#!/usr/bin/env python3
"""Offline dual-radar extrinsic calibration for RadarSense.

Reads a recorded session (frames.jsonl as written by backend.storage) plus a
ground-truth point table and fits, per radar, five parameters:
(tx_m, ty_m, yaw_deg, range_scale, range_bias_m).  Angle zero-bias is
absorbed into yaw_deg.  Output is a YAML snippet for
geometry.calibration in config.yaml plus a residual report.

Ground-truth CSV columns: point_id,x_m,y_m,start_ns,end_ns
  x_m/y_m are the surveyed global coordinates of the reference target,
  start_ns/end_ns bound the recording window for that point (wall-clock
  nanoseconds, matching frames.jsonl timestamp_ns).

Method: per point and radar, take the robust median local observation;
fit with Levenberg-Marquardt (numeric Jacobian, Huber reweighting).
Every 4th point is held out (when at least 8 points are usable) to report
honest prediction error and the A/B projection difference on unseen points.
The printed parameters are refitted on all points.

Only numpy + standard library; this tool is not part of the runtime.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

NOMINAL = {
    "A": (-0.201087, 0.025058, 31.25, 1.0, 0.0),
    "B": (0.201087, 0.025058, -31.25, 1.0, 0.0),
}
PARAM_NAMES = ("tx_m", "ty_m", "yaw_deg", "range_scale", "range_bias_m")
# Physical bounds must match backend.geometry._calibration so the wizard never
# returns a result that cannot be validated/written.  LM steps are projected
# into these bounds instead of allowing unphysical negative range scale etc.
PARAM_LOWER = np.array([-2.0, -2.0, -180.0, 0.5, -1.0])
PARAM_UPPER = np.array([2.0, 2.0, 180.0, 1.5, 1.0])


def predict(params, local_xy):
    """params (5,) + local (N,2) -> global (N,2)."""
    tx, ty, yaw_deg, scale, bias = params
    x = local_xy[:, 0]
    y = local_xy[:, 1]
    r = np.hypot(x, y)
    phi = np.arctan2(x, y)
    r_corr = np.maximum(0.0, scale * r + bias)
    xc = r_corr * np.sin(phi)
    yc = r_corr * np.cos(phi)
    theta = math.radians(yaw_deg)
    c, s = math.cos(theta), math.sin(theta)
    gx = tx + xc * c + yc * s
    gy = ty - xc * s + yc * c
    return np.column_stack([gx, gy])


def fit_radar(local_xy, truth_xy, init, iterations=100):
    """Robust LM fit; returns (params, residuals (N,2))."""
    params = np.array(init, dtype=float)
    local_xy = np.asarray(local_xy, dtype=float)
    truth_xy = np.asarray(truth_xy, dtype=float)
    if len(local_xy) < 4:
        raise ValueError("need at least 4 points per radar to fit 5 parameters")
    steps = np.array([1e-4, 1e-4, 1e-3, 1e-5, 1e-4])
    lam = 1e-3
    weights = np.ones(len(local_xy))
    for _ in range(iterations):
        residual = (predict(params, local_xy) - truth_xy).ravel()
        cost = float(np.sum((weights.repeat(2)) * residual ** 2))
        jac = np.empty((len(residual), len(params)))
        for j in range(len(params)):
            bumped = params.copy()
            bumped[j] += steps[j]
            jac[:, j] = ((predict(bumped, local_xy) - truth_xy).ravel() - residual) / steps[j]
        w = np.repeat(weights, 2)
        jw = jac * np.sqrt(w)[:, None]
        rw = residual * np.sqrt(w)
        try:
            delta = np.linalg.solve(jw.T @ jw + lam * np.eye(len(params)), -(jw.T @ rw))
        except np.linalg.LinAlgError:
            break
        candidate = np.clip(params + delta, PARAM_LOWER, PARAM_UPPER)
        cand_residual = (predict(candidate, local_xy) - truth_xy).ravel()
        cand_cost = float(np.sum(w * cand_residual ** 2))
        if cand_cost < cost:
            params = candidate
            lam = max(lam * 0.3, 1e-9)
            if np.max(np.abs(delta)) < 1e-10:
                break
        else:
            lam *= 10.0
            if lam > 1e9:
                break
        # Huber reweighting on per-point residual norm (delta = 0.15 m).
        norms = np.hypot(*(predict(params, local_xy) - truth_xy).T)
        weights = np.where(norms <= 0.15, 1.0, 0.15 / np.maximum(norms, 1e-9))
    return params, predict(params, local_xy) - truth_xy


def robust_median(points, cluster_radius_m=0.35):
    """Densest-cluster median in local coordinates (multi-target/ghost robust).

    Taking the component-wise median of *all* detections can land between a
    stationary operator and a second person/ghost.  Instead pick the sample
    with the most neighbours within cluster_radius_m, then take the component
    median of that inlier cluster.  Returns (center_xy, inlier_count).
    """
    arr = np.asarray(points, dtype=float)
    if arr.ndim != 2 or len(arr) == 0:
        raise ValueError("no samples for robust_median")
    finite = np.isfinite(arr).all(axis=1)
    arr = arr[finite]
    if len(arr) == 0:
        raise ValueError("no finite samples for robust_median")
    # Limit candidate centers to ~256 evenly-spaced samples; enough for 30 s
    # at 10 Hz without quadratic blow-up if a generous window is recorded.
    stride = max(1, len(arr) // 256)
    seeds = arr[::stride]
    # Chunk candidate counting to bound peak memory for long point windows.
    counts = np.empty(len(seeds), dtype=int)
    for start in range(0, len(seeds), 64):
        block = seeds[start:start + 64]
        diff = arr[None, :, :] - block[:, None, :]
        counts[start:start + len(block)] = (np.hypot(diff[..., 0], diff[..., 1]) <= cluster_radius_m).sum(axis=1)
    seed = seeds[int(np.argmax(counts))]
    keep = np.hypot(arr[:, 0] - seed[0], arr[:, 1] - seed[1]) <= cluster_radius_m
    centre = np.median(arr[keep], axis=0)
    return centre, int(keep.sum())


def load_points(path):
    points = []
    with open(path, newline="", encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        required = {"point_id", "x_m", "y_m", "start_ns", "end_ns"}
        if reader.fieldnames is None or not required.issubset(set(reader.fieldnames)):
            raise ValueError(f"points CSV must have columns {sorted(required)}")
        for row in reader:
            start, end = int(row["start_ns"]), int(row["end_ns"])
            if end <= start:
                raise ValueError(f"point {row['point_id']}: end_ns must exceed start_ns")
            points.append({
                "point_id": row["point_id"],
                "truth": (float(row["x_m"]), float(row["y_m"])),
                "start_ns": start, "end_ns": end,
            })
    if len(points) < 4:
        raise ValueError("need at least 4 ground-truth points")
    intervals = sorted((p["start_ns"], p["end_ns"], p["point_id"]) for p in points)
    for (_, previous_end, previous_id), (start, _, point_id) in zip(intervals, intervals[1:]):
        if start < previous_end:
            raise ValueError(f"point windows overlap: {previous_id} and {point_id}")
    return points


def collect_observations(frames_path, points, min_samples):
    """Return {radar_id: {point_id: (median_local_xy, samples)}}."""
    buckets = {p["point_id"]: {"A": [], "B": []} for p in points}
    with open(frames_path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            frame = json.loads(line)
            radar = frame.get("radar_id")
            stamp = frame.get("timestamp_ns")
            if radar not in ("A", "B") or not isinstance(stamp, (int, float)):
                continue
            for point in points:
                if point["start_ns"] <= stamp <= point["end_ns"]:
                    for target in frame.get("targets") or []:
                        x, y = target.get("x_m"), target.get("y_m")
                        if (isinstance(x, (int, float)) and isinstance(y, (int, float))
                                and not isinstance(x, bool) and not isinstance(y, bool)
                                and math.isfinite(x) and math.isfinite(y)):
                            buckets[point["point_id"]][radar].append((float(x), float(y)))
                    break
    result = {"A": {}, "B": {}}
    for point in points:
        for radar in ("A", "B"):
            samples = buckets[point["point_id"]][radar]
            if len(samples) >= min_samples:
                centre, kept = robust_median(samples)
                # Require enough inliers in the dominant cluster, not merely
                # enough raw detections (a crowd of ghosts must not pass).
                if kept >= min_samples:
                    result[radar][point["point_id"]] = (centre, kept, len(samples))
    return result


def sigma_estimates(params, local_xy, residuals):
    """Rough radial/tangential noise sigmas from fit residuals."""
    tx, ty = params[0], params[1]
    predicted = predict(params, local_xy)
    radial = predicted - np.array([tx, ty])
    ranges = np.maximum(np.hypot(radial[:, 0], radial[:, 1]), 1e-6)
    er = radial / ranges[:, None]
    et = np.column_stack([er[:, 1], -er[:, 0]])
    res_r = np.sum(residuals * er, axis=1)
    res_t = np.sum(residuals * et, axis=1)
    sigma_r = float(np.std(res_r)) if len(res_r) > 1 else 0.03
    sigma_angle = float(np.degrees(np.std(res_t / ranges))) if len(res_t) > 1 else 1.2
    return max(sigma_r, 0.005), min(max(sigma_angle, 0.1), 10.0)


def parameter_condition(params, local_xy):
    """Column-normalised Jacobian condition (collinearity / observability)."""
    params = np.asarray(params, dtype=float)
    local_xy = np.asarray(local_xy, dtype=float)
    steps = np.array([1e-4, 1e-4, 1e-3, 1e-5, 1e-4])
    base = predict(params, local_xy).ravel()
    columns = []
    for j, step in enumerate(steps):
        bumped = params.copy()
        bumped[j] += step
        columns.append((predict(bumped, local_xy).ravel() - base) / step)
    jac = np.column_stack(columns)
    norms = np.linalg.norm(jac, axis=0)
    if np.any(norms < 1e-15):
        return None
    singular = np.linalg.svd(jac / norms[None, :], compute_uv=False)
    if singular[-1] <= 1e-12:
        return None
    return float(singular[0] / singular[-1])


def parameter_warnings(radar, params, condition, residual_rms):
    warnings = []
    nominal = np.array(NOMINAL[radar], dtype=float)
    yaw_delta = ((params[2] - nominal[2] + 180.0) % 360.0) - 180.0
    translation = float(np.hypot(params[0] - nominal[0], params[1] - nominal[1]))
    if abs(yaw_delta) > 20.0:
        warnings.append(f"radar {radar}: yaw differs from nominal by {yaw_delta:+.2f} deg; verify mounting/coordinate handedness")
    if translation > 0.50:
        warnings.append(f"radar {radar}: origin shifted {translation:.3f} m from nominal; verify truth origin/front-center")
    if not 0.85 <= params[3] <= 1.15:
        warnings.append(f"radar {radar}: range_scale {params[3]:.4f} outside 0.85..1.15; possible scale/position trade-off")
    if abs(params[4]) > 0.30:
        warnings.append(f"radar {radar}: range_bias {params[4]:+.3f} m is large; verify point distance/range units")
    if condition is None or condition > 1e5:
        warnings.append(f"radar {radar}: geometry is poorly conditioned (condition={condition}); points may be nearly collinear or lack range/angle diversity")
    if residual_rms > 0.15:
        warnings.append(f"radar {radar}: in-sample residual RMS {residual_rms:.3f} m is high")
    return warnings


def calibrate(frames_path, points_path, min_samples=20):
    points = load_points(points_path)
    observations = collect_observations(frames_path, points, min_samples)
    truth = {p["point_id"]: np.array(p["truth"], dtype=float) for p in points}
    order = [p["point_id"] for p in points]
    report = {"points": len(points), "radars": {}}
    fitted = {}
    holdout_ids = set(order[3::4]) if len(order) >= 8 else set()
    holdout_pred = {}
    for radar in ("A", "B"):
        usable = [pid for pid in order if pid in observations[radar]]
        if len(usable) < 4:
            raise ValueError(
                f"radar {radar}: only {len(usable)} points with >= {min_samples} samples")
        local = np.array([observations[radar][pid][0] for pid in usable])
        inlier_counts = [observations[radar][pid][1] for pid in usable]
        target = np.array([truth[pid] for pid in usable])
        train = [i for i, pid in enumerate(usable) if pid not in holdout_ids]
        if holdout_ids and len(train) >= 4:
            train_params, _ = fit_radar(local[train], target[train], NOMINAL[radar])
            for i, pid in enumerate(usable):
                if pid in holdout_ids:
                    holdout_pred.setdefault(pid, {})[radar] = predict(
                        train_params, local[i:i + 1])[0]
        params, residuals = fit_radar(local, target, NOMINAL[radar])
        fitted[radar] = params
        sigma_r, sigma_a = sigma_estimates(params, local, residuals)
        norms = np.hypot(residuals[:, 0], residuals[:, 1])
        rms = float(np.sqrt(np.mean(norms ** 2)))
        condition = parameter_condition(params, local)
        warnings = parameter_warnings(radar, params, condition, rms)
        report.setdefault("warnings", []).extend(warnings)
        report["radars"][radar] = {
            "params": dict(zip(PARAM_NAMES, (float(v) for v in params))),
            "sigma_range_m": sigma_r,
            "sigma_angle_deg": sigma_a,
            "points_used": len(usable),
            "samples_min": int(min(inlier_counts)),
            "samples_median": float(np.median(inlier_counts)),
            "residual_rms_m": rms,
            "residual_max_m": float(np.max(norms)),
            "condition_number": condition,
            "warnings": warnings,
        }
    if holdout_pred:
        errors, ab_diffs = [], []
        for pid, preds in holdout_pred.items():
            for radar, pred in preds.items():
                errors.append(float(np.hypot(*(pred - truth[pid]))))
            if "A" in preds and "B" in preds:
                ab_diffs.append(float(np.hypot(*(preds["A"] - preds["B"]))))
        report["holdout_points"] = len(holdout_pred)
        report["holdout_ab_points"] = len(ab_diffs)
        report["holdout_error_median_m"] = float(np.median(errors)) if errors else None
        report["holdout_error_p90_m"] = float(np.percentile(errors, 90)) if errors else None
        report["holdout_ab_median_m"] = float(np.median(ab_diffs)) if ab_diffs else None
        report["holdout_ab_p90_m"] = float(np.percentile(ab_diffs, 90)) if ab_diffs else None
    report["residual_rms_m"] = float(np.sqrt(np.mean(
        [r["residual_rms_m"] ** 2 for r in report["radars"].values()])))
    return fitted, report


def render_yaml(report, version, date):
    lines = [
        "  calibration:",
        "    enabled: true",
        f"    version: {json.dumps(version)}",
        f"    date: {json.dumps(date)}",
        "    radars:",
    ]
    for radar in ("A", "B"):
        info = report["radars"][radar]
        p = info["params"]
        lines += [
            f"      {radar}:",
            f"        tx_m: {p['tx_m']:.6f}",
            f"        ty_m: {p['ty_m']:.6f}",
            f"        yaw_deg: {p['yaw_deg']:.4f}",
            f"        range_scale: {p['range_scale']:.6f}",
            f"        range_bias_m: {p['range_bias_m']:.6f}",
            f"        sigma_range_m: {info['sigma_range_m']:.4f}",
            f"        sigma_angle_deg: {info['sigma_angle_deg']:.3f}",
        ]
    lines.append(f"    residual_rms_m: {report['residual_rms_m']:.4f}")
    for key in ("holdout_error_median_m", "holdout_error_p90_m",
                "holdout_ab_median_m", "holdout_ab_p90_m", "holdout_points",
                "holdout_ab_points"):
        if key not in report:
            continue
        value = report.get(key)
        if value is None:
            lines.append(f"    {key}: null")
        elif key in ("holdout_points", "holdout_ab_points"):
            lines.append(f"    {key}: {int(value)}")
        else:
            lines.append(f"    {key}: {float(value):.4f}")
    for warning in report.get("warnings") or []:
        # JSON string is valid YAML double-quoted scalar.
        lines.append(f"    # WARNING: {json.dumps(warning, ensure_ascii=False)}")
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Fit per-radar extrinsic calibration from a recorded "
                    "session and surveyed ground-truth points.")
    parser.add_argument("frames", help="frames.jsonl from a recorded session")
    parser.add_argument("points", help="CSV: point_id,x_m,y_m,start_ns,end_ns")
    parser.add_argument("--min-samples", type=int, default=20,
                        help="minimum target samples per point/radar (default 20)")
    parser.add_argument("--version", default="calibration-v1",
                        help="calibration version string for the YAML output")
    parser.add_argument("--date", default="",
                        help="calibration date string, e.g. 2026-12-25")
    parser.add_argument("--output", help="also write the YAML snippet to this file")
    args = parser.parse_args(argv)
    for path in (args.frames, args.points):
        if not Path(path).is_file():
            parser.error(f"input file not found: {path}")
    if args.min_samples < 1:
        parser.error("--min-samples must be >= 1")
    try:
        _, report = calibrate(args.frames, args.points, args.min_samples)
    except (ValueError, json.JSONDecodeError) as exc:
        print(f"calibration failed: {exc}", file=sys.stderr)
        return 2
    print(f"points: {report['points']}")
    for radar in ("A", "B"):
        info = report["radars"][radar]
        print(f"radar {radar}: used {info['points_used']} points, "
              f"residual RMS {info['residual_rms_m']:.3f} m, "
              f"max {info['residual_max_m']:.3f} m, params {info['params']}")
    if "holdout_points" in report:
        print(f"holdout: {report['holdout_points']} points ({report.get('holdout_ab_points', 0)} A/B pairs), "
              f"absolute error median {report['holdout_error_median_m']:.3f} m / "
              f"P90 {report['holdout_error_p90_m']:.3f} m, "
              f"A/B difference median {report['holdout_ab_median_m']} / P90 {report['holdout_ab_p90_m']}")
    for warning in report.get("warnings") or []:
        print(f"WARNING: {warning}", file=sys.stderr)
    print("\n# Paste under geometry: in config.yaml (replacing the old block)")
    yaml_text = render_yaml(report, args.version, args.date or "unspecified")
    print(yaml_text)
    if args.output:
        Path(args.output).write_text(yaml_text, encoding="utf-8")
        print(f"YAML written to {args.output}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
