"""Guided-calibration backend helpers.

Reuses the offline fitting logic in tools/calibrate_geometry.py (loaded by
path so the CLI tool and the web wizard share one implementation), validates
wizard payloads, persists per-session ground-truth point windows next to the
recording, and writes fitted parameters back into config.yaml.

Config write-back is text-level: only the ``geometry.calibration`` block is
replaced (or appended under ``geometry:`` when absent), everything else --
including comments -- is preserved byte for byte.  A timestamped backup copy
of config.yaml is made before every write.  The running service does not
reload config; a restart is required for new calibration to take effect.
"""
from __future__ import annotations

import csv
import importlib.util
import json
import math
import re
import shutil
import tempfile
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
_SESSION_ID = re.compile(r"^[0-9a-f]{32}$")
_POINT_ID = re.compile(r"^[A-Za-z0-9_-]{1,32}$")
PARAM_BOUNDS = {
    "tx_m": (-2, 2), "ty_m": (-2, 2), "yaw_deg": (-180, 180),
    "range_scale": (0.5, 1.5), "range_bias_m": (-1, 1),
    "sigma_range_m": (0.001, 1), "sigma_angle_deg": (0.01, 30),
}
# Acceptance: holdout A/B projection difference within 3 m.
ACCEPT_MEDIAN_M = 0.15
ACCEPT_P90_M = 0.25

_tool = None


def _load_tool():
    global _tool
    if _tool is None:
        spec = importlib.util.spec_from_file_location(
            "radarsense_calibrate_geometry", ROOT / "tools" / "calibrate_geometry.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        _tool = module
    return _tool


def valid_session_id(value) -> bool:
    return isinstance(value, str) and bool(_SESSION_ID.match(value))


def _number(value, low, high, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name} 必须是 {low} 至 {high} 的有限数值")
    return float(value)


def _timestamp(value, name):
    if isinstance(value, str) and value.isdigit():
        value = int(value)
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ValueError(f"{name} 必须是正整数纳秒时间戳")
    return value


def validate_points(raw, require_windows=True):
    """Normalise wizard ground-truth points; raise ValueError on bad input."""
    if not isinstance(raw, list) or not 4 <= len(raw) <= 64:
        raise ValueError("真值点数量必须是 4 至 64 个")
    points, seen = [], set()
    for entry in raw:
        if not isinstance(entry, dict):
            raise ValueError("每个真值点必须是对象")
        pid = entry.get("point_id")
        if not isinstance(pid, str) or not _POINT_ID.match(pid) or pid in seen:
            raise ValueError(f"point_id 无效或重复: {pid!r}")
        seen.add(pid)
        point = {
            "point_id": pid,
            "x_m": _number(entry.get("x_m"), -6, 6, f"{pid}.x_m"),
            "y_m": _number(entry.get("y_m"), -1, 8, f"{pid}.y_m"),
        }
        if require_windows or entry.get("start_ns") is not None:
            start = _timestamp(entry.get("start_ns"), f"{pid}.start_ns")
            end = _timestamp(entry.get("end_ns"), f"{pid}.end_ns")
            if end <= start:
                raise ValueError(f"{pid}: end_ns 必须大于 start_ns")
            if end - start > 3600 * 1_000_000_000:
                raise ValueError(f"{pid}: 采集窗口超过 1 小时")
            point.update(start_ns=start, end_ns=end)
        points.append(point)
    return points


def session_dir(sessions_root: Path, session_id) -> Path:
    if not valid_session_id(session_id):
        raise ValueError("session_id 无效")
    folder = (sessions_root / session_id).resolve()
    if folder.parent != sessions_root.resolve() or not folder.is_dir():
        raise ValueError("录制会话不存在")
    return folder


def save_points(sessions_root, session_id, raw_points):
    folder = session_dir(sessions_root, session_id)
    points = validate_points(raw_points, require_windows=False)
    payload = {"session_id": session_id, "saved_ns": time.time_ns(),
               "points": points}
    tmp = folder / "calibration_points.json.part"
    tmp.write_text(json.dumps(payload), encoding="utf-8")
    tmp.replace(folder / "calibration_points.json")
    return payload


def load_points(sessions_root, session_id):
    folder = session_dir(sessions_root, session_id)
    path = folder / "calibration_points.json"
    if not path.is_file():
        return {"session_id": session_id, "points": []}
    return json.loads(path.read_text(encoding="utf-8"))


def run_calibration(sessions_root, session_id, raw_points, min_samples=20):
    """Fit calibration for a recorded session; return report + acceptance."""
    folder = session_dir(sessions_root, session_id)
    frames = folder / "frames.jsonl"
    if not frames.is_file():
        raise ValueError("该会话没有 frames.jsonl")
    if frames.stat().st_size > 512 * 1024 * 1024:
        raise ValueError("frames.jsonl 过大（>512MB），请缩短录制后重试")
    points = validate_points(raw_points, require_windows=True)
    if isinstance(min_samples, bool) or not isinstance(min_samples, int) \
            or not 1 <= min_samples <= 10000:
        raise ValueError("min_samples 必须是 1 至 10000 的整数")
    tool = _load_tool()
    with tempfile.NamedTemporaryFile(
            "w", suffix=".csv", newline="", encoding="utf-8",
            delete=False) as fh:
        writer = csv.writer(fh)
        writer.writerow(["point_id", "x_m", "y_m", "start_ns", "end_ns"])
        for p in points:
            writer.writerow([p["point_id"], p["x_m"], p["y_m"],
                             p["start_ns"], p["end_ns"]])
        csv_path = fh.name
    try:
        _, report = tool.calibrate(str(frames), csv_path, min_samples)
    finally:
        Path(csv_path).unlink(missing_ok=True)
    median = report.get("holdout_ab_median_m")
    p90 = report.get("holdout_ab_p90_m")
    accepted = bool(median is not None and p90 is not None
                    and median < ACCEPT_MEDIAN_M and p90 < ACCEPT_P90_M)
    report["acceptance"] = {
        "accepted": accepted,
        "median_limit_m": ACCEPT_MEDIAN_M,
        "p90_limit_m": ACCEPT_P90_M,
        "note": ("留出点 A/B 投影差达标" if accepted else
                 "未达标或留出点不足（需至少 8 个可用点才有留出验证）"),
    }
    report["session_id"] = session_id
    return report


def validate_report(raw):
    """Validate a calibration report payload before writing it to config."""
    if not isinstance(raw, dict) or not isinstance(raw.get("radars"), dict):
        raise ValueError("标定结果格式无效")
    radars = {}
    for name in ("A", "B"):
        info = raw["radars"].get(name)
        if not isinstance(info, dict) or not isinstance(info.get("params"), dict):
            raise ValueError(f"标定结果缺少雷达 {name} 参数")
        params = {key: _number(info["params"].get(key), lo, hi, f"{name}.{key}")
                  for key, (lo, hi) in PARAM_BOUNDS.items()
                  if key in info["params"]}
        for key in ("tx_m", "ty_m", "yaw_deg", "range_scale", "range_bias_m"):
            if key not in params:
                raise ValueError(f"标定结果缺少 {name}.{key}")
        radars[name] = {
            "params": params,
            "sigma_range_m": _number(info.get("sigma_range_m"), 0.001, 1,
                                     f"{name}.sigma_range_m"),
            "sigma_angle_deg": _number(info.get("sigma_angle_deg"), 0.01, 30,
                                       f"{name}.sigma_angle_deg"),
        }
    report = {"radars": radars}
    for key in ("residual_rms_m", "holdout_ab_median_m", "holdout_ab_p90_m"):
        value = raw.get(key)
        report[key] = None if value is None else _number(value, 0, 10, key)
    return report


def _replace_calibration_block(text: str, block: str) -> str:
    """Replace (or insert) the geometry.calibration block in config text."""
    lines = text.splitlines(keepends=True)
    geo = next((i for i, ln in enumerate(lines)
                if re.match(r"^geometry:\s*(#.*)?$", ln)), None)
    if geo is None:
        raise ValueError("config.yaml 中找不到 geometry: 段")
    # End of the geometry section: next top-level key or EOF.
    geo_end = next((i for i in range(geo + 1, len(lines))
                    if re.match(r"^[A-Za-z_][\w-]*:", lines[i])), len(lines))
    cal = next((i for i in range(geo + 1, geo_end)
                if re.match(r"^  calibration:\s*(#.*)?$", lines[i])), None)
    if cal is None:
        lines[geo_end:geo_end] = [block]
        return "".join(lines)
    cal_end = next((i for i in range(cal + 1, geo_end)
                    if lines[i].strip() and not lines[i].startswith(("   ", "\t"))),
                   geo_end)
    lines[cal:cal_end] = [block]
    return "".join(lines)


def apply_calibration(config_path: Path, raw_report, version=None):
    """Backup config.yaml and write the calibration block; return summary."""
    report = validate_report(raw_report)
    tool = _load_tool()
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    version = version if isinstance(version, str) and version.strip() \
        and len(version) <= 80 else f"wizard-{stamp}"
    date = datetime.now().strftime("%Y-%m-%d")
    block = tool.render_yaml(report, version, date)
    text = config_path.read_text(encoding="utf-8")
    updated = _replace_calibration_block(text, block)
    # Sanity: the result must still parse and pass geometry validation.
    import yaml
    from .geometry import geometry
    geometry(yaml.safe_load(updated))
    backup = config_path.with_name(
        f"{config_path.name}.bak-{stamp}")
    shutil.copy2(config_path, backup)
    tmp = config_path.with_suffix(".yaml.part")
    tmp.write_text(updated, encoding="utf-8")
    tmp.replace(config_path)
    return {"backup": backup.name, "version": version, "date": date,
            "restart_required": True}
