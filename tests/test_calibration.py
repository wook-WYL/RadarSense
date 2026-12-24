"""Tests for geometry calibration, covariance fusion, parsing and auth.

Written alongside feat/geometry-calibration-and-hardening.  Run with:
    python -m unittest tests.test_calibration -v
"""
import csv
import importlib.util
import json
import math
import struct
import tempfile
import unittest
from pathlib import Path

from backend.auth import token_authorized
from backend.geometry import geometry, project
from backend.radar import parse, plausible
from backend.tracking.kalman import CVKalmanTracker
from backend.tracking.models import Observation

ROOT = Path(__file__).resolve().parents[1]


def load_calibrate_tool():
    spec = importlib.util.spec_from_file_location(
        "calibrate_geometry", ROOT / "tools" / "calibrate_geometry.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def base_config(calibration=None):
    cfg = {"geometry": {
        "enabled": True, "layout": "horizontal", "origin_mode": "front_center",
        "radar_a_length_m": 0.044, "radar_b_length_m": 0.044,
        "gap_m": 0.389350298581, "center_distance_m": 0.425,
        "yaw_a_deg": 31.25, "yaw_b_deg": -31.25,
        "offset_a_x_m": 0.0, "offset_a_y_m": 0.00625,
        "offset_b_x_m": 0.0, "offset_b_y_m": 0.00625,
    }}
    if calibration is not None:
        cfg["geometry"]["calibration"] = calibration
    return cfg


CAL = {
    "enabled": True, "version": "test-v1", "date": "2026-12-24",
    "radars": {
        "A": {"tx_m": -0.21, "ty_m": 0.004, "yaw_deg": 30.0,
              "range_scale": 1.02, "range_bias_m": -0.01,
              "sigma_range_m": 0.03, "sigma_angle_deg": 1.2},
        "B": {"tx_m": 0.214, "ty_m": 0.007, "yaw_deg": -32.0,
              "range_scale": 0.99, "range_bias_m": 0.005,
              "sigma_range_m": 0.03, "sigma_angle_deg": 1.3},
    },
    "residual_rms_m": 0.06, "holdout_ab_median_m": 0.11,
}


class GeometryCalibrationTests(unittest.TestCase):
    def test_disabled_calibration_keeps_legacy_projection(self):
        legacy = geometry(base_config())
        disabled = geometry(base_config(dict(CAL, enabled=False)))
        target = {"x_m": -0.5, "y_m": 2.0}
        self.assertEqual(project(target, legacy["radars"]["A"]),
                         project(target, disabled["radars"]["A"]))
        self.assertFalse(disabled["calibration"]["enabled"])

    def test_enabled_calibration_replaces_pose_and_corrects_range(self):
        model = geometry(base_config(CAL))
        pose = model["radars"]["A"]
        self.assertEqual((pose["x_m"], pose["y_m"], pose["yaw_deg"]), (-0.21, 0.004, 30.0))
        # Local point straight ahead at 2 m: corrected range 1.02*2-0.01=2.03,
        # rotated by yaw 30 deg from +Y.
        result = project({"x_m": 0.0, "y_m": 2.0}, pose)
        self.assertAlmostEqual(result["global_x_m"], -0.21 + 2.03 * math.sin(math.radians(30)))
        self.assertAlmostEqual(result["global_y_m"], 0.004 + 2.03 * math.cos(math.radians(30)))

    def test_enabled_calibration_requires_both_radars(self):
        broken = dict(CAL, radars={"A": CAL["radars"]["A"]})
        with self.assertRaises(ValueError):
            geometry(base_config(broken))

    def test_calibration_metadata_in_model(self):
        model = geometry(base_config(CAL))
        self.assertEqual(model["calibration"]["version"], "test-v1")
        self.assertAlmostEqual(model["calibration"]["residual_rms_m"], 0.06)


class ObservationCovarianceTests(unittest.TestCase):
    def test_covariance_must_be_complete_and_psd(self):
        with self.assertRaises(ValueError):
            Observation("A", 0, 2, 0, 0, cov_xx=0.01)
        with self.assertRaises(ValueError):
            Observation("A", 0, 2, 0, 0, cov_xx=0.01, cov_xy=0.1, cov_yy=0.01)
        obs = Observation("A", 0, 2, 0, 0, cov_xx=0.01, cov_xy=0.0, cov_yy=0.04)
        self.assertTrue(obs.has_covariance)

    def test_weighted_fusion_prefers_low_covariance(self):
        tracker = CVKalmanTracker({})
        precise = Observation("A", 0.0, 3.0, -0.2, 0.0,
                              cov_xx=0.0001, cov_xy=0.0, cov_yy=0.0001)
        vague = Observation("B", 0.3, 3.0, 0.2, 0.0,
                            cov_xx=0.09, cov_xy=0.0, cov_yy=0.09)
        result = tracker.update([precise, vague], 0.1)
        self.assertEqual(result.used_measurements, 2)
        self.assertLess(abs(result.x_m - 0.0), 0.02)  # not the 0.15 midpoint

    def test_pair_gate_expands_with_covariance_but_clamps(self):
        tracker = CVKalmanTracker({})
        seed = Observation("A", 0.0, 4.0, -0.2, 0.0,
                           cov_xx=0.04, cov_xy=0.0, cov_yy=0.04)
        far = Observation("B", 0.55, 4.0, 0.2, 0.0,
                          cov_xx=0.04, cov_xy=0.0, cov_yy=0.04)
        self.assertTrue(tracker._pair_compatible(seed, far))   # d2 small, <= 2*radius
        too_far = Observation("B", 0.9, 4.0, 0.2, 0.0,
                              cov_xx=0.04, cov_xy=0.0, cov_yy=0.04)
        self.assertFalse(tracker._pair_compatible(seed, too_far))  # beyond clamp


def encode(value):
    """LD2450 sign-magnitude encoding used by backend.radar.decode."""
    return (0x8000 | value) if value >= 0 else -value


def make_frame(targets):
    slots = []
    for x_mm, y_mm, speed_cm_s in targets:
        slots.append((encode(x_mm), encode(y_mm), encode(speed_cm_s), 10))
    while len(slots) < 3:
        slots.append((0, 0, 0, 0))
    return bytes.fromhex("AA FF 03 00") + struct.pack("<12H", *sum(slots, ())) \
        + bytes.fromhex("55 CC")


class ParserValidationTests(unittest.TestCase):
    def test_plausible_limits(self):
        self.assertTrue(plausible(0.5, 2.0, 1.0))
        self.assertFalse(plausible(0.0, -1.0, 0.0))    # behind radar
        self.assertFalse(plausible(0.0, 7.0, 0.0))     # beyond range
        self.assertFalse(plausible(3.0, 0.5, 0.0))     # beyond angle
        self.assertFalse(plausible(0.0, 2.0, 20.0))    # impossible speed

    def test_parse_drops_and_counts_implausible(self):
        frame = parse(make_frame([(500, 2000, 100), (0, -1000, 0), (0, 2000, 2000)]))
        self.assertEqual(frame["target_count"], 1)
        self.assertEqual(frame["rejected_targets"], 2)
        self.assertEqual(frame["targets"][0]["slot"], 1)


class AuthTests(unittest.TestCase):
    def test_disabled_allows_everything(self):
        self.assertTrue(token_authorized(None))
        self.assertTrue(token_authorized(""))

    def test_bearer_and_query_forms(self):
        self.assertTrue(token_authorized("s3cret", "Bearer s3cret"))
        self.assertTrue(token_authorized("s3cret", None, "s3cret"))
        self.assertFalse(token_authorized("s3cret", "Bearer wrong"))
        self.assertFalse(token_authorized("s3cret"))
        self.assertFalse(token_authorized("s3cret", "Basic s3cret"))


class CalibrateToolTests(unittest.TestCase):
    def test_synthetic_extrinsic_recovery(self):
        tool = load_calibrate_tool()
        truth_points = [(x, y) for y in (1.0, 2.0, 3.0, 4.0)
                        for x in (-1.5, -0.5, 0.5, 1.5)]
        true_params = {
            "A": (-0.21, 0.004, 30.0, 1.02, -0.01),
            "B": (0.214, 0.007, -32.0, 0.99, 0.005),
        }

        def to_local(params, gx, gy):
            tx, ty, yaw, scale, bias = params
            dx, dy = gx - tx, gy - ty
            theta = math.radians(yaw)
            # Inverse of project(): rotate by -yaw in project convention.
            xc = dx * math.cos(theta) - dy * math.sin(theta)
            yc = dx * math.sin(theta) + dy * math.cos(theta)
            r_corr = math.hypot(xc, yc)
            phi = math.atan2(xc, yc)
            r = (r_corr - bias) / scale
            return r * math.sin(phi), r * math.cos(phi)

        with tempfile.TemporaryDirectory() as tmp:
            frames_path = Path(tmp) / "frames.jsonl"
            points_path = Path(tmp) / "points.csv"
            with open(points_path, "w", newline="", encoding="utf-8") as fh:
                writer = csv.writer(fh)
                writer.writerow(["point_id", "x_m", "y_m", "start_ns", "end_ns"])
                for i, (gx, gy) in enumerate(truth_points):
                    writer.writerow([f"p{i}", gx, gy, i * 10**10, (i + 1) * 10**10 - 1])
            with open(frames_path, "w", encoding="utf-8") as fh:
                for i, (gx, gy) in enumerate(truth_points):
                    for radar, params in true_params.items():
                        lx, ly = to_local(params, gx, gy)
                        for k in range(30):
                            fh.write(json.dumps({
                                "radar_id": radar,
                                "timestamp_ns": i * 10**10 + k * 10**8,
                                "targets": [{"x_m": lx, "y_m": ly}],
                            }) + "\n")
            fitted, report = tool.calibrate(str(frames_path), str(points_path),
                                            min_samples=20)
        for radar, expected in true_params.items():
            got = fitted[radar]
            self.assertAlmostEqual(got[0], expected[0], delta=0.01)
            self.assertAlmostEqual(got[1], expected[1], delta=0.01)
            self.assertAlmostEqual(got[2], expected[2], delta=0.5)
            self.assertAlmostEqual(got[3], expected[3], delta=0.01)
            self.assertAlmostEqual(got[4], expected[4], delta=0.02)
        self.assertLess(report["residual_rms_m"], 0.01)
        self.assertLess(report["holdout_ab_median_m"], 0.02)
        # Review/UI additions: absolute holdout P90, enough A/B pairs and
        # parameter-conditioning diagnostics are always reported.
        self.assertIn("holdout_error_p90_m", report)
        self.assertLess(report["holdout_error_p90_m"], 0.02)
        self.assertGreaterEqual(report["holdout_ab_points"], 2)
        for radar in ("A", "B"):
            info = report["radars"][radar]
            self.assertIn("condition_number", info)
            self.assertIn("samples_min", info)
            self.assertIsInstance(info["warnings"], list)


if __name__ == "__main__":
    unittest.main()
