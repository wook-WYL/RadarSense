"""Regression tests for calibration robustness/likelihood review (2026-12-24)."""
import csv
import json
import math
import tempfile
import unittest
from pathlib import Path

from tests.test_calibration import load_calibrate_tool


class CalibrationAuditTests(unittest.TestCase):
    def setUp(self):
        self.tool = load_calibrate_tool()

    def test_densest_cluster_median_does_not_mix_two_groups(self):
        # Two equal groups on opposite sides of a 0.6m gap: component-wise
        # median of all samples would land in the empty gap. Densest-cluster
        # seed must return one real group and its inlier count.
        points = [(0.0, 2.0)] * 5 + [(0.6, 2.0)] * 5
        centre, kept = self.tool.robust_median(points)
        self.assertEqual(kept, 5)
        self.assertLess(abs(centre[0] - 0.0), 1e-9)
        self.assertAlmostEqual(centre[1], 2.0)

    def test_overlapping_point_windows_are_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "points.csv"
            with open(path, "w", newline="", encoding="utf-8") as fh:
                w = csv.writer(fh)
                w.writerow(["point_id", "x_m", "y_m", "start_ns", "end_ns"])
                w.writerow(["P1", 0, 2, 100, 500])
                w.writerow(["P2", 0.5, 2, 400, 800])  # overlaps P1
                w.writerow(["P3", 1, 2, 900, 1200])
                w.writerow(["P4", -1, 2, 1300, 1600])
            with self.assertRaisesRegex(ValueError, "overlap"):
                self.tool.load_points(str(path))

    def test_min_samples_counts_dominant_cluster_inliers_not_raw_points(self):
        # A crowd of two equally sized groups produces many raw samples but no
        # dominant 20-sample cluster; that point must not enter the fit.
        with tempfile.TemporaryDirectory() as tmp:
            fp = Path(tmp) / "frames.jsonl"
            with open(fp, "w", encoding="utf-8") as fh:
                for i in range(15):
                    for radar in ("A", "B"):
                        for x in (0.0, 0.8):
                            fh.write(json.dumps({
                                "radar_id": radar, "timestamp_ns": 100 + i,
                                "targets": [{"x_m": x, "y_m": 2.0}],
                            }) + "\n")
            points = [{"point_id": "P1", "start_ns": 50, "end_ns": 999}]
            got = self.tool.collect_observations(str(fp), points, min_samples=20)
        self.assertEqual(got["A"].get("P1"), None)
        self.assertEqual(got["B"].get("P1"), None)

    def test_fit_respects_physical_bounds(self):
        import numpy as np
        local = np.array([[0.0, 1.0], [0.5, 2.0], [-0.5, 2.0], [0.0, 3.0], [1.0, 1.5], [-1.0, 1.5]])
        # Very inconsistent truth (range scale would want to explode); output
        # must still stay inside the documented physical bounds.
        truth = local * np.array([10.0, 20.0]) + np.array([3.0, 5.0])
        params, _ = self.tool.fit_radar(local, truth, self.tool.NOMINAL["A"])
        self.assertTrue(np.all(params >= self.tool.PARAM_LOWER - 1e-9))
        self.assertTrue(np.all(params <= self.tool.PARAM_UPPER + 1e-9))


if __name__ == "__main__":
    unittest.main()
