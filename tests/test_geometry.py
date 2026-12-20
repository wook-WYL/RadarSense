import unittest

from backend.geometry import geometry, project

MATLAB_ORIGIN_X = 0.20108698832046852
MATLAB_ORIGIN_Y = 0.025058061154804825


class GeometryTests(unittest.TestCase):
    def test_matlab_recommended_baseline(self):
        model = geometry({"geometry": {
            "enabled": True, "layout": "horizontal", "origin_mode": "front_center",
            "reference": "matlab-v4.2-recommended",
            "radar_a_length_m": 0.044, "radar_b_length_m": 0.044,
            "radar_a_width_m": 0.015, "radar_b_width_m": 0.015,
            "gap_m": 0.389350298581, "center_distance_m": 0.425,
            "yaw_a_deg": 31.25, "yaw_b_deg": -31.25,
            "offset_a_x_m": 0.0, "offset_a_y_m": 0.00625,
            "offset_b_x_m": 0.0, "offset_b_y_m": 0.00625,
        }})
        a, b = model["radars"]["A"], model["radars"]["B"]
        self.assertEqual(model["origin_mode"], "front_center")
        self.assertEqual(model["reference"], "matlab-v4.2-recommended")
        self.assertEqual(model["center_distance_m"], 0.425)
        self.assertEqual(model["radar_a_width_m"], 0.015)
        self.assertAlmostEqual(a["x_m"], -MATLAB_ORIGIN_X, places=12)
        self.assertAlmostEqual(a["y_m"], MATLAB_ORIGIN_Y, places=12)
        self.assertAlmostEqual(b["x_m"], MATLAB_ORIGIN_X, places=12)
        self.assertAlmostEqual(b["y_m"], MATLAB_ORIGIN_Y, places=12)
        self.assertAlmostEqual(a["center_x_m"], -0.2125, places=12)
        self.assertAlmostEqual(a["center_y_m"], 0.00625, places=12)
        self.assertEqual(a["yaw_deg"], 31.25)
        self.assertEqual(b["yaw_deg"], -31.25)
        # Same local reading as MATLAB recommended-layout calculation.
        p = project({"x_m": -0.782, "y_m": 1.713}, a)
        self.assertAlmostEqual(p["global_x_m"], 0.019030520042260492, places=12)
        self.assertAlmostEqual(p["global_y_m"], 1.89520278349909, places=12)
        self.assertAlmostEqual(p["global_angle_deg"], 0.5753114362069383, places=9)

    def test_legacy_center_origin_is_unchanged(self):
        model = geometry({"geometry": {
            "enabled": True, "layout": "horizontal",
            "radar_a_length_m": 0.05, "radar_b_length_m": 0.05, "gap_m": 0.4,
            "center_distance_m": None, "yaw_a_deg": -31.0, "yaw_b_deg": 31.0,
            "offset_a_x_m": 0.0, "offset_a_y_m": 0.0,
            "offset_b_x_m": 0.0, "offset_b_y_m": 0.0,
        }})
        self.assertEqual(model["origin_mode"], "center")
        self.assertEqual(model["radars"]["A"]["x_m"], -0.225)
        self.assertNotIn("center_x_m", model["radars"]["A"])

    def test_invalid_origin_mode(self):
        with self.assertRaises(ValueError):
            geometry({"geometry": {"enabled": True, "layout": "horizontal",
                                   "origin_mode": "rear_center", "radar_a_length_m": 0.044,
                                   "radar_b_length_m": 0.044, "gap_m": 0.1}})


if __name__ == "__main__":
    unittest.main()
