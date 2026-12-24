import math
import unittest

from backend.gimbal_follow import GimbalFollowBridge
from tests.test_gimbal_follow import FakeGimbal, FakeTracking


def set_bearing(tracker, degrees):
    rad = math.radians(degrees)
    tracker.latest["predicted_x_m"] = math.sin(rad) * 2.0
    tracker.latest["predicted_y_m"] = math.cos(rad) * 2.0
    tracker.latest["x_m"] = tracker.latest["predicted_x_m"]
    tracker.latest["y_m"] = tracker.latest["predicted_y_m"]


class FollowSmoothingTests(unittest.TestCase):
    def test_lowpass_and_deadband_reduce_small_bearing_jitter(self):
        tr, gb = FakeTracking(), FakeGimbal()
        bridge = GimbalFollowBridge({"enabled": True, "center_x_m": 0.0, "center_y_m": 0.0, "smoothing_alpha": 0.5,
                                     "deadband_deg": 0.0, "reset_jump_deg": 30.0}, tr, gb)
        set_bearing(tr, 10.0)
        bridge._tick()
        self.assertAlmostEqual(gb.calls[-1][0], 10.0, places=9)
        set_bearing(tr, 14.0)
        bridge._tick()
        self.assertAlmostEqual(gb.calls[-1][0], 12.0, places=9)  # half the 4 deg innovation
        bridge._tick()
        self.assertAlmostEqual(gb.calls[-1][0], 13.0, places=9)
        self.assertAlmostEqual(bridge.status()["last_bearing_deg"], 13.0, places=9)
        self.assertAlmostEqual(bridge.status()["last_raw_bearing_deg"], 14.0, places=9)
        # A large reacquire jump resets rather than sweeping slowly through angles.
        set_bearing(tr, 60.0)
        bridge._tick()
        self.assertAlmostEqual(gb.calls[-1][0], 60.0, places=9)
        # Every tick still refreshed the gimbal lease; only the target value changed.
        self.assertEqual(len(gb.calls), 4)

    def test_deadband_holds_output_for_subthreshold_jitter(self):
        tr, gb = FakeTracking(), FakeGimbal()
        bridge = GimbalFollowBridge({"enabled": True, "center_x_m": 0.0, "center_y_m": 0.0, "smoothing_alpha": 0.5,
                                     "deadband_deg": 1.0, "reset_jump_deg": 30.0}, tr, gb)
        set_bearing(tr, 10.0)
        bridge._tick()
        for raw in (10.5, 9.6, 10.8, 9.4):
            set_bearing(tr, raw)
            bridge._tick()
        self.assertTrue(all(abs(call[0] - 10.0) < 1e-9 for call in gb.calls))
        self.assertAlmostEqual(bridge.status()["last_raw_bearing_deg"], 9.4, places=9)

    def test_target_loss_resets_filter_for_next_fresh_target(self):
        tr, gb = FakeTracking(), FakeGimbal()
        bridge = GimbalFollowBridge({"enabled": True, "center_x_m": 0.0, "center_y_m": 0.0, "smoothing_alpha": 0.3,
                                     "deadband_deg": 0.0, "reset_jump_deg": 30.0}, tr, gb)
        set_bearing(tr, 10.0)
        bridge._tick()
        set_bearing(tr, 16.0)
        bridge._tick()
        smoothed = gb.calls[-1][0]
        self.assertLess(smoothed, 16.0)
        tr.latest.update(initialized=False, status="lost")
        bridge._tick()
        tr.latest.update(initialized=True, status="tracking")
        set_bearing(tr, 20.0)
        bridge._tick()
        self.assertAlmostEqual(gb.calls[-1][0], 20.0, places=9)
        self.assertGreaterEqual(gb.cleared, 1)

    def test_smoothing_config_validation(self):
        with self.assertRaises(ValueError):
            GimbalFollowBridge({"smoothing_alpha": 0.0}, FakeTracking(), FakeGimbal())
        with self.assertRaises(ValueError):
            GimbalFollowBridge({"deadband_deg": -1}, FakeTracking(), FakeGimbal())
        with self.assertRaises(ValueError):
            GimbalFollowBridge({"reset_jump_deg": 0}, FakeTracking(), FakeGimbal())


if __name__ == "__main__":
    unittest.main()
