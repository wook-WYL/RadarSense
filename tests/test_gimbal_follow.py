import math
import time
import unittest

from backend.gimbal_follow import GimbalFollowBridge, GimbalFollowConfig, GimbalFollowError


class FakeGimbal:
    def __init__(self, enabled=True):
        class C:
            pass
        self.cfg = C()
        self.cfg.enabled = enabled
        self.calls = []
        self.cleared = 0
        self.stops = 0
        self.state = "connected"
        self.port = "fake-port"
        self.error = None

    def status(self):
        return {"state": self.state, "port": self.port, "error": self.error}

    def set_target_bearing(self, bearing, hold_ms=None):
        self.calls.append((bearing, hold_ms))
        return self.status()

    def clear_target(self):
        self.cleared += 1

    def request_stop(self):
        self.stops += 1


class FakeTracking:
    runnable = True

    def __init__(self):
        self.state = "running"
        self.latest = {
            "algorithm": "B", "status": "tracking", "initialized": True, "updated": True,
            "x_m": 1.0, "y_m": 1.0, "predicted_x_m": 1.0, "predicted_y_m": 1.0,
            "details": {"engine": "B"},
        }
        self.age = 0.05

    def live_snapshot(self):
        return {"state": self.state, "last_update_age_s": self.age, "latest": self.latest}


class GimbalFollowTests(unittest.TestCase):
    def test_config_validation(self):
        cfg = GimbalFollowConfig.from_mapping({"enabled": True, "rate_hz": 20, "hold_ms": 300})
        self.assertTrue(cfg.enabled)
        self.assertEqual(cfg.rate_hz, 20.0)
        with self.assertRaises(GimbalFollowError):
            GimbalFollowConfig.from_mapping({"hold_ms": 10})
        with self.assertRaises(GimbalFollowError):
            GimbalFollowConfig.from_mapping({"enabled": "yes"})

    def test_tick_computes_bearing_to_predicted_global_position(self):
        tr, gb = FakeTracking(), FakeGimbal()
        bridge = GimbalFollowBridge({"enabled": True, "center_x_m": 0.0, "center_y_m": 0.0,
                                     "hold_ms": 300}, tr, gb)
        bridge._tick()
        self.assertEqual(len(gb.calls), 1)
        bearing, hold = gb.calls[0]
        self.assertAlmostEqual(bearing, 45.0, places=9)
        self.assertEqual(hold, 300)
        st = bridge.status()
        self.assertEqual((st["state"], st["enabled"], st["commands"]), ("active", True, 1))
        self.assertAlmostEqual(st["last_bearing_deg"], 45.0, places=9)
        self.assertAlmostEqual(st["last_input_x_m"], 1.0, places=9)
        self.assertIsNotNone(st["last_action_age_s"])

    def test_center_offset_and_coasting_prediction(self):
        tr, gb = FakeTracking(), FakeGimbal()
        tr.latest.update(status="coasting", updated=False, predicted_x_m=0.0, predicted_y_m=2.0)
        bridge = GimbalFollowBridge({"enabled": True, "center_x_m": -1.0, "center_y_m": 1.0},
                                    tr, gb)
        bridge._tick()
        self.assertEqual(len(gb.calls), 1)
        self.assertAlmostEqual(gb.calls[0][0], 45.0, places=9)

    def test_invalid_or_stale_track_clears_target_and_does_not_command(self):
        cases = [
            ("lost", lambda tr: tr.latest.update(initialized=False, status="lost"), "tracking_lost"),
            ("stale", lambda tr: setattr(tr, "age", 1.0), "stale_track"),
            ("no_state", lambda tr: setattr(tr, "state", "error"), "no_track"),
            ("no_position", lambda tr: tr.latest.update(predicted_x_m=None, x_m=None), "no_track"),
        ]
        for name, mutate, expected in cases:
            with self.subTest(name=name):
                tr, gb = FakeTracking(), FakeGimbal()
                bridge = GimbalFollowBridge({"enabled": True}, tr, gb)
                bridge._tick()                  # acquire a target first
                self.assertEqual(len(gb.calls), 1)
                mutate(tr)
                bridge._tick()                  # must clear and not send a new command
                self.assertEqual(len(gb.calls), 1)
                self.assertEqual(gb.cleared, 1)
                self.assertEqual(bridge.status()["state"], expected)

    def test_gimbal_unplugged_clears_and_waits(self):
        tr, gb = FakeTracking(), FakeGimbal()
        bridge = GimbalFollowBridge({"enabled": True}, tr, gb)
        bridge._tick()
        gb.port = None
        gb.state = "disconnected"
        gb.error = "serial path is gone"
        bridge._tick()
        self.assertEqual(len(gb.calls), 1)
        self.assertEqual(gb.cleared, 1)
        self.assertEqual(bridge.status()["state"], "gimbal_unavailable")
        gb.port = "fake-port"
        gb.state = "connected"
        bridge._tick()
        self.assertEqual(len(gb.calls), 2)

    def test_pause_disable_enable_semantics(self):
        tr, gb = FakeTracking(), FakeGimbal()
        bridge = GimbalFollowBridge({"enabled": True}, tr, gb)
        bridge._tick()
        self.assertEqual(len(gb.calls), 1)
        bridge.pause("manual aim")
        self.assertFalse(bridge.status()["enabled"])
        self.assertEqual(gb.cleared, 1)
        self.assertEqual(gb.stops, 0)
        # A paused bridge must not run _tick from its thread.  Force enable=False
        # on a real thread and check no new command arrives.
        bridge.start()
        try:
            time.sleep(0.08)
            self.assertEqual(len(gb.calls), 1)
            st = bridge.set_enabled(True)
            self.assertTrue(st["enabled"])
            end = time.monotonic() + 1.0
            while time.monotonic() < end and len(gb.calls) < 3:
                time.sleep(0.01)
            self.assertGreaterEqual(len(gb.calls), 3)
            st = bridge.set_enabled(False)
            self.assertFalse(st["enabled"])
            self.assertGreaterEqual(gb.stops, 1)
            after = len(gb.calls)
            time.sleep(0.08)
            self.assertEqual(len(gb.calls), after)
        finally:
            bridge.stop_event.set()
            bridge.join(timeout=1.0)
        self.assertFalse(bridge.is_alive())

    def test_thread_naturally_stops_commands_when_track_lost(self):
        tr, gb = FakeTracking(), FakeGimbal()
        bridge = GimbalFollowBridge({"enabled": True, "rate_hz": 100}, tr, gb)
        bridge.start()
        try:
            end = time.monotonic() + 1.0
            while time.monotonic() < end and not gb.calls:
                time.sleep(0.01)
            self.assertGreaterEqual(len(gb.calls), 1)
            tr.latest.update(initialized=False, status="lost")
            end = time.monotonic() + 1.0
            while time.monotonic() < end and bridge.status()["state"] != "tracking_lost":
                time.sleep(0.01)
            self.assertEqual(bridge.status()["state"], "tracking_lost")
            self.assertGreaterEqual(gb.cleared, 1)
            after = len(gb.calls)
            time.sleep(0.08)
            self.assertEqual(len(gb.calls), after)
        finally:
            bridge.stop_event.set()
            bridge.join(timeout=1.0)

    def test_unavailable_bridge_rejects_enable(self):
        gb = FakeGimbal(enabled=False)
        bridge = GimbalFollowBridge({"enabled": True}, FakeTracking(), gb)
        self.assertFalse(bridge.runnable)
        self.assertFalse(bridge.status()["enabled"])
        with self.assertRaises(GimbalFollowError):
            bridge.set_enabled(True)


if __name__ == "__main__":
    unittest.main()
