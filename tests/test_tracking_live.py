import time
import unittest

from backend.tracking import TrackingService
from tests.test_tracking import FakeRadar, target_frame


class TrackingLiveSnapshotTests(unittest.TestCase):
    def test_revision_and_live_snapshot_shape(self):
        radars = {"A": FakeRadar(), "B": FakeRadar()}
        model = {"enabled": True, "radars": {
            "A": {"x_m": -0.2010869883, "y_m": 0.0250580612},
            "B": {"x_m": 0.2010869883, "y_m": 0.0250580612},
        }}
        cfg = {"enabled": True, "algorithm": "B", "rate_hz": 50, "poll_hz": 200,
               "max_frame_age_s": 2.0,
               "initiation": {"confirm_frames": 1, "confirm_frames_dual": 1}}
        svc = TrackingService(cfg, model, radars)
        svc.start()
        try:
            for rid in ("A", "B"):
                radars[rid].latest = target_frame(rid, 1, 0.0)
            end = time.monotonic() + 2.0
            while time.monotonic() < end and svc.status()["revision"] < 1:
                time.sleep(0.01)
            snap = svc.live_snapshot()
            self.assertEqual(snap["type"], "tracking")
            self.assertEqual(snap["state"], "running")
            self.assertGreaterEqual(snap["revision"], 1)
            self.assertIsNotNone(snap["latest"])
            self.assertTrue(snap["latest"]["initialized"])
            self.assertIsNotNone(snap["last_update_age_s"])
            rev = snap["revision"]
            svc.set_algorithm("D")
            snap = svc.live_snapshot()
            self.assertGreater(snap["revision"], rev)
            self.assertEqual(snap["algorithm"], "D")
            self.assertIsNone(snap["latest"])
            rev = snap["revision"]
            svc.reset()
            snap = svc.live_snapshot()
            self.assertGreater(snap["revision"], rev)
            self.assertEqual(svc.status()["revision"], snap["revision"])
        finally:
            svc.stop_event.set()
            svc.join(timeout=2.0)


if __name__ == "__main__":
    unittest.main()
