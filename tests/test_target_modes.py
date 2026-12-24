import json
import math
import time
import unittest

from backend.tracking import CVKalmanTracker, TrackingService, TrackerAlgorithmError
from backend.tracking.multi import MultiTargetTracker
from tests.test_tracking import FakeRadar, observation, target_frame


BASE = {"fusion_radius_m": 0.35, "gate_chi2": 13.816, "init_focus_m": (0.0, 3.0),
        "max_missed_frames": 10, "reacquire_after_missed_frames": 3,
        # Existing tests below exercise selection/multi features, not the new
        # initiation countdown; dedicated defense tests use default 5/3.
        "initiation": {"confirm_frames": 1, "confirm_frames_dual": 1}}


def dual_target(x, y, slot=1):
    return [observation("A", x - 0.004, y, slot=slot),
            observation("B", x + 0.004, y, slot=slot)]


class MultiTargetTests(unittest.TestCase):
    def test_multi_mode_keeps_two_tracks_with_stable_ids_across_slot_renames(self):
        tracker = MultiTargetTracker({**BASE, "max_tracks": 3}, lambda: CVKalmanTracker(BASE), "B")
        r = tracker.update(dual_target(-1.0, 3.0, 1) + dual_target(1.0, 3.0, 1), 0.1)
        self.assertTrue(r.initialized)
        self.assertEqual(len(r.tracks), 2)
        ids = [t.track_id for t in r.tracks]
        self.assertEqual(ids, [1, 2])
        self.assertEqual(r.track_id, 1)
        self.assertEqual(sorted(round(t.x_m, 1) for t in r.tracks), [-1.0, 1.0])
        for step in range(1, 5):
            # Same two people move smoothly; the radar slot labels change arbitrarily.
            left = dual_target(-1.0 + 0.05 * step, 3.0 + 0.01 * step, slot=2 if step % 2 else 3)
            right = dual_target(1.0 + 0.05 * step, 3.0 - 0.01 * step, slot=1 if step % 2 else 2)
            r = tracker.update(left + right, 0.1)
            self.assertEqual([t.track_id for t in r.tracks], ids)
            self.assertTrue(all(t.initialized and t.status == "tracking" for t in r.tracks))
            self.assertEqual(len({t.track_id for t in r.tracks}), 2)
        payload = r.to_dict()
        self.assertEqual(len(payload["tracks"]), 2)
        self.assertTrue(all(t["tracks"] == [] for t in payload["tracks"]))
        json.dumps(payload)

    def test_single_radar_duplicate_is_not_born_as_second_track(self):
        tracker = MultiTargetTracker({**BASE, "max_tracks": 3}, lambda: CVKalmanTracker(BASE), "B")
        r = tracker.update([observation("A", 0.30, 3.0),
                            observation("B", 0.305, 3.0),
                            observation("A", 0.305, 3.0)], 0.1)
        self.assertEqual(len(r.tracks), 1)
        self.assertTrue(r.initialized)
        self.assertLessEqual(r.used_measurements, 2)
        self.assertEqual(len(r.used_radars), len(set(r.used_radars)))

    def test_lost_track_is_removed_and_primary_moves_to_survivor(self):
        tracker = MultiTargetTracker({**BASE, "max_tracks": 3}, lambda: CVKalmanTracker(BASE), "B")
        r = tracker.update(dual_target(-1.0, 3.0) + dual_target(1.0, 3.0), 0.1)
        self.assertEqual([t.track_id for t in r.tracks], [1, 2])
        for _ in range(12):
            r = tracker.update(dual_target(1.0, 3.0), 0.1)
        self.assertEqual([t.track_id for t in r.tracks], [2])
        self.assertEqual(r.track_id, 2)
        self.assertAlmostEqual(r.x_m, 1.0, delta=0.05)

    def test_primary_hands_off_to_actively_measured_track_when_old_only_coasts(self):
        tracker = MultiTargetTracker({**BASE, "max_tracks": 3}, lambda: CVKalmanTracker(BASE), "B")
        r = tracker.update(dual_target(-1.0, 3.0) + dual_target(1.0, 3.0), 0.1)
        self.assertEqual(r.track_id, 1)
        # Both old targets vanish; a new dual-radar target appears elsewhere.
        r = tracker.update(dual_target(2.5, 3.0), 0.1)
        self.assertEqual([t.track_id for t in r.tracks], [1, 2, 3])
        self.assertEqual(r.track_id, 3)       # never keep following a coasting ghost
        self.assertEqual(r.status, "tracking")
        self.assertTrue(r.updated)
        self.assertAlmostEqual(r.x_m, 2.5, delta=0.02)

    def test_reset_clears_tracks_and_ids(self):
        tracker = MultiTargetTracker({**BASE, "max_tracks": 3}, lambda: CVKalmanTracker(BASE), "B")
        tracker.update(dual_target(0.5, 3.0), 0.1)
        self.assertEqual(tracker.predict(0.1), (tracker.predict(0.1)))  # both finite or None
        tracker.reset()
        self.assertEqual(tracker.predict(0.18), None)
        r = tracker.update(dual_target(0.5, 3.0), 0.1)
        self.assertEqual([t.track_id for t in r.tracks], [1])


class TrackingModeTests(unittest.TestCase):
    def _service(self, mode):
        radars = {"A": FakeRadar(), "B": FakeRadar()}
        model = {"enabled": True, "radars": {
            "A": {"x_m": -0.2010869883, "y_m": 0.0250580612},
            "B": {"x_m": 0.2010869883, "y_m": 0.0250580612},
        }}
        cfg = {"enabled": True, "algorithm": "B", "target_mode": mode,
               "rate_hz": 50, "poll_hz": 200, "max_frame_age_s": 2.0,
               "init_focus_m": (0.0, 2.0),
               "initiation": {"confirm_frames": 1, "confirm_frames_dual": 1}}
        return TrackingService(cfg, model, radars), radars

    def test_runtime_switch_single_to_multi_and_validation(self):
        svc, _ = self._service("single")
        try:
            svc.start()
            st = svc.status()
            self.assertEqual(st["target_mode"], "single")
            self.assertNotIn("tracks", st["latest"] or {})
            before = st["revision"]
            st = svc.set_target_mode("multi")
            self.assertEqual(st["target_mode"], "multi")
            self.assertGreater(st["revision"], before)
            self.assertIsNone(st["latest"])
            self.assertEqual(svc.live_snapshot()["target_mode"], "multi")
            self.assertIn("MULTI", svc._algorithm.algorithm_id)
            st = svc.set_algorithm("D")
            self.assertEqual(st["target_mode"], "multi")
            self.assertIn("MULTI", svc._algorithm.algorithm_id)
            with self.assertRaises(TrackerAlgorithmError):
                svc.set_target_mode("many")
            with self.assertRaises(TrackerAlgorithmError):
                svc.set_algorithm("UNKNOWN")
            st = svc.set_target_mode("single")
            self.assertEqual(st["target_mode"], "single")
            self.assertIsNone(st["latest"])
        finally:
            svc.stop_event.set()
            svc.join(timeout=2.0)

    def test_multi_service_publishes_tracks(self):
        svc, radars = self._service("multi")
        try:
            svc.start()
            # one target per radar in the synthetic frame is enough to exercise the
            # multi wrapper; the dedicated MultiTargetTests cover two live tracks.
            radars["A"].latest = target_frame("A", 1, 0.0)
            radars["B"].latest = target_frame("B", 1, 0.0)
            end = time.monotonic() + 2.0
            while time.monotonic() < end:
                latest = svc.status().get("latest")
                if latest and latest.get("tracks"):
                    break
                time.sleep(0.01)
            snapshot = svc.live_snapshot()
            self.assertEqual(snapshot["target_mode"], "multi")
            self.assertTrue(snapshot["latest"]["tracks"])
            self.assertEqual(snapshot["latest"]["tracks"][0]["track_id"], 1)
        finally:
            svc.stop_event.set()
            svc.join(timeout=2.0)


if __name__ == "__main__":
    unittest.main()
