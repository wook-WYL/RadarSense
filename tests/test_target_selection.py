import time
import unittest

from backend.tracking import CVKalmanTracker, TrackerAlgorithmError, TrackingService
from backend.tracking.multi import MultiTargetTracker, SingleTargetTracker
from tests.test_tracking import FakeRadar, observation, target_frame


BASE = {
    "fusion_radius_m": 0.35,
    "gate_chi2": 13.816,
    "init_focus_m": (0.0, 3.0),
    "max_missed_frames": 10,
    "reacquire_after_missed_frames": 3,
    "selection": {"grace_frames": 2, "motion_window_s": 1.5, "switch_margin_m": 0.05},
    "initiation": {"confirm_frames": 1, "confirm_frames_dual": 1},
}


def dual_target(x, y, slot=1):
    return [observation("A", x - 0.004, y, slot=slot),
            observation("B", x + 0.004, y, slot=slot)]


class TargetSelectionTests(unittest.TestCase):
    def test_auto_primary_prefers_largest_motion_amplitude_and_switches(self):
        tracker = MultiTargetTracker(BASE, lambda: CVKalmanTracker(BASE), "B")
        r = tracker.update(dual_target(-1.0, 3.0) + dual_target(1.0, 3.0), 0.1)
        self.assertEqual(r.track_id, 1)
        for step in range(1, 5):
            r = tracker.update(dual_target(-1.0, 3.0) + dual_target(1.0 + 0.08 * step, 3.0), 0.1)
        self.assertEqual(r.track_id, 2)
        self.assertGreater(r.details["motion_amplitude_m"], 0.05)
        self.assertEqual(r.details["target_selection"]["mode"], "auto")
        self.assertEqual(r.details["target_selection"]["selected_track_id"], 2)
        self.assertGreater(r.x_m, 0.9)
        # Now the formerly stationary left target starts moving more; auto can
        # switch again once its recent position span clearly exceeds the right.
        for step in range(1, 10):
            r = tracker.update(dual_target(-1.0 - 0.08 * step, 3.0) + dual_target(1.32, 3.0), 0.1)
        self.assertEqual(r.track_id, 1)
        self.assertGreater(r.details["motion_amplitude_m"], 0.2)
        self.assertLess(r.x_m, -1.0)

    def test_single_mode_hides_candidates_but_auto_selects_most_moving(self):
        tracker = SingleTargetTracker(BASE, lambda: CVKalmanTracker(BASE), "B")
        r = tracker.update(dual_target(-1.0, 3.0) + dual_target(1.0, 3.0), 0.1)
        self.assertEqual((r.track_id, r.tracks, r.algorithm), (None, [], "B"))
        self.assertEqual(r.details["target_mode"], "single")
        self.assertEqual(r.details["target_selection"]["mode"], "auto")
        for step in range(1, 5):
            r = tracker.update(dual_target(-1.0, 3.0) + dual_target(1.0 + 0.08 * step, 3.0), 0.1)
        self.assertEqual(r.tracks, [])
        self.assertIsNone(r.track_id)
        self.assertEqual(r.details["target_selection"]["selected_track_id"], 2)
        self.assertGreater(r.x_m, 0.9)
        self.assertGreater(r.details["motion_amplitude_m"], 0.05)

    def test_manual_selection_near_target_falls_back_to_nearest_active_neighbour(self):
        tracker = SingleTargetTracker(dict(BASE, max_tracks=3),
                                      lambda: CVKalmanTracker(BASE), "B")
        all_three = dual_target(-1.0, 3.0) + dual_target(0.45, 3.0) + dual_target(1.0, 3.0)
        r = tracker.update(all_three, 0.1)
        self.assertEqual(r.details["target_selection"]["mode"], "auto")
        tracker.select_target(1.02, 3.0)
        r = tracker.update(all_three, 0.1)
        sel = r.details["target_selection"]
        self.assertEqual(sel["mode"], "manual")
        self.assertEqual(sel["selected_track_id"], 3)
        self.assertAlmostEqual(sel["anchor_x_m"], 1.0, delta=0.03)
        self.assertAlmostEqual(r.x_m, 1.0, delta=0.03)
        self.assertEqual(r.tracks, [])
        # The selected right target disappears.  Keep it for grace_frames=2
        # missed frames, then jump to the nearest *active* neighbour (0.45m),
        # not the farther left target at -1.0m and not the coasting old track.
        survivors = dual_target(-1.0, 3.0) + dual_target(0.45, 3.0)
        for i in range(2):
            r = tracker.update(survivors, 0.1)
            self.assertEqual(r.details["target_selection"]["selected_track_id"], 3)
            self.assertEqual(r.status, "coasting")
        r = tracker.update(survivors, 0.1)
        sel = r.details["target_selection"]
        self.assertEqual(sel["selected_track_id"], 1)  # middle target is the nearest survivor
        self.assertEqual(r.status, "tracking")
        self.assertAlmostEqual(r.x_m, 0.45, delta=0.03)
        self.assertAlmostEqual(sel["anchor_x_m"], r.x_m, delta=0.001)
        self.assertEqual(sel["mode"], "manual")  # still manually anchored, now to the neighbour

    def test_clear_selection_returns_to_auto_motion_policy(self):
        tracker = SingleTargetTracker(dict(BASE, max_tracks=3),
                                      lambda: CVKalmanTracker(BASE), "B")
        tracker.update(dual_target(-1.0, 3.0) + dual_target(1.0, 3.0), 0.1)
        tracker.select_target(1.0, 3.0)
        r = tracker.update(dual_target(-1.0, 3.0) + dual_target(1.0, 3.0), 0.1)
        self.assertEqual(r.details["target_selection"]["selected_track_id"], 2)
        tracker.clear_selection()
        # Right is stationary; move the left target so auto policy picks it.
        for step in range(1, 5):
            r = tracker.update(dual_target(-1.0 - 0.08 * step, 3.0) + dual_target(1.0, 3.0), 0.1)
        self.assertEqual(r.details["target_selection"]["mode"], "auto")
        self.assertEqual(r.details["target_selection"]["selected_track_id"], 1)
        self.assertLess(r.x_m, -1.0)

    def test_manual_selection_also_controls_multi_primary_and_all_tracks_stay_visible(self):
        tracker = MultiTargetTracker(dict(BASE, max_tracks=3),
                                     lambda: CVKalmanTracker(BASE), "B")
        all_three = dual_target(-1.0, 3.0) + dual_target(0.45, 3.0) + dual_target(1.0, 3.0)
        tracker.update(all_three, 0.1)
        tracker.select_target(1.02, 3.0)
        r = tracker.update(all_three, 0.1)
        self.assertEqual(r.track_id, 3)
        self.assertEqual(len(r.tracks), 3)
        self.assertEqual(r.details["target_selection"]["mode"], "manual")

    def test_selection_config_validation(self):
        with self.assertRaises(TrackerAlgorithmError):
            MultiTargetTracker({**BASE, "selection": {"grace_frames": -1}},
                               lambda: CVKalmanTracker(BASE), "B")
        with self.assertRaises(TrackerAlgorithmError):
            MultiTargetTracker({**BASE, "selection": {"motion_window_s": 0}},
                               lambda: CVKalmanTracker(BASE), "B")
        tracker = SingleTargetTracker(BASE, lambda: CVKalmanTracker(BASE), "B")
        with self.assertRaises(TrackerAlgorithmError):
            tracker.select_target(float("nan"), 3.0)


class SelectionServiceTests(unittest.TestCase):
    def _wait(self, predicate, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            value = predicate()
            if value:
                return value
            time.sleep(0.01)
        self.fail("condition not reached before timeout")

    def test_service_select_clear_and_preserve_manual_anchor_across_mode_switch(self):
        radars = {"A": FakeRadar(), "B": FakeRadar()}
        model = {"enabled": True, "radars": {
            "A": {"x_m": -0.2010869883, "y_m": 0.0250580612},
            "B": {"x_m": 0.2010869883, "y_m": 0.0250580612},
        }}
        cfg = {"enabled": True, "algorithm": "B", "target_mode": "single",
               "rate_hz": 50, "poll_hz": 200, "max_frame_age_s": 2.0,
               "init_focus_m": (0.0, 2.2), "selection": BASE["selection"],
               "initiation": BASE["initiation"]}
        svc = TrackingService(cfg, model, radars)
        svc.start()
        try:
            for rid in ("A", "B"):
                radars[rid].latest = target_frame(rid, 1, 0.0)
            self._wait(lambda: (svc.status()["latest"] or {}).get("initialized"))
            st = svc.status()
            self.assertEqual(st["target_selection"]["mode"], "auto")
            self.assertEqual(st["target_mode"], "single")
            rev = st["revision"]
            st = svc.select_target(0.1, 2.2)
            self.assertEqual(st["target_selection"]["mode"], "manual")
            self.assertGreater(st["revision"], rev)
            self.assertEqual(st["target_selection"]["selected_track_id"], 1)
            self.assertEqual(st["latest"]["tracks"], [])
            # Runtime single -> multi keeps the manual anchor and selects a primary.
            st = svc.set_target_mode("multi")
            self.assertEqual(st["target_selection"]["mode"], "manual")
            self.assertIsNone(st["latest"])
            for rid in ("A", "B"):
                radars[rid].latest = target_frame(rid, 2, 0.1)
            self._wait(lambda: (svc.status()["latest"] or {}).get("tracks"))
            st = svc.status()
            self.assertEqual(st["target_mode"], "multi")
            self.assertEqual(st["target_selection"]["mode"], "manual")
            self.assertEqual(st["latest"]["track_id"], 1)
            self.assertTrue(st["latest"]["tracks"])
            # clear -> auto; the next update exposes the auto policy state.
            st = svc.clear_target_selection()
            self.assertEqual(st["target_selection"]["mode"], "auto")
            self.assertEqual(st["target_selection"]["selected_track_id"], 1)
            rev = st["revision"]
            for rid in ("A", "B"):
                radars[rid].latest = target_frame(rid, 3, 0.2)
            self._wait(lambda: svc.status()["revision"] > rev)
            st = svc.status()
            self.assertEqual(st["target_selection"]["mode"], "auto")
            self.assertEqual(st["latest"]["details"]["target_selection"]["mode"], "auto")
            self.assertEqual(len(st["latest"]["tracks"]), 1)
            # Back to single: only the current primary remains visible.
            st = svc.set_target_mode("single")
            for rid in ("A", "B"):
                radars[rid].latest = target_frame(rid, 4, 0.3)
            self._wait(lambda: (svc.status()["latest"] or {}).get("initialized"))
            st = svc.status()
            self.assertEqual(st["latest"]["tracks"], [])
            self.assertIsNone(st["latest"]["track_id"])
        finally:
            svc.stop_event.set()
            svc.join(timeout=2.0)

    def test_custom_algorithm_rejects_manual_selection(self):
        from tests.test_tracking import EchoAlgorithm
        from backend.tracking import AlgorithmRegistry
        radars = {"A": FakeRadar()}
        model = {"enabled": True, "radars": {"A": {"x_m": 0.0, "y_m": 0.0}}}
        registry = AlgorithmRegistry()
        registry.register("ECHO", lambda cfg: EchoAlgorithm(cfg))
        svc = TrackingService({"enabled": True, "algorithm": "ECHO"}, model, radars, registry=registry)
        with self.assertRaises(TrackerAlgorithmError):
            svc.select_target(0.1, 2.0)
        self.assertEqual(svc.status()["target_selection"]["mode"], "auto")
        self.assertFalse(svc.status()["target_selection"].get("supported", True))


if __name__ == "__main__":
    unittest.main()
