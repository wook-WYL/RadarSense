import math
import time
import unittest
from dataclasses import replace

from backend.gimbal_service import GimbalService
from backend.tracking import CVKalmanTracker, TrackingService
from backend.tracking.defense import (
    GimbalExclusionConfig, GimbalMotionConfig, GimbalMotionGate,
    NearFieldConfig, ObservationFilter, TrackingDefenseConfig,
)
from backend.tracking.multi import MultiTargetTracker, SingleTargetTracker
from tests.test_tracking import FakeRadar, observation as base_observation


SHORT = {"initiation": {"confirm_frames": 1, "confirm_frames_dual": 1}}
DEFAULT = {}


def obs(radar, x, y, speed=None, slot=1, local_range=None,
        local_angle=None, low=False, allow=True):
    o = base_observation(radar, x, y, speed, slot)
    return replace(o, local_range_m=local_range, local_angle_deg=local_angle,
                   low_confidence=low, allow_initiation=allow)


def dual_obs(x, y, speed=None, slot=1):
    return [obs("A", x - 0.004, y, speed, slot), obs("B", x + 0.004, y, speed, slot)]


def confirmed_tracker(config=None, radar_both=True):
    cfg = DEFAULT if config is None else config
    tr = MultiTargetTracker(cfg, lambda: CVKalmanTracker(cfg), "B")
    frames = 5 if radar_both else 5
    for i in range(frames):
        o = dual_obs(0.001 * i, 3.0) if radar_both else [obs("A", 0.001 * i, 3.0)]
        r = tr.update(o, 0.1)
    assert r.initialized, (r.status, r.details)
    return tr


class Layer1FilterTests(unittest.TestCase):
    def test_mechanical_defaults_shared_by_exclusion_and_follow(self):
        from backend.gimbal_follow import GimbalFollowConfig
        cfg = TrackingDefenseConfig.from_mapping({})
        self.assertEqual((cfg.gimbal_exclusion.center_x_m, cfg.gimbal_exclusion.center_y_m),
                         (0.0, -0.12))
        self.assertEqual((cfg.gimbal_exclusion.radius_m, cfg.gimbal_exclusion.radius_moving_m),
                         (0.20, 0.28))
        follow = GimbalFollowConfig.from_mapping({"enabled": True})
        self.assertEqual((follow.center_x_m, follow.center_y_m), (0.0, -0.12))
        self.assertEqual(cfg.association.max_innovation_m, 0.35)
        self.assertEqual(cfg.association.mahalanobis_gate, 9.21)
        self.assertEqual(cfg.association.max_coast_frames, 5)
        self.assertEqual((cfg.initiation.confirm_frames, cfg.initiation.confirm_frames_dual), (5, 3))

    def setUp(self):
        self.cfg = TrackingDefenseConfig.from_mapping({})
        self.filter = ObservationFilter(self.cfg.near_field, self.cfg.gimbal_exclusion)

    def apply(self, o, motion=None):
        kept, counts = self.filter.apply([o], motion or {"moving": False, "init_allowed": True})
        return kept, counts

    def test_near_gate_global_near_global_min_y(self):
        kept, c = self.apply(obs("A", 1.0, 3.0, local_range=0.44))
        self.assertEqual(kept, [])
        self.assertEqual(c["dropped_near_gate"], 1)
        kept, c = self.apply(obs("A", 0.3, 0.35, local_range=2.0))
        self.assertEqual(kept, [])
        self.assertEqual(c["dropped_global_near"], 1)
        kept, c = self.apply(obs("A", 1.0, 0.20, local_range=2.0))
        self.assertEqual(kept, [])
        self.assertEqual(c["dropped_global_min_y"], 1)
        kept, c = self.apply(obs("A", 1.0, 3.0, local_range=3.0))
        self.assertEqual(len(kept), 1)
        self.assertFalse(kept[0].low_confidence)
        self.assertTrue(kept[0].allow_initiation)

    def test_gimbal_exclusion_circle_grows_while_moving(self):
        cfg = NearFieldConfig(near_gate_m=0.01, global_near_radius_m=0.01,
                              global_min_y_m=-10.0, edge_angle_deg=55)
        filt = ObservationFilter(cfg, GimbalExclusionConfig(radius_m=0.20, radius_moving_m=0.28))
        # Distance from gimbal centre (0,-0.12) is 0.24m: outside still radius,
        # inside the enlarged moving radius.
        o = obs("A", 0.0, 0.12, local_range=1.0)
        kept, c = filt.apply([o], {"moving": False, "init_allowed": True})
        self.assertEqual(len(kept), 1)
        self.assertEqual(c["dropped_gimbal_exclusion"], 0)
        kept, c = filt.apply([o], {"moving": True, "init_allowed": False})
        self.assertEqual(kept, [])
        self.assertEqual(c["dropped_gimbal_exclusion"], 1)
        self.assertEqual(c["exclusion_radius_m"], 0.28)
        self.assertEqual(c["exclusion_center"], [0.0, -0.12])

    def test_edge_is_low_confidence_kept_for_updates_but_cannot_initiate(self):
        o = obs("A", 0.2, 3.0, local_range=3.0, local_angle=56.0)
        kept, c = self.apply(o)
        self.assertEqual(len(kept), 1)
        self.assertTrue(kept[0].low_confidence)
        self.assertFalse(kept[0].allow_initiation)
        self.assertEqual(c["low_confidence_edge"], 1)
        edge_neg = obs("B", 0.2, 3.0, local_range=3.0, local_angle=-55.5)
        kept, c = self.apply(edge_neg)
        self.assertTrue(kept[0].low_confidence)
        inside = obs("A", 0.2, 3.0, local_range=3.0, local_angle=54.9)
        kept, c = self.apply(inside)
        self.assertFalse(kept[0].low_confidence)
        self.assertTrue(kept[0].allow_initiation)

    def test_motion_period_keeps_observation_for_existing_track_but_blocks_init_flag(self):
        o = obs("A", 0.2, 3.0, local_range=3.0, local_angle=10.0)
        kept, c = self.apply(o, {"moving": True, "init_allowed": False})
        self.assertEqual(len(kept), 1)
        self.assertTrue(kept[0].allow_initiation is False)
        self.assertEqual(c["init_blocked_observations"], 1)


class Layer2MotionTests(unittest.TestCase):
    def test_omega_and_command_blanking_and_resume_delay(self):
        gate = GimbalMotionGate(GimbalMotionConfig())
        t = 1_000_000_000
        s = gate.update({"omega_deg_s": 2.0, "last_motion_command_age_ms": None}, t)
        self.assertFalse(s["moving"])
        self.assertTrue(s["init_allowed"])
        s = gate.update({"omega_deg_s": 2.01}, t)
        self.assertTrue(s["moving"])
        self.assertFalse(s["init_allowed"])
        self.assertEqual(s["reason"], "omega")
        # 300ms after last real motion -> no longer moving, but 200ms cooldown.
        t += 100_000_000
        s = gate.update({"omega_deg_s": 0.0, "last_motion_command_age_ms": 500.0}, t)
        self.assertFalse(s["moving"])
        self.assertFalse(s["init_allowed"])
        self.assertEqual(s["reason"], "resume_delay")
        self.assertAlmostEqual(s["cooldown_age_ms"], 100.0, places=6)
        t += 100_000_000
        s = gate.update({"omega_deg_s": 0.0, "last_motion_command_age_ms": 500.0}, t)
        self.assertTrue(s["init_allowed"])
        self.assertEqual(s["reason"], "clear")
        # A recent movement command alone blocks even when measured omega is 0.
        s = gate.update({"omega_deg_s": 0.0, "last_motion_command_age_ms": 300.0}, t + 200_000_000)
        self.assertTrue(s["moving"])
        self.assertEqual(s["reason"], "recent_command")
        self.assertFalse(s["init_allowed"])

    def test_allow_initiation_false_blocks_new_tentatives_and_streak_restarts(self):
        tr = MultiTargetTracker({}, lambda: CVKalmanTracker({}), "B")
        for _ in range(5):
            r = tr.update([obs("A", 0.1, 3.0, allow=False)], 0.1)
        self.assertFalse(r.initialized)
        self.assertEqual(r.details["tentative_count"], 0)
        for _ in range(4):
            r = tr.update([obs("A", 0.1, 3.0)], 0.1)
        self.assertFalse(r.initialized)  # streak only starts after motion/cooldown clears
        r = tr.update([obs("A", 0.1, 3.0)], 0.1)
        self.assertTrue(r.initialized)

    def test_gimbal_service_loopback_exposes_ack_derived_motion(self):
        svc = GimbalService(dict(enabled=True, loopback=True, control_hz=50,
                                 ack_timeout_ms=40, ack_retries=0,
                                 target_timeout_ms=1000, ttl_ms=350), radar_ports=[])
        svc.start()
        try:
            end = time.monotonic() + 1.5
            while time.monotonic() < end and svc.status()["state"] != "connected":
                time.sleep(0.01)
            svc.set_target_bearing(90, hold_ms=1000)
            end = time.monotonic() + 1.5
            motion = {}
            while time.monotonic() < end:
                motion = svc.status()["motion"]
                if motion["omega_deg_s"] > 2.0 and motion["last_motion_command_age_ms"] is not None:
                    break
                time.sleep(0.01)
            self.assertGreater(motion["omega_deg_s"], 2.0)
            self.assertLessEqual(motion["last_motion_command_age_ms"], 300.0)
            self.assertGreater(motion["sample_count"], 1)
            self.assertIsNotNone(svc.motion_snapshot()["omega_deg_s"])
            svc.request_stop()
            self.assertTrue(svc.wait_stop(1.0))
            time.sleep(0.4)
            motion = svc.status()["motion"]
            self.assertLessEqual(motion["omega_deg_s"], 2.0)
            if motion["last_motion_command_age_ms"] is not None:
                self.assertGreater(motion["last_motion_command_age_ms"], 300.0)
        finally:
            svc.stop_event.set()
            svc.join(timeout=2.0)


class Layer3AssociationTests(unittest.TestCase):
    def test_near_cloud_observation_does_not_steal_far_track_then_true_resumes(self):
        tr = confirmed_tracker()
        before_x = tr._tracks[0].core.x[0]
        r = tr.update([obs("A", 0.2, 0.6, speed=0.0)], 0.1)  # near gimbal-area observation, 2.4m from track
        self.assertFalse(r.updated)
        self.assertEqual(r.status, "coasting")
        self.assertEqual(len(r.tracks), 1)
        self.assertGreater(r.y_m, 2.85)
        self.assertAlmostEqual(r.x_m, before_x, delta=0.08)
        # A qualified far target observation immediately resumes the coasting track.
        r = tr.update([obs("A", 0.01, 3.02), obs("B", 0.02, 3.01)], 0.1)
        self.assertTrue(r.updated)
        self.assertEqual(r.status, "tracking")
        self.assertAlmostEqual(r.y_m, 3.02, delta=0.08)
        self.assertEqual(set(r.used_radars), {"A", "B"})

    def test_max_innovation_rejects_jump_and_coast_limit_deletes_track(self):
        tr = confirmed_tracker()
        r = tr.update([obs("A", 0.0, 3.6)], 0.1)  # 0.6m jump > hard innovation cap
        self.assertFalse(r.updated)
        self.assertEqual(r.status, "coasting")
        self.assertEqual(len(r.tracks), 1)
        last = r
        for _ in range(4):
            last = tr.update([], 0.1)
        self.assertTrue(last.initialized)  # missed_frames == 5 is still allowed
        self.assertEqual(len(last.tracks), 1)
        last = tr.update([], 0.1)           # 6th consecutive miss > max_coast_frames
        self.assertFalse(last.initialized)
        self.assertEqual(last.status, "lost")
        self.assertEqual(last.tracks, [])
        self.assertIsNone(last.x_m)

    def test_speed_consistency_rejects_fast_claim_only_at_large_position_innovation(self):
        cfg = {}
        tr = MultiTargetTracker(cfg, lambda: CVKalmanTracker(cfg), "B")
        for _ in range(5):
            tr.update([obs("A", 0.0, 3.0)], 0.1)
        # A single radar track has larger covariance; 0.21m is within the
        # spatial/chi-square gates, but 2 m/s measured vs 0 predicted radial
        # speed violates speed consistency at innovation > 0.2m.
        r_bad = tr.update([obs("A", 0.0, 3.21, speed=2.0)], 0.1)
        self.assertFalse(r_bad.updated)
        self.assertEqual(r_bad.status, "coasting")
        tr2 = MultiTargetTracker(cfg, lambda: CVKalmanTracker(cfg), "B")
        for _ in range(5):
            tr2.update([obs("A", 0.0, 3.0)], 0.1)
        r_ok = tr2.update([obs("A", 0.0, 3.21, speed=None)], 0.1)
        self.assertTrue(r_ok.updated)
        self.assertEqual(r_ok.status, "tracking")

    def test_single_mode_chooses_nearest_prediction_not_nearest_radar_range(self):
        cfg = dict(SHORT)
        tr = SingleTargetTracker(cfg, lambda: CVKalmanTracker(cfg), "B")
        for _ in range(2):
            tr.update(dual_obs(0.0, 3.0), 0.1)  # dual + first update -> confirmed
        # Both are A observations.  The distractor is nearer in raw radar range
        # (to origin A) but farther from the predicted (0,3).  Single selection
        # uses Euclidean distance to prediction, never radar range/signal.
        true_o = obs("A", 0.020, 3.030, slot=1)
        distract = obs("A", -0.100, 2.850, slot=2)
        self.assertLess(math.hypot(distract.x_m + 0.201, distract.y_m - 0.025),
                        math.hypot(true_o.x_m + 0.201, true_o.y_m - 0.025))
        self.assertLess(math.hypot(true_o.x_m, true_o.y_m - 3.0),
                        math.hypot(distract.x_m, distract.y_m - 3.0))
        r = tr.update([true_o, distract], 0.1)
        self.assertTrue(r.updated)
        self.assertEqual(r.used_radars, ("A",))
        self.assertAlmostEqual(r.x_m, 0.020, delta=0.025)
        self.assertGreater(r.y_m, 3.0)


class Layer4InitiationTests(unittest.TestCase):
    def test_single_radar_requires_five_consecutive_qualified_hits(self):
        tr = MultiTargetTracker({}, lambda: CVKalmanTracker({}), "B")
        for i in range(1, 6):
            r = tr.update([obs("A", 0.2 + 0.001 * i, 3.0)], 0.1)
            self.assertEqual(r.initialized, i == 5)
            self.assertEqual(len(r.tracks), 0 if i < 5 else 1)
            if i < 5:
                self.assertEqual(r.details["tentative_count"], 1)

    def test_dual_radar_same_frame_corroboration_shortens_to_three(self):
        tr = MultiTargetTracker({}, lambda: CVKalmanTracker({}), "B")
        for i in range(1, 4):
            r = tr.update(dual_obs(0.2 + 0.001 * i, 3.0), 0.1)
            self.assertEqual(r.initialized, i == 3)
        self.assertEqual(len(r.tracks), 1)
        self.assertTrue(r.initialized)

    def test_inter_frame_step_must_be_below_350mm_and_streak_resets(self):
        tr = MultiTargetTracker({}, lambda: CVKalmanTracker({}), "B")
        r = tr.update([obs("A", 0.20, 3.0)], 0.1)
        r = tr.update([obs("A", 0.56, 3.0)], 0.1)  # 0.36m >= max_step -> new streak at hit 1
        self.assertFalse(r.initialized)
        self.assertEqual(r.details["tentative_count"], 1)
        for x in (0.57, 0.58, 0.59):
            r = tr.update([obs("A", x, 3.0)], 0.1)
            self.assertFalse(r.initialized)  # hits 2,3,4 after reset
        r = tr.update([obs("A", 0.60, 3.0)], 0.1)  # hit 5 of the new streak
        self.assertTrue(r.initialized)

    def test_sector_edge_low_confidence_does_not_count_but_can_update_existing(self):
        cfg = {}
        tr = MultiTargetTracker(cfg, lambda: CVKalmanTracker(cfg), "B")
        for _ in range(5):
            r = tr.update([obs("A", 0.2, 3.0, local_angle=56.0, low=True)], 0.1)
        self.assertFalse(r.initialized)
        self.assertEqual(r.tracks, [])
        for _ in range(5):
            r = tr.update([obs("A", 0.2, 3.0, local_angle=20.0)], 0.1)
        self.assertTrue(r.initialized)
        # A low-confidence edge observation can maintain this existing track.
        r = tr.update([obs("A", 0.202, 3.001, local_angle=56.0, low=True)], 0.1)
        self.assertTrue(r.updated)
        self.assertEqual(r.status, "tracking")

    def test_person_walks_from_5m_to_1m_remains_one_continuous_track(self):
        tr = MultiTargetTracker({}, lambda: CVKalmanTracker({}), "B")
        r = None
        # 10 Hz, 1 m/s toward the radar: 0.1 m per update from y=5 to y=1.
        for i in range(41):
            y = 5.0 - 0.1 * i
            a = obs("A", -0.004, y, speed=-1.0, slot=1)
            b = obs("B", 0.004, y, speed=-1.0, slot=1)
            r = tr.update([a, b], 0.1)
            if i >= 2:
                self.assertTrue(r.initialized, f"lost at step {i}, y={y}")
                self.assertEqual(r.status, "tracking")
                self.assertEqual(len(r.tracks), 1)
                self.assertEqual(r.track_id, 1)
        self.assertTrue(r.initialized)
        self.assertAlmostEqual(r.y_m, 1.0, delta=0.15)
        self.assertGreater(r.y_m, 0.5)  # genuine 1m target not removed by near-field gates


class _FakeMotionGimbal:
    def __init__(self):
        self.motion = {"omega_deg_s": 0.0, "last_motion_command_age_ms": None}

    def motion_snapshot(self, now_ns=None):
        return dict(self.motion)


class ServiceDefenseIntegrationTests(unittest.TestCase):
    def _wait(self, predicate, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            value = predicate()
            if value:
                return value
            time.sleep(0.01)
        self.fail("condition not reached before timeout")

    def _frame(self, rid, frame_id, x, y, angle=0.0, distance=None):
        return {"radar_id": rid, "frame_id": frame_id, "timestamp_ns": time.time_ns(),
                "targets": [{"slot": 1, "global_x_m": x, "global_y_m": y,
                             "speed_m_s": 0.0, "x_m": x, "y_m": y,
                             "distance_m": (distance if distance is not None else math.hypot(x, y)),
                             "angle_deg": angle}]}

    def test_service_layer1_and_layer2_gimbal_moving_blocks_then_recovers(self):
        radars = {"A": FakeRadar(), "B": FakeRadar()}
        model = {"enabled": True, "radars": {
            "A": {"x_m": -0.2010869883, "y_m": 0.0250580612, "yaw_deg": 31.25},
            "B": {"x_m": 0.2010869883, "y_m": 0.0250580612, "yaw_deg": -31.25},
        }}
        gimbal = _FakeMotionGimbal()
        gimbal.motion = {"omega_deg_s": 10.0, "last_motion_command_age_ms": 20.0}
        cfg = {"enabled": True, "algorithm": "B", "target_mode": "single",
               "rate_hz": 50, "poll_hz": 200, "max_frame_age_s": 2.0}
        svc = TrackingService(cfg, model, radars, gimbal=gimbal)
        svc.start()
        try:
            fid = 0
            for _ in range(9):
                fid += 1
                for rid in ("A", "B"):
                    radars[rid].latest = self._frame(rid, fid, 0.2 + (rid == "B") * 0.004, 3.0)
                time.sleep(0.025)
            st = svc.status()
            self.assertEqual(st["state"], "running")
            self.assertFalse((st["latest"] or {}).get("initialized", False))
            self.assertTrue(st["defense"]["last"]["gimbal_motion"]["moving"])
            self.assertFalse(st["defense"]["last"]["gimbal_motion"]["init_allowed"])
            self.assertGreater(st["defense"]["totals"].get("init_blocked_observations", 0), 0)
            self.assertEqual((st["latest"] or {}).get("details", {}).get("tentative_count", 0), 0)
            # Stop the gimbal command/omega; the 200ms resume cooldown must pass.
            gimbal.motion = {"omega_deg_s": 0.0, "last_motion_command_age_ms": 1000.0}
            time.sleep(0.30)
            confirmed = None
            for _ in range(20):
                fid += 1
                for rid in ("A", "B"):
                    radars[rid].latest = self._frame(rid, fid, 0.2 + (rid == "B") * 0.004, 3.0)
                time.sleep(0.028)
                confirmed = (svc.status()["latest"] or {}).get("initialized")
                if confirmed:
                    break
            self.assertTrue(confirmed, svc.status()["latest"])
            st = svc.status()
            self.assertFalse(st["defense"]["last"]["gimbal_motion"]["moving"])
            self.assertTrue(st["defense"]["last"]["gimbal_motion"]["init_allowed"])
        finally:
            svc.stop_event.set()
            svc.join(timeout=2.0)

    def test_service_near_field_filter_is_before_tracker_and_reported(self):
        radars = {"A": FakeRadar(), "B": FakeRadar()}
        model = {"enabled": True, "radars": {
            "A": {"x_m": -0.2010869883, "y_m": 0.0250580612, "yaw_deg": 31.25},
            "B": {"x_m": 0.2010869883, "y_m": 0.0250580612, "yaw_deg": -31.25},
        }}
        cfg = {"enabled": True, "algorithm": "B", "target_mode": "single",
               "rate_hz": 50, "poll_hz": 200, "max_frame_age_s": 2.0}
        svc = TrackingService(cfg, model, radars, gimbal=_FakeMotionGimbal())
        svc.start()
        try:
            fid = 0
            for _ in range(5):
                fid += 1
                # Point is under global_min_y=0.30 and inside the gimbal circle;
                # give it a large local_range to prove the global/exclusion filter.
                radars["A"].latest = self._frame("A", fid, 0.0, 0.05, distance=1.0)
                time.sleep(0.03)
            st = svc.status()
            self.assertGreater(st["defense"]["totals"].get("dropped_gimbal_exclusion", 0), 0)
            self.assertEqual(st["defense"]["last"]["filter"]["kept"], 0)
            self.assertFalse((st["latest"] or {}).get("initialized", False))
            self.assertEqual(st["observations"], 0)  # dropped before algorithm.update
        finally:
            svc.stop_event.set()
            svc.join(timeout=2.0)


if __name__ == "__main__":
    unittest.main()
