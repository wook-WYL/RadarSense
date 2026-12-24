import math
import time
import unittest

import numpy as np

from backend.tracking import (
    AlgorithmRegistry, CVKalmanTracker, Observation, RadialSpeedCVKalman,
    TrackerAlgorithm, TrackerAlgorithmError, TrackingService, TrackResult,
    default_registry,
)

A = (-0.20108698832046853, 0.02505806115480482)
B = (0.20108698832046853, 0.02505806115480482)


def observation(radar, x, y, speed=None, slot=1, timestamp_ns=1):
    ox, oy = A if radar == "A" else B
    return Observation(radar, x, y, ox, oy, speed, slot, timestamp_ns)


def truth_observation(radar, t, start=(0.1, 3.0), velocity=(0.6, 0.2)):
    x, y = start[0] + velocity[0] * t, start[1] + velocity[1] * t
    ox, oy = A if radar == "A" else B
    dx, dy = x - ox, y - oy
    distance = math.hypot(dx, dy)
    radial = (dx * velocity[0] + dy * velocity[1]) / distance
    return observation(radar, x, y, radial)


class BBaselineTests(unittest.TestCase):
    def test_matches_matlab_reference_sequence(self):
        tracker = CVKalmanTracker({})
        result = tracker.update([observation("A", 0.100, 3.000), observation("B", 0.130, 2.990)], 0.1)
        self.assertEqual((result.status, result.updated, result.reinitialized), ("tracking", True, True))
        self.assertEqual(result.used_measurements, 2)
        self.assertEqual(result.used_radars, ("A", "B"))
        self.assertAlmostEqual(result.x_m, 0.115, places=12)
        self.assertAlmostEqual(result.y_m, 2.995, places=12)
        self.assertEqual((result.vx_m_s, result.vy_m_s), (0.0, 0.0))
        self.assertAlmostEqual(tracker.P[0, 0], 0.0015125, places=12)
        self.assertAlmostEqual(tracker.P[1, 1], 0.0015125, places=12)
        self.assertAlmostEqual(tracker.P[2, 2], 0.81, places=12)
        self.assertAlmostEqual(tracker.P[3, 3], 0.81, places=12)

        result = tracker.update([observation("A", 0.220, 3.010)], 0.1)
        for got, want in zip((result.x_m, result.y_m, result.vx_m_s, result.vy_m_s),
                             (0.194870942858838, 3.00641013469412, 0.673251053224945, 0.096178721889278)):
            self.assertAlmostEqual(got, want, places=10)
        self.assertAlmostEqual(tracker.P[0, 0], 0.002301043829980815, places=12)
        self.assertAlmostEqual(tracker.P[0, 2], 0.019396042247671037, places=12)
        self.assertAlmostEqual(tracker.P[2, 2], 0.291246365632231638, places=12)

        result = tracker.update([observation("A", 0.330, 3.040), observation("B", 0.300, 3.020)], 0.1)
        for got, want in zip((result.x_m, result.y_m, result.vx_m_s, result.vy_m_s),
                             (0.307470776940616, 3.028007757958666, 0.915010940033282, 0.160148696826781)):
            self.assertAlmostEqual(got, want, places=10)
        self.assertAlmostEqual(tracker.P[0, 0], 0.001296835272548823, places=12)
        self.assertAlmostEqual(tracker.P[0, 2], 0.006924895130071326, places=12)
        self.assertAlmostEqual(tracker.P[2, 2], 0.069791170467822099, places=12)

        result = tracker.update([], 0.1)
        self.assertEqual((result.status, result.updated, result.missed_frames), ("coasting", False, 1))
        self.assertAlmostEqual(result.x_m, 0.3989718709439445, places=12)
        self.assertAlmostEqual(result.y_m, 3.044022627641345, places=12)
        for _ in range(7):
            result = tracker.update([], 0.1)
        self.assertEqual((result.status, result.initialized, result.missed_frames), ("coasting", True, 8))
        for _ in range(3):
            result = tracker.update([], 0.1)
        self.assertEqual((result.status, result.initialized), ("lost", False))
        self.assertIsNone(result.x_m)
        # A new valid observation reinitializes a lost track.
        result = tracker.update([observation("A", 0.5, 2.5)], 0.1)
        self.assertEqual((result.status, result.initialized, result.reinitialized), ("tracking", True, True))

    def test_position_gate_rejects_outlier_and_coasts(self):
        tracker = CVKalmanTracker({})
        tracker.update([observation("A", 0.0, 3.0)], 0.1)
        before = tracker.x.copy()
        result = tracker.update([observation("A", 1.5, 3.0)], 0.1)
        self.assertEqual(result.status, "coasting")
        self.assertFalse(result.updated)
        self.assertEqual(result.missed_frames, 1)
        self.assertAlmostEqual(result.x_m, before[0] + before[2] * 0.1, places=12)
        self.assertAlmostEqual(result.y_m, before[1] + before[3] * 0.1, places=12)
        self.assertEqual(result.details["engine"], "B")

    def test_initialization_uses_focus_and_only_one_observation_per_radar(self):
        tracker = CVKalmanTracker({})
        result = tracker.update([
            observation("A", 0.2, 3.1),
            observation("A", 0.25, 2.95),
            observation("B", 2.5, 2.5),
        ], 0.1)
        # Two A slots are ghost/duplicate candidates, not two radars: never average them.
        self.assertEqual(result.used_measurements, 1)
        self.assertEqual(result.used_radars, ("A",))
        self.assertAlmostEqual(result.x_m, 0.2, places=12)
        self.assertAlmostEqual(result.y_m, 3.1, places=12)

    def test_prefers_dual_radar_corroborated_candidate_over_single_ghost(self):
        tracker = CVKalmanTracker({})
        result = tracker.update([
            observation("A", 0.0, 3.0),          # near focus, but only one radar
            observation("A", 0.80, 3.0),        # real person seen by both radars
            observation("B", 0.83, 3.01),
        ], 0.1)
        self.assertEqual(result.used_measurements, 2)
        self.assertEqual(set(result.used_radars), {"A", "B"})
        self.assertAlmostEqual(result.x_m, 0.815, places=12)
        self.assertAlmostEqual(result.y_m, 3.005, places=12)
        # preference can be disabled to reproduce the old focus-only choice
        plain = CVKalmanTracker({"prefer_dual_radar": False})
        res = plain.update([observation("A", 0.0, 3.0),
                            observation("A", 0.8, 3.0), observation("B", 0.83, 3.01)], 0.1)
        self.assertEqual(res.used_radars, ("A",))
        self.assertAlmostEqual(res.x_m, 0.0, places=12)

    def test_duplicate_same_radar_slots_do_not_pull_update(self):
        tracker = CVKalmanTracker({})
        tracker.update([observation("A", 0.1, 3.0), observation("B", 0.11, 3.0)], 0.1)
        result = tracker.update([
            observation("A", 0.2, 3.0), observation("A", 0.48, 3.0),
            observation("B", 0.205, 3.0), observation("B", 0.50, 3.0),
        ], 0.1)
        self.assertEqual(result.used_measurements, 2)
        self.assertEqual(set(result.used_radars), {"A", "B"})
        self.assertGreater(result.x_m, 0.17)
        self.assertLess(result.x_m, 0.24)

    def test_slot_rename_does_not_break_continuous_track(self):
        tracker = CVKalmanTracker({})
        tracker.update([observation("B", 0.1, 3.0, slot=1)], 0.1)
        result = tracker.update([observation("B", 0.2, 3.0, slot=2)], 0.1)  # B1 -> B2 label
        self.assertEqual(result.status, "tracking")
        self.assertTrue(result.updated)
        self.assertFalse(result.reinitialized)
        self.assertEqual(result.used_radars, ("B",))
        self.assertGreater(result.x_m, 0.15)
        self.assertLess(result.x_m, 0.20)
        self.assertAlmostEqual(result.y_m, 3.0, places=2)

    def test_reacquires_new_location_after_three_missed_frames(self):
        tracker = CVKalmanTracker({"reacquire_after_missed_frames": 3})
        tracker.update([observation("B", 0.1, 3.0, slot=1)], 0.1)
        results = [tracker.update([observation("B", 1.2, 3.0, slot=2)], 0.1) for _ in range(3)]
        self.assertFalse(results[0].reinitialized)
        self.assertEqual(results[0].status, "coasting")
        self.assertEqual(results[1].status, "coasting")
        self.assertTrue(results[2].reinitialized)
        self.assertTrue(results[2].updated)
        self.assertAlmostEqual(results[2].x_m, 1.2, places=12)
        self.assertEqual(results[2].used_radars, ("B",))
        self.assertEqual(results[2].details["reacquired"], True)
        # Disabled (0) keeps the original MATLAB full-timeout behavior.
        old = CVKalmanTracker({"reacquire_after_missed_frames": 0})
        old.update([observation("B", 0.1, 3.0)], 0.1)
        for _ in range(3):
            r = old.update([observation("B", 1.2, 3.0)], 0.1)
        self.assertEqual(r.status, "coasting")
        self.assertFalse(r.reinitialized)

    def test_predict_and_validation(self):
        tracker = CVKalmanTracker({})
        self.assertIsNone(tracker.predict(0.18))
        tracker.update([observation("A", 0.1, 3.0)], 0.1)
        tracker.update([observation("A", 0.2, 3.0)], 0.1)
        p = tracker.predict(0.18)
        self.assertAlmostEqual(p[0], tracker.x[0] + tracker.x[2] * 0.18, places=12)
        self.assertAlmostEqual(p[1], tracker.x[1] + tracker.x[3] * 0.18, places=12)
        with self.assertRaises(TrackerAlgorithmError):
            tracker.update([], 0.0)
        with self.assertRaises(TrackerAlgorithmError):
            CVKalmanTracker({"measurement_std_m": -1})


class DRadialSpeedTests(unittest.TestCase):
    def test_disabled_speed_channel_is_exactly_B(self):
        cfg = {"radial_speed": {"enabled": False}}
        b, d = CVKalmanTracker(cfg), RadialSpeedCVKalman(cfg)
        for k in range(5):
            obs = [truth_observation("A", k * 0.1), truth_observation("B", k * 0.1)]
            rb, rd = b.update(obs, 0.1), d.update(obs, 0.1)
            np.testing.assert_allclose(b.x, d.x, rtol=0, atol=0)
            np.testing.assert_allclose(b.P, d.P, rtol=0, atol=0)
            self.assertEqual(rd.details["engine"], "B_fallback")
            self.assertEqual(rd.details["fallback_reason"], "speed_channel_disabled")
            self.assertEqual(rd.details["speed_measurements_used"], 0)
        self.assertEqual(rb.algorithm, "B")
        self.assertEqual(rd.algorithm, "D")

    def test_missing_speed_falls_back_to_B(self):
        b, d = CVKalmanTracker({}), RadialSpeedCVKalman({})
        for k in range(3):
            obs = [truth_observation("A", k * 0.1), truth_observation("B", k * 0.1)]
            obs = [Observation(o.radar_id, o.x_m, o.y_m, o.origin_x_m, o.origin_y_m, None)
                   for o in obs]
            b.update(obs, 0.1)
            result = d.update(obs, 0.1)
            np.testing.assert_allclose(b.x, d.x, rtol=0, atol=0)
            np.testing.assert_allclose(b.P, d.P, rtol=0, atol=0)
            self.assertEqual(result.details["engine"], "B_fallback")
            self.assertEqual(result.details["fallback_reason"], "speed_missing")

    def test_radial_speed_improves_first_frame_velocity_estimate(self):
        b, d = CVKalmanTracker({}), RadialSpeedCVKalman({})
        obs = [truth_observation("A", 0.0), truth_observation("B", 0.0)]
        rb = b.update(obs, 0.1)
        rd = d.update(obs, 0.1)
        self.assertEqual(rd.details["engine"], "D")
        self.assertEqual(rd.details["speed_measurements_used"], 2)
        self.assertEqual(rd.details["speed_measurements_rejected"], [])
        err_b = math.hypot(rb.vx_m_s - 0.6, rb.vy_m_s - 0.2)
        err_d = math.hypot(rd.vx_m_s - 0.6, rd.vy_m_s - 0.2)
        self.assertGreater(err_b, 0.6)       # B starts with velocity zero
        self.assertLess(err_d, err_b)        # D uses both radial projections
        # Both remain close to the position measurement; D's EKF may move the
        # position by a tiny covariance cross-term while adding angular speed.
        self.assertLess(abs(rd.x_m - 0.1), 1e-3)
        self.assertLess(abs(rd.y_m - 3.0), 1e-3)

    def test_bad_speed_is_gated_and_step_rolls_back_to_B_posterior(self):
        # Both start with speed missing so their prior state is identical.
        b, d = CVKalmanTracker({}), RadialSpeedCVKalman({})
        obs0 = [Observation(o.radar_id, o.x_m, o.y_m, o.origin_x_m, o.origin_y_m, None)
                for o in [truth_observation("A", 0.0), truth_observation("B", 0.0)]]
        b.update(obs0, 0.1)
        d.update(obs0, 0.1)
        np.testing.assert_allclose(b.x, d.x, rtol=0, atol=0)
        # Same new positions, but an impossible radial speed for both radars.
        obs1 = [truth_observation("A", 0.1), truth_observation("B", 0.1)]
        obs1 = [Observation(o.radar_id, o.x_m, o.y_m, o.origin_x_m, o.origin_y_m, 5.0)
                for o in obs1]
        rb = b.update(obs1, 0.1)
        rd = d.update(obs1, 0.1)
        np.testing.assert_allclose(b.x, d.x, rtol=0, atol=0)
        np.testing.assert_allclose(b.P, d.P, rtol=0, atol=0)
        self.assertEqual(rd.details["engine"], "B_fallback")
        self.assertTrue(rd.details["fallback_reason"].startswith("speed_gate_exceeded"))
        self.assertEqual(len(rd.details["speed_measurements_rejected"]), 2)
        self.assertEqual(rb.status, "tracking")

    def test_partial_speed_use_ignores_duplicate_same_radar_observation(self):
        d = RadialSpeedCVKalman({})
        obs = [truth_observation("A", 0.0),
               Observation("B", 0.1, 3.0, B[0], B[1], None),  # no speed on B
               Observation("A", 0.1005, 3.0005, A[0], A[1], 0.2)]  # duplicate radar slot
        result = d.update(obs, 0.1)
        self.assertEqual(result.details["engine"], "D")
        self.assertEqual(result.details["speed_measurements_used"], 1)
        self.assertEqual(result.used_measurements, 2)
        self.assertEqual(set(result.used_radars), {"A", "B"})
        reasons = [r["reason"] for r in result.details["speed_measurements_rejected"]]
        self.assertEqual(reasons, ["speed_missing"])

    def test_invalid_speed_shapes_never_raise(self):
        d = RadialSpeedCVKalman({})
        for bad in (float("nan"), float("inf"), 1e6):
            obs = [Observation("A", 0.1, 3.0, A[0], A[1], bad)]
            result = d.update(obs, 0.1)
            self.assertEqual(result.details["engine"], "B_fallback")
            self.assertTrue(result.details["fallback_reason"] in
                            ("speed_invalid", "speed_out_of_range", "speed_gate_exceeded" ) or
                            result.details["fallback_reason"].startswith("speed_gate_exceeded"))


class FakeRadar:
    def __init__(self):
        self.latest = None
        self.state = "connected"

    def status(self):
        return {"state": self.state}


def target_frame(radar_id, frame_id, t):
    ox, oy = A if radar_id == "A" else B
    x, y = 0.1 + 0.4 * t, 2.2 + 0.1 * t
    dx, dy = x - ox, y - oy
    speed = (dx * 0.4 + dy * 0.1) / math.hypot(dx, dy)
    return {
        "radar_id": radar_id, "frame_id": frame_id, "timestamp_ns": time.time_ns(),
        "targets": [{"slot": 1, "global_x_m": x, "global_y_m": y,
                     "speed_m_s": speed, "x_m": x, "y_m": y}],
    }


class EchoAlgorithm:
    """Minimal custom algorithm proving the service only relies on the protocol."""
    algorithm_id = "ECHO"

    def __init__(self, cfg):
        self.cfg = cfg
        self.seen = 0

    def reset(self):
        self.seen = 0

    def update(self, observations, dt_s):
        self.seen += 1
        if not observations:
            return TrackResult(algorithm=self.algorithm_id, status="lost", initialized=False,
                               updated=False, details={"engine": "ECHO"})
        o = observations[0]
        return TrackResult(algorithm=self.algorithm_id, status="tracking", initialized=True,
                           updated=True, x_m=o.x_m, y_m=o.y_m, vx_m_s=0.0, vy_m_s=0.0,
                           used_measurements=len(observations), details={"engine": "ECHO"})

    def predict(self, lead_s):
        return None


class TrackingServiceTests(unittest.TestCase):
    def _wait(self, predicate, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            value = predicate()
            if value:
                return value
            time.sleep(0.01)
        self.fail("condition not reached before timeout")

    def test_runtime_switch_B_D_B_and_fallback_counter(self):
        radars = {"A": FakeRadar(), "B": FakeRadar()}
        model = {"enabled": True, "radars": {"A": {"x_m": A[0], "y_m": A[1], "yaw_deg": 31.25},
                                              "B": {"x_m": B[0], "y_m": B[1], "yaw_deg": -31.25}}}
        cfg = {"enabled": True, "algorithm": "B", "rate_hz": 50, "poll_hz": 200,
               "max_frame_age_s": 2.0, "max_missed_frames": 5,
               "initiation": {"confirm_frames": 1, "confirm_frames_dual": 1}}
        svc = TrackingService(cfg, model, radars)
        self.assertIsInstance(svc._algorithm, TrackerAlgorithm)
        svc.start()
        try:
            frame_id = 0
            def feed(t, speeds=True):
                nonlocal frame_id
                frame_id += 1
                for radar in radars.values():
                    radar.state = "disconnected"
                for rid in ("A", "B"):
                    f = target_frame(rid, frame_id, t)
                    if not speeds:
                        f["targets"][0]["speed_m_s"] = None
                    radars[rid].latest = f
                for radar in radars.values():
                    radar.state = "connected"
            feed(0.0)
            self._wait(lambda: (svc.status()["latest"] or {}).get("updated") and svc.status()["steps"] >= 1)
            st = svc.status()
            self.assertEqual((st["algorithm"], st["effective_engine"]), ("B", "B"))
            self.assertEqual(st["latest"]["algorithm"], "B")
            self.assertEqual(st["available_algorithms"], ["B", "D"])

            st = svc.set_algorithm("D")
            self.assertEqual(st["algorithm"], "D")
            self.assertIsNone(st["latest"])
            self.assertTrue(st["runnable"])
            feed(0.1)
            self._wait(lambda: svc.status()["latest"] is not None and svc.status()["latest"]["algorithm"] == "D")
            st = svc.status()
            self.assertEqual(st["effective_engine"], "D")
            self.assertEqual(st["latest"]["details"]["speed_measurements_used"], 2)
            before_fallback = st["fallback_steps"]
            feed(0.2, speeds=False)
            self._wait(lambda: svc.status()["fallback_steps"] > before_fallback)
            st = svc.status()
            self.assertEqual(st["algorithm"], "D")
            self.assertEqual(st["effective_engine"], "B_fallback")
            self.assertEqual(st["latest"]["details"]["fallback_reason"], "speed_missing")

            st = svc.set_algorithm("b")
            self.assertEqual(st["algorithm"], "B")
            self.assertIsNone(st["latest"])
            feed(0.3)
            self._wait(lambda: svc.status()["latest"] is not None and svc.status()["latest"]["algorithm"] == "B")
            self.assertEqual(svc.status()["effective_engine"], "B")
            self.assertEqual(svc.status()["steps"] > 0, True)

            with self.assertRaises(TrackerAlgorithmError):
                svc.set_algorithm("not-registered")
            st = svc.reset()
            self.assertEqual(st["steps"], 0)
            self.assertIsNone(st["latest"])
            self.assertEqual(st["algorithm"], "B")
        finally:
            svc.stop_event.set()
            svc.join(timeout=2.0)
        self.assertFalse(svc.is_alive())

    def test_custom_algorithm_registry_swap(self):
        radars = {"A": FakeRadar(), "B": FakeRadar()}
        model = {"enabled": True, "radars": {"A": {"x_m": A[0], "y_m": A[1]}, "B": {"x_m": B[0], "y_m": B[1]}}}
        registry = default_registry()
        registry.register("ECHO", lambda cfg: EchoAlgorithm(cfg))
        cfg = {"enabled": True, "algorithm": "ECHO", "rate_hz": 50, "poll_hz": 200,
               "max_frame_age_s": 2.0,
               "initiation": {"confirm_frames": 1, "confirm_frames_dual": 1}}
        svc = TrackingService(cfg, model, radars, registry=registry)
        self.assertIsInstance(svc._algorithm, EchoAlgorithm)
        svc.start()
        try:
            radars["A"].latest = target_frame("A", 1, 0.0)
            self._wait(lambda: (svc.status()["latest"] or {}).get("status") == "tracking")
            st = svc.status()
            self.assertEqual(st["algorithm"], "ECHO")
            self.assertIn("ECHO", st["available_algorithms"])
            self.assertEqual(st["latest"]["algorithm"], "ECHO")
            st = svc.set_algorithm("B")
            self.assertEqual(st["algorithm"], "B")
            self.assertNotIsInstance(svc._algorithm, EchoAlgorithm)
        finally:
            svc.stop_event.set()
            svc.join(timeout=2.0)

    def test_service_states_without_geometry_and_registry_validation(self):
        svc = TrackingService({"enabled": True, "algorithm": "B"}, {"enabled": False}, {})
        self.assertEqual(svc.status()["state"], "unavailable")
        self.assertFalse(svc.runnable)
        disabled = TrackingService({"enabled": False}, {"enabled": True, "radars": {}}, {})
        self.assertEqual(disabled.status()["state"], "disabled")
        with self.assertRaises(TrackerAlgorithmError):
            disabled.set_algorithm("B")
        registry = AlgorithmRegistry()
        with self.assertRaises(ValueError):
            registry.create("B", {})
        registry.register("BAD", lambda cfg: object())
        with self.assertRaises(TypeError):
            registry.create("BAD", {})
        registry.register("B", lambda cfg: EchoAlgorithm(cfg))
        with self.assertRaises(ValueError):
            registry.register("b", lambda cfg: EchoAlgorithm(cfg))
        registry.register("b", lambda cfg: EchoAlgorithm(cfg), replace=True)


if __name__ == "__main__":
    unittest.main()
