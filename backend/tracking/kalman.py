"""B: position-only CV-Kalman baseline. D: radial-speed-assisted CV-EKF.

Both are pure NumPy/Python algorithms that depend only on
``backend.tracking.models``.  D shares B's prediction, gating, dual-radar
position fusion and lifecycle.  When its speed channel is off/unusable for a
step, it uses the same position-only posterior as B (per-step fallback).

Units: metres, metres/second, seconds.  Defaults are MATLAB v4.2 values
converted from mm/mm/s to SI; radial-speed defaults are deliberately
conservative placeholders until on-site calibration.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Mapping, Sequence

import numpy as np

from .base import TrackerAlgorithmError
from .models import Observation, TrackResult


def _is_number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


@dataclass(frozen=True)
class RadialSpeedConfig:
    enabled: bool = True
    measurement_std_m_s: float = 0.10   # placeholder until sensor calibration
    gate_chi2: float = 9.0             # 1-DOF, roughly 3 sigma
    min_range_m: float = 0.2
    max_abs_m_s: float = 10.0

    @classmethod
    def from_mapping(cls, raw: Mapping | None) -> "RadialSpeedConfig":
        raw = raw or {}
        if not isinstance(raw, Mapping):
            raise TrackerAlgorithmError("tracking.radial_speed 必须是映射")
        defaults = cls()
        if "enabled" in raw and not isinstance(raw["enabled"], bool):
            raise TrackerAlgorithmError("tracking.radial_speed.enabled 必须为 true/false")

        def number(key, low, high):
            value = raw.get(key, getattr(defaults, key))
            if not _is_number(value) or not low <= value <= high:
                raise TrackerAlgorithmError(f"tracking.radial_speed.{key} must be in {low}..{high}")
            return float(value)

        return cls(
            enabled=raw.get("enabled", defaults.enabled),
            measurement_std_m_s=number("measurement_std_m_s", 1e-4, 100.0),
            gate_chi2=number("gate_chi2", 0.01, 1000.0),
            min_range_m=number("min_range_m", 0.0, 100.0),
            max_abs_m_s=number("max_abs_m_s", 0.01, 1000.0),
        )


@dataclass(frozen=True)
class CVKalmanConfig:
    process_accel_std_m_s2: float = 0.3
    measurement_std_m: float = 0.055
    gate_chi2: float = 13.816
    fusion_radius_m: float = 0.35
    init_velocity_std_m_s: float = 0.9
    init_focus_m: tuple[float, float] = (0.0, 3.0)
    max_missed_frames: int = 10
    lookahead_s: float = 0.18
    radial_speed: RadialSpeedConfig = field(default_factory=RadialSpeedConfig)

    @classmethod
    def from_mapping(cls, raw: Mapping | None) -> "CVKalmanConfig":
        raw = raw or {}
        if not isinstance(raw, Mapping):
            raise TrackerAlgorithmError("tracking configuration must be a mapping")
        defaults = cls()

        def number(key, low, high, default=None):
            value = raw.get(key, getattr(defaults, key) if default is None else default)
            if not _is_number(value) or not low <= value <= high:
                raise TrackerAlgorithmError(f"tracking.{key} must be in {low}..{high}")
            return float(value)

        missed = raw.get("max_missed_frames", defaults.max_missed_frames)
        if isinstance(missed, bool) or not isinstance(missed, int) or not 0 <= missed <= 10000:
            raise TrackerAlgorithmError("tracking.max_missed_frames must be an integer in 0..10000")
        focus = raw.get("init_focus_m")
        if focus is None:
            focus = (number("init_focus_x_m", -10000.0, 10000.0, defaults.init_focus_m[0]),
                     number("init_focus_y_m", -10000.0, 10000.0, defaults.init_focus_m[1]))
        elif (not isinstance(focus, (list, tuple)) or len(focus) != 2
              or not all(_is_number(v) for v in focus)):
            raise TrackerAlgorithmError("tracking.init_focus_m must be two finite numbers")
        radial_raw = raw.get("radial_speed", {})
        radial = radial_raw if isinstance(radial_raw, RadialSpeedConfig) else RadialSpeedConfig.from_mapping(radial_raw)
        return cls(
            process_accel_std_m_s2=number("process_accel_std_m_s2", 0.0, 10000.0),
            measurement_std_m=number("measurement_std_m", 1e-5, 100.0),
            gate_chi2=number("gate_chi2", 0.01, 1000.0),
            fusion_radius_m=number("fusion_radius_m", 1e-5, 100.0),
            init_velocity_std_m_s=number("init_velocity_std_m_s", 0.0, 1000.0),
            init_focus_m=(float(focus[0]), float(focus[1])),
            max_missed_frames=missed,
            lookahead_s=number("lookahead_s", 0.0, 10.0),
            radial_speed=radial,
        )

    def to_dict(self) -> dict:
        return asdict(self)


class CVKalmanTracker:
    """MATLAB ``track.updateTracker`` port: single main track, position only."""

    algorithm_id = "B"

    def __init__(self, config: CVKalmanConfig | Mapping | None = None):
        self.cfg = config if isinstance(config, CVKalmanConfig) else CVKalmanConfig.from_mapping(config)
        self.reset()

    def reset(self) -> None:
        self.x = np.zeros(4, dtype=float)       # [X, Y, VX, VY] in SI
        self.P = np.zeros((4, 4), dtype=float)
        self.initialized = False
        self.missed_frames = 0
        self.frames = 0
        self.updates = 0
        self.status = "lost"

    # ---- framework-neutral interface ----
    def predict(self, lead_s: float) -> tuple[float, float] | None:
        if not _is_number(lead_s):
            raise TrackerAlgorithmError("lead_s must be finite")
        if not self.initialized:
            return None
        x = self.x
        return float(x[0] + x[2] * lead_s), float(x[1] + x[3] * lead_s)

    def update(self, observations: Sequence[Observation], dt_s: float) -> TrackResult:
        if not _is_number(dt_s) or dt_s <= 0:
            raise TrackerAlgorithmError("dt_s must be positive and finite")
        obs = list(observations or [])
        self.frames += 1
        if not self.initialized:
            if not obs:
                self.status = "lost"
                self.missed_frames = 0
                return self._result(updated=False, details=self._no_update_details("no_observations"))
            best, cluster = self._initial_cluster(obs)
            self._initialize(cluster)
            self.initialized = True
            self.updates += 1
            self.missed_frames = 0
            self.status = "tracking"
            details = self._assist(cluster, "init")
            return self._result(updated=True, reinitialized=True, used_measurements=len(cluster),
                                used_radars=tuple(o.radar_id for o in cluster), details=details)

        x_pred, P_pred = self._predict_state(dt_s)
        if obs:
            S = self._H @ P_pred @ self._H.T + self._R()
            try:
                S_inv = np.linalg.inv(S)
            except np.linalg.LinAlgError:
                S_inv = None
            accepted = []
            if S_inv is not None:
                for k, o in enumerate(obs):
                    innovation = np.array([o.x_m - x_pred[0], o.y_m - x_pred[1]])
                    d2 = float(innovation @ S_inv @ innovation)
                    accepted.append((k, d2))
            accepted = [(k, d2) for k, d2 in accepted if d2 <= self.cfg.gate_chi2 and math.isfinite(d2)]
            if accepted:
                best_k, best_d2 = min(accepted, key=lambda item: item[1])
                bx, by = obs[best_k].x_m, obs[best_k].y_m
                cluster = [obs[k] for k, _ in accepted
                           if math.hypot(obs[k].x_m - bx, obs[k].y_m - by) <= self.cfg.fusion_radius_m]
                z_fused = np.array([sum(o.x_m for o in cluster) / len(cluster),
                                    sum(o.y_m for o in cluster) / len(cluster)])
                m = len(cluster)
                R_pos = self._R()
                R_eff = R_pos / m
                S_eff = self._H @ P_pred @ self._H.T + R_eff
                K = P_pred @ self._H.T @ np.linalg.inv(S_eff)
                x_new = x_pred.reshape(4, 1) + K @ (z_fused.reshape(2, 1) - self._H @ x_pred.reshape(4, 1))
                A = np.eye(4) - K @ self._H
                P_new = A @ P_pred @ A.T + K @ R_eff @ K.T
                self.x = x_new.reshape(4)
                self.P = (P_new + P_new.T) / 2.0
                self.missed_frames = 0
                self.updates += 1
                self.status = "tracking"
                details = self._assist(cluster, "update")
                details.update({"mahalanobis_d2": best_d2})
                return self._result(updated=True, used_measurements=m,
                                    used_radars=tuple(o.radar_id for o in cluster), details=details)
        # No observation, or every observation failed the position gate.
        self.x = x_pred
        self.P = P_pred
        self.missed_frames += 1
        reason = "no_observations" if not obs else "position_gate_rejected"
        if self.missed_frames > self.cfg.max_missed_frames:
            self.initialized = False
            self.x = np.zeros(4, dtype=float)
            self.P = np.zeros((4, 4), dtype=float)
            self.status = "lost"
        else:
            self.status = "coasting"
        return self._result(updated=False, details=self._no_update_details(reason))

    # ---- internals shared with D ----
    @property
    def _H(self) -> np.ndarray:
        return np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])

    def _R(self) -> np.ndarray:
        return np.eye(2) * (self.cfg.measurement_std_m ** 2)

    def _predict_state(self, dt_s: float) -> tuple[np.ndarray, np.ndarray]:
        dt = dt_s
        dt2, dt3, dt4 = dt * dt, dt * dt * dt, dt * dt * dt * dt
        F = np.eye(4)
        F[0, 2] = dt
        F[1, 3] = dt
        q = (self.cfg.process_accel_std_m_s2 ** 2) * np.array([
            [dt4 / 4.0, 0.0, dt3 / 2.0, 0.0],
            [0.0, dt4 / 4.0, 0.0, dt3 / 2.0],
            [dt3 / 2.0, 0.0, dt2, 0.0],
            [0.0, dt3 / 2.0, 0.0, dt2],
        ])
        return F @ self.x, F @ self.P @ F.T + q

    def _initial_cluster(self, obs: list[Observation]) -> tuple[int, list[Observation]]:
        fx, fy = self.cfg.init_focus_m
        dist_focus = [math.hypot(o.x_m - fx, o.y_m - fy) for o in obs]
        best = min(range(len(obs)), key=lambda i: dist_focus[i])
        bx, by = obs[best].x_m, obs[best].y_m
        cluster = [o for o in obs if math.hypot(o.x_m - bx, o.y_m - by) <= self.cfg.fusion_radius_m]
        return best, cluster

    def _initialize(self, cluster: list[Observation]) -> None:
        m = len(cluster)
        z = np.array([sum(o.x_m for o in cluster) / m, sum(o.y_m for o in cluster) / m])
        R_eff = self._R() / m
        self.x = np.array([z[0], z[1], 0.0, 0.0], dtype=float)
        self.P = np.zeros((4, 4), dtype=float)
        self.P[:2, :2] = R_eff
        self.P[2:, 2:] = np.eye(2) * (self.cfg.init_velocity_std_m_s ** 2)

    def _assist(self, cluster: list[Observation], moment: str) -> dict:
        """Hook for a subclass; B does no speed/other assistance."""
        return {"engine": "B"}

    def _no_update_details(self, reason: str) -> dict:
        return {"engine": "B"}

    def _result(self, *, updated: bool, reinitialized: bool = False, used_measurements: int = 0,
                used_radars: tuple[str, ...] = (), details: dict | None = None) -> TrackResult:
        details = details or {}
        if not self.initialized:
            return TrackResult(algorithm=self.algorithm_id, status="lost", initialized=False,
                               updated=updated, reinitialized=reinitialized,
                               missed_frames=self.missed_frames, details=details)
        predicted = self.predict(self.cfg.lookahead_s)
        return TrackResult(
            algorithm=self.algorithm_id, status=self.status, initialized=True, updated=updated,
            reinitialized=reinitialized, x_m=float(self.x[0]), y_m=float(self.x[1]),
            vx_m_s=float(self.x[2]), vy_m_s=float(self.x[3]),
            speed_m_s=float(math.hypot(self.x[2], self.x[3])),
            position_std_m=float(math.sqrt(max(0.0, float(np.trace(self.P[:2, :2]))))),
            velocity_std_m_s=float(math.sqrt(max(0.0, float(np.trace(self.P[2:, 2:]))))),
            missed_frames=self.missed_frames, used_measurements=used_measurements,
            used_radars=used_radars,
            predicted_x_m=predicted[0] if predicted else None,
            predicted_y_m=predicted[1] if predicted else None,
            details=details,
        )


class RadialSpeedCVKalman(CVKalmanTracker):
    """D: B's CV-Kalman with a conservative radial-speed EKF assist.

    Each step first performs exactly B's position update.  Valid radial speeds
    from the assigned observations are then applied as scalar EKF updates.
    Missing/rejected/unusable speeds leave the B posterior untouched; a numeric
    failure rolls the whole assist back to B.  ``radial_speed.enabled=False``
    makes every step take the B fallback path.
    """

    algorithm_id = "D"

    def _no_update_details(self, reason: str) -> dict:
        return {
            "engine": "B_fallback", "requested_engine": "D",
            "speed_channel_enabled": self.cfg.radial_speed.enabled,
            "fallback_reason": reason, "speed_measurements_used": 0,
            "speed_measurements_rejected": [],
        }

    def _assist(self, cluster: list[Observation], moment: str) -> dict:
        rs = self.cfg.radial_speed
        if not rs.enabled:
            return {"engine": "B_fallback", "requested_engine": "D",
                    "speed_channel_enabled": False, "fallback_reason": "speed_channel_disabled",
                    "speed_measurements_used": 0, "speed_measurements_rejected": []}
        base_x, base_P = self.x.copy(), self.P.copy()
        used = 0
        rejected = []
        seen_radars = set()
        for observation in cluster:
            radar = observation.radar_id
            if radar in seen_radars:
                rejected.append({"radar_id": radar, "reason": "duplicate_radar_speed"})
                continue
            seen_radars.add(radar)
            ok, reason = self._apply_radial_speed(observation)
            if ok:
                used += 1
            else:
                rejected.append({"radar_id": radar, "reason": reason})
        if used == 0:
            self.x, self.P = base_x, base_P
            reason = rejected[0]["reason"] if rejected else "no_radial_speed_available"
            return {"engine": "B_fallback", "requested_engine": "D",
                    "speed_channel_enabled": True, "fallback_reason": reason,
                    "speed_measurements_used": 0, "speed_measurements_rejected": rejected}
        return {"engine": "D", "requested_engine": "D", "speed_channel_enabled": True,
                "fallback_reason": None, "speed_measurements_used": used,
                "speed_measurements_rejected": rejected}

    def _apply_radial_speed(self, observation: Observation) -> tuple[bool, str | None]:
        rs = self.cfg.radial_speed
        speed = observation.radial_speed_m_s
        if speed is None:
            return False, "speed_missing"
        if not _is_number(speed):
            return False, "speed_invalid"
        if abs(speed) > rs.max_abs_m_s:
            return False, "speed_out_of_range"
        x, y, vx, vy = (float(v) for v in self.x)
        dx, dy = x - observation.origin_x_m, y - observation.origin_y_m
        d = math.hypot(dx, dy)
        if not math.isfinite(d) or d < rs.min_range_m or d == 0.0:
            return False, "target_too_close"
        ex, ey = dx / d, dy / d
        predicted = ex * vx + ey * vy
        # EKF Jacobian of h(x)=e·v, with e=(target-origin)/distance.
        H = np.array([[(vx - predicted * ex) / d, (vy - predicted * ey) / d, ex, ey]], dtype=float)
        Rv = rs.measurement_std_m_s ** 2
        S = (H @ self.P @ H.T).item() + Rv
        if not math.isfinite(S) or S <= 1e-12:
            return False, "invalid_innovation_covariance"
        innovation = float(speed) - predicted
        nis = innovation * innovation / S
        if nis > rs.gate_chi2:
            return False, f"speed_gate_exceeded:{nis:.3f}"
        K = (self.P @ H.T) / S
        x_new = self.x.reshape(4, 1) + K * innovation
        A = np.eye(4) - K @ H
        P_new = A @ self.P @ A.T + Rv * (K @ K.T)
        P_new = (P_new + P_new.T) / 2.0
        if not (np.all(np.isfinite(x_new)) and np.all(np.isfinite(P_new))):
            return False, "numeric_failure"
        try:
            np.linalg.cholesky(P_new)
        except np.linalg.LinAlgError:
            return False, "covariance_not_positive_definite"
        self.x = x_new.reshape(4)
        self.P = P_new
        return True, None


__all__ = ["CVKalmanConfig", "RadialSpeedConfig", "CVKalmanTracker", "RadialSpeedCVKalman"]
