"""Framework adapter for pluggable tracking algorithms.

The service knows about RadarSense's radar objects, geometry model and wall
clock, but the algorithms only see Observation/TrackResult and elapsed dt.
Switching an algorithm is a registry lookup; algorithm implementations never
import this module or FastAPI.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Mapping

from .base import TrackerAlgorithm, TrackerAlgorithmError
from .defense import GimbalMotionGate, ObservationFilter, TrackingDefenseConfig
from .models import Observation, TrackResult
from .multi import MultiTargetTracker, SingleTargetTracker
from .registry import AlgorithmRegistry, default_registry


def _finite_number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


@dataclass(frozen=True)
class TrackingServiceConfig:
    enabled: bool = False
    algorithm: str = "B"
    target_mode: str = "single"
    rate_hz: float = 10.0
    poll_hz: float = 50.0
    max_frame_age_s: float = 0.5
    lookahead_s: float = 0.18

    @classmethod
    def from_mapping(cls, raw: Mapping | None) -> "TrackingServiceConfig":
        raw = raw or {}
        if not isinstance(raw, Mapping):
            raise TrackerAlgorithmError("tracking configuration must be a mapping")
        d = cls()
        if "enabled" in raw and not isinstance(raw["enabled"], bool):
            raise TrackerAlgorithmError("tracking.enabled 必须为 true/false")
        algorithm = raw.get("algorithm", d.algorithm)
        if not isinstance(algorithm, str) or not algorithm.strip():
            raise TrackerAlgorithmError("tracking.algorithm 必须是非空字符串")
        target_mode = raw.get("target_mode", d.target_mode)
        if not isinstance(target_mode, str) or target_mode.strip().lower() not in ("single", "multi"):
            raise TrackerAlgorithmError("tracking.target_mode 仅支持 single 或 multi")
        target_mode = target_mode.strip().lower()

        def number(key, low, high):
            value = raw.get(key, getattr(d, key))
            if not _finite_number(value) or not low <= value <= high:
                raise TrackerAlgorithmError(f"tracking.{key} must be in {low}..{high}")
            return float(value)

        return cls(
            enabled=raw.get("enabled", d.enabled),
            algorithm=algorithm.strip(),
            target_mode=target_mode,
            rate_hz=number("rate_hz", 0.1, 1000.0),
            poll_hz=number("poll_hz", 1.0, 1000.0),
            max_frame_age_s=number("max_frame_age_s", 0.01, 60.0),
            lookahead_s=number("lookahead_s", 0.0, 10.0),
        )


class TrackingService(threading.Thread):
    def __init__(self, raw_cfg: Mapping | None, model: Mapping | None,
                 radars: Mapping[str, Any], registry: AlgorithmRegistry | None = None,
                 gimbal=None):
        super().__init__(name="tracking", daemon=True)
        self.raw_cfg = dict(raw_cfg or {})
        self.cfg = TrackingServiceConfig.from_mapping(self.raw_cfg)
        self.model = dict(model or {})
        self.radars = dict(radars or {})
        self.registry = registry or default_registry()
        self.gimbal = gimbal
        self.defense_cfg = TrackingDefenseConfig.from_mapping(self.raw_cfg)
        self._observation_filter = ObservationFilter(self.defense_cfg.near_field,
                                                         self.defense_cfg.gimbal_exclusion)
        self._motion_gate = GimbalMotionGate(self.defense_cfg.gimbal_motion)
        self._defense_status: dict = {}
        self._defense_totals: dict[str, int] = {}
        self.stop_event = threading.Event()
        self._lock = threading.RLock()
        self.enabled = self.cfg.enabled
        self._algorithm: TrackerAlgorithm | None = None
        self._algorithm_name = self.registry.normalize(self.cfg.algorithm)
        self.target_mode = self.cfg.target_mode
        self._pending: list[Observation] = []
        self._last_seen: dict[str, tuple] = {}
        self._last_result: TrackResult | None = None
        self._last_step_ns: int | None = None
        self._last_error: str | None = None
        self._revision = 0
        self._steps = 0
        self._observations = 0
        self._frames_seen = 0
        self._fallback_steps = 0
        self._state = "disabled"
        self.runnable = False
        if not self.enabled:
            return
        if self.model.get("enabled") is not True or not isinstance(self.model.get("radars"), dict):
            self._state = "unavailable"
            self._last_error = "geometry is disabled; tracking needs global_x_m/global_y_m targets"
            return
        self._algorithm = self._build_algorithm(self.cfg.algorithm)
        self.runnable = True
        self._state = "waiting"

    def _build_algorithm(self, name: str):
        normalized = self.registry.normalize(name)
        if normalized in ("B", "D"):
            factory = lambda: self.registry.create(normalized, self.raw_cfg)
            if self.target_mode == "multi":
                return MultiTargetTracker(self.raw_cfg, factory, normalized)
            return SingleTargetTracker(self.raw_cfg, factory, normalized)
        if self.target_mode == "multi":
            raise TrackerAlgorithmError("multi target_mode currently supports built-in B/D only")
        return self.registry.create(name, self.raw_cfg)

    def _selection_status(self) -> dict:
        if self._algorithm is not None and hasattr(self._algorithm, "selection_status"):
            return self._algorithm.selection_status()
        return {"mode": "auto", "supported": False, "selected_track_id": None}

    @staticmethod
    def _restore_selection(old: dict | None, new_algorithm) -> None:
        if (old and old.get("mode") == "manual" and old.get("anchor_x_m") is not None
                and hasattr(new_algorithm, "select_target")):
            new_algorithm.select_target(old["anchor_x_m"], old["anchor_y_m"])

    # ----------------------------- public API -----------------------------
    def status(self) -> dict:
        with self._lock:
            latest = self._last_result.to_dict() if self._last_result is not None else None
            result = {
                "revision": self._revision,
                "state": self._state, "enabled": self.enabled, "runnable": self.runnable,
                "algorithm": self._algorithm_name, "target_mode": self.target_mode,
                "available_algorithms": self.registry.names(),
                "rate_hz": self.cfg.rate_hz, "poll_hz": self.cfg.poll_hz,
                "lookahead_s": self.cfg.lookahead_s,
                "max_frame_age_s": self.cfg.max_frame_age_s,
                "radial_speed_enabled": bool((self.raw_cfg.get("radial_speed") or {}).get("enabled", True)),
                "steps": self._steps, "observations": self._observations,
                "frames_seen": self._frames_seen, "fallback_steps": self._fallback_steps,
                "last_error": self._last_error,
                "last_update_age_s": ((time.time_ns() - self._last_step_ns) / 1e9
                                      if self._last_step_ns is not None else None),
                "effective_engine": (latest or {}).get("details", {}).get("engine"),
                "target_selection": self._selection_status(),
                "defense": self._defense_view_locked(),
                "latest": latest,
            }
            cfg = getattr(self._algorithm, "cfg", None)
            if cfg is not None and hasattr(cfg, "to_dict"):
                result["parameters"] = cfg.to_dict()
            return result

    def set_algorithm(self, name: str) -> dict:
        with self._lock:
            if not self.enabled:
                raise TrackerAlgorithmError("tracking is disabled")
            if not self.runnable:
                raise TrackerAlgorithmError("tracking is unavailable: geometry is disabled")
            old_selection = self._selection_status()
            new_algorithm = self._build_algorithm(name)
            self._restore_selection(old_selection, new_algorithm)
            self._algorithm = new_algorithm
            self._algorithm_name = self.registry.normalize(name)
            self._revision += 1
            self._pending.clear()
            self._last_result = None
            self._last_step_ns = None
            self._last_error = None
            self._state = "waiting"
            return self.status()

    def set_target_mode(self, mode: str) -> dict:
        if not isinstance(mode, str) or mode.strip().lower() not in ("single", "multi"):
            raise TrackerAlgorithmError("target_mode must be 'single' or 'multi'")
        mode = mode.strip().lower()
        with self._lock:
            if not self.enabled:
                raise TrackerAlgorithmError("tracking is disabled")
            if not self.runnable:
                raise TrackerAlgorithmError("tracking is unavailable: geometry is disabled")
            if mode == "multi" and self._algorithm_name not in ("B", "D"):
                raise TrackerAlgorithmError("multi target_mode currently supports built-in B/D only")
            old_selection = self._selection_status()
            self.target_mode = mode
            new_algorithm = self._build_algorithm(self._algorithm_name)
            self._restore_selection(old_selection, new_algorithm)
            self._algorithm = new_algorithm
            self._revision += 1
            self._pending.clear()
            self._last_result = None
            self._last_step_ns = None
            self._last_error = None
            self._state = "waiting"
            return self.status()

    def select_target(self, x_m: float, y_m: float, radar_id: str | None = None,
                      slot: int | None = None) -> dict:
        with self._lock:
            if not self.enabled or not self.runnable or self._algorithm is None:
                raise TrackerAlgorithmError("tracking is not running")
            if not hasattr(self._algorithm, "select_target"):
                raise TrackerAlgorithmError("manual target selection requires built-in B or D")
            self._algorithm.select_target(x_m, y_m)
            self._revision += 1
            return self.status()

    def clear_target_selection(self) -> dict:
        with self._lock:
            if not self.enabled or not self.runnable or self._algorithm is None:
                raise TrackerAlgorithmError("tracking is not running")
            if not hasattr(self._algorithm, "clear_selection"):
                raise TrackerAlgorithmError("target selection requires built-in B or D")
            self._algorithm.clear_selection()
            self._revision += 1
            return self.status()

    def reset(self) -> dict:
        with self._lock:
            if not self.runnable or self._algorithm is None:
                raise TrackerAlgorithmError("tracking is not running")
            self._algorithm.reset()
            self._revision += 1
            self._pending.clear()
            self._last_result = None
            self._last_step_ns = None
            self._steps = 0
            self._observations = 0
            self._fallback_steps = 0
            self._last_error = None
            self._state = "waiting"
            return self.status()

    def live_snapshot(self) -> dict:
        """Small revision-stamped payload for live clients (WS /ws/tracking)."""
        with self._lock:
            latest = self._last_result.to_dict() if self._last_result is not None else None
            now = time.time_ns()
            return {
                "type": "tracking", "revision": self._revision,
                "state": self._state, "algorithm": self._algorithm_name,
                "target_mode": self.target_mode,
                "last_update_age_s": ((now - self._last_step_ns) / 1e9
                                      if self._last_step_ns is not None else None),
                "available_algorithms": self.registry.names(),
                "lookahead_s": self.cfg.lookahead_s,
                "effective_engine": (latest or {}).get("details", {}).get("engine"),
                "steps": self._steps, "observations": self._observations,
                "fallback_steps": self._fallback_steps, "last_error": self._last_error,
                "target_selection": self._selection_status(),
                "defense": self._defense_view_locked(),
                "latest": latest,
            }

    def _defense_view_locked(self) -> dict:
        return {
            "totals": dict(self._defense_totals),
            "last": dict(self._defense_status),
            "config": self.defense_cfg.to_dict(),
        }

    # ----------------------------- thread body -----------------------------
    def run(self) -> None:
        if not self.runnable:
            return
        interval = 1.0 / self.cfg.rate_hz
        poll = 1.0 / self.cfg.poll_hz
        last_step = time.monotonic()
        next_step = last_step + interval
        while not self.stop_event.is_set():
            self._collect()
            now = time.monotonic()
            if now >= next_step:
                with self._lock:
                    if self._algorithm is not None:
                        raw_observations = sorted(
                            self._pending,
                            key=lambda o: o.timestamp_ns if o.timestamp_ns is not None else 0)
                        self._pending.clear()
                        dt = max(now - last_step, 1e-4)
                        now_ns = time.time_ns()
                        gimbal_motion = {}
                        if self.gimbal is not None:
                            try:
                                gimbal_motion = self.gimbal.motion_snapshot(now_ns=now_ns) or {}
                            except Exception:
                                gimbal_motion = {}
                        motion = self._motion_gate.update(gimbal_motion, now_ns)
                        observations, filter_report = self._observation_filter.apply(raw_observations, motion)
                        self._defense_status = {"gimbal_motion": motion, "filter": filter_report}
                        for key, value in filter_report.items():
                            if isinstance(value, int) and not isinstance(value, bool):
                                self._defense_totals[key] = self._defense_totals.get(key, 0) + value
                        try:
                            result = self._algorithm.update(observations, dt)
                            self._last_result = result
                            self._last_step_ns = time.time_ns()
                            self._revision += 1
                            self._steps += 1
                            self._observations += len(observations)
                            self._state = "running"
                            self._last_error = None
                            if result.details.get("engine") == "B_fallback":
                                self._fallback_steps += 1
                        except Exception as exc:  # keep service alive and visible
                            self._last_error = f"{type(exc).__name__}: {exc}"
                            self._state = "error"
                last_step = now
                next_step = now + interval
            wait = min(poll, max(0.0, next_step - time.monotonic()))
            if wait > 0:
                self.stop_event.wait(wait)

    def _covariance(self, pose, target, x, y, ox, oy):
        """Global-frame position covariance for one observation.

        With calibration enabled, radial sigma comes from the radar's
        sigma_range_m and tangential sigma grows with range
        (r * sigma_angle).  Without calibration this is the configured
        isotropic measurement_std_m, matching legacy behaviour.
        """
        cal = pose.get("calibration") if isinstance(pose, dict) else None
        if cal:
            sigma_r = float(cal["sigma_range_m"])
            sigma_phi = math.radians(float(cal["sigma_angle_deg"]))
            r = target.get("distance_m")
            if not _finite_number(r) or r <= 0:
                r = math.hypot(x - ox, y - oy)
            sigma_t = max(float(r) * sigma_phi, 1e-4)
        else:
            std = self.raw_cfg.get("measurement_std_m", 0.055)
            sigma_r = sigma_t = float(std) if _finite_number(std) and std > 0 else 0.055
        bearing = math.atan2(x - ox, y - oy)
        # Radial unit (sin, cos); tangential unit is its derivative wrt bearing.
        er = (math.sin(bearing), math.cos(bearing))
        et = (math.cos(bearing), -math.sin(bearing))
        var_r, var_t = sigma_r ** 2, sigma_t ** 2
        cov_xx = var_r * er[0] ** 2 + var_t * et[0] ** 2
        cov_yy = var_r * er[1] ** 2 + var_t * et[1] ** 2
        cov_xy = var_r * er[0] * er[1] + var_t * et[0] * et[1]
        return cov_xx, cov_xy, cov_yy

    def _collect(self) -> None:
        with self._lock:
            if not self.runnable:
                return
            now_ns = time.time_ns()
            for radar_id, radar in self.radars.items():
                try:
                    status = radar.status()
                    if status.get("state") != "connected":
                        continue
                    frame = getattr(radar, "latest", None)
                except Exception:
                    continue
                if not isinstance(frame, dict):
                    continue
                stamp = frame.get("timestamp_ns")
                if not _finite_number(stamp) or (now_ns - stamp) / 1e9 > self.cfg.max_frame_age_s:
                    continue
                ident = (frame.get("frame_id"), stamp)
                if self._last_seen.get(radar_id) == ident:
                    continue
                self._last_seen[radar_id] = ident
                self._frames_seen += 1
                pose = self.model.get("radars", {}).get(radar_id)
                if not isinstance(pose, dict):
                    continue
                try:
                    ox, oy = float(pose["x_m"]), float(pose["y_m"])
                except (KeyError, TypeError, ValueError):
                    continue
                for target in frame.get("targets") or []:
                    try:
                        x, y = target.get("global_x_m"), target.get("global_y_m")
                        if not (_finite_number(x) and _finite_number(y)):
                            continue
                        speed = target.get("speed_m_s")
                        if not _finite_number(speed):
                            speed = None
                        cov = self._covariance(pose, target, float(x), float(y), ox, oy)
                        local_range = target.get("distance_m")
                        if not _finite_number(local_range):
                            local_range = math.hypot(float(x) - ox, float(y) - oy)
                        local_angle = target.get("angle_deg")
                        if not _finite_number(local_angle):
                            yaw = pose.get("yaw_deg", 0.0)
                            yaw = float(yaw) if _finite_number(yaw) else 0.0
                            local_angle = math.degrees(math.atan2(float(x) - ox, float(y) - oy)) - yaw
                            local_angle = ((local_angle + 180.0) % 360.0) - 180.0
                        self._pending.append(Observation(
                            radar_id=radar_id, x_m=float(x), y_m=float(y),
                            origin_x_m=ox, origin_y_m=oy,
                            radial_speed_m_s=(float(speed) if speed is not None else None),
                            slot=target.get("slot"), timestamp_ns=stamp,
                            cov_xx=cov[0], cov_xy=cov[1], cov_yy=cov[2],
                            local_range_m=float(local_range), local_angle_deg=float(local_angle),
                        ))
                    except (TypeError, ValueError):
                        continue
