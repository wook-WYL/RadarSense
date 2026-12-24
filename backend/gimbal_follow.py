"""Bridge: TrackResult -> global bearing -> GimbalService target lease.

This is deliberately a separate adapter.  Tracking algorithms do not know about
the gimbal and GimbalService does not depend on tracking.  The bridge only reads
the generic TrackResult protocol (predicted_x_m/y_m, status) and calls the
public GimbalService.set_target_bearing/clear_target methods.

Manual /api/gimbal/aim or /api/gimbal/stop pauses auto-follow so a subsequent
bridge tick cannot override the operator.  POST /api/gimbal/follow re-enables it.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import asdict, dataclass
from typing import Mapping

from .gimbal import GimbalError


class GimbalFollowError(ValueError):
    pass


def _number(value, low, high, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise GimbalFollowError(f"{name} must be a finite number")
    value = float(value)
    if not low <= value <= high:
        raise GimbalFollowError(f"{name} must be in {low}..{high}")
    return value


@dataclass(frozen=True)
class GimbalFollowConfig:
    enabled: bool = False
    center_x_m: float = 0.0
    # Mechanical optimization moved the pan axis behind the radar line to
    # (0,-0.12)m; override after actual measurement (same value as
    # tracking.gimbal_exclusion.center_y_m).
    center_y_m: float = -0.12
    rate_hz: float = 20.0
    hold_ms: int = 300
    max_track_age_s: float = 0.5
    smoothing_alpha: float = 0.35
    deadband_deg: float = 0.5
    reset_jump_deg: float = 30.0

    @classmethod
    def from_mapping(cls, raw: Mapping | None) -> "GimbalFollowConfig":
        raw = raw or {}
        if not isinstance(raw, Mapping):
            raise GimbalFollowError("tracking.gimbal_follow must be a mapping")
        d = cls()
        if "enabled" in raw and not isinstance(raw["enabled"], bool):
            raise GimbalFollowError("tracking.gimbal_follow.enabled must be true/false")
        hold = raw.get("hold_ms", d.hold_ms)
        if isinstance(hold, bool) or not isinstance(hold, int) or not 50 <= hold <= 5000:
            raise GimbalFollowError("tracking.gimbal_follow.hold_ms must be an integer 50..5000")
        return cls(
            enabled=raw.get("enabled", d.enabled),
            center_x_m=_number(raw.get("center_x_m", d.center_x_m), -100.0, 100.0,
                              "tracking.gimbal_follow.center_x_m"),
            center_y_m=_number(raw.get("center_y_m", d.center_y_m), -100.0, 100.0,
                              "tracking.gimbal_follow.center_y_m"),
            rate_hz=_number(raw.get("rate_hz", d.rate_hz), 1.0, 100.0,
                            "tracking.gimbal_follow.rate_hz"),
            hold_ms=hold,
            max_track_age_s=_number(raw.get("max_track_age_s", d.max_track_age_s), 0.05, 5.0,
                                    "tracking.gimbal_follow.max_track_age_s"),
            smoothing_alpha=_number(raw.get("smoothing_alpha", d.smoothing_alpha), 0.05, 1.0,
                                    "tracking.gimbal_follow.smoothing_alpha"),
            deadband_deg=_number(raw.get("deadband_deg", d.deadband_deg), 0.0, 30.0,
                                 "tracking.gimbal_follow.deadband_deg"),
            reset_jump_deg=_number(raw.get("reset_jump_deg", d.reset_jump_deg), 0.1, 180.0,
                                   "tracking.gimbal_follow.reset_jump_deg"),
        )

    def to_dict(self) -> dict:
        return asdict(self)


class GimbalFollowBridge(threading.Thread):
    def __init__(self, raw_cfg: Mapping | None, tracking, gimbal):
        super().__init__(name="gimbal-follow", daemon=True)
        self.cfg = GimbalFollowConfig.from_mapping(raw_cfg)
        self.tracking = tracking
        self.gimbal = gimbal
        self.stop_event = threading.Event()
        self._lock = threading.RLock()
        self.runnable = bool(
            tracking is not None and getattr(tracking, "runnable", False)
            and gimbal is not None and getattr(gimbal.cfg, "enabled", False)
        )
        self._enabled = bool(self.cfg.enabled and self.runnable)
        self._state = "starting" if self._enabled else ("paused" if self.runnable else "unavailable")
        self._reason = None if self._enabled else (
            "disabled by config" if self.runnable else "tracking or gimbal is unavailable")
        self._last_bearing = None
        self._last_raw_bearing = None
        self._smoothed_bearing = None
        self._last_x_m = None
        self._last_y_m = None
        self._last_action_ns = None
        self._commands = 0
        self._had_target = False

    def _set(self, state: str, reason: str | None) -> None:
        with self._lock:
            self._state = state
            self._reason = reason

    def status(self) -> dict:
        with self._lock:
            now = time.time_ns()
            return {
                "state": self._state, "enabled": self._enabled,
                "configured_enabled": self.cfg.enabled, "runnable": self.runnable,
                "reason": self._reason,
                "last_bearing_deg": self._last_bearing,
                "last_raw_bearing_deg": self._last_raw_bearing,
                "smoothing_alpha": self.cfg.smoothing_alpha,
                "deadband_deg": self.cfg.deadband_deg,
                "reset_jump_deg": self.cfg.reset_jump_deg,
                "last_input_x_m": self._last_x_m, "last_input_y_m": self._last_y_m,
                "last_action_age_s": ((now - self._last_action_ns) / 1e9
                                      if self._last_action_ns is not None else None),
                "commands": self._commands,
                "hold_ms": self.cfg.hold_ms, "rate_hz": self.cfg.rate_hz,
                "center_x_m": self.cfg.center_x_m, "center_y_m": self.cfg.center_y_m,
                "max_track_age_s": self.cfg.max_track_age_s,
                "parameters": self.cfg.to_dict(),
            }

    def pause(self, reason: str = "paused by operator") -> dict:
        """Stop auto-follow without issuing STOP (caller may set manual target)."""
        with self._lock:
            self._enabled = False
            self._state = "paused"
            self._reason = reason
            self._had_target = False
            self._smoothed_bearing = None
            self._last_raw_bearing = None
        if self.gimbal is not None:
            self.gimbal.clear_target()
        return self.status()

    def set_enabled(self, enabled: bool) -> dict:
        if not isinstance(enabled, bool):
            raise GimbalFollowError("enabled must be true or false")
        if enabled and not self.runnable:
            raise GimbalFollowError("auto-follow is unavailable: tracking or gimbal is disabled")
        with self._lock:
            self._enabled = enabled
        if enabled:
            self._set("waiting", "enabled; waiting for a valid track")
        else:
            self.pause("disabled by operator")
            if self.gimbal is not None:
                self.gimbal.request_stop()
        return self.status()

    def _clear_if_needed(self) -> None:
        with self._lock:
            had = self._had_target
            self._had_target = False
            self._smoothed_bearing = None
            self._last_raw_bearing = None
        if had:
            self.gimbal.clear_target()

    @staticmethod
    def _wrap(angle: float) -> float:
        return ((angle + 180.0) % 360.0) - 180.0

    def _smooth(self, raw: float) -> float:
        """Low-pass the bearing for camera stability with a small deadband.

        A large jump (reinitialized/reacquired target) resets the filter so the
        camera does not sweep slowly through unrelated angles.
        """
        cfg = self.cfg
        if self._smoothed_bearing is None:
            out = self._wrap(raw)
        else:
            delta = self._wrap(raw - self._smoothed_bearing)
            if abs(delta) >= cfg.reset_jump_deg:
                out = self._wrap(raw)
            elif abs(delta) <= cfg.deadband_deg:
                out = self._smoothed_bearing
            else:
                out = self._wrap(self._smoothed_bearing + cfg.smoothing_alpha * delta)
        self._smoothed_bearing = out
        self._last_raw_bearing = self._wrap(raw)
        return out

    def run(self) -> None:
        if not self.runnable:
            return
        period = 1.0 / self.cfg.rate_hz
        while not self.stop_event.is_set():
            with self._lock:
                enabled = self._enabled
            if enabled:
                try:
                    self._tick()
                except Exception as exc:  # keep the bridge alive/visible
                    self._clear_if_needed()
                    self._set("error", f"{type(exc).__name__}: {exc}")
            self.stop_event.wait(period)

    def _tick(self) -> None:
        gimbal_state = self.gimbal.status()
        if gimbal_state.get("port") is None:
            self._clear_if_needed()
            self._set("gimbal_unavailable",
                      f"gimbal {gimbal_state.get('state')}: {gimbal_state.get('error')}")
            return
        snapshot = self.tracking.live_snapshot()
        latest = snapshot.get("latest")
        age = snapshot.get("last_update_age_s")
        if snapshot.get("state") != "running" or latest is None:
            self._clear_if_needed()
            self._set("no_track", f"tracking state={snapshot.get('state')}")
            return
        if (not latest.get("initialized")
                or latest.get("status") not in ("tracking", "coasting")):
            self._clear_if_needed()
            self._set("tracking_lost", "no initialized tracking target")
            return
        if age is None or not math.isfinite(age) or age > self.cfg.max_track_age_s:
            self._clear_if_needed()
            self._set("stale_track", f"tracking snapshot age {age!r} > {self.cfg.max_track_age_s}s")
            return
        px = latest.get("predicted_x_m")
        py = latest.get("predicted_y_m")
        if not (isinstance(px, (int, float)) and math.isfinite(px)
                and isinstance(py, (int, float)) and math.isfinite(py)):
            px, py = latest.get("x_m"), latest.get("y_m")
        if not (isinstance(px, (int, float)) and math.isfinite(px)
                and isinstance(py, (int, float)) and math.isfinite(py)):
            self._clear_if_needed()
            self._set("no_track", "track has no finite predicted/estimated position")
            return
        dx = float(px) - self.cfg.center_x_m
        dy = float(py) - self.cfg.center_y_m
        if abs(dx) < 1e-12 and abs(dy) < 1e-12:
            bearing = 0.0
        else:
            bearing = math.degrees(math.atan2(dx, dy))
        bearing = self._smooth(bearing)
        try:
            self.gimbal.set_target_bearing(bearing, self.cfg.hold_ms)
        except GimbalError as exc:
            self._clear_if_needed()
            self._set("error", str(exc))
            return
        with self._lock:
            self._last_bearing = bearing
            self._last_x_m = float(px)
            self._last_y_m = float(py)
            self._last_action_ns = time.time_ns()
            self._commands += 1
            self._had_target = True
            self._state = "active"
            engine = (latest.get("details") or {}).get("engine", latest.get("algorithm"))
            self._reason = f"following tracking ({engine}) predicted global point"
