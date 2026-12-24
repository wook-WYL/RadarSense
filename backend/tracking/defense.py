"""Four-layer anti-interference defense for the LD2450/gimbal platform.

The camera rotates on the gimbal, and the nearby moving radar echoes are real
observations from the sensor's point of view.  The defense is therefore split
by responsibility:

1. ``ObservationFilter`` -- near-field / gimbal-exclusion / sector-edge
   pre-filter before any association or fusion (tracking.near_gate_m,
   tracking.global_*, tracking.gimbal_exclusion, tracking.edge_angle_deg).
2. ``GimbalMotionGate`` -- blanking/cooldown around real gimbal commands.  It
   consumes raw ``GimbalService.motion_snapshot()`` (ACK-derived angle speed and
   command timestamp) and decides whether track initiation is allowed.
3. Association gates live in ``MultiTargetTracker`` next to the existing
   prediction/covariance code (hard innovation, chi-square, radial-speed
   consistency, max coast); this module only supplies their validated config.
4. Initiation confirmation (5 frames, 3 with same-frame A+B corroboration,
   0.35 m inter-frame step) also lives with the candidate tracker so it can use
   the same assignment / prediction conventions.

See docs/tracking.md section 9 "云台近距离干扰抑制" and
docs/DEPLOYMENT_AND_CALIBRATION.md section 9 for the physical model, config
trade-offs and the manual acceptance procedure.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field, replace
from typing import Mapping, Sequence

from .base import TrackerAlgorithmError
from .models import Observation


def _finite(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _number(raw, key, default, low, high, label):
    value = raw.get(key, default)
    if not _finite(value) or not low <= float(value) <= high:
        raise TrackerAlgorithmError(f"{label}.{key} must be in {low}..{high}")
    return float(value)


def _integer(raw, key, default, low, high, label):
    value = raw.get(key, default)
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise TrackerAlgorithmError(f"{label}.{key} must be an integer in {low}..{high}")
    return value


@dataclass(frozen=True)
class NearFieldConfig:
    near_gate_m: float = 0.45
    global_near_radius_m: float = 0.50
    global_min_y_m: float = 0.30
    edge_angle_deg: float = 55.0

    @classmethod
    def from_mapping(cls, raw: Mapping | None) -> "NearFieldConfig":
        raw = raw or {}
        d = cls()
        return cls(
            near_gate_m=_number(raw, "near_gate_m", d.near_gate_m, 0.0, 10.0, "tracking"),
            global_near_radius_m=_number(raw, "global_near_radius_m", d.global_near_radius_m, 0.0, 20.0, "tracking"),
            global_min_y_m=_number(raw, "global_min_y_m", d.global_min_y_m, -20.0, 20.0, "tracking"),
            edge_angle_deg=_number(raw, "edge_angle_deg", d.edge_angle_deg, 0.0, 180.0, "tracking"),
        )


@dataclass(frozen=True)
class GimbalExclusionConfig:
    center_x_m: float = 0.0
    center_y_m: float = -0.12
    radius_m: float = 0.20
    radius_moving_m: float = 0.28

    @classmethod
    def from_mapping(cls, raw: Mapping | None) -> "GimbalExclusionConfig":
        raw = raw or {}
        if not isinstance(raw, Mapping):
            raise TrackerAlgorithmError("tracking.gimbal_exclusion must be a mapping")
        d = cls()
        return cls(
            center_x_m=_number(raw, "center_x_m", d.center_x_m, -100.0, 100.0, "tracking.gimbal_exclusion"),
            center_y_m=_number(raw, "center_y_m", d.center_y_m, -100.0, 100.0, "tracking.gimbal_exclusion"),
            radius_m=_number(raw, "radius_m", d.radius_m, 0.0, 20.0, "tracking.gimbal_exclusion"),
            radius_moving_m=_number(raw, "radius_moving_m", d.radius_moving_m, 0.0, 20.0, "tracking.gimbal_exclusion"),
        )

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass(frozen=True)
class GimbalMotionConfig:
    omega_threshold_deg_s: float = 2.0
    blanking_after_cmd_ms: float = 300.0
    init_resume_delay_ms: float = 200.0

    @classmethod
    def from_mapping(cls, raw: Mapping | None) -> "GimbalMotionConfig":
        raw = raw or {}
        if not isinstance(raw, Mapping):
            raise TrackerAlgorithmError("tracking.gimbal_motion must be a mapping")
        d = cls()
        return cls(
            omega_threshold_deg_s=_number(raw, "omega_threshold_deg_s", d.omega_threshold_deg_s, 0.0, 3600.0, "tracking.gimbal_motion"),
            blanking_after_cmd_ms=_number(raw, "blanking_after_cmd_ms", d.blanking_after_cmd_ms, 0.0, 10000.0, "tracking.gimbal_motion"),
            init_resume_delay_ms=_number(raw, "init_resume_delay_ms", d.init_resume_delay_ms, 0.0, 10000.0, "tracking.gimbal_motion"),
        )

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass(frozen=True)
class AssociationConfig:
    max_innovation_m: float = 0.35
    v_max_m_s: float = 3.0
    mahalanobis_gate: float = 9.21
    radial_speed_diff_max_m_s: float = 1.5
    max_coast_frames: int = 5

    @classmethod
    def from_mapping(cls, raw: Mapping | None) -> "AssociationConfig":
        raw = raw or {}
        if not isinstance(raw, Mapping):
            raise TrackerAlgorithmError("tracking.association must be a mapping")
        d = cls()
        return cls(
            max_innovation_m=_number(raw, "max_innovation_m", d.max_innovation_m, 0.001, 100.0, "tracking.association"),
            v_max_m_s=_number(raw, "v_max_m_s", d.v_max_m_s, 0.01, 1000.0, "tracking.association"),
            mahalanobis_gate=_number(raw, "mahalanobis_gate", d.mahalanobis_gate, 0.01, 1000.0, "tracking.association"),
            radial_speed_diff_max_m_s=_number(raw, "radial_speed_diff_max_m_s", d.radial_speed_diff_max_m_s, 0.01, 100.0, "tracking.association"),
            max_coast_frames=_integer(raw, "max_coast_frames", d.max_coast_frames, 0, 10000, "tracking.association"),
        )

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass(frozen=True)
class InitiationConfig:
    confirm_frames: int = 5
    confirm_frames_dual: int = 3
    max_step_m: float = 0.35
    max_tentative: int = 6

    @classmethod
    def from_mapping(cls, raw: Mapping | None) -> "InitiationConfig":
        raw = raw or {}
        if not isinstance(raw, Mapping):
            raise TrackerAlgorithmError("tracking.initiation must be a mapping")
        d = cls()
        confirm = _integer(raw, "confirm_frames", d.confirm_frames, 1, 1000, "tracking.initiation")
        dual = _integer(raw, "confirm_frames_dual", d.confirm_frames_dual, 1, confirm, "tracking.initiation")
        return cls(
            confirm_frames=confirm, confirm_frames_dual=dual,
            max_step_m=_number(raw, "max_step_m", d.max_step_m, 0.001, 10.0, "tracking.initiation"),
            max_tentative=_integer(raw, "max_tentative", d.max_tentative, 1, 100, "tracking.initiation"),
        )

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass(frozen=True)
class TrackingDefenseConfig:
    near_field: NearFieldConfig = field(default_factory=NearFieldConfig)
    gimbal_exclusion: GimbalExclusionConfig = field(default_factory=GimbalExclusionConfig)
    gimbal_motion: GimbalMotionConfig = field(default_factory=GimbalMotionConfig)
    association: AssociationConfig = field(default_factory=AssociationConfig)
    initiation: InitiationConfig = field(default_factory=InitiationConfig)

    @classmethod
    def from_mapping(cls, raw: Mapping | None) -> "TrackingDefenseConfig":
        raw = raw or {}
        if not isinstance(raw, Mapping):
            raise TrackerAlgorithmError("tracking configuration must be a mapping")
        return cls(
            near_field=NearFieldConfig.from_mapping(raw),
            gimbal_exclusion=GimbalExclusionConfig.from_mapping(raw.get("gimbal_exclusion")),
            gimbal_motion=GimbalMotionConfig.from_mapping(raw.get("gimbal_motion")),
            association=AssociationConfig.from_mapping(raw.get("association")),
            initiation=InitiationConfig.from_mapping(raw.get("initiation")),
        )

    def to_dict(self) -> dict:
        return {
            "near_field": asdict(self.near_field),
            "gimbal_exclusion": asdict(self.gimbal_exclusion),
            "gimbal_motion": asdict(self.gimbal_motion),
            "association": asdict(self.association),
            "initiation": asdict(self.initiation),
        }


class GimbalMotionGate:
    """Turn raw gimbal ACK/command feedback into movement/initiation flags.

    Layer 2 in docs/tracking.md section 9: a real angular speed > threshold or
    a movement command younger than blanking_after_cmd_ms is a motion period.
    After the motion indicators clear, track initiation remains blocked for
    init_resume_delay_ms.  Existing tracks are still updated during all phases.
    """

    def __init__(self, config: GimbalMotionConfig | None = None):
        self.cfg = config or GimbalMotionConfig()
        self._last_motion_ns: int | None = None
        self.last_state: dict = {}

    def reset(self) -> None:
        self._last_motion_ns = None
        self.last_state = {}

    def update(self, raw: Mapping | None, now_ns: int) -> dict:
        raw = raw or {}
        omega_raw = raw.get("omega_deg_s")
        omega = abs(float(omega_raw)) if _finite(omega_raw) else 0.0
        age = raw.get("last_motion_command_age_ms")
        if not _finite(age):
            age = None
        moving_by_speed = omega > self.cfg.omega_threshold_deg_s
        moving_by_cmd = age is not None and 0.0 <= float(age) <= self.cfg.blanking_after_cmd_ms
        moving = bool(moving_by_speed or moving_by_cmd)
        if moving:
            self._last_motion_ns = int(now_ns)
        cooldown_age_ms = ((now_ns - self._last_motion_ns) / 1e6
                           if self._last_motion_ns is not None else None)
        init_allowed = (not moving and
                        (cooldown_age_ms is None or cooldown_age_ms >= self.cfg.init_resume_delay_ms))
        if moving:
            reason = "omega" if moving_by_speed else "recent_command"
        elif not init_allowed:
            reason = "resume_delay"
        else:
            reason = "clear"
        self.last_state = {
            "moving": moving, "init_allowed": init_allowed, "reason": reason,
            "omega_deg_s": omega, "omega_threshold_deg_s": self.cfg.omega_threshold_deg_s,
            "last_motion_command_age_ms": (float(age) if age is not None else None),
            "blanking_after_cmd_ms": self.cfg.blanking_after_cmd_ms,
            "cooldown_age_ms": cooldown_age_ms,
            "init_resume_delay_ms": self.cfg.init_resume_delay_ms,
            "last_motion_ns": self._last_motion_ns,
        }
        return dict(self.last_state)


class ObservationFilter:
    """Layer 1 pre-filter; never updates tracks or covariance itself."""

    def __init__(self, near_field: NearFieldConfig | None = None,
                 exclusion: GimbalExclusionConfig | None = None):
        self.cfg = near_field or NearFieldConfig()
        self.exclusion = exclusion or GimbalExclusionConfig()

    def _range_m(self, o: Observation) -> float:
        if _finite(o.local_range_m):
            return float(o.local_range_m)
        return math.hypot(o.x_m - o.origin_x_m, o.y_m - o.origin_y_m)

    def apply(self, observations: Sequence[Observation], motion: Mapping | None) -> tuple[list[Observation], dict]:
        motion = motion or {}
        moving = bool(motion.get("moving"))
        init_allowed = bool(motion.get("init_allowed", True))
        radius = self.exclusion.radius_moving_m if moving else self.exclusion.radius_m
        counts = {"input": 0, "kept": 0, "dropped_near_gate": 0,
                  "dropped_global_near": 0, "dropped_global_min_y": 0,
                  "dropped_gimbal_exclusion": 0, "low_confidence_edge": 0,
                  "init_blocked_observations": 0}
        kept: list[Observation] = []
        for o in observations:
            counts["input"] += 1
            if self._range_m(o) < self.cfg.near_gate_m:
                counts["dropped_near_gate"] += 1
                continue
            # Gimbal-circle is checked before global near so diagnostics can
            # distinguish camera/gimbal clutter inside the nominal near-field.
            if math.hypot(o.x_m - self.exclusion.center_x_m,
                          o.y_m - self.exclusion.center_y_m) < radius:
                counts["dropped_gimbal_exclusion"] += 1
                continue
            if math.hypot(o.x_m, o.y_m) < self.cfg.global_near_radius_m:
                counts["dropped_global_near"] += 1
                continue
            if o.y_m < self.cfg.global_min_y_m:
                counts["dropped_global_min_y"] += 1
                continue
            edge = (abs(float(o.local_angle_deg)) > self.cfg.edge_angle_deg
                    if _finite(o.local_angle_deg) else False)
            if edge:
                counts["low_confidence_edge"] += 1
            if not init_allowed:
                counts["init_blocked_observations"] += 1
            # A sector-edge observation can still maintain an existing track,
            # but is never counted as an initiation hit.  The same applies while
            # the gimbal is moving or inside the post-motion cooldown.
            kept.append(replace(o,
                                low_confidence=bool(getattr(o, "low_confidence", False) or edge),
                                allow_initiation=bool(getattr(o, "allow_initiation", True)
                                                      and init_allowed and not edge)))
            counts["kept"] += 1
        counts["dropped"] = counts["input"] - counts["kept"]
        counts["exclusion_radius_m"] = radius
        counts["exclusion_center"] = [self.exclusion.center_x_m, self.exclusion.center_y_m]
        return kept, counts
