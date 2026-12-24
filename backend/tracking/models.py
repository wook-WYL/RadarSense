"""Framework-independent data types shared by tracking algorithms and adapters."""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field


@dataclass(frozen=True)
class Observation:
    """One target observation already projected into the global metre frame.

    ``radial_speed_m_s`` is the LD2450 scalar speed along the line of sight
    from ``(origin_x_m, origin_y_m)`` to ``(x_m, y_m)``; positive = moving away.
    Algorithms that do not use speed simply ignore this optional field.
    """
    radar_id: str
    x_m: float
    y_m: float
    origin_x_m: float
    origin_y_m: float
    radial_speed_m_s: float | None = None
    slot: int | None = None
    timestamp_ns: int | None = None
    # Raw local LD2450 fields, if available (fallbacks are derived from origin
    # and projected position).  Used by layer-1 near-field/sector-edge filters.
    local_range_m: float | None = None
    local_angle_deg: float | None = None
    # Set by the adapter after the four-layer defense pre-filter.  Edge/low
    # confidence observations may update an existing track but cannot start one;
    # allow_initiation is false during gimbal motion and post-motion cooldown.
    low_confidence: bool = False
    allow_initiation: bool = True

    def __post_init__(self):
        for name in ("x_m", "y_m", "origin_x_m", "origin_y_m"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"observation.{name} must be a finite number")
        if self.radial_speed_m_s is not None:
            value = self.radial_speed_m_s
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError("observation.radial_speed_m_s must be numeric or None")
        for name in ("local_range_m", "local_angle_deg"):
            value = getattr(self, name)
            if value is not None:
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise ValueError(f"observation.{name} must be finite numeric or None")
        if not isinstance(self.low_confidence, bool) or not isinstance(self.allow_initiation, bool):
            raise ValueError("observation.low_confidence/allow_initiation must be bool")


@dataclass
class TrackResult:
    """Algorithm-neutral snapshot. Optional fields are None when unavailable."""
    algorithm: str
    status: str                       # tracking / coasting / lost
    initialized: bool
    updated: bool
    reinitialized: bool = False
    x_m: float | None = None
    y_m: float | None = None
    vx_m_s: float | None = None
    vy_m_s: float | None = None
    speed_m_s: float | None = None
    position_std_m: float | None = None
    velocity_std_m_s: float | None = None
    missed_frames: int = 0
    used_measurements: int = 0
    used_radars: tuple[str, ...] = ()
    predicted_x_m: float | None = None
    predicted_y_m: float | None = None
    details: dict = field(default_factory=dict)
    track_id: int | None = None
    tracks: list["TrackResult"] = field(default_factory=list)

    def to_dict(self) -> dict:
        return asdict(self)
