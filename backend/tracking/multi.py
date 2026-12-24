"""Multi-target tracker and the selectable single-target adapter for built-in B/D.

``MultiTargetTracker`` owns several independent CV tracks and performs a small
greedy one-observation-per-track-per-radar assignment.  It supports:

* automatic primary selection by recent motion amplitude (the default when no
  target is manually selected): largest estimated-position span in the recent
  window, with instantaneous |v| as the early/tie-breaker;
* ``select_target(x,y)`` manual lock to the nearest track, with a short grace
  period before falling back to the nearest actively tracked neighbour;
* the explicit experimental ``target_mode: multi`` output (all tracks) via
  ``TrackResult.tracks``.

``SingleTargetTracker`` wraps this engine so the default single mode can still
look at every candidate internally, but returns only the selected/current
track.  It hides ``tracks`` (empty) so the normal UI draws exactly one purple
diamond.  This is lightweight GNN/nearest-neighbour logic, not JPDA/MHT.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Callable, Mapping, Sequence

import numpy as np

from .base import TrackerAlgorithm, TrackerAlgorithmError
from .kalman import CVKalmanConfig
from .models import Observation, TrackResult


@dataclass
class _Slot:
    track_id: int
    core: TrackerAlgorithm
    last_result: TrackResult | None = None
    last_support: int = 0
    hits: int = 0
    history: list[tuple[float, float, float]] = field(default_factory=list)
    age_s: float = 0.0


class MultiTargetTracker:
    def __init__(self, config: Mapping | None, factory: Callable[[], TrackerAlgorithm],
                 algorithm_name: str):
        raw = config or {}

        def number(mapping, key, default, low, high):
            value = mapping.get(key, default)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= float(value) <= high:
                raise TrackerAlgorithmError(f"tracking.selection.{key} must be in {low}..{high}")
            return float(value)

        max_tracks = raw.get("max_tracks", 3)
        if isinstance(max_tracks, bool) or not isinstance(max_tracks, int) or not 1 <= max_tracks <= 8:
            raise TrackerAlgorithmError("tracking.max_tracks must be an integer in 1..8")
        sel = raw.get("selection", {})
        if sel is None:
            sel = {}
        if not isinstance(sel, Mapping):
            raise TrackerAlgorithmError("tracking.selection must be a mapping")
        grace = sel.get("grace_frames", 2)
        if isinstance(grace, bool) or not isinstance(grace, int) or not 0 <= grace <= 100:
            raise TrackerAlgorithmError("tracking.selection.grace_frames must be an integer in 0..100")
        self.cfg = CVKalmanConfig.from_mapping(raw)
        self._factory = factory
        self._algorithm_name = algorithm_name
        self.algorithm_id = f"{algorithm_name}-MULTI"
        self.max_tracks = max_tracks
        self.selection_grace_frames = grace
        self.motion_window_s = number(sel, "motion_window_s", 1.5, 0.1, 30.0)
        self.motion_switch_margin_m = number(sel, "switch_margin_m", 0.05, 0.0, 10.0)
        self._tracks: list[_Slot] = []
        self._next_id = 1
        self._primary_id: int | None = None
        self._manual_anchor: tuple[float, float] | None = None
        self._selection_dirty = True
        self.reset()

    def reset(self) -> None:
        self._tracks = []
        self._next_id = 1
        self._primary_id = None
        self._selection_dirty = True

    # -------------------------- manual selection --------------------------
    def select_target(self, x_m: float, y_m: float) -> None:
        if (isinstance(x_m, bool) or isinstance(y_m, bool)
                or not isinstance(x_m, (int, float)) or not isinstance(y_m, (int, float))
                or not math.isfinite(x_m) or not math.isfinite(y_m)
                or not -10000.0 <= float(x_m) <= 10000.0 or not -10000.0 <= float(y_m) <= 10000.0):
            raise TrackerAlgorithmError("selection x_m/y_m must be finite metres in -10000..10000")
        self._manual_anchor = (float(x_m), float(y_m))
        self._selection_dirty = True
        self._primary_id = None
        self._primary()  # reflect the chosen existing track immediately in status

    def clear_selection(self) -> None:
        self._manual_anchor = None
        self._selection_dirty = True
        self._primary_id = None
        self._primary()  # choose the current max-motion primary immediately

    def selection_status(self) -> dict:
        slot = next((t for t in self._tracks if t.track_id == self._primary_id), None)
        anchor = self._manual_anchor
        return {
            "mode": "manual" if anchor is not None else "auto",
            "anchor_x_m": anchor[0] if anchor is not None else None,
            "anchor_y_m": anchor[1] if anchor is not None else None,
            "selected_track_id": self._primary_id,
            "selected_motion_amplitude_m": self._motion_amplitude(slot) if slot is not None else None,
            "motion_window_s": self.motion_window_s,
            "switch_margin_m": self.motion_switch_margin_m,
            "grace_frames": self.selection_grace_frames,
        }

    # ------------------------- auto motion score --------------------------
    def _motion_amplitude(self, slot: _Slot | None) -> float:
        """Max pairwise distance (m) of this track's estimated positions in window."""
        if slot is None or len(slot.history) < 2:
            return 0.0
        points = slot.history
        best = 0.0
        for i in range(len(points)):
            for j in range(i + 1, len(points)):
                dist = math.hypot(points[i][1] - points[j][1], points[i][2] - points[j][2])
                if dist > best:
                    best = dist
        return best

    @staticmethod
    def _speed(slot: _Slot) -> float:
        try:
            return float(math.hypot(float(slot.core.x[2]), float(slot.core.x[3])))
        except (AttributeError, TypeError, ValueError):
            return 0.0

    def _auto_priority(self, track: _Slot) -> tuple:
        fx, fy = self.cfg.init_focus_m
        x, y = self._position(track.core)
        return (self._motion_amplitude(track), self._speed(track), track.last_support,
                -math.hypot(x - fx, y - fy), -track.track_id)

    # ---------------------------- primary role -----------------------------
    def _primary(self) -> _Slot | None:
        previous = None
        if self._primary_id is not None:
            previous = next((t for t in self._tracks if t.track_id == self._primary_id), None)
        if not self._tracks:
            self._primary_id = None
            return None
        tracking = [t for t in self._tracks
                    if t.last_result is not None and t.last_result.status == "tracking"]

        if self._manual_anchor is not None:
            # A manual click wins over the automatic motion policy.  Keep the
            # selected track while it is active, allow a short occlusion grace,
            # then choose the nearest still-measured neighbour to the last anchor.
            if self._selection_dirty or previous is None:
                pool = tracking or self._tracks
                best = min(pool, key=lambda t: (
                    math.hypot(self._position(t.core)[0] - self._manual_anchor[0],
                               self._position(t.core)[1] - self._manual_anchor[1]),
                    -t.last_support, t.track_id,
                ))
                self._selection_dirty = False
            else:
                was_tracking = previous.last_result is not None and previous.last_result.status == "tracking"
                missed = (previous.last_result.missed_frames if previous.last_result is not None else 0) or 0
                if was_tracking:
                    best = previous
                elif tracking and missed > self.selection_grace_frames:
                    best = min(tracking, key=lambda t: (
                        math.hypot(self._position(t.core)[0] - self._manual_anchor[0],
                                   self._position(t.core)[1] - self._manual_anchor[1]),
                        -t.last_support, t.track_id,
                    ))
                else:
                    best = previous
            self._primary_id = best.track_id
            # The anchor follows the actually selected track.  If the original
            # disappears and a nearby target is picked, the anchor moves with it.
            self._manual_anchor = self._position(best.core)
            return best

        # Automatic mode: prefer actively measured tracks; a coasting previous
        # primary loses to a live track.  Rank by recent position span first,
        # then instantaneous speed (helps on the first few frames when the span
        # is still zero).  Hysteresis avoids flipping on tiny amplitude noise.
        pool = tracking or ([previous] if previous is not None else self._tracks)
        if not pool:
            self._primary_id = None
            return None
        best = max(pool, key=self._auto_priority)
        if previous is not None and any(t is previous for t in pool) and best is not previous:
            prev_amp = self._motion_amplitude(previous)
            best_amp = self._motion_amplitude(best)
            prev_speed = self._speed(previous)
            best_speed = self._speed(best)
            switch = best_amp >= prev_amp + self.motion_switch_margin_m
            if (not switch and max(best_amp, prev_amp) < self.motion_switch_margin_m
                    and best_speed > prev_speed + 0.1):
                switch = True  # obvious immediate motion on otherwise-zero span
            if not switch:
                best = previous
        self._primary_id = best.track_id
        return best

    @staticmethod
    def _position(core) -> tuple[float, float]:
        return float(core.x[0]), float(core.x[1])

    def predict(self, lead_s: float) -> tuple[float, float] | None:
        primary = self._primary()
        return primary.core.predict(lead_s) if primary is not None else None

    # ------------------------- observation grouping ------------------------
    def _pair_compatible(self, seed: Observation, other: Observation) -> bool:
        """Same gate as kalman._pair_compatible (radius clamp + Mahalanobis)."""
        dist = math.hypot(other.x_m - seed.x_m, other.y_m - seed.y_m)
        if dist <= self.cfg.fusion_radius_m:
            return True
        if dist > 2.0 * self.cfg.fusion_radius_m:
            return False
        def cov(o):
            if getattr(o, "has_covariance", False):
                return np.array([[o.cov_xx, o.cov_xy], [o.cov_xy, o.cov_yy]], dtype=float)
            return np.eye(2) * (self.cfg.measurement_std_m ** 2)
        delta = np.array([seed.x_m - other.x_m, seed.y_m - other.y_m])
        try:
            d2 = float(delta @ np.linalg.inv(cov(seed) + cov(other)) @ delta)
        except np.linalg.LinAlgError:
            return False
        return d2 <= 9.21

    def _pairs(self, obs: list[Observation]) -> list[list[Observation]]:
        """Tiny cross-radar pairing: seed + nearest compatible other-radar obs."""
        pairs: list[list[Observation]] = []
        used: set[int] = set()
        for i, seed in enumerate(obs):
            if i in used:
                continue
            cluster = [seed]
            used.add(i)
            best_j = None
            best_dist = None
            for j, o in enumerate(obs):
                if j in used or o.radar_id == seed.radar_id:
                    continue
                dist = math.hypot(o.x_m - seed.x_m, o.y_m - seed.y_m)
                if self._pair_compatible(seed, o) and (best_dist is None or dist < best_dist):
                    best_dist, best_j = dist, j
            if best_j is not None:
                used.add(best_j)
                cluster.append(obs[best_j])
            pairs.append(cluster)
        return pairs

    def _explains(self, track: _Slot, cluster: list[Observation],
                  cx: float, cy: float) -> bool:
        tx, ty = self._position(track.core)
        dist = math.hypot(cx - tx, cy - ty)
        if dist <= self.cfg.fusion_radius_m:
            return True
        if dist > 2.0 * self.cfg.fusion_radius_m:
            return False
        try:
            cov = np.array(track.core.P[:2, :2], dtype=float)
            for o in cluster:
                if getattr(o, "has_covariance", False):
                    cov = cov + np.array([[o.cov_xx, o.cov_xy],
                                          [o.cov_xy, o.cov_yy]], dtype=float) / len(cluster)
                else:
                    cov = cov + np.eye(2) * (self.cfg.measurement_std_m ** 2) / len(cluster)
            delta = np.array([cx - tx, cy - ty])
            return float(delta @ np.linalg.inv(cov) @ delta) <= 9.21
        except (AttributeError, TypeError, ValueError, np.linalg.LinAlgError):
            return False

    def update(self, observations: Sequence[Observation], dt_s: float) -> TrackResult:
        if isinstance(dt_s, bool) or not isinstance(dt_s, (int, float)) or not math.isfinite(dt_s) or dt_s <= 0:
            raise TrackerAlgorithmError("dt_s must be positive and finite")
        obs = list(observations or [])
        # Predict every active track once so association uses the correct
        # state-dependent position covariance (and D's velocity covariance).
        predicted = {}
        for track in self._tracks:
            core = track.core
            predicted[track.track_id] = core._predict_state(dt_s)
        # Per radar, greedily assign at most one observation to each track.
        by_radar: dict[str, list[int]] = {}
        for index, ob in enumerate(obs):
            by_radar.setdefault(ob.radar_id, []).append(index)
        assigned: dict[int, list[Observation]] = {t.track_id: [] for t in self._tracks}
        unmatched_indices: set[int] = set(range(len(obs)))
        for radar, indices in by_radar.items():
            edges = []
            for track in self._tracks:
                core = track.core
                x_pred, P_pred = predicted[track.track_id]
                base = core._H @ P_pred @ core._H.T
                for index in indices:
                    ob = obs[index]
                    r_obs = core._R_obs(ob) if hasattr(core, "_R_obs") else core._R()
                    try:
                        S_inv = np.linalg.inv(base + r_obs)
                    except np.linalg.LinAlgError:
                        continue
                    innovation = np.array([ob.x_m - x_pred[0], ob.y_m - x_pred[1]])
                    d2 = float(innovation @ S_inv @ innovation)
                    if math.isfinite(d2) and d2 <= self.cfg.gate_chi2:
                        edges.append((d2, track.track_id, index))
            edges.sort(key=lambda e: (e[0], e[1], e[2]))
            used_tracks: set[int] = set()
            for _, track_id, index in edges:
                if track_id in used_tracks or index not in unmatched_indices:
                    continue
                assigned[track_id].append(obs[index])
                used_tracks.add(track_id)
                unmatched_indices.discard(index)
        # Update or coast every existing track and maintain the motion window.
        for track in self._tracks:
            obs_for_track = assigned[track.track_id]
            result = track.core.update(obs_for_track, dt_s)
            track.last_result = result
            track.age_s += dt_s
            if result.updated:
                track.last_support = result.used_measurements
                track.hits += 1
                if result.x_m is not None and result.y_m is not None:
                    track.history.append((track.age_s, float(result.x_m), float(result.y_m)))
            cutoff = track.age_s - self.motion_window_s
            if track.history and track.history[0][0] < cutoff:
                track.history = [p for p in track.history if p[0] >= cutoff]
        self._tracks = [t for t in self._tracks if t.core.initialized]
        ids = {t.track_id for t in self._tracks}
        if self._primary_id not in ids:
            self._primary_id = None
        # Birth new tracks only for observations not already explained by an
        # active track and only when capacity remains.  Prefer a cross-radar
        # pair over a lone detection, then prefer the configured focus.
        unmatched = [obs[i] for i in sorted(unmatched_indices)]
        if unmatched and len(self._tracks) < self.max_tracks:
            fx, fy = self.cfg.init_focus_m
            candidates = self._pairs(unmatched)
            candidates.sort(key=lambda pair: (
                -len(pair),
                math.hypot(sum(o.x_m for o in pair) / len(pair) - fx,
                           sum(o.y_m for o in pair) / len(pair) - fy),
            ))
            for cluster in candidates:
                if len(self._tracks) >= self.max_tracks:
                    break
                cx = sum(o.x_m for o in cluster) / len(cluster)
                cy = sum(o.y_m for o in cluster) / len(cluster)
                # Do not create duplicate tracks for the same radar ghost that
                # is already explained by an existing target: within the
                # fusion radius, or within the combined covariance gate.
                if any(self._explains(t, cluster, cx, cy) for t in self._tracks):
                    continue
                core = self._factory()
                result = core.update(cluster, dt_s)
                if not result.initialized:
                    continue
                px = float(result.x_m) if result.x_m is not None else cx
                py = float(result.y_m) if result.y_m is not None else cy
                slot = _Slot(self._next_id, core, result, result.used_measurements, 1,
                             history=[(0.0, px, py)], age_s=0.0)
                self._tracks.append(slot)
                self._next_id += 1
        primary = self._primary()
        selection = self.selection_status()
        if primary is None:
            return TrackResult(
                algorithm=self._algorithm_name, status="lost", initialized=False,
                updated=bool(obs), details={"engine": "multi", "target_mode": "multi",
                                             "track_count": 0, "tracks": [],
                                             "target_selection": selection,
                                             "motion_amplitude_m": 0.0},
                tracks=[],
            )
        # Each nested track is a plain snapshot (tracks=[]) so serialising the
        # top-level object cannot recurse infinitely.
        snapshots = [replace(t.last_result, track_id=t.track_id, tracks=[]) for t in self._tracks if t.last_result]
        primary_snapshot = next(s for s in snapshots if s.track_id == primary.track_id)
        details = dict(primary_snapshot.details or {})
        details.update({"engine": details.get("engine", "B"), "target_mode": "multi",
                        "track_count": len(snapshots), "target_selection": selection,
                        "motion_amplitude_m": self._motion_amplitude(primary)})
        return replace(primary_snapshot, algorithm=self._algorithm_name,
                       tracks=snapshots, details=details)


class SingleTargetTracker:
    """Default single-target output backed by candidate tracks for selection.

    Only the primary/current target is exposed (``tracks=[]``, ``track_id=None``
    at the top level); internal candidate tracks remain available for manual
    selection fallback and automatic maximum-motion prioritisation.
    """

    def __init__(self, config: Mapping | None, factory: Callable[[], TrackerAlgorithm],
                 algorithm_name: str):
        self._inner = MultiTargetTracker(config, factory, algorithm_name)
        self._algorithm_name = algorithm_name
        self.algorithm_id = f"{algorithm_name}-SINGLE"

    def reset(self) -> None:
        self._inner.reset()

    def predict(self, lead_s: float) -> tuple[float, float] | None:
        return self._inner.predict(lead_s)

    def select_target(self, x_m: float, y_m: float) -> None:
        self._inner.select_target(x_m, y_m)

    def clear_selection(self) -> None:
        self._inner.clear_selection()

    def selection_status(self) -> dict:
        return self._inner.selection_status()

    def update(self, observations: Sequence[Observation], dt_s: float) -> TrackResult:
        result = self._inner.update(observations, dt_s)
        details = dict(result.details or {})
        selection = self._inner.selection_status()
        details.update({"target_mode": "single", "selection_mode": selection["mode"],
                        "target_selection": selection,
                        "motion_amplitude_m": selection.get("selected_motion_amplitude_m") or 0.0})
        if details.get("engine") == "multi":
            details["engine"] = self._algorithm_name
        return replace(result, algorithm=self._algorithm_name, track_id=None, tracks=[], details=details)
