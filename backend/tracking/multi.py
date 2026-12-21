"""Optional multi-target wrapper for the built-in B/D trackers.

The default remains single-target.  ``MultiTargetTracker`` owns several
independent CV tracks and performs one-assignment-per-track-per-radar gating
with a small greedy nearest-neighbour association (max ~6 observations, 3
tracks, so this is cheap).  Each track result is also returned in
``TrackResult.tracks`` while the top-level fields describe the primary track
(id stable across slot changes).  It is intended for the explicit
``tracking.target_mode: multi`` experiment switch, not as a full JPDA/MHT
tracker.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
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


class MultiTargetTracker:
    def __init__(self, config: Mapping | None, factory: Callable[[], TrackerAlgorithm],
                 algorithm_name: str):
        raw = config or {}
        max_tracks = raw.get("max_tracks", 3)
        if isinstance(max_tracks, bool) or not isinstance(max_tracks, int) or not 1 <= max_tracks <= 8:
            raise TrackerAlgorithmError("tracking.max_tracks must be an integer in 1..8")
        self.cfg = CVKalmanConfig.from_mapping(raw)
        self._factory = factory
        self._algorithm_name = algorithm_name
        self.algorithm_id = f"{algorithm_name}-MULTI"
        self.max_tracks = max_tracks
        self._tracks: list[_Slot] = []
        self._next_id = 1
        self._primary_id: int | None = None
        self.reset()

    def reset(self) -> None:
        self._tracks = []
        self._next_id = 1
        self._primary_id = None

    def predict(self, lead_s: float) -> tuple[float, float] | None:
        primary = self._primary()
        return primary.core.predict(lead_s) if primary is not None else None

    def _primary(self) -> _Slot | None:
        previous = None
        if self._primary_id is not None:
            for track in self._tracks:
                if track.track_id == self._primary_id:
                    previous = track
                    break
            # Keep the primary while it is actively observed.  If it is only
            # coasting (e.g. B1 vanished after a slot jump) and another track
            # is being measured, hand the primary/follow role to the visible
            # track immediately instead of aiming at the old position.
            if previous is not None and previous.last_result is not None and previous.last_result.status == "tracking":
                return previous
        if not self._tracks:
            return None
        candidates = [t for t in self._tracks
                      if t.last_result is not None and t.last_result.status == "tracking"]
        pool = candidates or ([previous] if previous is not None else self._tracks)
        fx, fy = self.cfg.init_focus_m
        best = min(pool, key=lambda t: (
            -t.last_support,
            0 if t.last_result and t.last_result.status == "tracking" else 1,
            math.hypot(float(t.core.x[0]) - fx, float(t.core.x[1]) - fy),
            t.track_id,
        ))
        self._primary_id = best.track_id
        return best

    @staticmethod
    def _position(core) -> tuple[float, float]:
        return float(core.x[0]), float(core.x[1])

    def _pairs(self, obs: list[Observation]) -> list[list[Observation]]:
        """Tiny cross-radar pairing: seed + nearest other-radar obs in radius."""
        pairs: list[list[Observation]] = []
        used: set[int] = set()
        for i, seed in enumerate(obs):
            if i in used:
                continue
            cluster = [seed]
            used.add(i)
            best_j = None
            best_dist = self.cfg.fusion_radius_m
            for j, o in enumerate(obs):
                if j in used or o.radar_id == seed.radar_id:
                    continue
                dist = math.hypot(o.x_m - seed.x_m, o.y_m - seed.y_m)
                if dist <= best_dist:
                    best_dist, best_j = dist, j
            if best_j is not None:
                used.add(best_j)
                cluster.append(obs[best_j])
            pairs.append(cluster)
        return pairs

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
                S = core._H @ P_pred @ core._H.T + core._R()
                try:
                    S_inv = np.linalg.inv(S)
                except np.linalg.LinAlgError:
                    continue
                for index in indices:
                    ob = obs[index]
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
        # Update or coast every existing track.
        for track in self._tracks:
            obs_for_track = assigned[track.track_id]
            result = track.core.update(obs_for_track, dt_s)
            track.last_result = result
            if result.updated:
                track.last_support = result.used_measurements
                track.hits += 1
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
                # is already within the fusion radius of an existing target.
                if any(math.hypot(cx - self._position(t.core)[0], cy - self._position(t.core)[1])
                       <= self.cfg.fusion_radius_m for t in self._tracks):
                    continue
                core = self._factory()
                result = core.update(cluster, dt_s)
                if not result.initialized:
                    continue
                slot = _Slot(self._next_id, core, result, result.used_measurements, 1)
                self._tracks.append(slot)
                self._next_id += 1
        primary = self._primary()
        if primary is None:
            return TrackResult(
                algorithm=self._algorithm_name, status="lost", initialized=False,
                updated=bool(obs), details={"engine": "multi", "target_mode": "multi",
                                             "track_count": 0, "tracks": []},
                tracks=[],
            )
        # prune stale primary if lost above already handled.  Each nested track
        # is a plain snapshot (tracks=[]) so serialising the top-level object
        # cannot recurse infinitely.
        snapshots = [replace(t.last_result, track_id=t.track_id, tracks=[]) for t in self._tracks if t.last_result]
        primary_snapshot = next(s for s in snapshots if s.track_id == primary.track_id)
        details = dict(primary_snapshot.details or {})
        details.update({"engine": details.get("engine", "B"), "target_mode": "multi",
                        "track_count": len(snapshots)})
        return replace(primary_snapshot, algorithm=self._algorithm_name,
                       tracks=snapshots, details=details)
