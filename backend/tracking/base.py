"""Protocol for pluggable tracking algorithms.

Algorithms in this package must not import FastAPI, serial, storage or the
gimbal/service.  They receive already-globalised ``Observation`` objects and a
real elapsed time ``dt_s``; experiments can register any object implementing
this protocol in the registry and switch to it at runtime.
"""
from __future__ import annotations

from typing import Protocol, Sequence, runtime_checkable

from .models import Observation, TrackResult


class TrackerAlgorithmError(ValueError):
    """Invalid tracking configuration or update request."""


@runtime_checkable
class TrackerAlgorithm(Protocol):
    algorithm_id: str

    def reset(self) -> None:
        ...

    def update(self, observations: Sequence[Observation], dt_s: float) -> TrackResult:
        ...

    def predict(self, lead_s: float) -> tuple[float, float] | None:
        ...
