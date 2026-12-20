"""Small name -> factory registry so algorithms can be replaced for experiments."""
from __future__ import annotations

from typing import Callable, Mapping

from .base import TrackerAlgorithm, TrackerAlgorithmError

AlgorithmFactory = Callable[[Mapping], TrackerAlgorithm]


class AlgorithmRegistry:
    def __init__(self) -> None:
        self._factories: dict[str, AlgorithmFactory] = {}

    @staticmethod
    def normalize(name: str) -> str:
        return str(name).strip().upper()

    def register(self, name: str, factory: AlgorithmFactory, *, replace: bool = False) -> None:
        key = self.normalize(name)
        if not key:
            raise ValueError("algorithm name must not be empty")
        if not callable(factory):
            raise TypeError("algorithm factory must be callable")
        if key in self._factories and not replace:
            raise ValueError(f"algorithm {key!r} already registered")
        self._factories[key] = factory

    def names(self) -> list[str]:
        return sorted(self._factories)

    def create(self, name: str, config: Mapping) -> TrackerAlgorithm:
        key = self.normalize(name)
        factory = self._factories.get(key)
        if factory is None:
            raise TrackerAlgorithmError(f"unknown tracking algorithm {name!r}; available: {', '.join(self.names()) or '(none)'}")
        algorithm = factory(config)
        if not isinstance(algorithm, TrackerAlgorithm):
            raise TypeError("factory result does not implement the TrackerAlgorithm protocol")
        return algorithm


def default_registry() -> AlgorithmRegistry:
    """Built-in B (position-only CV-Kalman) and D (radial-speed assisted CV-EKF)."""
    from .kalman import CVKalmanConfig, CVKalmanTracker, RadialSpeedCVKalman

    registry = AlgorithmRegistry()
    registry.register("B", lambda cfg: CVKalmanTracker(CVKalmanConfig.from_mapping(cfg)))
    registry.register("D", lambda cfg: RadialSpeedCVKalman(CVKalmanConfig.from_mapping(cfg)))
    return registry
