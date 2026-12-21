"""Pluggable target tracking: pure algorithms, registry and a thin backend adapter."""
from .base import TrackerAlgorithm, TrackerAlgorithmError
from .kalman import CVKalmanConfig, CVKalmanTracker, RadialSpeedConfig, RadialSpeedCVKalman
from .models import Observation, TrackResult
from .multi import MultiTargetTracker, SingleTargetTracker
from .registry import AlgorithmRegistry, default_registry
from .service import TrackingService, TrackingServiceConfig

__all__ = [
    "Observation", "TrackResult", "TrackerAlgorithm", "TrackerAlgorithmError",
    "AlgorithmRegistry", "default_registry", "CVKalmanConfig", "RadialSpeedConfig",
    "CVKalmanTracker", "RadialSpeedCVKalman", "MultiTargetTracker", "SingleTargetTracker", "TrackingService", "TrackingServiceConfig",
]
