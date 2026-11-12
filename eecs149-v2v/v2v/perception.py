"""Synthetic adapters; no radar or learned model is used."""
from typing import Protocol
from .models import PedestrianObservation
from .geometry import Pose2D, RADAR_POSE, transform


class RadarAdapter(Protocol):
    def observe(self, timestamp: float) -> list[PedestrianObservation]: ...


class PoseEstimator(Protocol):
    def estimate(self, observation: PedestrianObservation) -> list[list[float]] | None: ...


class ActivityClassifier(Protocol):
    def classify(self, observation: PedestrianObservation) -> tuple[str | None, float | None]: ...


class UnknownPoseEstimator:
    def estimate(self, observation: PedestrianObservation) -> None:
        return None


class UnknownActivityClassifier:
    def classify(self, observation: PedestrianObservation) -> tuple[None, None]:
        return None, None


class MockRadar:
    scenarios = ("crossing", "safe", "standing")

    def __init__(self, scenario: str = "crossing", radar_pose: Pose2D = RADAR_POSE):
        if scenario not in self.scenarios:
            raise ValueError(f"Unknown scenario: {scenario}")
        self.scenario, self.radar_pose = scenario, radar_pose
        self.pose_estimator = UnknownPoseEstimator()
        self.activity_classifier = UnknownActivityClassifier()

    def observe(self, timestamp: float) -> list[PedestrianObservation]:
        if self.scenario == "crossing":
            x, y, vx, vy = 4.0, -4.0 + timestamp, 0.0, 1.0
        elif self.scenario == "safe":
            x, y, vx, vy = 4.0, 4.0 + timestamp, 0.0, 1.0
        else:
            x, y = 5.0, -3.0 + max(0.0, timestamp-2.0)
            vx, vy = 0.0, float(timestamp >= 2.0)
        obs = PedestrianObservation(timestamp, "ped-1", "world", x, y, vx, vy)
        return [transform(obs, Pose2D(), self.radar_pose, "radar_a")]
