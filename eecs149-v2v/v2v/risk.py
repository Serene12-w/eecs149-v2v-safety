"""Time-aligned swept-segment closest approach under constant velocity."""
from dataclasses import dataclass
from math import cos, sin, hypot
from .models import PedestrianObservation, RobotState, Risk, RiskResult
from .prediction import ConstantVelocityPredictor, TrajectoryPredictor


@dataclass(frozen=True)
class RiskConfig:
    horizon: float = 5.0
    step: float = 0.1
    robot_radius: float = 0.35
    pedestrian_radius: float = 0.3
    clearance: float = 0.2
    uncertainty_per_second: float = 0.1
    medium_margin: float = 0.8
    max_age: float = 0.5


class CollisionAssessor:
    def __init__(self, config: RiskConfig = RiskConfig(), predictor: TrajectoryPredictor | None = None):
        self.config = config
        self.predictor = predictor or ConstantVelocityPredictor()

    def assess(self, observations: list[PedestrianObservation] | None,
               robot: RobotState, commanded_speed: float) -> RiskResult:
        cfg, now = self.config, robot.timestamp
        if observations is None or any(not 0 <= now-o.timestamp <= cfg.max_age+1e-9 for o in observations):
            return RiskResult(float("inf"), 0.0, Risk.HIGH, False)
        minimum, closest, level = float("inf"), 0.0, Risk.LOW
        ranks = {Risk.LOW: 0, Risk.MEDIUM: 1, Risk.HIGH: 2}
        for obs in observations:
            if obs.frame_id != "world":
                raise ValueError("Risk assessment requires world observations")
            trajectory = self.predictor.predict(obs, cfg.horizon, cfg.step, now)
            relative = [(p.timestamp-now,
                         p.x-robot.x-commanded_speed*cos(robot.heading)*(p.timestamp-now),
                         p.y-robot.y-commanded_speed*sin(robot.heading)*(p.timestamp-now)) for p in trajectory]
            for a, b in zip(relative, relative[1:]):
                dx, dy = b[1]-a[1], b[2]-a[2]
                denom = dx*dx+dy*dy
                fraction = max(0.0, min(1.0, -(a[1]*dx+a[2]*dy)/denom)) if denom else 0.0
                t = a[0]+fraction*(b[0]-a[0])
                distance = hypot(a[1]+fraction*dx, a[2]+fraction*dy)
                if distance < minimum:
                    minimum, closest = distance, t
                # Use the segment end for a conservative uncertainty envelope.
                margin = cfg.robot_radius+cfg.pedestrian_radius+cfg.clearance+cfg.uncertainty_per_second*(now-obs.timestamp+b[0])
                candidate = Risk.HIGH if distance <= margin else Risk.MEDIUM if distance <= margin+cfg.medium_margin else Risk.LOW
                if ranks[candidate] > ranks[level]:
                    level = candidate
        return RiskResult(minimum, closest, level)
