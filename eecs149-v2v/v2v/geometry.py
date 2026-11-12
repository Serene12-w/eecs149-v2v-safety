"""Rigid planar frames. Pose2D locates a local frame in world."""
from dataclasses import dataclass, replace
from math import cos, sin, pi
from .models import PedestrianObservation


@dataclass(frozen=True)
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0

    def rotate(self, x: float, y: float) -> tuple[float, float]:
        c, s = cos(self.theta), sin(self.theta)
        return c*x - s*y, s*x + c*y

    def inverse(self) -> "Pose2D":
        rotation = Pose2D(theta=-self.theta)
        x, y = rotation.rotate(-self.x, -self.y)
        return Pose2D(x, y, -self.theta)


RADAR_POSE = Pose2D(2.0, -3.0, pi/6)


def transform(obs: PedestrianObservation, source: Pose2D,
              target: Pose2D, frame_id: str) -> PedestrianObservation:
    """Convert source-local observation to target-local, through world."""
    x, y = source.rotate(obs.x, obs.y)
    vx, vy = source.rotate(obs.vx, obs.vy)
    inverse = target.inverse()
    x, y = inverse.rotate(x + source.x - target.x, y + source.y - target.y)
    vx, vy = inverse.rotate(vx, vy)
    pose = None
    if obs.pose is not None:
        pose = []
        for px, py in obs.pose:
            px, py = source.rotate(px, py)
            pose.append(list(inverse.rotate(px+source.x-target.x, py+source.y-target.y)))
    return replace(obs, x=x, y=y, vx=vx, vy=vy, pose=pose, frame_id=frame_id)
