from typing import Protocol
from .models import PedestrianObservation, TrajectoryPoint


class TrajectoryPredictor(Protocol):
    def predict(self, observation: PedestrianObservation, horizon: float,
                step: float, start_time: float | None = None) -> list[TrajectoryPoint]: ...


class ConstantVelocityPredictor:
    def predict(self, observation: PedestrianObservation, horizon: float,
                step: float, start_time: float | None = None) -> list[TrajectoryPoint]:
        if horizon <= 0 or step <= 0:
            raise ValueError("Horizon and step must be positive")
        start = observation.timestamp if start_time is None else start_time
        if start < observation.timestamp:
            raise ValueError("Cannot predict before observation")
        offsets = [i*step for i in range(int(horizon/step)+1)]
        if offsets[-1] < horizon-1e-9:
            offsets.append(horizon)
        return [TrajectoryPoint(start+d,
                                observation.x+observation.vx*(start+d-observation.timestamp),
                                observation.y+observation.vy*(start+d-observation.timestamp)) for d in offsets]
