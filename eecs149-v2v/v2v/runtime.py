"""Vehicle B application pipeline, independent of transport and visualization."""
from dataclasses import asdict, replace
from .models import PedestrianObservation, Risk
from .protocol import ObservationStore
from .geometry import Pose2D, RADAR_POSE, transform
from .control import SafetyController, VirtualRobot
from .risk import CollisionAssessor


class VehicleB:
    def __init__(self, session_id: str):
        self.store = ObservationStore(session_id)
        self.robot = VirtualRobot()
        self.controller = SafetyController()
        self.assessor = CollisionAssessor()

    def tick(self, packets: list[bytes], dt: float) -> dict:
        now = self.robot.state.timestamp
        for packet in packets:
            self.store.accept(packet, now)
        raw = self.store.current(now)
        observations: list[PedestrianObservation] | None = None
        if raw is not None:
            observations = []
            for obs in raw:
                if obs.frame_id == "radar_a":
                    observations.append(transform(obs, RADAR_POSE, Pose2D(), "world"))
                elif obs.frame_id == "world":
                    observations.append(obs)
                else:
                    # Historical robot-frame observations need a historical ego pose.
                    observations = None
                    break
        robot = self.robot.state
        current = self.assessor.assess(observations, robot, robot.speed)
        resume = self.assessor.assess(observations, robot, self.controller.config.normal_speed)
        ranks = {Risk.LOW: 0, Risk.MEDIUM: 1, Risk.HIGH: 2}
        risk = max((current, resume), key=lambda r: ranks[r.level])
        state, speed = self.controller.update(now, risk)
        prediction = []
        if observations:
            for obs in observations:
                prediction.append([asdict(p) for p in self.assessor.predictor.predict(
                    obs, self.assessor.config.horizon, self.assessor.config.step, now)])
        robot_record = asdict(replace(robot, speed=speed, fsm_state=state))
        robot_record["fsm_state"] = state.value
        row = {"timestamp": now, "robot": robot_record,
               "risk": risk.level.value, "data_valid": risk.data_valid,
               "minimum_separation": risk.minimum_separation if risk.minimum_separation != float("inf") else None,
               "time_to_closest": risk.time_to_closest,
               "observations": [asdict(o) for o in observations] if observations is not None else [],
               "predictions": prediction, "rejected_packets": self.store.rejected}
        self.robot.advance(dt, state, speed)
        return row
