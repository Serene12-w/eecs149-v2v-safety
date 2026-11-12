from dataclasses import dataclass
from math import cos, sin
from .models import Risk, RiskResult, State, RobotState


@dataclass(frozen=True)
class ControlConfig:
    normal_speed: float = 1.0
    slow_speed: float = 0.35
    stop_hold: float = 1.0
    recovery_time: float = 0.6


class SafetyController:
    def __init__(self, config: ControlConfig = ControlConfig()):
        self.config = config
        self.state = State.STOP
        self.stop_since = 0.0
        self.clear_since: float | None = None

    def update(self, now: float, risk: RiskResult) -> tuple[State, float]:
        if not risk.data_valid or risk.level == Risk.HIGH:
            if self.state != State.STOP:
                self.stop_since = now
            self.state, self.clear_since = State.STOP, None
        elif self.state == State.STOP:
            if risk.level == Risk.LOW:
                if self.clear_since is None:
                    self.clear_since = now
                if now-self.stop_since >= self.config.stop_hold and now-self.clear_since >= self.config.recovery_time:
                    self.state, self.clear_since = State.SLOW, None
            else:
                self.clear_since = None
        elif risk.level == Risk.MEDIUM:
            self.state, self.clear_since = State.SLOW, None
        elif self.state == State.SLOW:
            if self.clear_since is None:
                self.clear_since = now
            if now-self.clear_since >= self.config.recovery_time:
                self.state, self.clear_since = State.NORMAL, None
        return self.state, {State.STOP: 0.0, State.SLOW: self.config.slow_speed,
                            State.NORMAL: self.config.normal_speed}[self.state]


class VirtualRobot:
    def __init__(self):
        self.state = RobotState()

    def advance(self, dt: float, state: State, speed: float) -> RobotState:
        if dt <= 0 or speed < 0:
            raise ValueError("Invalid integration step or speed")
        old = self.state
        self.state = RobotState(round(old.timestamp+dt, 12), old.x+speed*cos(old.heading)*dt,
                                old.y+speed*sin(old.heading)*dt, old.heading, speed, state)
        return self.state
