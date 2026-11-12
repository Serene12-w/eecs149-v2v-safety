"""Shared immutable interfaces; SI units and simulation seconds."""
from dataclasses import dataclass
from enum import Enum


class State(str, Enum):
    NORMAL = "NORMAL"
    SLOW = "SLOW"
    STOP = "STOP"


class Risk(str, Enum):
    LOW = "LOW"
    MEDIUM = "MEDIUM"
    HIGH = "HIGH"


@dataclass(frozen=True)
class PedestrianObservation:
    timestamp: float
    track_id: str
    frame_id: str
    x: float
    y: float
    vx: float
    vy: float
    pose: list[list[float]] | None = None
    activity: str | None = None
    confidence: float | None = None


@dataclass(frozen=True)
class RobotState:
    timestamp: float = 0.0
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0
    speed: float = 0.0
    fsm_state: State = State.STOP


@dataclass(frozen=True)
class TrajectoryPoint:
    timestamp: float
    x: float
    y: float


@dataclass(frozen=True)
class RiskResult:
    minimum_separation: float
    time_to_closest: float
    level: Risk
    data_valid: bool = True
