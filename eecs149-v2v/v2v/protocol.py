"""Strict versioned JSON codec, separate from UDP and authentication."""
import json
import math
from dataclasses import asdict, dataclass
from typing import Protocol
from .models import PedestrianObservation


class MessageAuthenticator(Protocol):
    """Future authenticated envelope adapter. No implementation is installed."""
    def seal(self, payload: bytes) -> bytes: ...
    def verify_and_open(self, envelope: bytes) -> bytes: ...


@dataclass(frozen=True)
class Message:
    session_id: str
    sequence: int
    timestamp: float
    observations: list[PedestrianObservation]
    version: int = 1


def number(value: object) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


def decode(payload: bytes) -> Message:
    try:
        obj = json.loads(payload)
        if not isinstance(obj, dict) or set(obj) != {
            "session_id", "sequence", "timestamp", "observations", "version"
        }:
            raise ValueError("Invalid envelope fields")
        if type(obj["version"]) is not int or obj["version"] != 1:
            raise ValueError("Unsupported version")
        if not isinstance(obj["session_id"], str) or not obj["session_id"]:
            raise ValueError("Invalid session")
        if type(obj["sequence"]) is not int or obj["sequence"] < 0:
            raise ValueError("Invalid sequence")
        if not number(obj["timestamp"]) or obj["timestamp"] < 0:
            raise ValueError("Invalid timestamp")
        if not isinstance(obj["observations"], list) or len(obj["observations"]) > 100:
            raise ValueError("Invalid observations")
        observations, ids = [], set()
        fields = set(PedestrianObservation.__dataclass_fields__)
        for item in obj["observations"]:
            if not isinstance(item, dict) or set(item) != fields:
                raise ValueError("Invalid observation fields")
            if not isinstance(item["track_id"], str) or not item["track_id"] or item["track_id"] in ids:
                raise ValueError("Invalid or duplicate track ID")
            ids.add(item["track_id"])
            if item["frame_id"] not in ("radar_a", "world", "robot_b"):
                raise ValueError("Unknown frame")
            if not all(number(item[k]) for k in ("timestamp", "x", "y", "vx", "vy")):
                raise ValueError("Nonfinite observation")
            if item["timestamp"] != obj["timestamp"]:
                raise ValueError("Observation must match snapshot timestamp")
            pose = item["pose"]
            if pose is not None and (not isinstance(pose, list) or any(
                not isinstance(p, list) or len(p) != 2 or not all(number(v) for v in p) for p in pose
            )):
                raise ValueError("Pose must contain 2D points")
            activity, confidence = item["activity"], item["confidence"]
            if activity is not None and (not isinstance(activity, str) or not activity):
                raise ValueError("Invalid activity")
            if confidence is not None and (activity is None or not number(confidence) or not 0 <= confidence <= 1):
                raise ValueError("Invalid confidence")
            observations.append(PedestrianObservation(**item))
        return Message(obj["session_id"], obj["sequence"], obj["timestamp"], observations)
    except (TypeError, KeyError, UnicodeError, json.JSONDecodeError, OverflowError) as exc:
        raise ValueError("Malformed JSON message") from exc


def encode(message: Message) -> bytes:
    payload = json.dumps(asdict(message), allow_nan=False, separators=(",", ":")).encode()
    decode(payload)
    if len(payload) > 60000:
        raise ValueError("Message exceeds UDP payload limit")
    return payload


class ObservationStore:
    """Full snapshots; pinned run ID prevents accidental cross-run replay."""
    def __init__(self, session_id: str, max_age: float = 0.5):
        self.session_id, self.max_age = session_id, max_age
        self.latest: Message | None = None
        self.rejected = 0

    def accept(self, payload: bytes, now: float) -> bool:
        try:
            msg = decode(payload)
            if msg.session_id != self.session_id or not 0 <= now-msg.timestamp <= self.max_age+1e-9:
                raise ValueError("Wrong session, future or stale snapshot")
            if self.latest and (msg.sequence <= self.latest.sequence or msg.timestamp <= self.latest.timestamp):
                raise ValueError("Out-of-order snapshot")
            self.latest = msg
            return True
        except ValueError:
            self.rejected += 1
            return False

    def current(self, now: float) -> list[PedestrianObservation] | None:
        if self.latest is None or not 0 <= now-self.latest.timestamp <= self.max_age+1e-9:
            return None
        return self.latest.observations
