from dataclasses import replace
import json
from math import pi, hypot
import pytest
from v2v.models import PedestrianObservation as Obs, RobotState, Risk, RiskResult, State
from v2v.geometry import Pose2D, RADAR_POSE, transform
from v2v.perception import MockRadar, UnknownPoseEstimator, UnknownActivityClassifier
from v2v.prediction import ConstantVelocityPredictor
from v2v.protocol import Message, encode, decode, ObservationStore
from v2v.risk import CollisionAssessor, RiskConfig
from v2v.control import SafetyController, VirtualRobot
from v2v.runtime import VehicleB


def observation(**kwargs):
    return replace(Obs(0.0, "p", "world", 4.0, -4.0, 0.0, 1.0), **kwargs)


def test_nontrivial_position_and_velocity_transform():
    source, target = Pose2D(2, 3, pi/2), Pose2D(-1, 1, pi/2)
    obs = observation(x=1, y=2, vx=3, vy=4, pose=[[1, 2]])
    world = transform(obs, source, Pose2D(), "world")
    assert (world.x, world.y, world.vx, world.vy) == pytest.approx((0, 4, -4, 3))
    local = transform(world, Pose2D(), target, "robot_b")
    assert (local.x, local.y, local.vx, local.vy) == pytest.approx((3, -1, 3, 4))
    back = transform(local, target, source, "radar_a")
    assert (back.x, back.y, back.vx, back.vy) == pytest.approx((1, 2, 3, 4))
    assert back.pose[0] == pytest.approx([1, 2])
    assert hypot(world.vx, world.vy) == pytest.approx(5)


def test_radar_roundtrip_and_unknown_models():
    radar = MockRadar()
    raw = radar.observe(1)[0]
    world = transform(raw, RADAR_POSE, Pose2D(), "world")
    assert (world.x, world.y, world.vx, world.vy) == pytest.approx((4, -3, 0, 1))
    assert UnknownPoseEstimator().estimate(raw) is None
    assert UnknownActivityClassifier().classify(raw) == (None, None)


def test_timestamp_aligned_prediction_and_endpoint():
    path = ConstantVelocityPredictor().predict(observation(timestamp=1, x=2, y=3, vx=2, vy=-1), 1, .3, 2)
    assert (path[0].timestamp, path[0].x, path[0].y) == pytest.approx((2, 4, 2))
    assert (path[-1].timestamp, path[-1].x, path[-1].y) == pytest.approx((3, 6, 1))
    with pytest.raises(ValueError):
        ConstantVelocityPredictor().predict(observation(), 1, 0)


@pytest.mark.parametrize("scenario, expected", [("crossing", Risk.HIGH), ("safe", Risk.LOW)])
def test_risk_scenarios(scenario, expected):
    raw = MockRadar(scenario).observe(0)[0]
    obs = transform(raw, RADAR_POSE, Pose2D(), "world")
    risk = CollisionAssessor().assess([obs], RobotState(), 1)
    assert risk.level == expected
    if expected == Risk.HIGH:
        assert risk.minimum_separation == pytest.approx(0, abs=1e-10)
        assert risk.time_to_closest == pytest.approx(4)


def test_continuous_segment_avoids_sampling_tunnel():
    cfg = RiskConfig(step=1, horizon=1, robot_radius=.01, pedestrian_radius=.01,
                     clearance=0, uncertainty_per_second=0, medium_margin=0)
    result = CollisionAssessor(cfg).assess([observation(x=.5, y=-5, vx=0, vy=10)], RobotState(), 1)
    assert result.level == Risk.HIGH
    assert result.time_to_closest == pytest.approx(.5)


def test_standing_to_walking():
    radar = MockRadar("standing")
    before = transform(radar.observe(1)[0], RADAR_POSE, Pose2D(), "world")
    after = transform(radar.observe(3)[0], RADAR_POSE, Pose2D(), "world")
    assert (before.y, before.vy) == pytest.approx((-3, 0))
    assert (after.y, after.vy) == pytest.approx((-2, 1))


def test_protocol_round_trip():
    message = Message("test", 0, 0, [observation(pose=[[1, 2]], activity="mock:walking", confidence=.5)])
    assert decode(encode(message)) == message
    assert decode(encode(Message("test", 1, 0, []))).observations == []


@pytest.mark.parametrize("mutate", [
    lambda d: d.update(version=True),
    lambda d: d.update(sequence=-1),
    lambda d: d.update(timestamp=float("nan")),
    lambda d: d.update(extra=1),
    lambda d: d.update(observations=[{}]),
    lambda d: d["observations"][0].update(vx=True),
    lambda d: d["observations"][0].update(frame_id="invalid"),
    lambda d: d["observations"][0].update(pose=[[1, 2, 3]]),
    lambda d: d["observations"][0].update(confidence=.5),
    lambda d: d["observations"].append(d["observations"][0]),
])
def test_malformed_schema(mutate):
    data = json.loads(encode(Message("test", 0, 0, [observation()])))
    mutate(data)
    with pytest.raises(ValueError):
        decode(json.dumps(data).encode())


@pytest.mark.parametrize("payload", [b"broken", b"[]", b"null", b"\xff"])
def test_malformed_json(payload):
    assert not ObservationStore("test").accept(payload, 0)


def test_stale_out_of_order_future_wrong_session_missing():
    store = ObservationStore("test")
    assert store.current(0) is None
    packet = lambda seq, t, session="test": encode(Message(session, seq, t, [observation(timestamp=t)]))
    assert store.accept(packet(2, 1), 1.1)
    assert not store.accept(packet(1, .9), 1.1)
    assert not store.accept(packet(3, .8), 1.1)
    assert not store.accept(packet(3, 1), 1.1)
    assert not store.accept(packet(3, 2), 1.1)
    assert not store.accept(packet(3, 1.1, "other"), 1.1)
    assert not store.accept(packet(3, 1.2), 2)
    assert store.current(1.6) is None
    assert store.latest.sequence == 2


def test_risk_data_age_and_unknown_frame():
    assessor = CollisionAssessor()
    assert not assessor.assess(None, RobotState(), 1).data_valid
    assert not assessor.assess([observation()], RobotState(timestamp=1), 1).data_valid
    assert assessor.assess([], RobotState(), 1).level == Risk.LOW
    with pytest.raises(ValueError):
        assessor.assess([observation(frame_id="radar_a")], RobotState(), 1)


def test_freshness_boundary_and_uncertainty_age():
    obs = observation(timestamp=.3, x=1.38, y=0, vx=0, vy=0)
    store = ObservationStore("test")
    assert store.accept(encode(Message("test", 0, .3, [obs])), .8)
    assert store.current(.8) == [obs]
    assessor = CollisionAssessor()
    fresh = assessor.assess([obs], RobotState(timestamp=.3), 0)
    aged = assessor.assess([obs], RobotState(timestamp=.8), 0)
    assert fresh.level == Risk.MEDIUM
    assert aged.level == Risk.HIGH
    assert aged.data_valid


def test_fsm_hysteresis_hold_recovery_and_data_loss():
    controller = SafetyController()
    low, medium, high = [RiskResult(1, 1, r) for r in (Risk.LOW, Risk.MEDIUM, Risk.HIGH)]
    assert controller.update(0, low)[0] == State.STOP
    assert controller.update(.9, low)[0] == State.STOP
    assert controller.update(1, low)[0] == State.SLOW
    controller.update(1.1, low)
    assert controller.update(1.8, low)[0] == State.NORMAL
    assert controller.update(2, medium)[0] == State.SLOW
    assert controller.update(2.1, high)[0] == State.STOP
    controller.update(2.2, low)
    assert controller.update(2.9, low)[0] == State.STOP
    assert controller.update(3.2, low)[0] == State.SLOW
    assert controller.update(3.3, RiskResult(0, 0, Risk.HIGH, False))[0] == State.STOP


def test_robot_moves_and_obeys_stop():
    robot = VirtualRobot()
    robot.advance(1, State.NORMAL, 1)
    assert robot.state.x == 1
    robot.advance(1, State.STOP, 0)
    assert robot.state.x == 1 and robot.state.timestamp == 2


def test_pipeline_transforms_and_stops_on_expiry():
    vehicle = VehicleB("test")
    row = vehicle.tick([encode(Message("test", 0, 0, MockRadar("safe").observe(0)))], .1)
    assert row["observations"][0]["y"] == pytest.approx(4)
    for _ in range(7):
        row = vehicle.tick([], .1)
    assert not row["data_valid"]
    assert row["robot"]["fsm_state"] == State.STOP
