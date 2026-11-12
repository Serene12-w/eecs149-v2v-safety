# Architecture and assumptions

## Responsibilities and interfaces

| Module | Responsibility / replaceable interface |
| --- | --- |
| `models.py` | Immutable typed observations, robot state, risk results, trajectory points |
| `perception.py` | `RadarAdapter.observe(timestamp) -> list[PedestrianObservation]`; deterministic `MockRadar`, optional `PoseEstimator` and `ActivityClassifier` protocols |
| `geometry.py` | `Pose2D` rigid transforms; point translation/rotation, velocity rotation only, optional skeleton point transforms |
| `protocol.py` | Versioned JSON validation; future `MessageAuthenticator`; freshness/order store |
| `transport.py` | Byte-oriented `Sender`, UDP sender/receiver; no perception or control logic |
| `prediction.py` | `TrajectoryPredictor.predict(observation, horizon, step, start_time)`; constant velocity implementation |
| `risk.py` | Common-time predicted pedestrian and commanded robot paths; swept relative segments; configurable radii and uncertainty |
| `control.py` | Hysteretic safety FSM; independent virtual robot kinematics |
| `runtime.py` | Vehicle B pipeline: ingest, transform, assess, command, integrate, log |
| `demo.py` | Spawn Vehicle A, synchronize ticks over a control pipe, deliver observations only through UDP |
| `visualization.py` | Replay world tracks, predictions, robot path, radar orientation, state and risk |

The control pipe is exclusively a deterministic test scheduler: timestamps travel
to A and a sent-packet count comes back. Sensor messages never use this pipe.
An expected UDP packet missing for two wall-clock seconds fails the deterministic
demo explicitly. Independent CLI processes instead continue ticking and stop
conservatively on missing information.

## Coordinate conventions

All frames are right-handed planar frames. x points forward, y points left,
heading is counterclockwise from world +x in radians. Positions and radii are
meters; velocities are meters/second. World origin is the robot's initial pose.
Robot initial heading is 0; its planned path is world +x. Radar A is stationary
at world `(2, -3)` with heading `pi/6`, deliberately nonidentity calibration.

For frame pose `(t, theta)`, `p_world = R(theta) p_local + t` and
`p_local = R(theta).T (p_world - t)`. Velocities rotate without translation.
`transform` also supports world -> robot and radar -> robot. Optional skeletons
are lists of 2D joint positions in the observation frame, transformed as points.
Velocity denotes world translational velocity expressed on the named axes;
moving-frame relative velocity and angular ego-motion are not modeled.
Vehicle B's network input accepts radar/world observations; robot-frame network
observations cause fail-safe missing data because historical ego poses are not
available. Robot-frame transforms are provided and tested for later integration.

## Time and prediction

Timestamps are nonnegative seconds since a shared run origin, never packet-arrival
time. `demo` sends the current fixed simulation time to A and runs B at that same
time. Separate terminals share an explicit Unix `--epoch`, but wire timestamps
remain elapsed simulation seconds. No clock synchronization is inferred.

Before predicting, each pedestrian is extrapolated from acquisition timestamp to
the robot's current timestamp. Both future paths use exactly the same future
times. The predictor includes the horizon endpoint even when step does not divide
horizon. Closest separation is computed along each relative trajectory segment,
so collisions between samples are detected. Risk uncertainty uses segment-end
time conservatively: `0.35 + 0.30 + 0.20 + 0.10 * (age + future_time)` meters.
HIGH is inside that threshold, MEDIUM within another 0.8m, otherwise LOW. Defaults:
5-second horizon, 0.1-second step, 0.5-second maximum data age. Minimum separation
and time to closest approach describe geometry, before uncertainty expansion.
Across tracks, maximum risk and global minimum separation are returned; these
can belong to different tracks. Empty fresh full snapshots mean observed clear
space; absent/expired snapshots mean unknown space and trigger HIGH invalid data.

## FSM and motion

Evaluate both current-speed and nominal-speed robot trajectories and take the
worst risk. The nominal-speed check prevents a stationary robot from treating a
dangerous restart as safe. Speeds default to 1.0 / 0.35 / 0 m/s.

| Current state | Condition | Result |
| --- | --- | --- |
| Any | HIGH, missing, stale or unsupported frame | STOP immediately; reset clear evidence |
| STOP | LOW continuously >=0.6s and STOP held >=1s | SLOW |
| STOP | MEDIUM | Remain STOP; reset clear evidence |
| NORMAL/SLOW | MEDIUM | SLOW; reset clear evidence |
| SLOW | LOW continuously >=0.6s | NORMAL |
| NORMAL | LOW | NORMAL |

STOP starts at t=0. A new HIGH event while stopped resets clear evidence; the
minimum hold is measured from entry into STOP. Robot integrates commanded speed
at fixed dt along heading, with instantaneous acceleration/deceleration. Logs
describe each tick's pose and newly selected command before integration.

## Later hardware integration

Implement `RadarAdapter` using TI tracks in SI units, acquisition times, track IDs
and calibrated frame; retain the wire schema. Insert pose inference behind
`PoseEstimator`, and activity inference behind `ActivityClassifier`; unknown
adapters currently return None and never claim a model ran. Implement an HAR-aware
`TrajectoryPredictor` without changing the FSM; specify uncertainty and validate
new predictor segment interpolation. Replace byte transport with Wi-Fi/network
code and a real authenticated envelope via `MessageAuthenticator`. No current
message is authenticated. Add real clock synchronization and frame calibration.
Replace `VirtualRobot` with an ego-state source and actuator adapter, adding
braking dynamics and watchdogs before any physical experiment.

## Limitations

No real hardware/model integration, obstacle geometry, sensor coverage model,
track association, uncertainty covariance, packet retransmission, reconnect or
automatic session switching. Full snapshots require a producer that can represent
all tracks in one datagram. Tests cover synthetic examples, not real-world safety.
Independent-process wall scheduling is not deterministic; lockstep demo is.
