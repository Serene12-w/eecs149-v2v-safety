# Real hardware messages

## A to B (UDP 5005)

The radar v2 schema is unchanged; see
[Vehicle A](../vehicle_a/README.md#udp-contract-version-2).
Positions and velocities use world_b_start: B's marked start and initial
heading, +x forward and +y left, meters and meters/second. A's ts is its UART
receive Unix time. Pi validates fields and sequence order before ROS forwarding.

## B to A (UDP 5006)

The controller publishes /vehicle_b/status as std_msgs/msg/String at 20 Hz;
the relay forwards the latest message at 10 Hz.

```json
{
  "version": 2, "source": "kobuki_pi", "frame_id": "world_b_start",
  "session_id": "relay-run", "seq": 82, "ts": 1797000000.1,
  "controller_session_id": "controller-run", "controller_seq": 163,
  "controller_age_ms": 45, "controller_stale": false,
  "decision_policy": "ORIGINAL_REGION_ACTIVITY",
  "state": "STOP", "risk": "HIGH",
  "reason": "PEDESTRIAN_STARTING_OR_ACCELERATING",
  "data_valid": true, "pose_valid": true,
  "pose": {"x": 0.85, "y": 0.12, "yaw_deg": 8.5},
  "control_frame": "odom", "control_x_m": 0.85,
  "distance_m": 0.85, "remaining_m": 1.65,
  "velocity": {
    "cmd_vx": 0.0, "cmd_wz": 0.0,
    "actual_vx": 0.02, "actual_vy": 0.0, "actual_wz": 0.01,
    "world_vx": 0.0198, "world_vy": 0.003
  },
  "odom_age_ms": 30, "radar_age_ms": 40,
  "conflict": {"track_id": null, "min_distance_m": null, "closest_time_s": null}
}
```

state names the actual original decision branch and cmd_vx exactly matches
the published speed. The risk labels describe region/activity rules; no
predictive distance/time drives this version. Reserved conflict values are null.

| Original condition | State / risk |
| --- | --- |
| Radar data older than 0.5 s | STOP / HIGH, RADAR_STALE |
| Raw odom x >= 2.50 m | STOP / LOW, GOAL_REACHED |
| Accepted target in region, starting or accelerating | STOP / HIGH, PEDESTRIAN_STARTING_OR_ACCELERATING |
| Other accepted target in region, before stopping tolerance | SLOW / MEDIUM, CROSSWALK_OCCUPIED |
| Occupied region at stop line | STOP / MEDIUM, YIELD_AT_STOP_LINE |
| Region clear under original filters | NORMAL / LOW, CLEAR |

Clearing the region releases the robot immediately. Original LOST/EXITED,
tentative and near-robot filters are retained. There is no added recovery
delay, odom watchdog or reset latch.

pose is a first-sample-aligned world estimate; yaw_deg is relative to B's
initial heading. actual_vx/actual_vy/actual_wz are measured in the body frame;
world_vx/world_vy are rotated into world. control_x_m remains raw odom x to
preserve the existing stopping thresholds. distance_m is world x displacement;
remaining_m is max(0,goal_x-control_x_m). The two origins should be aligned in
the original driver setup. pose_valid=false means no first pose measurement.

data_valid and odom_age_ms expose stale/missing odometry or unavailable radar
association without introducing extra speed decisions. STOP/HIGH is still
issued for the original radar timeout. These telemetry flags must not be
mistaken for a new automatic safety policy.

The relay retains controller ts and reports controller_age_ms/controller_stale.
A shows STALE on either network silence or stale controller data. Receive age
is computed locally, not inferred from unsynchronized Unix clocks. Duplicate
or regressed sequence numbers in a session do not refresh freshness. Legacy
status without a session can be displayed but lacks this sequence guard.
A radar and car lines are latest independent observations, not synchronized
samples.
