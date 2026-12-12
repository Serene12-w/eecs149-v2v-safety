# Vehicle B: ROS 2 Kobuki control

The original region/activity stopping policy is preserved. NORMAL/SLOW/STOP
and LOW/MEDIUM/HIGH describe its current branch; they do not introduce a
different braking or recovery strategy.

## Start

Run from the repository root, after sourcing the installed ROS 2 and Kobuki
workspace environments in each terminal. Start the existing Kobuki driver.
These example addresses are A=172.20.10.4 and B=172.20.10.2; replace them.

```bash
source /opt/ros/humble/setup.bash
cd ~/eecs149-v2v-safety
python3 -m vehicle_b.pi_ros_bridge --udp-port 5005
```

```bash
cd ~/eecs149-v2v-safety
python3 -m vehicle_b.kobuki_controller
```

```bash
cd ~/eecs149-v2v-safety
python3 -m vehicle_b.pi_status_sender --ros-args -p target_ip:=172.20.10.4 -p local_ip:=172.20.10.2
```

Use your installed ROS distribution and source the driver workspace as needed.
Default controller topics are /odom and /commands/velocity. If the driver
uses /cmd_vel, launch the controller with
`--ros-args -p cmd_topic:=/cmd_vel`. Do not run another velocity publisher
alongside it. The relay reads /vehicle_b/status, not an unrelated cmd topic.
Direct-script invocation also works when all vehicle_b files stay together.

## Original control rules

The priority and default values match the uploaded original controller:

1. Radar callback data older than 0.5 s: STOP, zero speed.
2. Raw /odom position.x >= 2.50 m: STOP at goal.
3. An accepted target inside 1.50 < x < 2.40 and |y| < 0.75 with
   activity STARTING or speed_change ACCELERATING: STOP.
4. Other accepted targets inside that region: approach the x=1.50 m stop
   line at min(0.15,0.4*distance) m/s while distance > 0.05 m; otherwise STOP.
5. No accepted target in the region: NORMAL at 0.30 m/s immediately.

The original LOST/EXITED rejection, tentative filtering, and near-robot
exclusion (|target_x-raw_odom_x| < 0.35 and |target_y| < 0.35) are preserved.
No predictive stopping, LOST hold, new odom watchdog, restart latch, startup
hold or delayed recovery is added. Parameters remain available for the six
original speed, stop-line, goal and radar-timeout values; defaults match.

## Position feedback is independent of the stopping rule

World pose uses the first valid odometry sample as the initial B center and
heading: world +x forward, +y left. It reports world x/y/yaw, body vx/vy/yaw
rate and world vx/vy. Put B at its marked start before launching.

To avoid moving the original stopping thresholds, the controller still uses
raw /odom position.x, exposed as control_x_m with control_frame="odom".
Ensure /odom is reset/aligned as required by the original setup. Starting a
controller does not reset the driver odom. World pose is for telemetry only;
lateral displacement and yaw do not add stop/steering conditions.

distance_m is world forward displacement. remaining_m is the original
controller goal minus control_x_m. These can differ if raw odom was not zero
at the marked start. pose_valid and odom_age_ms make missing/old pose visible.
data_valid also reflects odom/association quality, but is a monitoring field
and does not add a new stopping condition.

The risk label describes the original region/activity branch, not predicted
collision probability. The reserved conflict distance/time fields are null.
World y/yaw are wheel-odometry estimates and do not independently measure slip.
No automatic steering correction is enabled.

## State return and checks

The controller publishes the actual state and exact cmd_vx to /vehicle_b/status
each tick. The relay forwards it at 10 Hz with its controller age. A marks old
controller data STALE even if relay UDP keeps arriving. Same-session duplicate
or old sequences cannot refresh freshness.

```bash
ros2 topic echo /vehicle_b/status
python3 -m unittest discover -s vehicle_b/tests -p 'test_*.py'
python3 -m unittest discover -s vehicle_a/tests -p 'test_*.py'
```

Offline tests use a substituted ROS boundary and real localhost UDP. A direct
comparison against the original GitHub control_loop covered 2,352 input
combinations with identical velocity results. Physical ROS/driver delivery
and braking still require hardware testing. Ctrl+C publishes zero velocity.
