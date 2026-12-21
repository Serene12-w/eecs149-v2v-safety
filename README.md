# Collaborative Vehicular Perception: Radar-Based Infrastructure-to-Vehicle Pedestrian Awareness

**EECS 149 · Fall 2026 · Group 14**  
Xinyue Zhang · Ke Geng · Katrina Zhu

A parked van can hide a pedestrian from an approaching vehicle. Our
**infrastructure-to-vehicle (I2V)** prototype gives the vehicle a second
view of the crossing through a fixed roadside mmWave radar.

The roadside station (Station A, `vehicle_a/`) checks TI radar tracks
against the point cloud and uses short-term prediction to bridge brief
gaps in detection. It sends pedestrian positions, velocities, and motion
labels over Wi-Fi to a Kobuki robot (Vehicle B). A ROS 2 controller on
the robot uses these tracks and wheel odometry to set its speed at 20 Hz.
The robot reports its pose, speed, and control state back to Station A.

In one indoor trial, the robot slowed when a pedestrian entered the
crossing. When the pedestrian accelerated, the controller commanded
zero speed. Station A received the first `SLOW` and `STOP` reports 165 ms
and 374 ms after entry, respectively. These intervals include processing,
sampling, and Wi-Fi feedback. Neither measures time to a complete stop.

[Hardware](#hardware) · [Dashboard](#dashboard) · [ROS 2 topics](#ros-2-topics) · [Reproduce the demo](#reproduce-the-demo) · [Simulation](#simulation) · [Tests](#tests)

## Hardware

| Component | Role |
| --- | --- |
| [TI IWR6843ISK](https://www.ti.com/tool/IWR6843ISK) mmWave radar | Runs TI's 3D People Tracking firmware and streams point clouds and tracked targets over USB/UART |
| Windows computer (Station A) | Configures the radar, filters tracks, transforms coordinates, and runs the PySide6 dashboard |
| Raspberry Pi 4 (Vehicle B) | Runs the ROS 2 bridge, speed controller, and status relay |
| Kobuki mobile base | Executes velocity commands and reports wheel odometry |
| Shared Wi-Fi network | Carries pedestrian tracks to B and robot telemetry back to A |

## System architecture

```text
A · Radar → Track filter ── UDP 5005 ──► ROS 2 bridge → Controller → Kobuki · B
A · Dashboard ◄──────────── UDP 5006 ─── Status relay ← Controller ← Odometry · B
```

[Station A](vehicle_a/README.md) checks each target against its associated
radar points and sends a JSON snapshot of tracks in the robot's starting
frame. Point clouds stay on A. The optional MARS pose overlay runs locally
and has no effect on driving decisions.

[Vehicle B](vehicle_b/README.md) makes the speed decision on the Pi.
The status relay sends the controller's decision and odometry back to A
at 10 Hz so the dashboard can show commanded and measured speed together.
See the [UDP protocol](docs/real_hardware_protocol.md) for fields and units.

### Dashboard

<a href="docs/images/crosswalk-monitor.png"><img src="docs/images/crosswalk-monitor.png" width="720" alt="Crosswalk monitor showing two radar tracks on the site map, Vehicle B in NORMAL at 0.26 m/s, and the 3D point cloud"></a>

The blue line on the map shows where B would travel over five seconds at
its current heading and commanded speed. The right panel shows B's reported
state and measured speed above the live radar point cloud.

### ROS 2 topics

All four topics run on Vehicle B. The two network-facing nodes handle UDP,
so the radar computer can run without ROS 2.

| Default topic | Message type | Publisher → subscriber | Payload |
| --- | --- | --- | --- |
| `/pedestrian/tracks` | `std_msgs/msg/String` | `radar_udp_bridge` → `kobuki_crosswalk_controller` | Latest accepted JSON snapshot with track IDs, positions, velocities, and motion labels |
| `/odom` | `nav_msgs/msg/Odometry` | Kobuki driver → `kobuki_crosswalk_controller` | Pose and measured velocity |
| `/commands/velocity` | `geometry_msgs/msg/Twist` | `kobuki_crosswalk_controller` → Kobuki driver | Forward speed in `linear.x` at 20 Hz |
| `/vehicle_b/status` | `std_msgs/msg/String` | `kobuki_crosswalk_controller` → `pi_status_sender` | JSON with state, reason, pose, and speeds at 20 Hz |

### Speed control

The [controller](vehicle_b/safety.py) checks for accepted tracks inside
`1.50 < x < 2.40` m and `-0.75 < y < 0.75` m. With the default settings,
it applies the first matching rule below.

| Condition | State | Commanded speed |
| --- | --- | --- |
| No radar update yet, or the last update is over 0.5 s old | `STOP` | 0 m/s |
| Raw odometry X reaches the 2.50 m goal | `STOP` | 0 m/s |
| A pedestrian in the crossing starts moving or accelerates | `STOP` | 0 m/s |
| Crossing occupied, more than 5 cm before the 1.50 m stop line | `SLOW` | Up to 0.15 m/s, decreasing on approach |
| Crossing occupied, within 5 cm of the line or past it | `STOP` | 0 m/s |
| Crossing clear | `NORMAL` | 0.30 m/s |

## Reproduce the demo

Clone the repository on both machines and connect them to the same Wi-Fi
network. Allow inbound UDP on port `5005` on B and `5006` on A.

```bash
git clone https://github.com/Serene12-w/eecs149-v2v-safety.git
cd eecs149-v2v-safety
```

### 1. Set up the radar

Texas Instruments provides the **3D People Tracking** firmware and the base
6 m configuration in [TI Radar Toolbox 4.30.00.06](https://www.ti.com/tool/download/RADAR-TOOLBOX/4.30.00.06).
Our project adds point-based track filtering, coordinate transforms, I2V
messaging, the dashboard, and the ROS 2 controller.

In the extracted toolbox, open
`source/ti/examples/Industrial_and_Personal_Electronics/People_Tracking/3D_People_Tracking/`.

1. Follow `docs/3d_people_tracking_user_guide.html` to flash
   `prebuilt_binaries/3D_people_track_6843_demo.bin` with TI UniFlash.
   Return the board to functional mode and power-cycle it.
2. Use the repository's [ISK_6m_default.cfg](vehicle_a/config/ISK_6m_default.cfg).
   We adapted TI's `chirp_configs/ISK_6m_default.cfg` for a 1.5 m mounting
   height instead of 2 m (`sensorPosition 1.5 0 15`). The sender loads this
   file automatically at startup.

### 2. Lay out the crossing

<a href="docs/images/experimental-setup.png"><img src="docs/images/experimental-setup.png" width="560" alt="Top view of the crossing, movable barrier, pedestrian path, radar and Kobuki, with the world, radar and robot coordinate frames"></a>

Mark B's start as `(0, 0)`, with +X forward and +Y to the left. Mark the
stop line at X = 1.50 m and the crossing center at `(2.00, 0)` m. Place the
radar at `(2.50, -0.80)` m or pass `--radar-x` and `--radar-y` to the sender.
Measure its heading counterclockwise from +X. Move the barrier until it
hides the approaching pedestrian from B while leaving A's view clear.

The world frame (W) stays fixed at B's starting pose. The robot frame (B)
moves with the Kobuki. In the radar frame (R), +Y points forward and +X
points right. Station A converts tracks from R to W before transmission.

### 3. Start Vehicle B

The Pi needs ROS 2 with `rclpy`, `std_msgs`, `nav_msgs`, `geometry_msgs`,
and a working Kobuki driver. Start the driver with B at the marked start.
Align or reset the driver's odometry. The dashboard uses the first valid
pose as its origin, but the stop line and goal use raw `/odom` X.

Open three terminals in the repository root. Source ROS 2 and the Kobuki
workspace in each. Run one command per terminal, replacing `172.20.10.4`
with **Station A's IP address**.

```bash
python3 -m vehicle_b.pi_ros_bridge --udp-port 5005
python3 -m vehicle_b.kobuki_controller
python3 -m vehicle_b.pi_status_sender --ros-args -p target_ip:=172.20.10.4
```

If the driver uses `/cmd_vel`, append `--ros-args -p cmd_topic:=/cmd_vel`
to the controller command. See [Vehicle B setup](vehicle_b/README.md#start).

### 4. Start Station A

Connect the radar to the Windows computer and close TI Visualizer to release
the serial ports. In PowerShell, run

```powershell
python -m pip install pyserial PySide6 numpy
python -m serial.tools.list_ports
python vehicle_a/ti_radar_sender.py
```

In **Settings**, enter the CLI port (115200 baud), data port (921600 baud),
measured heading, and **Vehicle B's IP address**. Save the settings.
The default B address `0.0.0.0` disables sending.
See [Station A setup](vehicle_a/README.md#start) for Linux, terminal-only
operation, and optional TensorFlow installation for MARS.

### 5. Verify the data flow

Before streaming, check that the dashboard shows radar tracks and B reports
`STOP` with reason `RADAR_STALE`. To monitor both topics during the demo,
run these commands in separate ROS 2 terminals on the Pi.

```bash
ros2 topic echo /vehicle_b/status
ros2 topic echo /pedestrian/tracks
```

Select **Send to B** when the test area is ready. **The robot can move
immediately if the crossing is clear.** Check the displayed state and speed
against the [control rules](#speed-control) as a pedestrian enters and leaves
the crossing. **Pause UDP** interrupts the track stream. After more than 0.5 s without
an update, B should report `RADAR_STALE` and command zero speed. Re-enable
sending after a radar reconnect or a settings change.

## Simulation

The [standalone simulation](eecs149-v2v/README.md) runs without hardware.
It uses localhost UDP and predicts trajectories to evaluate collision risk.
The physical robot uses the crossing and motion rules above.

From the repository root with Python 3.11 or newer, run

```bash
cd eecs149-v2v
python -m pip install -r requirements.txt
python -m v2v demo --scenario crossing --headless
```

Omit `--headless` for a visual replay. Try `safe` or `standing` for other scenarios.

## Tests

Run the offline tests from the repository root. The Vehicle B tests use a
simulated ROS 2 interface. The simulation tests require the dependencies above.

```bash
python -m unittest discover -s vehicle_a/tests
python -m unittest discover -s vehicle_b/tests
cd eecs149-v2v
python -m pytest -q
```
