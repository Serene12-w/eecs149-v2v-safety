# Vehicle A: stationary radar → UDP → ROS 2

This folder is for the real IWR6843ISK and Kobuki demonstration. It does not
change the software simulation. Radar A is fixed; B starts at the world origin
and drives toward the crossing.

## Current implementation

- `ti_radar_sender.py` reads TI UART frames, target lists, compressed point
  cloud (TLV 1020), and point-to-target indexes (TLV 1011).
- `radar_pipeline.py` matches indexes in frame `n+1` to points in frame
  `n`. Missing indexes, unequal lengths, skipped frame numbers, or a gap
  over 0.25 s make point support **unavailable**, not zero.
- New tracks need at least five of the last ten frames with 15 or more
  associated points and a point median within 0.40 m of the predicted track
  location. Confirmed tracks can be OBSERVED, WEAK (1–14 consistent points),
  COASTING, AMBIGUOUS, LOST, or EXITED.
- A confirmed moving track is predicted for at most 0.5 s when observations
  disappear. After 1 s it becomes LOST and remains uncertain. EXITED requires
  supported outward motion beyond the experiment area plus 0.15 m for 0.30 s.
- The terminal shows world position, velocity, states, point count, age, and
  UDP bytes. UDP contains **track summaries only**, never the point cloud.
- `pi_status_receiver.py` receives Vehicle B's controller status on UDP 5006
  in a background thread. The sender shows state, risk, reason, world x/y,
  yaw, commanded/measured speed and world lateral velocity in the same terminal.
- The bridge, safety FSM and Kobuki ROS nodes live in [`../vehicle_b`](../vehicle_b/README.md).
- When enabled, an experimental MARS worker keeps only the latest associated
  point cloud, batches up to two live TI tracks, and overlays a separately
  smoothed 19-joint pose for each person in the dashboard's 3D panel.  It can
  accumulate three motion-compensated clouds, anchors each pose horizontally
  to the TI target, and briefly holds the last valid pose across sparse or
  implausible frames.  The poses are visualization-only and are never included
  in Vehicle B's UDP message.

## Coordinates and calibration

The fixed world frame starts at B's initial center: `+X` is B's initial
forward direction (up in the final diagram), `+Y` is B's left. Radar A is
`(2.50,-0.80) m`; crossing center C is `(2.00,0) m`. Radar-local `+x`
points right of the radar's own forward direction, and `+y` points forward.
The sender transforms target **position and velocity** into the world frame.

`--heading-deg` measures radar forward direction counterclockwise from
world `+X`. Aiming exactly at C gives about 122° on the diagram, while the
walking replay suggested about 141° if the path followed the marked lines.
Neither is a final measured installation angle. The dashboard suggests
122° until you enter the measured angle. Height and tilt come from
`sensorPosition` in the exact cfg sent
to the radar. The current cfg has `sensorPosition 1.5 0 15`.

The initial experiment bounds are `x=[-0.30,2.80]` and
`y=[-1.20,1.20]` meters. Override them with `--x-min`, `--x-max`,
`--y-min`, and `--y-max` after measuring the site. Replays saved by the
TI Visualizer may have display-transformed positions; this sender uses raw
UART instead.

## Start

Connect the radar computer and Pi to the same reachable Wi-Fi network.
Close TI Visualizer before opening the serial ports.

### Raspberry Pi

Get the Pi's IP address with:

```bash
hostname -I
```

From the project root, run:

```bash
source /opt/ros/humble/setup.bash
python3 -m vehicle_b.pi_ros_bridge --udp-port 5005
```

Use the ROS 2 distribution actually installed on the Pi.
For vehicle feedback, also start the controller and status sender as shown
in the [Vehicle B instructions](../vehicle_b/README.md#run).

### Windows radar computer

From the `eecs149-v2v-safety` project root:

```powershell
python -m pip install pyserial PySide6 numpy tensorflow "matplotlib>=3.5"
python -m serial.tools.list_ports
python vehicle_a/ti_radar_sender.py
```

The first launch opens connection settings. Blank fields use COM3 (CLI),
COM4 (data), 0.0.0.0 for both IP fields and 122°.
Local IP uses automatic routing. With Vehicle B IP set to 0.0.0.0, the
dashboard accepts valid telemetry from any source and disables radar sending.
Enter the Pi's actual IP to filter telemetry and enable **Send to B**.
Save to connect and reuse
`vehicle_a/config/connection.local.json` on subsequent launches. Use
**Settings** to edit or reconnect. Saving restarts the sender and reconfigures
the radar. Command-line values override saved fields for that run.

- Select **Send to B** in the state machine panel to stream current radar
  tracks. **Pause UDP** keeps the local display and B telemetry running.
  The dashboard starts paused, including after saving Settings. Leave sending
  enabled across B restarts if its IP stays the same. The button indicates
  local sending, not delivery. Terminal-only mode (`--no-gui`) sends automatically.
- **MARS Off** beside **Refresh Radar** enables the experimental skeleton
  overlay. It starts off. The model loads in the background on the first
  associated cloud. Select **MARS On** to hide the skeleton and stop new
  inference. The loaded model stays in memory until radar restart.
- **Refresh Radar** clears the current tracks and pose history, resets the
  3D view and reopens the configured serial ports. The dashboard retries
  after a disconnect or sustained frame timeout, waiting two seconds between
  attempts. If Windows assigns different ports, update **Settings**.
  After refresh or reconnection, select **Send to B** to resume streaming.
  B telemetry stays open. By default, absent confirmed IDs expire after
  five seconds and disappear from both the log and UDP snapshots.
- Select **Day** or **Night** to switch colors without reconnecting. The
  dashboard remembers the last choice and defaults to Night on first launch.
- The map draws the start, radar direction, B's odometry and filtered tracks.
  Road markings and the direction sector are illustrative. Missing or stale
  poses hide B. The **5 s projection** assumes a fixed yaw and command
  speed for five seconds, matching the simulation in `v2v/risk.py`. It
  disappears at STOP, when stationary, or if pose, yaw or command speed
  is unavailable. The overlay has no effect on driving decisions.
- The state diagram highlights B's reported state. A stale relay or controller
  clears the highlight. Data quality is shown separately.
- The 3D view applies `sensorPosition 1.5 0 15` from the supplied cfg to both
  points and TI targets. Z is height above the floor. The map additionally
  applies world yaw and position. The radar view expands as needed to fit
  incoming points at default zoom. Drag to rotate, scroll to zoom and
  double-click to reset. A frame gap over
  `--max-frame-gap` clears old radar data. The point cloud stays on A.

Close the window or press Ctrl+C to stop. For terminal-only operation without
PySide6 or saved settings, pass `--no-gui` and all four connection arguments.

### Record an experiment on A

Install `matplotlib>=3.5` in the dashboard Python environment. Set the Pi IP and
radar calibration first. Select **Record** in Site map, then **Send to B**
when ready. B can start later. Check that the **B** packet count increases.
**Pause UDP** and radar retries do not end a recording. **Stop & Save** ends
logging only and leaves sending unchanged. Closing the window (including Save
in Settings) also finishes the run. Wait for **Saved** before opening the PNG.
Hover over Record or check the terminal for the output directory.

Each run creates `vehicle_a/experiments/<timestamp>/`. Times are seconds from
Record on A's high-resolution clock, including the period before sending.

- `events.csv` records recording boundaries and UDP toggles.
- `vehicle.csv` contains one row per accepted B packet, including world pose,
  measured and commanded forward velocity (m/s), state, risk, reason, age,
  sequence numbers and the complete status JSON. Check for stale controllers,
  invalid poses and gaps in relay sequence numbers. A cannot recover lost UDP
  packets or measure the exact physical brake time from reception timestamps.
- `tracks.csv` contains one row per processed track with world coordinates (m),
  velocity (m/s), tracking state, position source and whether A sent the frame.
- `clouds.jsonl` has one entry per processed radar frame, even with no tracks or
  MARS off. Points are decoded sensor-local `[x_m, y_m, z_m, doppler_mps, snr_db]`.
  `null` means no cloud TLV and `[]` means zero points. Use session, sensor epoch
  and frame number together. Indexes refer to the **previous** cloud when
  `association_frame` is present. Mount values are radar world X/Y, heading,
  height, azimuth tilt and elevation tilt (meters and degrees).
- `response.png` plots pedestrian Y, risk, speed and control. The shaded band
  is the Y extent only. Zone entry uses the first observed or weak outside-to-inside
  transition for the same track in 1.50 < X < 2.40 m and |Y| < 0.75 m.
  This marks geometric entry, not walking onset. Pedestrian STOP marks the first
  live STOP reported for a pedestrian reason. Startup timeouts and goal stops
  are excluded from that marker. Missing events are marked unobserved.

### Ubuntu radar computer

From the project root:

```bash
python3 -m pip install pyserial
python3 -m serial.tools.list_ports
python3 -m vehicle_a.ti_radar_sender --no-gui --cli-port /dev/ttyACM0 --data-port /dev/ttyACM1 --pi-ip 172.20.10.2 --heading-deg 122
```

Replace the example device names after identifying the CLI and data ports.

### Radar configuration

The default radar configuration file is included in the repository:

`vehicle_a/config/ISK_6m_default.cfg`

The sender automatically resolves the configuration path relative to
`ti_radar_sender.py`, so no machine-specific absolute path is required.
The same default configuration works on both Windows and Ubuntu.

To use a different configuration file, specify `--cfg PATH`.

Default baud rates:

- CLI port: 115200
- Data port: 921600

122° is the diagram angle when A faces the crossing center; the earlier
141° walking-data estimate is also provisional. Measure the actual installation.
The sender expects positive yaw from world +X toward +Y.

### Monitoring and filtering options

- `--print-every 10`: reduce terminal output.
- `--local-ip`: bind radar UDP and status reception to the local WLAN IP.
  Default `0.0.0.0` uses normal routing. IPs in examples must be replaced.
- `--status-port 5006`, `--status-timeout 1.0`: status listening port and stale threshold.
- `--confirm-points`: adjust the point support threshold (default: 15).
- `--gate-m`: adjust the spatial consistency threshold (default: 0.40 m).
- `--coast-duration`: adjust the track loss threshold (default: 1.0 s).
- `--exit-buffer-m`: adjust the ROI exit buffer (default: 0.15 m).
- `--exit-duration`: adjust the exit confirmation time (default: 0.30 s).
- `--max-frame-gap`: adjust the maximum valid frame interval (default: 0.25 s).
- `--no-mars`: run the dashboard without loading TensorFlow or the experimental
  MARS model.  By default the model is read from
  `eecs149-v2v/MARS/model/MARS.h5`; override it with `--mars-model PATH`.
- `--mars-max-tracks`: maximum simultaneous pose overlays (default: 2).
- `--mars-track-id`: optionally pin the overlay to one target ID instead of
  automatically choosing the two tracks with the most associated points.
- `--mars-smooth-window`: median pose window (default: 5 frames).
- `--mars-accumulation-frames`: associated point-cloud frames combined after
  TI-center motion compensation (default: 3).
- `--mars-hold-seconds`: maximum time to retain a valid pose through sparse,
  invalid, or abruptly flipped predictions (default: 0.30 s).
- `--mars-jump-threshold-m`: maximum accepted one-frame relative joint change
  before the previous pose is held (default: 0.60 m).

Press Ctrl+C to stop the sender.
Stop old status receivers before starting this sender (they share port 5006).
Vehicle B must target the Windows WLAN IP, not its own IP. `CAR WAITING` means
no valid packet yet; `CAR STALE` means network silence or stale controller
data from the relay. `received_age` is local receive age, not network latency.
Radar and car summaries are latest independent samples, not synchronized poses.

On the Pi, monitor the forwarded JSON messages with:

```bash
ros2 topic echo /pedestrian/tracks
```

WSL can also be used to run the unit tests without physical radar access.

## UDP contract, version 2

Each valid radar frame produces one UTF-8 JSON datagram. Example:

```json
{
  "version": 2, "session_id": "a1b2c3d4e5f6", "seq": 42,
  "fn": 546, "ts": 1796455966.008, "frame_id": "world_b_start",
  "sensor_epoch": 0, "association_valid": true,
  "tracks": [{
    "id": 0, "pos": [2.0, 0.1], "vel": [-0.05, 0.0],
    "speed_mps": 0.05, "activity": "STATIONARY",
    "last_activity": "STATIONARY", "speed_change": "STEADY",
    "tracking": "WEAK",
    "confidence": {
      "presence": "confirmed", "support": "weak", "identity": "stable"
    },
    "support_points": 3, "age_ms": 0, "uncertainty_m": 0.4,
    "position_source": "weak"
  }]
}
```

`ts` is the radar computer's UNIX receive time, not radar acquisition time.
`pos` and `vel` use world meters and meters/second. Confidence values are
**text labels, not calibrated probabilities**. A valid empty scene has
`"tracks":[]`; a UART failure sends no packet. On the Pi, use the **Pi's
receive clock** for network-staleness detection. A rising `sensor_epoch`
means the radar frame counter restarted. The current B controller preserves
the original region/activity decisions, including ignoring LOST targets;
it does not add a reset latch or occupancy-memory stop. See the
[current B policy](../vehicle_b/README.md#original-control-rules).

Activity uses the median planar speed over the last 0.30 s of supported
frames: STATIONARY ≤0.10 m/s, SLOW_MOVING (0.10,0.40] m/s, MOVING >0.40 m/s.
STATIONARY needs 0.70 s; motion transitions need 0.30 s; STARTING displays
for 0.50 s. Dropout or ambiguity yields activity UNKNOWN while preserving
`last_activity`. These are first-pass thresholds, not validated posture or
probability classifications. The speed-change label uses a provisional
0.15 m/s difference between adjacent smoothing windows, adjustable with
`--trend-delta-mps`.

## Check

```powershell
python -m unittest discover -s vehicle_a/tests -p 'test_*.py'
```

To repeat the offline comparison against the four local xWR6843 recording
sets, run the following from the project root with TI's bundled Python.

```powershell
C:\ti\prople_tracking_3D\python310\python.exe -B -m vehicle_a.tests.check_ti_replay C:\ti\prople_tracking_3D
```

The check recovers quantized values from the JSON snapshots, reconstructs
the relevant TLVs, and compares the local decoder and mounted coordinates
with TI's parser and rotation. It skips ZIP duplicates and sends no packets.
The recordings contain both raw and already transformed frames. They do
not include original UART bytes or ground truth for detection accuracy.
Live serial throughput, Wi-Fi timing and vehicle behavior require hardware tests.
