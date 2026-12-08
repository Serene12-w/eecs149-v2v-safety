# Real radar → UDP → ROS 2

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
- `pi_ros_bridge.py` publishes validated snapshots as `std_msgs/msg/String`
  on `/pedestrian/tracks`. Pi risk judgment and Kobuki speed control are not
  yet implemented in this folder.

## Coordinates and calibration

The fixed world frame starts at B's initial center: `+X` is B's initial
forward direction (up in the final diagram), `+Y` is B's left. Radar A is
`(2.50,-0.80) m`; crossing center C is `(2.00,0) m`. Radar-local `+x`
points right of the radar's own forward direction, and `+y` points forward.
The sender transforms target **position and velocity** into the world frame.

`--heading-deg` measures radar forward direction counterclockwise from
world `+X`. Aiming exactly at C gives about 122° on the diagram, while the
walking replay suggested about 141° if the path followed the marked lines.
Neither is a final measured installation angle; the argument is required at
startup. Height and tilt come from `sensorPosition` in the exact cfg sent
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
python3 -m hardware.pi_ros_bridge --udp-port 5005
```

Use the ROS 2 distribution actually installed on the Pi.

### Windows radar computer

From the `eecs149-v2v-safety` project root:

```powershell
python -m pip install pyserial
python -m serial.tools.list_ports
python -m hardware.ti_radar_sender --cli-port COM3 --data-port COM4 --pi-ip 192.168.1.42 --heading-deg 141
```

Replace the COM ports, Pi IP address, and radar heading with the actual
values measured at the experiment site.

### Ubuntu radar computer

From the project root:

```bash
python3 -m pip install pyserial
python3 -m serial.tools.list_ports
python3 -m hardware.ti_radar_sender --cli-port /dev/ttyACM0 --data-port /dev/ttyACM1 --pi-ip 192.168.1.42 --heading-deg 141
```

Replace the example device names after identifying the CLI and data ports.

### Radar configuration

The default radar configuration file is included in the repository:

`hardware/config/ISK_6m_default.cfg`

The sender automatically resolves the configuration path relative to
`ti_radar_sender.py`, so no machine-specific absolute path is required.
The same default configuration works on both Windows and Ubuntu.

To use a different configuration file, specify `--cfg PATH`.

Default baud rates:

- CLI port: 115200
- Data port: 921600

**141° is only a provisional walking-data estimate**, not a calibrated
installation angle. Measure the actual radar heading before the experiment.

### Monitoring and filtering options

- `--print-every 10`: reduce terminal output.
- `--confirm-points`: adjust the point support threshold (default: 15).
- `--gate-m`: adjust the spatial consistency threshold (default: 0.40 m).
- `--coast-duration`: adjust the track loss threshold (default: 1.0 s).
- `--exit-buffer-m`: adjust the ROI exit buffer (default: 0.15 m).
- `--exit-duration`: adjust the exit confirmation time (default: 0.30 s).
- `--max-frame-gap`: adjust the maximum valid frame interval (default: 0.25 s).

Press Ctrl+C to stop the sender.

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
means the radar frame counter restarted; treat the scene as unknown until
fresh tracks are confirmed. LOST is not automatic clearance to resume B.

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
python -m unittest discover -s hardware/tests -p 'test_*.py'
```

Tests cover binary parsing, delayed association, coordinate conversion,
confirmation, weak support, ambiguity, coasting, and exit. Two replay groups
were also checked offline after undoing Visualizer display transforms. Live
serial throughput, Wi-Fi timing, Pi ROS 2, and Kobuki still need hardware
testing.
