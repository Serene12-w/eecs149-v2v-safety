"""Filter live TI 3D People Tracking frames and send world-frame tracks by UDP."""

import argparse
from contextlib import nullcontext
import json
import math
from pathlib import Path
import socket
import struct
import threading
import time
from uuid import uuid4

if __package__:
    from .radar_pipeline import RadarProcessor
    from .pi_status_receiver import PiStatusReceiver
else:
    from radar_pipeline import RadarProcessor
    from pi_status_receiver import PiStatusReceiver


MAGIC = b"\x02\x01\x04\x03\x06\x05\x08\x07"
HEADER = struct.Struct("<8s8I")
TLV = struct.Struct("<II")
TARGET = struct.Struct("<I27f")
POINT_UNITS = struct.Struct("<5f")
COMPRESSED_POINT = struct.Struct("<bbhHH")
DEFAULT_CFG = Path(__file__).resolve().parent / "config" / "ISK_6m_default.cfg"
DEFAULT_MARS_MODEL = (Path(__file__).resolve().parents[1] /
                      "eecs149-v2v" / "MARS" / "model" / "MARS.h5")

def read_exact(port, size, stop=None):
    result = bytearray()
    while len(result) < size:
        if stop is not None and stop.is_set():
            raise TimeoutError("Stopping")
        chunk = port.read(size - len(result))
        if not chunk:
            raise TimeoutError("Incomplete radar frame")
        result.extend(chunk)
    return bytes(result)


def read_frame(port, stop=None):
    window = b""
    while window != MAGIC:
        if stop is not None and stop.is_set():
            raise TimeoutError("Stopping")
        byte = port.read(1)
        if not byte:
            raise TimeoutError("No radar data")
        window = (window + byte)[-len(MAGIC):]
    header = MAGIC + read_exact(port, HEADER.size - len(MAGIC), stop)
    total_length = HEADER.unpack(header)[2]
    if not HEADER.size <= total_length <= 1_000_000:
        raise ValueError("Invalid radar frame length")
    return header + read_exact(port, total_length - HEADER.size, stop)


def parse_frame(packet):
    if len(packet) < HEADER.size:
        raise ValueError("Short radar frame")
    magic, _, total_length, _, frame_num, _, count, num_tlvs, _ = HEADER.unpack_from(packet)
    if magic != MAGIC or len(packet) != total_length or num_tlvs > 128:
        raise ValueError("Invalid radar frame header")
    tracks, points, indexes, offset = [], None, None, HEADER.size
    for _ in range(num_tlvs):
        if offset + TLV.size > len(packet):
            raise ValueError("Short TLV header")
        kind, length = TLV.unpack_from(packet, offset)
        offset += TLV.size
        if offset + length > len(packet):
            raise ValueError("Short TLV payload")
        if kind in (1010, 308):  # TI 3D target list types
            if length % TARGET.size:
                raise ValueError("Invalid target list length")
            for pos in range(offset, offset + length, TARGET.size):
                tid, x, y, z, vx, vy, vz, *_ = TARGET.unpack_from(packet, pos)
                if not all(map(math.isfinite, (x, y, z, vx, vy, vz))):
                    raise ValueError("Nonfinite radar target")
                tracks.append({"id": tid, "x_m": x, "y_m": y, "z_m": z,
                               "vx_mps": vx, "vy_mps": vy, "vz_mps": vz})
        elif kind == 1020:  # Compressed point cloud: units, then 8 bytes per point.
            if length < POINT_UNITS.size or (length-POINT_UNITS.size) % COMPRESSED_POINT.size:
                raise ValueError("Invalid compressed point cloud length")
            units = POINT_UNITS.unpack_from(packet, offset)
            if not all(map(math.isfinite, units)):
                raise ValueError("Nonfinite point units")
            points = []
            for pos in range(offset+POINT_UNITS.size, offset+length, COMPRESSED_POINT.size):
                elev, azim, doppler, rng, snr = COMPRESSED_POINT.unpack_from(packet, pos)
                elevation, azimuth = elev*units[0], azim*units[1]
                radius = rng*units[3]
                xyz_doppler_snr = (radius*math.sin(azimuth)*math.cos(elevation),
                                   radius*math.cos(azimuth)*math.cos(elevation),
                                   radius*math.sin(elevation), doppler*units[2],
                                   snr*units[4])
                if not all(map(math.isfinite, xyz_doppler_snr)):
                    raise ValueError("Nonfinite radar point")
                points.append(xyz_doppler_snr)
        elif kind == 1011:  # These IDs refer to the PREVIOUS frame's points.
            indexes = list(packet[offset:offset+length])
        offset += length
    if (offset+31)//32*32 != total_length or (count and count != len(points or ())):
        raise ValueError("Inconsistent radar packet length or point count")
    if len({t["id"] for t in tracks}) != len(tracks):
        raise ValueError("Duplicate target ID")
    return frame_num, tracks, points, indexes


def make_message(session_id, sequence, frame_num, timestamp_s, tracks):
    compact = []
    for item in tracks["tracks"]:
        compact.append({
            "id": item["id"], "pos": item["pos"], "vel": item["vel"],
            "speed_mps": item["speed_mps"], "activity": item["activity_state"],
            "last_activity": item["last_activity"],
            "speed_change": item["speed_change"],
            "tracking": item["tracking_state"], "confidence": item["confidence"],
            "support_points": item["support_points"],
            "age_ms": item["observation_age_ms"],
            "uncertainty_m": item["uncertainty_radius_m"],
            "position_source": item["position_source"],
        })
    return {"version": 2, "session_id": session_id, "seq": sequence,
            "fn": frame_num, "ts": timestamp_s,
            "frame_id": "world_b_start",
            "sensor_epoch": tracks["sensor_epoch"],
            "association_valid": tracks["association_valid"], "tracks": compact}


def select_mars_track_ids(tracks, indexes, max_tracks=2, pinned_track_id=None):
    """Choose the best-supported live TI tracks for optional pose display."""

    if max_tracks < 1:
        raise ValueError("max_tracks must be positive")
    support = {}
    for value in indexes or ():
        track_id = int(value)
        support[track_id] = support.get(track_id, 0) + 1
    live_ids = [int(track["id"]) for track in tracks]
    if pinned_track_id is not None:
        pinned_track_id = int(pinned_track_id)
        return ([pinned_track_id]
                if pinned_track_id in live_ids and support.get(pinned_track_id, 0)
                else [])
    order = {track_id: position for position, track_id in enumerate(live_ids)}
    candidates = [track_id for track_id in live_ids if support.get(track_id, 0)]
    candidates.sort(key=lambda track_id: (-support[track_id], order[track_id]))
    return candidates[:max_tracks]


def read_mount(path):
    mount = None
    for raw in path.read_text(encoding="utf-8").splitlines():
        parts = raw.split()
        if parts and parts[0] == "sensorPosition":
            if len(parts) != 4:
                raise ValueError("Expected sensorPosition HEIGHT AZIMUTH ELEVATION")
            mount = tuple(map(float, parts[1:]))
    if mount is None or not all(map(math.isfinite, mount)):
        raise ValueError("Missing or invalid sensorPosition in cfg")
    return mount


def format_status(sequence, frame_num, processed, packet_bytes):
    assoc = "ok" if processed["association_valid"] else "unavailable"
    line = (f"seq={sequence} fn={frame_num} assoc={assoc} "
            f"cloud={processed['cloud_points']} bytes={packet_bytes}")
    for track in processed["tracks"]:
        pos = track["pos"]
        where = "W=(?,?)" if pos is None else f"W=({pos[0]:.2f},{pos[1]:+.2f})"
        vx, vy = track["vel"]
        conf = track["confidence"]
        line += (f" | id={track['id']} {where} v=({vx:+.2f},{vy:+.2f})"
                 f" {track['tracking_state']}/{track['activity_state']}"
                 f" conf={conf['presence']}/{conf['support']}/{conf['identity']}"
                 f" pts={track['support_points']} age={track['observation_age_ms']}ms")
    return line if processed["tracks"] else line+" | no retained tracks"


def send_cfg(cli, path, stop=None):
    cli.reset_input_buffer()
    for raw in path.read_text(encoding="utf-8").splitlines():
        if stop is not None and stop.is_set():
            return
        line = raw.strip()
        if not line or line.startswith("%"):
            continue
        time.sleep(0.03)
        cli.write((line + "\n").encode("ascii"))
        echoed = False
        for _ in range(8):
            if stop is not None and stop.is_set():
                return
            reply = cli.readline()
            if not reply or b"error" in reply.lower():
                raise RuntimeError(f"Radar did not confirm {line!r}: {reply!r}")
            if echoed and reply.strip().lower() == b"done":
                break
            echoed |= line.encode("ascii") in reply
        else:
            raise RuntimeError(f"Missing Done for {line!r}")


def main():
    parser = argparse.ArgumentParser(description="Live TI 3D People Tracking UDP sender")
    parser.add_argument("--cli-port", help="Radar configuration COM port")
    parser.add_argument("--data-port", help="Radar data COM port")
    parser.add_argument("--pi-ip", help="Raspberry Pi Wi-Fi IP address")
    parser.add_argument("--no-gui", action="store_true", help="Run the terminal sender only")
    parser.add_argument("--cfg", type=Path, default=DEFAULT_CFG)
    parser.add_argument("--udp-port", type=int, default=5005)
    parser.add_argument("--local-ip", help="Local WLAN IP for outgoing radar UDP")
    parser.add_argument("--status-port", type=int, default=5006)
    parser.add_argument("--status-timeout", type=float, default=1.)
    parser.add_argument("--cli-baud", type=int, default=115200)
    parser.add_argument("--data-baud", type=int, default=921600)
    parser.add_argument("--radar-x", type=float, default=2.50, help="Radar X in fixed world frame (m)")
    parser.add_argument("--radar-y", type=float, default=-0.80, help="Radar Y in fixed world frame (m)")
    parser.add_argument("--heading-deg", type=float,
                        help="Radar forward yaw, degrees CCW from world +X; calibrate on site")
    parser.add_argument("--x-min", type=float, default=-0.30)
    parser.add_argument("--x-max", type=float, default=2.80)
    parser.add_argument("--y-min", type=float, default=-1.20)
    parser.add_argument("--y-max", type=float, default=1.20)
    parser.add_argument("--stationary-speed", type=float, default=0.10)
    parser.add_argument("--moving-speed", type=float, default=0.40)
    parser.add_argument("--speed-window", type=float, default=0.30)
    parser.add_argument("--stationary-duration", type=float, default=0.70)
    parser.add_argument("--motion-duration", type=float, default=0.30)
    parser.add_argument("--starting-duration", type=float, default=0.50)
    parser.add_argument("--confirm-points", type=int, default=15)
    parser.add_argument("--gate-m", type=float, default=0.40)
    parser.add_argument("--trend-delta-mps", type=float, default=0.15)
    parser.add_argument("--exit-buffer-m", type=float, default=0.15)
    parser.add_argument("--exit-duration", type=float, default=0.30)
    parser.add_argument("--coast-duration", type=float, default=1.0)
    parser.add_argument("--predict-duration", type=float, default=0.50)
    parser.add_argument("--max-frame-gap", type=float, default=0.25)
    parser.add_argument("--print-every", type=int, default=1, help="Print every N sent frames")
    parser.add_argument("--no-mars", action="store_true",
                        help="Disable experimental MARS pose overlay")
    parser.add_argument("--mars-model", type=Path, default=DEFAULT_MARS_MODEL)
    parser.add_argument("--mars-track-id", type=int,
                        help="Only overlay this TI target ID (default: auto-select)")
    parser.add_argument("--mars-max-tracks", type=int, default=2,
                        help="Maximum simultaneous MARS skeletons (default: 2)")
    parser.add_argument("--mars-smooth-window", type=int, default=5)
    parser.add_argument("--mars-accumulation-frames", type=int, default=3,
                        help="Point-cloud frames accumulated per pose (default: 3)")
    parser.add_argument("--mars-hold-seconds", type=float, default=0.30,
                        help="Hold the last valid pose through short gaps")
    parser.add_argument("--mars-jump-threshold-m", type=float, default=0.60,
                        help="Suppress larger single-frame relative joint jumps")
    args = parser.parse_args()
    if args.print_every < 1:
        parser.error("--print-every must be positive")
    if args.mars_max_tracks < 1:
        parser.error("--mars-max-tracks must be positive")
    if args.mars_accumulation_frames < 1:
        parser.error("--mars-accumulation-frames must be positive")
    if args.mars_hold_seconds < 0 or args.mars_jump_threshold_m <= 0:
        parser.error("MARS hold must be nonnegative and jump threshold positive")

    if args.no_gui:
        if args.pi_ip == "0.0.0.0":
            parser.error("--pi-ip must specify Vehicle B's actual IP address")
        if not (args.cli_port and args.data_port and args.pi_ip) or args.heading_deg is None:
            parser.error("--no-gui requires --cli-port, --data-port, --pi-ip and --heading-deg")
        with PiStatusReceiver(args.local_ip or "0.0.0.0", args.status_port, args.status_timeout,
                              expected_ip=args.pi_ip) as car:
            send_radar(args, car, threading.Event())
        return
    if __package__:
        from .dashboard import run_dashboard
    else:
        from dashboard import run_dashboard
    run_dashboard(args, PiStatusReceiver, send_radar)


def send_radar(args, car, stop, publish=None, send_enabled=None, mars_session=lambda: True, record=None):
    height, azimuth, elevation = read_mount(args.cfg)
    processor = RadarProcessor(
        args.radar_x, args.radar_y, args.heading_deg,
        (args.x_min, args.x_max, args.y_min, args.y_max),
        sensor_height=height, azimuth_tilt_deg=azimuth,
        elevation_tilt_deg=elevation, stationary_speed=args.stationary_speed,
        moving_speed=args.moving_speed, speed_window=args.speed_window,
        stationary_duration=args.stationary_duration,
        motion_duration=args.motion_duration,
        starting_duration=args.starting_duration, gate_m=args.gate_m,
        confirm_points=args.confirm_points, trend_delta_mps=args.trend_delta_mps,
        exit_buffer_m=args.exit_buffer_m, exit_duration=args.exit_duration,
        coast_duration=args.coast_duration, predict_duration=args.predict_duration,
        max_frame_gap=args.max_frame_gap)

    import serial  # Only the radar computer needs pyserial.

    mars_context = nullcontext(None)
    if not args.no_mars:
        try:
            if __package__:
                from .mars_pose import MarsPoseWorker
            else:
                from mars_pose import MarsPoseWorker
            mars_context = MarsPoseWorker(
                args.mars_model,
                smooth_window=args.mars_smooth_window,
                accumulation_frames=args.mars_accumulation_frames,
                hold_seconds=args.mars_hold_seconds,
                jump_threshold_m=args.mars_jump_threshold_m,
                session=mars_session,
            )
            print(f"Experimental MARS overlay enabled: {args.mars_model}", flush=True)
        except Exception as exc:
            print(f"MARS overlay disabled: {exc}", flush=True)

    session_id = uuid4().hex[:12]
    sequence = 0
    previous_mars_points = None
    with mars_context as mars, \
         serial.Serial(args.cli_port, args.cli_baud, timeout=0.6, write_timeout=1) as cli, \
         serial.Serial(args.data_port, args.data_baud, timeout=0.6) as data, \
         socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.bind((args.local_ip or "0.0.0.0", 0))
        send_cfg(cli, args.cfg, stop)
        if stop.is_set():
            return
        mode = "enabled" if send_enabled is None or send_enabled.is_set() else "paused"
        print(f"Radar started; UDP {mode} -> {args.pi_ip}:{args.udp_port}; session={session_id}", flush=True)
        print(f"W origin=B start, +X=B forward, +Y=B left; "
              f"A=({args.radar_x:.2f},{args.radar_y:.2f})m yaw={args.heading_deg:.1f}deg; "
              f"ROI=({args.x_min},{args.x_max},{args.y_min},{args.y_max})m; "
              f"mount=({height},{azimuth},{elevation})", flush=True)
        last_frame = time.monotonic()
        while not stop.is_set():
            try:
                frame_num, tracks, points, indexes = parse_frame(read_frame(data, stop))
            except (TimeoutError, ValueError) as exc:
                if stop.is_set():
                    return
                if publish is not None and time.monotonic()-last_frame >= max(2., args.max_frame_gap):
                    raise TimeoutError("No valid radar frames") from exc
                print(f"Skipped frame: {exc}\n{car.format_status()}", flush=True)
                continue  # No packet means lost sensor data, not an empty scene.
            if stop.is_set():
                return
            now = time.monotonic()
            capture_time = time.perf_counter()
            last_frame = now
            processed = processor.process(frame_num, tracks, points, indexes, now)
            token = mars_session()
            if token is not None and mars is not None:
                if (processed["association_valid"] and
                        previous_mars_points is not None):
                    track_ids = select_mars_track_ids(
                        tracks, indexes, args.mars_max_tracks,
                        args.mars_track_id)
                    track_centers = {
                        int(track["id"]): (track["x_m"], track["y_m"], track["z_m"])
                        for track in tracks if int(track["id"]) in track_ids
                    }
                    mars.submit(processed["association_frame_num"],
                                previous_mars_points, indexes, track_ids,
                                track_centers, token=token)
                else:
                    mars.submit(frame_num, (), (), (), token=token)
            previous_mars_points = points if token is not None else None
            if token is not None and not args.no_mars:
                processed["mars_session"] = token
                processed["mars_status"] = mars.status if mars else "MARS unavailable"
            if mars is not None and token is not None:
                poses = mars.latest(token)
                for pose in poses:
                    pose["joints"] = (None if pose["joints"] is None else
                                      [processor.mounted_xyz(*joint)
                                       for joint in pose["joints"]])
                if poses:
                    processed["mars_poses"] = poses
            sending = send_enabled is None or send_enabled.is_set()
            if sending:
                message = make_message(session_id, sequence, frame_num,
                                       time.time(), processed)
                payload = json.dumps(message, allow_nan=False, separators=(",", ":")).encode("utf-8")
                try:
                    udp.sendto(payload, (args.pi_ip, args.udp_port))
                    sequence += 1
                except OSError as exc:
                    processed["udp_failed"] = True
                    print(f"Radar UDP send failed: {exc}", flush=True)
            if record is not None:
                record("radar", capture_time, dict(session_id=session_id, frame=frame_num,
                    sensor_epoch=processed["sensor_epoch"], sent=sending and not processed.get("udp_failed", False),
                    association_frame=processed["association_frame_num"], indexes=indexes,
                    mount=[args.radar_x, args.radar_y, args.heading_deg, height, azimuth, elevation],
                    points=points, tracks=processed["tracks"]))
            if publish is not None:
                cloud = None if points is None else [
                    (*processor.mounted_xyz(*point[:3]), point[-1]) for point in points]
                targets = [(t["id"], *processor.mounted_xyz(t["x_m"], t["y_m"], t["z_m"]))
                           for t in tracks]
                publish((now, frame_num, cloud, targets, processed, height))
            if sending and not processed.get("udp_failed") and sequence % args.print_every == 0:
                print(format_status(sequence, frame_num, processed, len(payload)) +
                      "\n" + car.format_status(), flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Stopped radar sender")
