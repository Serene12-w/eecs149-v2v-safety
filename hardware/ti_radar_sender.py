"""Filter live TI 3D People Tracking frames and send world-frame tracks by UDP."""

import argparse
import json
import math
from pathlib import Path
import socket
import struct
import time
from uuid import uuid4

from .radar_pipeline import RadarProcessor


MAGIC = b"\x02\x01\x04\x03\x06\x05\x08\x07"
HEADER = struct.Struct("<8s8I")
TLV = struct.Struct("<II")
TARGET = struct.Struct("<I27f")
POINT_UNITS = struct.Struct("<5f")
COMPRESSED_POINT = struct.Struct("<bbhHH")
DEFAULT_CFG = Path(__file__).resolve().parent / "config" / "ISK_6m_default.cfg"

def read_exact(port, size):
    result = bytearray()
    while len(result) < size:
        chunk = port.read(size - len(result))
        if not chunk:
            raise TimeoutError("Incomplete radar frame")
        result.extend(chunk)
    return bytes(result)


def read_frame(port):
    window = b""
    while window != MAGIC:
        byte = port.read(1)
        if not byte:
            raise TimeoutError("No radar data")
        window = (window + byte)[-len(MAGIC):]
    header = MAGIC + read_exact(port, HEADER.size - len(MAGIC))
    total_length = HEADER.unpack(header)[2]
    if not HEADER.size <= total_length <= 1_000_000:
        raise ValueError("Invalid radar frame length")
    return header + read_exact(port, total_length - HEADER.size)


def parse_frame(packet):
    if len(packet) < HEADER.size:
        raise ValueError("Short radar frame")
    magic, _, total_length, _, frame_num, _, _, num_tlvs, _ = HEADER.unpack_from(packet)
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
                elev, azim, _, rng, snr = COMPRESSED_POINT.unpack_from(packet, pos)
                elevation, azimuth = elev*units[0], azim*units[1]
                radius = rng*units[3]
                xyz_snr = (radius*math.sin(azimuth)*math.cos(elevation),
                           radius*math.cos(azimuth)*math.cos(elevation),
                           radius*math.sin(elevation), snr*units[4])
                if not all(map(math.isfinite, xyz_snr)):
                    raise ValueError("Nonfinite radar point")
                points.append(xyz_snr)
        elif kind == 1011:  # These IDs refer to the PREVIOUS frame's points.
            indexes = list(packet[offset:offset+length])
        offset += length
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


def send_cfg(cli, path):
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("%"):
            continue
        time.sleep(0.03)
        cli.write((line + "\n").encode("ascii"))
        first, second = cli.readline(), cli.readline()
        if not first or b"Error" in first + second or b"error" in first + second:
            raise RuntimeError(f"Radar rejected cfg line: {line!r}: {first + second!r}")


def main():
    parser = argparse.ArgumentParser(description="Live TI 3D People Tracking UDP sender")
    parser.add_argument("--cli-port", required=True, help="Radar configuration COM port")
    parser.add_argument("--data-port", required=True, help="Radar data COM port")
    parser.add_argument("--pi-ip", required=True, help="Raspberry Pi Wi-Fi IP address")
    parser.add_argument("--cfg", type=Path, default=DEFAULT_CFG)
    parser.add_argument("--udp-port", type=int, default=5005)
    parser.add_argument("--cli-baud", type=int, default=115200)
    parser.add_argument("--data-baud", type=int, default=921600)
    parser.add_argument("--radar-x", type=float, default=2.50, help="Radar X in fixed world frame (m)")
    parser.add_argument("--radar-y", type=float, default=-0.80, help="Radar Y in fixed world frame (m)")
    parser.add_argument("--heading-deg", type=float, required=True,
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
    args = parser.parse_args()
    if args.print_every < 1:
        parser.error("--print-every must be positive")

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

    session_id = uuid4().hex[:12]
    sequence = 0
    with serial.Serial(args.cli_port, args.cli_baud, timeout=0.6) as cli, \
         serial.Serial(args.data_port, args.data_baud, timeout=0.6) as data, \
         socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        send_cfg(cli, args.cfg)
        print(f"Radar started; UDP -> {args.pi_ip}:{args.udp_port}; session={session_id}", flush=True)
        print(f"W origin=B start, +X=B forward, +Y=B left; "
              f"A=({args.radar_x:.2f},{args.radar_y:.2f})m yaw={args.heading_deg:.1f}deg; "
              f"ROI=({args.x_min},{args.x_max},{args.y_min},{args.y_max})m; "
              f"mount=({height},{azimuth},{elevation})", flush=True)
        while True:
            try:
                frame_num, tracks, points, indexes = parse_frame(read_frame(data))
            except (TimeoutError, ValueError) as exc:
                print(f"Skipped frame: {exc}", flush=True)
                continue  # No packet means lost sensor data, not an empty scene.
            processed = processor.process(frame_num, tracks, points, indexes, time.monotonic())
            message = make_message(session_id, sequence, frame_num,
                                   time.time(), processed)
            payload = json.dumps(message, allow_nan=False, separators=(",", ":")).encode("utf-8")
            udp.sendto(payload, (args.pi_ip, args.udp_port))
            sequence += 1
            if sequence % args.print_every == 0:
                print(format_status(sequence, frame_num, processed, len(payload)), flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Stopped radar sender")
