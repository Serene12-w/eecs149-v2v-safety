"""Publish the radar computer's UDP snapshots as a ROS 2 topic on the Pi."""

import argparse
import json
import math
import socket
import time


def accept_packet(payload, previous):
    try:
        message = json.loads(payload)
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError("Invalid JSON") from exc
    if (not isinstance(message, dict) or message.get("version") != 2 or
            message.get("frame_id") != "world_b_start" or
            not isinstance(message.get("session_id"), str) or
            type(message.get("seq")) is not int or message["seq"] < 0 or
            type(message.get("fn")) is not int or
            message["fn"] < 0 or
            type(message.get("ts")) not in (int, float) or not math.isfinite(message["ts"]) or
            type(message.get("sensor_epoch")) is not int or message["sensor_epoch"] < 0 or
            type(message.get("association_valid")) is not bool or
            not isinstance(message.get("tracks"), list)):
        raise ValueError("Invalid radar snapshot")
    for track in message["tracks"]:
        if (not isinstance(track, dict) or type(track.get("id")) is not int or
                track["id"] < 0 or
                "pos" not in track or
                (track.get("pos") is not None and
                 (not isinstance(track["pos"], list) or len(track["pos"]) != 2)) or
                not isinstance(track.get("vel"), list) or len(track["vel"]) != 2 or
                not all(type(v) in (int, float) and math.isfinite(v)
                        for v in (track["pos"] or []) + track["vel"]) or
                not isinstance(track.get("activity"), str) or
                not isinstance(track.get("tracking"), str) or
                track["tracking"] not in {"TENTATIVE", "OBSERVED", "WEAK", "COASTING", "AMBIGUOUS", "LOST", "EXITED"} or
                not isinstance(track.get("confidence"), dict) or
                not isinstance(track["confidence"].get("presence"), str) or
                track["confidence"].get("presence") not in {"confirmed", "uncertain", "tentative"} or
                any(track.get(key) is not None and
                    (type(track[key]) not in (int, float) or not math.isfinite(track[key]) or track[key] < 0)
                    for key in ("age_ms", "uncertainty_m"))):
            raise ValueError("Invalid track")
    if len({t["id"] for t in message["tracks"]}) != len(message["tracks"]):
        raise ValueError("Duplicate track ID")
    state = (message["session_id"], message["seq"])
    if previous and state[0] == previous[0] and state[1] <= previous[1]:
        raise ValueError("Old radar snapshot")
    return message, state


def main():
    parser = argparse.ArgumentParser(description="Radar UDP to ROS 2 bridge")
    parser.add_argument("--udp-port", type=int, default=5005)
    parser.add_argument("--topic", default="/pedestrian/tracks")
    args = parser.parse_args()

    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    class RadarBridge(Node):
        def __init__(self):
            super().__init__("radar_udp_bridge")
            self.publisher = self.create_publisher(String, args.topic, 1)
            self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp.bind(("0.0.0.0", args.udp_port))
            self.udp.setblocking(False)
            self.previous = None
            self.create_timer(0.02, self.poll)

        def poll(self):
            latest = None
            for _ in range(256):
                try:
                    payload, _ = self.udp.recvfrom(65535)
                except BlockingIOError:
                    break
                try:
                    message, self.previous = accept_packet(payload, self.previous)
                except (ValueError, TypeError, OverflowError) as exc:
                    self.get_logger().warn(f"Dropped radar packet: {exc}")
                    continue
                message["bridge_received_monotonic"] = time.monotonic()
                latest = message
            if latest is not None:
                self.publisher.publish(String(data=json.dumps(latest, allow_nan=False, separators=(",", ":"))))

        def close(self):
            self.udp.close()

    rclpy.init()
    node = RadarBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
