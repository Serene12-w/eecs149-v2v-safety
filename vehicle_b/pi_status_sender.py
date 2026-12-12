"""Forward the controller's actual decision; never infer a second safety state."""

import json
import math
import socket
import time
from uuid import uuid4

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class PiStatusSender(Node):
    def __init__(self):
        super().__init__("pi_status_sender")
        target_ip = self.declare_parameter("target_ip", "172.20.10.4").value
        target_port = self.declare_parameter("target_port", 5006).value
        local_ip = self.declare_parameter("local_ip", "0.0.0.0").value
        self.timeout = self.declare_parameter("controller_timeout", .5).value
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("controller_timeout must be finite and positive")
        self.target_addr = (target_ip, target_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((local_ip, 0))
        self.sock.setblocking(False)
        self.latest = self.received = None
        self.seq, self.session_id = 0, uuid4().hex[:12]
        self.create_subscription(String, "/vehicle_b/status", self.status_callback, 1)
        self.create_timer(.1, self.timer_cb)
        self.get_logger().info(f"Controller status UDP -> {target_ip}:{target_port} (10 Hz)")

    def status_callback(self, msg):
        try:
            data = json.loads(msg.data)
            if (not isinstance(data, dict) or
                    data.get("source") != "kobuki_pi" or data.get("frame_id") != "world_b_start" or
                    not isinstance(data.get("state"), str) or
                    type(data.get("seq")) is not int or data["seq"] < 0 or
                    not isinstance(data.get("session_id"), str) or not data["session_id"] or
                    data.get("state") not in {"NORMAL", "SLOW", "STOP"}):
                raise ValueError("Invalid controller status")
            numbers = (data["distance_m"], data["remaining_m"], data["pose"]["x"],
                       data["pose"]["y"], data["velocity"]["actual_vx"], data["velocity"]["cmd_vx"])
            if not all(type(v) in (int, float) and math.isfinite(v) for v in numbers):
                raise ValueError("Invalid controller measurements")
            json.dumps(data, allow_nan=False)
            if (self.latest is not None and data["session_id"] == self.latest["session_id"] and
                    data["seq"] <= self.latest["seq"]):
                raise ValueError("Old controller status")
            self.latest, self.received = data, time.monotonic()
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=1.0)

    def timer_cb(self):
        if self.latest is None:
            return
        age = time.monotonic()-self.received
        self.seq += 1
        payload = {**self.latest, "controller_seq": self.latest["seq"],
                   "controller_session_id": self.latest["session_id"],
                   "seq": self.seq, "session_id": self.session_id,
                   "controller_age_ms": round(age*1000), "controller_stale": age > self.timeout}
        try:
            self.sock.sendto(json.dumps(payload, allow_nan=False, separators=(",", ":")).encode(), self.target_addr)
        except OSError as exc:
            self.get_logger().warning(f"Status UDP failed: {exc}", throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = PiStatusSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
