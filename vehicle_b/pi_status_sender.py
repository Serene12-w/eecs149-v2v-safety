#!/usr/bin/env python3
import json
import math
import socket
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


class PiStatusSender(Node):
    def __init__(self, target_ip="172.20.10.4", target_port=5006, target_dist=2.50):
        super().__init__("pi_status_sender")
        self.target_addr = (target_ip, target_port)
        self.target_dist = target_dist

        # 绑定树莓派 hotspot 网卡，确保走热点发给朋友
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("172.20.10.2", 0))

        self.start_x = None
        self.start_y = None
        self.curr_x = 0.0
        self.curr_y = 0.0
        self.yaw_deg = 0.0
        self.actual_vx = 0.0
        self.cmd_vx = 0.0
        self.seq = 0

        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)
        # 10 Hz 定时回传
        self.create_timer(0.1, self.timer_cb)

        self.get_logger().info(
            f"状态回传节点已启动 -> 目标 {target_ip}:{target_port} (10Hz)"
        )

    def odom_cb(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.start_x is None:
            self.start_x = x
            self.start_y = y
        self.curr_x = x
        self.curr_y = y
        self.actual_vx = msg.twist.twist.linear.x

        # 四元数转偏航角 (度)
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw_deg = math.degrees(math.atan2(siny_cosp, cosy_cosp))

    def cmd_cb(self, msg: Twist):
        self.cmd_vx = msg.linear.x

    def timer_cb(self):
        if self.start_x is None:
            distance_m = 0.0
            rel_x = 0.0
            rel_y = 0.0
            state = "WAITING_ODOM"
        else:
            rel_x = self.curr_x - self.start_x
            rel_y = self.curr_y - self.start_y
            distance_m = math.hypot(rel_x, rel_y)

            if distance_m >= self.target_dist:
                state = "FINISHED"
            elif self.cmd_vx > 0.01:
                state = "CRUISING"
            else:
                state = "STOPPED_OR_YIELDING"

        self.seq += 1
        payload = {
            "version": 1,
            "source": "kobuki_pi",
            "seq": self.seq,
            "ts": round(time.time(), 3),
            "state": state,
            "distance_m": round(distance_m, 3),
            "remaining_m": round(max(0.0, self.target_dist - distance_m), 3),
            "pose": {
                "x": round(rel_x, 3),
                "y": round(rel_y, 3),
                "yaw_deg": round(self.yaw_deg, 1),
            },
            "velocity": {
                "cmd_vx": round(self.cmd_vx, 3),
                "actual_vx": round(self.actual_vx, 3),
            },
        }

        try:
            self.sock.sendto(json.dumps(payload).encode("utf-8"), self.target_addr)
        except OSError as e:
            self.get_logger().warning(f"UDP 发送失败: {e}")


def main():
    rclpy.init()
    node = PiStatusSender(target_ip="172.20.10.4", target_port=5006, target_dist=2.50)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()