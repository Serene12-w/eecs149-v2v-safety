"""ROS 2 adapter: original speed policy, world-pose monitoring and status return."""

from dataclasses import fields
import json
import math
import time
from uuid import uuid4

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

if __package__:
    from .safety import SafetyConfig, VehicleSafetyController
else:
    from safety import SafetyConfig, VehicleSafetyController


class KobukiCrosswalkController(Node):
    def __init__(self):
        super().__init__("kobuki_crosswalk_controller")
        defaults = SafetyConfig()
        config = {f.name: self.declare_parameter(f.name, getattr(defaults, f.name)).value
                  for f in fields(defaults)}
        self.core = VehicleSafetyController(SafetyConfig(**config))
        cmd_topic = self.declare_parameter("cmd_topic", "/commands/velocity").value
        odom_topic = self.declare_parameter("odom_topic", "/odom").value
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 1)
        self.status_pub = self.create_publisher(String, "/vehicle_b/status", 1)
        self.create_subscription(String, "/pedestrian/tracks", self.tracks_callback, 1)
        self.create_subscription(Odometry, odom_topic, self.odom_callback, qos_profile_sensor_data)
        self.seq, self.session_id = 0, uuid4().hex[:12]
        self.last_state = None
        self.create_timer(0.05, self.control_loop)
        self.get_logger().info(f"Waiting for odometry and radar; command topic={cmd_topic}")

    def odom_callback(self, msg):
        try:
            pos, vel = msg.pose.pose.position, msg.twist.twist
            if not math.isfinite(pos.x):
                raise ValueError("Invalid odometry x")
            self.core.bot_x = pos.x  # Keep the original raw-x decision even if pose telemetry is invalid.
            q = msg.pose.pose.orientation
            norm = math.sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z)
            if not math.isfinite(norm) or norm < 1e-6:
                raise ValueError("Invalid odometry quaternion")
            w, x, y, z = q.w/norm, q.x/norm, q.y/norm, q.z/norm
            yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
            self.core.update_odometry(pos.x, pos.y, yaw, vel.linear.x, vel.linear.y,
                                      vel.angular.z, time.monotonic())
        except (ValueError, TypeError, OverflowError) as exc:
            self.get_logger().warning(f"Dropped odometry: {exc}", throttle_duration_sec=1.0)

    def tracks_callback(self, msg):
        try:
            self.core.update_tracks(json.loads(msg.data), time.monotonic())
        except (ValueError, TypeError, OverflowError) as exc:
            self.get_logger().warning(f"Dropped radar snapshot: {exc}", throttle_duration_sec=1.0)

    def control_loop(self):
        status = self.core.step(time.monotonic())
        command = Twist()
        command.linear.x = float(status["velocity"]["cmd_vx"])
        self.cmd_pub.publish(command)
        self.seq += 1
        status.update(seq=self.seq, session_id=self.session_id, ts=time.time())
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False, separators=(",", ":"))))
        state = (status["state"], status["risk"], status["reason"])
        if state != self.last_state:
            self.get_logger().info(f"state={state[0]} risk={state[1]} reason={state[2]}")
            self.last_state = state


def main(args=None):
    rclpy.init(args=args)
    node = KobukiCrosswalkController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
