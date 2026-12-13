"""Exercise real adapters with only the unavailable ROS boundary substituted."""

import copy
import importlib
import json
import math
import socket
import sys
import types
import unittest
from unittest.mock import patch

from test_safety import snapshot


class Twist:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0., y=0., z=0.)
        self.angular = types.SimpleNamespace(x=0., y=0., z=0.)


class String:
    def __init__(self, data=""):
        self.data = data


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(copy.deepcopy(msg))


class Node:
    parameters = {}

    def __init__(self, name):
        self.topics = {}

    def declare_parameter(self, name, default):
        return types.SimpleNamespace(value=self.parameters.get(name, default))

    def create_publisher(self, message_type, topic, qos):
        self.topics[topic] = Publisher()
        return self.topics[topic]

    def create_subscription(self, *args):
        pass

    def create_timer(self, *args):
        pass

    def get_logger(self):
        return types.SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None)


class RosAdapterTests(unittest.TestCase):
    def setUp(self):
        Node.parameters = {}
        names = {"rclpy": {}, "rclpy.node": {"Node": Node},
                 "rclpy.qos": {"qos_profile_sensor_data": object()},
                 "std_msgs": {}, "std_msgs.msg": {"String": String},
                 "geometry_msgs": {}, "geometry_msgs.msg": {"Twist": Twist},
                 "nav_msgs": {}, "nav_msgs.msg": {"Odometry": object}}
        modules = {}
        for name, attrs in names.items():
            module = types.ModuleType(name)
            vars(module).update(attrs)
            modules[name] = module
        self.patch = patch.dict(sys.modules, modules)
        self.patch.start()
        self.controller = importlib.import_module("vehicle_b.kobuki_controller")
        self.relay = importlib.import_module("vehicle_b.pi_status_sender")

    def tearDown(self):
        self.patch.stop()
        sys.modules.pop("vehicle_b.kobuki_controller", None)
        sys.modules.pop("vehicle_b.pi_status_sender", None)

    def odom(self, stamp=1, x=.5, y=7., yaw=math.pi/2):
        return types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id="odom", stamp=types.SimpleNamespace(sec=stamp, nanosec=0)),
            child_frame_id="base_link",
            pose=types.SimpleNamespace(pose=types.SimpleNamespace(
                position=types.SimpleNamespace(x=x, y=y),
                orientation=types.SimpleNamespace(w=math.cos(yaw/2), x=0., y=0., z=math.sin(yaw/2)))),
            twist=types.SimpleNamespace(twist=Twist()))

    def test_command_status_and_udp_return_are_the_same_decision(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sink:
            sink.bind(("127.0.0.1", 0))
            sink.settimeout(1)
            Node.parameters = {"target_ip": "127.0.0.1", "local_ip": "127.0.0.1",
                               "target_port": sink.getsockname()[1]}
            controller, relay = self.controller.KobukiCrosswalkController(), self.relay.PiStatusSender()
            self.addCleanup(relay.sock.close)
            with patch("time.monotonic", return_value=0.):
                controller.odom_callback(self.odom())
                controller.tracks_callback(String(json.dumps(snapshot())))
                controller.control_loop()
            with patch("time.monotonic", return_value=1.1):
                controller.odom_callback(self.odom(2, x=.3, y=7.5))
                controller.tracks_callback(String(json.dumps(snapshot(seq=1))))
                controller.control_loop()
                raw = controller.status_pub.messages[-1]
                relay.status_callback(raw)
                relay.timer_cb()
                returned = json.loads(sink.recvfrom(65535)[0])
            command = controller.cmd_pub.messages[-1]
            self.assertEqual(returned["state"], "NORMAL")
            self.assertEqual(command.linear.x, returned["velocity"]["cmd_vx"])
            self.assertAlmostEqual(returned["pose"]["x"], .5)
            self.assertAlmostEqual(returned["pose"]["y"], .2)
            with patch("time.monotonic", return_value=2.):
                relay.timer_cb()
                stale = json.loads(sink.recvfrom(65535)[0])
            self.assertTrue(stale["controller_stale"])
            self.assertEqual(stale["state"], "NORMAL")  # Retained decision is explicitly stale.

    def test_stale_pose_is_reported_without_adding_a_new_stop_rule(self):
        controller = self.controller.KobukiCrosswalkController()
        with patch("time.monotonic", return_value=0.):
            controller.odom_callback(self.odom())
        with patch("time.monotonic", return_value=1.):
            controller.tracks_callback(String(json.dumps(snapshot())))
            controller.control_loop()
        status = json.loads(controller.status_pub.messages[-1].data)
        self.assertEqual(status["reason"], "CLEAR")
        self.assertFalse(status["data_valid"])
        self.assertEqual(status["odom_age_ms"], 1000)
        self.assertEqual(controller.cmd_pub.messages[-1].linear.x, .3)

    def test_relay_rejects_incomplete_or_duplicate_status_without_refreshing_age(self):
        Node.parameters = {"target_ip": "127.0.0.1", "local_ip": "127.0.0.1"}
        relay = self.relay.PiStatusSender()
        self.addCleanup(relay.sock.close)
        for state in ("NORMAL", []):
            relay.status_callback(String(json.dumps({"source": "kobuki_pi",
                                  "frame_id": "world_b_start", "state": state})))
            self.assertIsNone(relay.latest)
        controller = self.controller.KobukiCrosswalkController()
        with patch("time.monotonic", return_value=0.):
            controller.control_loop()
            message = controller.status_pub.messages[-1]
            relay.status_callback(message)
        with patch("time.monotonic", return_value=1.):
            relay.status_callback(message)
        self.assertEqual(relay.received, 0.)
