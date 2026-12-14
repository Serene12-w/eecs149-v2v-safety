"""Receive Vehicle B's world-frame status without blocking radar acquisition."""

import argparse
import json
import math
import socket
import threading
import time


def parse_status(payload):
    try:
        msg = json.loads(payload)
        numbers = (msg["distance_m"], msg["remaining_m"], msg["pose"]["x"],
                   msg["pose"]["y"], msg["velocity"]["actual_vx"])
        if (type(msg["seq"]) is not int or msg["seq"] < 0 or
                msg["state"] not in ("NORMAL", "SLOW", "STOP") or
                not all(type(v) in (int, float) and math.isfinite(v) for v in numbers)):
            raise ValueError("Invalid car status fields")
        optional_numbers = (msg["pose"].get("yaw_deg"), msg["velocity"].get("cmd_vx"),
                            msg["velocity"].get("world_vy"))
        for field in ("controller_age_ms", "odom_age_ms"):
            age = msg.get(field)
            if age is not None and (type(age) not in (float, int) or not math.isfinite(age) or age < 0):
                raise ValueError("Invalid measurement age")
        if any(v is not None and (type(v) not in (int, float) or not math.isfinite(v))
               for v in optional_numbers):
            raise ValueError("Invalid optional status numbers")
        if "risk" in msg and msg["risk"] not in {"LOW", "MEDIUM", "HIGH"}:
            raise ValueError("Invalid risk")
        if "reason" in msg and not isinstance(msg["reason"], str):
            raise ValueError("Invalid reason")
        if "session_id" in msg and (not isinstance(msg["session_id"], str) or not msg["session_id"]):
            raise ValueError("Invalid status session")
        if any(key in msg and type(msg[key]) is not bool
               for key in ("controller_stale", "data_valid", "pose_valid")):
            raise ValueError("Invalid status flags")
    except (ValueError, KeyError, TypeError, OverflowError, RecursionError) as exc:
        raise ValueError("Invalid car status JSON or fields") from exc
    return msg


class PiStatusReceiver:
    def __init__(self, bind_ip="0.0.0.0", port=5006, stale_seconds=1.0, expected_ip=None):
        if not math.isfinite(stale_seconds) or stale_seconds <= 0:
            raise ValueError("Status timeout must be finite and positive")
        self.stale_seconds, self.expected_ip = stale_seconds, expected_ip
        self.on_status = None
        self._latest, self._received, self._dropped = None, None, 0
        self._lock, self._stop = threading.Lock(), threading.Event()
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._socket.bind((bind_ip, port))
            self._socket.settimeout(0.1)
        except OSError:
            self._socket.close()
            raise
        self.address = self._socket.getsockname()
        self._thread = threading.Thread(target=self._receive, daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join()
        self._socket.close()

    def _receive(self):
        while not self._stop.is_set():
            try:
                payload, address = self._socket.recvfrom(65535)
            except socket.timeout:
                continue
            if self.expected_ip is not None and address[0] != self.expected_ip:
                continue
            try:
                msg = parse_status(payload)
            except ValueError:
                with self._lock:
                    self._dropped += 1
                continue
            with self._lock:
                if (self._latest is not None and msg.get("session_id") is not None and
                        msg["session_id"] == self._latest.get("session_id") and
                        msg["seq"] <= self._latest["seq"]):
                    self._dropped += 1
                    continue
                self._latest, self._received = msg, time.monotonic()
                if self.on_status:
                    self.on_status("vehicle", time.perf_counter(), msg)

    def snapshot(self, now=None):
        """Read the latest packet and its freshness without consuming it."""
        now = time.monotonic() if now is None else now
        with self._lock:
            msg, received, dropped = self._latest, self._received, self._dropped
        if msg is None:
            return None, "WAITING", None, dropped
        age = max(0.0, now-received)
        controller_age = age + (msg.get("controller_age_ms") or 0)/1000
        freshness = "STALE" if controller_age > self.stale_seconds or msg.get("controller_stale") else "LIVE"
        return msg, freshness, age, dropped

    def format_status(self, now=None):
        msg, freshness, age, dropped = self.snapshot(now)
        if msg is None:
            return f"CAR WAITING udp={self.address[0]}:{self.address[1]} dropped={dropped}"
        where = ("W=(?,?)" if msg.get("pose_valid") is False else
                 f"W=({msg['pose']['x']:.2f},{msg['pose']['y']:+.2f})")
        line = (f"CAR {freshness} seq={msg['seq']} state={msg['state']} {where} "
                f"actual_vx={msg['velocity']['actual_vx']:+.2f}m/s "
                f"distance={msg['distance_m']:.3f}m remaining={msg['remaining_m']:.3f}m "
                f"received_age={age*1000:.0f}ms dropped={dropped}")
        if "risk" in msg:
            line += f" risk={msg['risk']} reason={msg.get('reason', '?')} data_valid={msg.get('data_valid')}"
        if msg["pose"].get("yaw_deg") is not None:
            line += f" yaw={msg['pose']['yaw_deg']:.1f}deg"
        if msg["velocity"].get("cmd_vx") is not None:
            line += f" cmd_vx={msg['velocity']['cmd_vx']:+.2f}m/s"
        if msg["velocity"].get("world_vy") is not None:
            line += f" world_vy={msg['velocity']['world_vy']:+.3f}m/s"
        if "controller_age_ms" in msg:
            line += f" controller_age={msg['controller_age_ms']}ms"
        return line


def main():
    parser = argparse.ArgumentParser(description="Monitor Vehicle B UDP status without radar")
    parser.add_argument("--bind-ip", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5006)
    parser.add_argument("--stale-seconds", type=float, default=1.0)
    args = parser.parse_args()
    with PiStatusReceiver(args.bind_ip, args.port, args.stale_seconds) as receiver:
        while True:
            print(receiver.format_status(), flush=True)
            time.sleep(0.5)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Stopped car status receiver")
