"""Offscreen Vehicle A recording, with synthetic UART frames and loopback UDP."""
import csv
import json
import os
from importlib.util import find_spec
from queue import Queue
from pathlib import Path
import socket
import struct
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from vehicle_a import ti_radar_sender as radar
from vehicle_a.pi_status_receiver import PiStatusReceiver


def rows(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def wait_for(condition):
    deadline = time.monotonic()+8
    while not condition():
        if time.monotonic() >= deadline:
            raise AssertionError("Timed out waiting for test input or output")
        time.sleep(.01)


@unittest.skipUnless(all(find_spec(m) for m in ("PySide6", "matplotlib", "serial")),
                     "Recording test dependencies not installed")
class RecordingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication([])

    def test_record_before_send_and_late_vehicle(self):
        from vehicle_a import dashboard
        with patch("sys.argv", ["sender", "--no-mars", "--pi-ip", "127.0.0.1",
                                "--heading-deg", "122", "--print-every", "100"]), \
                patch.object(dashboard, "run_dashboard") as run:
            radar.main()
        args, _, sender = run.call_args.args
        with tempfile.TemporaryDirectory() as tmp, PiStatusReceiver("127.0.0.1", 0) as car, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            udp.bind(("127.0.0.1", 0))
            args.udp_port = udp.getsockname()[1]
            window = dashboard.Dashboard(args, car)
            window.timer.stop()
            self.assertTrue(hasattr(window, "record_button"), "Dashboard needs a Record button")
            window.record_root = Path(tmp)
            window.record_button.click()
            self.assertFalse(window.send_enabled.is_set())
            self.assertEqual(car.snapshot()[1], "WAITING")
            folder, = Path(tmp).iterdir()

            frames = Queue()
            targets = [dict(id=i, x_m=0., y_m=1., z_m=0., vx_mps=0., vy_mps=0., vz_mps=0.)
                       for i in (7, 9)]

            def publish_frame(fn, points, indexes=None):
                frames.put((fn, targets, points, indexes))
                wait_for(lambda: window.frames and window.frames[-1][1] == fn)

            with patch("serial.Serial"), patch.object(radar, "send_cfg"), \
                    patch.object(radar, "read_frame", side_effect=lambda *_: frames.get(timeout=3)), \
                    patch.object(radar, "parse_frame", side_effect=lambda frame: frame):
                window.start_radar(sender)
                try:
                    publish_frame(41, [(0., 1., 0., -.3, 8.)])
                    window.tick()
                    window.send_button.click()
                    self.assertTrue(window.send_enabled.is_set())
                    publish_frame(42, [], [7])
                    udp.settimeout(1)
                    packet = json.loads(udp.recv(65535))
                    self.assertNotIn("points", packet)
                    for seq, state in enumerate(("NORMAL", "SLOW", "STOP")):
                        msg = dict(seq=seq, session_id="pi", state=state, risk=("LOW","MEDIUM","HIGH")[seq],
                                   reason=("CLEAR", "CROSSWALK_OCCUPIED", "YIELD_AT_STOP_LINE")[seq],
                                   pose=dict(x=.2, y=0.), velocity=dict(actual_vx=.25, cmd_vx=.1),
                                   distance_m=.2, remaining_m=2., data_valid=True)
                        udp.sendto(json.dumps(msg).encode(), car.address)
                    wait_for(lambda: (car.snapshot()[0] or {}).get("seq") == 2)
                    window.send_button.click()
                    publish_frame(43, None)
                finally:
                    window.stop_radar.set()
                    frames.put((44, [], None, None))
                    window.worker.join(4)
                    window.record_button.click()
            window.recorder.worker.join(10)
            self.assertFalse(window.recorder.worker.is_alive())
            window.close()
            self.assertIsNone(window.recorder.error)
            self.assertEqual([r["event"] for r in rows(folder/"events.csv")],
                             ["RECORD", "SEND_ON", "SEND_OFF", "STOP_RECORD"])
            clouds = [json.loads(line) for line in (folder/"clouds.jsonl").read_text().splitlines()]
            self.assertEqual([c["frame"] for c in clouds], [41, 42, 43])
            self.assertEqual([c["points"] for c in clouds], [[[0., 1., 0., -.3, 8.]], [], None])
            self.assertEqual(clouds[1]["indexes"], [7])
            self.assertEqual(clouds[1]["association_frame"], 41)
            tracks = rows(folder/"tracks.csv")
            self.assertEqual([r["ped_id"] for r in tracks], ["7", "9"]*3)
            self.assertEqual([r["sent"] for r in tracks[::2]], ["False","True","False"])
            statuses = rows(folder/"vehicle.csv")
            self.assertEqual([r["state"] for r in statuses], ["NORMAL", "SLOW", "STOP"])
            self.assertEqual(statuses[0]["actual_vx"], "0.25")
            self.assertLess(float(tracks[0]["time_s"]), float(statuses[0]["time_s"]))
            self.assertLess(float(statuses[-1]["time_s"]), float(tracks[-1]["time_s"]))
            self.assertTrue((folder/"response.png").read_bytes().startswith(b"\x89PNG"))

    def test_close_without_vehicle_and_restart_no_overwrite(self):
        from vehicle_a import dashboard
        with tempfile.TemporaryDirectory() as tmp, PiStatusReceiver("127.0.0.1", 0) as car:
            args = type("Args", (), dict(pi_ip="0.0.0.0", no_mars=True))()
            window = dashboard.Dashboard(args, car)
            window.record_root = Path(tmp)
            self.assertTrue(hasattr(window, "record_button"))
            for trial in range(2):
                window.record_button.click()
                if trial == 0:
                    window.record_button.click()
                else:
                    window.close()
                window.recorder.worker.join(10)
                window.tick()
                self.assertIsNone(window.recorder.error)
            self.assertEqual(len(list(Path(tmp).iterdir())), 2)
            for folder in Path(tmp).iterdir():
                self.assertEqual(rows(folder/"vehicle.csv"), [])
                self.assertEqual(rows(folder/"events.csv")[-1]["event"], "STOP_RECORD")
                self.assertTrue((folder/"response.png").exists())

    def test_zone_entry_needs_observed_outside_then_inside_for_same_id(self):
        from vehicle_a import recording
        def observation(t, y, tid=1, x=2, source="observed"):
            return dict(time_s=t, ped_x=x, ped_y=y, ped_id=tid, position_source=source,
                        session_id="a", sensor_epoch=0, tracking_state="OBSERVED")
        data = [observation(0, .4, 2), observation(.1, .75), observation(.2, .7, source="predicted"),
                observation(.3, .6, x=2.4), observation(.4, .5)]
        self.assertEqual(recording.first_entry(data), .4)
        self.assertIsNone(recording.first_entry(data[:3]))
