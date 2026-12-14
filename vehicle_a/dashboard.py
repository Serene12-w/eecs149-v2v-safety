"""Vehicle A monitor. Only the UI thread touches Qt or draws the latest samples."""

from argparse import Namespace
from collections import deque
from ipaddress import IPv4Address
import json
import math
from pathlib import Path
import signal
import threading
import time

from PySide6.QtCore import QPointF, QRectF, QSettings, Qt, QTimer
from PySide6.QtGui import (QColor, QFont, QLinearGradient, QPainter, QPainterPath,
                           QPen, QPixmap, QPolygonF)
from PySide6.QtWidgets import (QApplication, QDialog, QDialogButtonBox, QFormLayout,
                               QLabel, QLineEdit, QMessageBox, QPushButton, QWidget)


if __package__:
    from .recording import Recorder
else:
    from recording import Recorder


SETTINGS = Path(__file__).with_name("config") / "connection.local.json"
DEFAULTS = dict(cli_port="COM3", data_port="COM4", pi_ip="0.0.0.0",
                local_ip="0.0.0.0", heading_deg=122.0)
NIGHT = Namespace(
    bg="#08101b", panel="#101d2c", line="#26394c", text="#eef6ff", muted="#97adc2",
    teal="#4ae8d4", blue="#66b6ff", amber="#ffbe60", normal="#47e7ad", stop="#ff7485",
    field="#0b242b", road="#213346", curb="#547082", stripe="#496074", stop_line="#d2dfeb",
    beam="#194ae8d4", cloud="#091421", control="#172b41", border="#36516a")
DAY = Namespace(
    bg="#edf3f8", panel="#ffffff", line="#cfdeea", text="#122b42", muted="#48637a",
    teal="#006f69", blue="#135fbd", amber="#994600", normal="#08764d", stop="#bc2944",
    field="#e0f1eb", road="#c3d2e0", curb="#8aa3b6", stripe="#f9fcff", stop_line="#ffffff",
    beam="#2600a699", cloud="#f4f9fd", control="#f2f7fc", border="#bdcfde")
REASONS = {"CLEAR": "Crosswalk clear", "CROSSWALK_OCCUPIED": "Crosswalk occupied",
           "PEDESTRIAN_STARTING_OR_ACCELERATING": "Pedestrian starting or accelerating",
           "YIELD_AT_STOP_LINE": "Yielding at the stop line", "GOAL_REACHED": "Destination reached",
           "RADAR_STALE": "Radar data timed out on Vehicle B"}
MARS_CONNECTIONS = [
    (0, 1), (1, 18), (18, 2), (2, 3),
    (18, 4), (4, 5), (5, 6),
    (18, 7), (7, 8), (8, 9),
    (0, 10), (10, 11), (11, 12), (12, 13),
    (0, 14), (14, 15), (15, 16), (16, 17),
]


def connection(values):
    cfg = {key: str(values.get(key) or "").strip() or default
           for key, default in DEFAULTS.items() if key != "heading_deg"}
    cfg["heading_deg"] = float(str(values.get("heading_deg", "")).strip() or DEFAULTS["heading_deg"])
    IPv4Address(cfg["pi_ip"])
    IPv4Address(cfg["local_ip"])
    if not math.isfinite(cfg["heading_deg"]) or cfg["cli_port"].lower() == cfg["data_port"].lower():
        raise ValueError("Enter a finite heading and select two different serial ports.")
    return cfg


def configure(values, parent=None):
    dialog = QDialog(parent)
    dialog.setWindowTitle("V2V  /  Connection settings")
    form = QFormLayout(dialog)
    form.setContentsMargins(26, 22, 26, 22)
    form.setSpacing(12)
    form.addRow(QLabel("Blank fields use the defaults shown below.\nEnter Vehicle B's IP to send radar data.\nSet the heading to match the radar installation."))
    fields = {}
    for key, label in zip(DEFAULTS, ("CLI port", "Data port", "Vehicle B IP", "Local IP", "Radar heading (°)")):
        fields[key] = QLineEdit(str(values.get(key, "")))
        fields[key].setPlaceholderText(str(DEFAULTS[key]))
        form.addRow(label, fields[key])
    buttons = QDialogButtonBox()
    buttons.addButton("Cancel", QDialogButtonBox.RejectRole)
    buttons.addButton("Save and connect", QDialogButtonBox.AcceptRole)
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    form.addRow(buttons)
    while dialog.exec():
        try:
            cfg = connection({k: v.text() for k, v in fields.items()})
            SETTINGS.write_text(json.dumps(cfg, indent=2), encoding="utf-8")
            return cfg
        except (ValueError, OSError) as exc:
            QMessageBox.warning(dialog, "Settings error", str(exc))


def apply_theme(colors):
    style = f"""
        QWidget {{background: {colors.panel}; color: {colors.text}; font: 15px 'Segoe UI'}}
        QLineEdit, QPushButton {{padding: 7px 12px; border: 1px solid {colors.border};
                                 border-radius: 10px; background: {colors.control}}}
        QPushButton {{border-radius: 18px}}
        QPushButton:hover {{border-color: {colors.teal}}}
        QPushButton:checked {{background: {colors.teal}; color: {colors.bg}; border: none}}
    """
    QApplication.instance().setStyleSheet(style)


def run_dashboard(args, receiver, sender):
    app = QApplication([])
    prefs = QSettings("EECS149", "VehicleA")
    colors = DAY if prefs.value("day", False, type=bool) else NIGHT
    apply_theme(colors)
    try:
        saved = json.loads(SETTINGS.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        saved = {}
    supplied = {k: getattr(args, k) for k in DEFAULTS if getattr(args, k) is not None}
    values = {**saved, **supplied} if isinstance(saved, dict) else supplied
    if not {"cli_port", "data_port", "pi_ip", "heading_deg"} <= values.keys():
        values = configure(values)
    while values:
        try:
            cfg = connection(values)
            car = receiver(cfg["local_ip"], args.status_port, args.status_timeout,
                           expected_ip=None if cfg["pi_ip"] == "0.0.0.0" else cfg["pi_ip"])
        except (OSError, ValueError) as exc:
            QMessageBox.warning(None, "Connection failed", str(exc))
            values = configure(values)
            continue
        with car:
            window = Dashboard(Namespace(**{**vars(args), **cfg}), car, colors)
            window.day.toggled.connect(lambda day: prefs.setValue("day", day))
            window.start_radar(sender)
            previous = signal.signal(signal.SIGINT, lambda *_: window.close())
            try:
                window.show()
                app.exec()
            finally:
                signal.signal(signal.SIGINT, previous)
                window.timer.stop()
                window.stop_radar.set()
                window.worker.join()
                window.recorder.stop()
                if window.recorder.worker:
                    window.recorder.worker.join()
        colors = window.colors
        values = window.next_config
        window.deleteLater()


def pose_for_map(msg, freshness, timeout, received_age=0):
    if not msg or freshness != "LIVE" or msg.get("pose_valid") is False:
        return None
    age = (msg.get("odom_age_ms") or 0) + (msg.get("controller_age_ms") or 0)
    if age/1000 + received_age > timeout:
        return None
    return msg["pose"]


def world_xy(x, y, cx, cy, scale):
    return cx - y*scale, cy - x*scale


def projected_endpoint(msg, pose):
    """Five seconds at the current command and heading, as in v2v/risk.py."""
    if not pose or pose.get("yaw_deg") is None or msg["state"] == "STOP":
        return None
    velocity = msg["velocity"]
    speed = velocity.get("cmd_vx")
    if not speed or speed <= 0 or velocity["actual_vx"] <= 0:
        return None
    yaw = math.radians(pose["yaw_deg"])
    return pose["x"] + 5*speed*math.cos(yaw), pose["y"] + 5*speed*math.sin(yaw)


def label(p, x, y, text, color, size=15, bold=False, center=False):
    font = QFont("Segoe UI")
    font.setPixelSize(size)
    font.setBold(bold)
    p.setFont(font)
    p.setPen(QColor(color))
    if center:
        x -= p.fontMetrics().horizontalAdvance(text)/2
    p.drawText(QPointF(x, y), text)


def box(p, x, y, w, h, fill, edge=None, r=0):
    p.setPen(QPen(QColor(edge), 1) if edge else Qt.NoPen)
    p.setBrush(QColor(fill))
    p.drawRoundedRect(QRectF(x, y, w, h), r, r)


def line(p, x1, y1, x2, y2, color, width=1):
    p.setPen(QPen(QColor(color), width))
    p.drawLine(QPointF(x1, y1), QPointF(x2, y2))


def backdrop(size, ratio, scale, panels, day):
    """Cache the soft background, shadows and glass edges outside the live draw loop."""
    layer = QPixmap(size*ratio)
    layer.setDevicePixelRatio(ratio)
    p = QPainter(layer)
    p.setRenderHint(QPainter.Antialiasing)
    sky = QLinearGradient(0, 0, 0, size.height())
    for t, light, dark in [(0, "#d9dcde", "#060b1a"), (.35, "#f0f1f2", "#17284f"),
                           (.51, "#fafafa", "#405b94"), (.65, "#eeeff0", "#202d51"),
                           (1, "#ced2d5", "#070c1c")]:
        sky.setColorAt(t, QColor(light if day else dark))
    p.fillRect(0, 0, size.width(), size.height(), sky)
    p.scale(scale, scale)
    for x, y, w, h, *_ in panels:
        for spread in (9, 5, 2):
            box(p, x-spread, y+5-spread, w+2*spread, h+2*spread, "#06000000", r=20+spread)
        glass = QLinearGradient(x, y, x+w*.55, y+h)
        glass.setColorAt(0, QColor("#ecffffff" if day else "#dc222e4f"))
        glass.setColorAt(.55, QColor("#bfffffff" if day else "#ac2a3d67"))
        glass.setColorAt(1, QColor("#a8f1f2f4" if day else "#df111b36"))
        p.setBrush(glass)
        p.setPen(QPen(QColor("#efffffff" if day else "#27d5e4ff"), 1))
        p.drawRoundedRect(QRectF(x, y, w, h), 20, 20)
    p.end()
    return layer


def plot_background(p, rect, color, day):
    path = QPainterPath()
    path.addRoundedRect(rect, 12, 12)
    p.setClipPath(path)
    p.fillPath(path, QColor(color))
    shine = QLinearGradient(rect.topLeft(), rect.bottomLeft())
    shine.setColorAt(0, QColor("#65ffffff" if day else "#45394e7b"))
    shine.setColorAt(1, QColor("#09000000" if day else "#80060b1f"))
    p.fillPath(path, shine)


class Dashboard(QWidget):
    def __init__(self, args, car, colors=NIGHT):
        super().__init__()
        self.args, self.car = args, car
        self.colors = colors
        self.frames = deque(maxlen=1)
        self.radar_error = None
        self.next_config = None
        self.drag = None
        self.reset_view()
        self.setWindowTitle("V2V  /  Vehicle and radar monitor")
        self.setMinimumSize(900, 585)
        screen = self.screen().availableGeometry()
        self.resize(min(1200, screen.width()-50), min(780, screen.height()-80))
        self.day, self.night = QPushButton("Day", self), QPushButton("Night", self)
        for button in (self.day, self.night):
            button.setCheckable(True)
            button.setAutoExclusive(True)
        (self.day if colors is DAY else self.night).setChecked(True)
        self.day.toggled.connect(self.switch_theme)
        self.settings = QPushButton("Settings", self)
        self.settings.clicked.connect(self.change_settings)
        self.recorder = Recorder()
        self.car.on_status = self.recorder.put
        self.record_root = Path(__file__).with_name("experiments")
        self.record_button = QPushButton("Record", self)
        self.record_button.setToolTip("Record radar and B telemetry, including while UDP is paused")
        self.record_button.clicked.connect(self.toggle_recording)
        self.send_enabled = threading.Event()
        self.send_button = QPushButton("Send to B", self)
        self.send_button.setCheckable(True)
        if args.pi_ip == "0.0.0.0":
            self.send_button.setText("Set B IP")
            self.send_button.setCheckable(False)
            self.send_button.clicked.connect(self.change_settings)
            self.send_button.setToolTip("Enter Vehicle B IP in Settings to enable sending")
        else:
            self.send_button.setToolTip(f"Stream live radar tracks to {args.pi_ip}:{args.udp_port}")
        self.send_button.toggled.connect(self.toggle_sending)
        self.send_button.setEnabled(False)
        self.refresh = QPushButton("Refresh Radar", self)
        self.refresh.setToolTip("Pause UDP, clear tracks and reconnect the radar")
        self.refresh.clicked.connect(self.refresh_radar)
        self.mars_session = None
        self.mars_button = QPushButton("MARS Off", self)
        self.mars_button.setCheckable(True)
        self.mars_button.setEnabled(not args.no_mars)
        self.mars_button.setToolTip("Disabled by --no-mars" if args.no_mars else
                                    "Toggle skeleton inference and overlay")
        self.mars_button.toggled.connect(self.toggle_mars)
        self.worker = None
        self.stop_radar = threading.Event()
        self.retry_at = None
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(66)

    def start_radar(self, sender):
        self.sender = sender
        self.stop_radar.clear()
        self.retry_at = None
        self.frames.clear()

        def publish(sample):
            if not self.stop_radar.is_set():
                self.radar_error = None
                self.frames.append(sample)

        def acquire():
            try:
                sender(self.args, self.car, self.stop_radar, publish, self.send_enabled,
                       mars_session=lambda: self.mars_session, record=self.recorder.put)
            except Exception as exc:
                if not self.stop_radar.is_set():
                    self.radar_error = str(exc) or type(exc).__name__
                    print(f"Radar stopped: {exc}", flush=True)

        self.worker = threading.Thread(target=acquire)
        self.worker.start()

    def refresh_radar(self):
        self.send_button.setChecked(False)
        self.send_button.setEnabled(False)
        self.stop_radar.set()
        self.retry_at = 0
        self.frames.clear()
        self.radar_error = None
        self.reset_view()

    def toggle_recording(self):
        if self.recorder.active:
            self.recorder.stop()
            self.record_button.setText("Saving...")
            self.record_button.setEnabled(False)
            return
        if self.recorder.worker:
            return
        try:
            self.recorder.start(self.record_root, self.send_enabled.is_set())
        except OSError as exc:
            QMessageBox.warning(self, "Cannot record", str(exc))
            return
        self.record_button.setText("Stop && Save")
        self.record_button.setToolTip(str(self.recorder.folder))

    def closeEvent(self, event):
        self.recorder.stop()
        super().closeEvent(event)

    def tick(self):
        rec = self.recorder
        if rec.worker and not rec.worker.is_alive():
            rec.worker = None
            self.record_button.setText("Record")
            self.record_button.setEnabled(True)
            if rec.error:
                QMessageBox.warning(self, "Recording incomplete", f"{rec.folder}\\n{rec.error}")
        now = time.monotonic()
        if self.worker and not self.worker.is_alive():
            self.send_button.setChecked(False)
            self.send_button.setEnabled(False)
            self.frames.clear()
            if self.retry_at is None:
                self.retry_at = now + 2
                self.reset_view()
            if now >= self.retry_at:
                self.start_radar(self.sender)
        elif self.frames and not self.stop_radar.is_set() and not self.radar_error:
            self.send_button.setEnabled(True)
        self.update()

    def toggle_mars(self, enabled):
        # A new token prevents old predictions from reappearing after a quick toggle.
        self.mars_session = object() if enabled else None
        self.mars_button.setText("MARS On" if enabled else "MARS Off")
        self.update()

    def toggle_sending(self, enabled):
        self.recorder.put("event", time.perf_counter(), "SEND_ON" if enabled else "SEND_OFF")
        if enabled:
            self.send_enabled.set()
        else:
            self.send_enabled.clear()
        self.send_button.setText("Pause UDP" if enabled else "Send to B")

    def switch_theme(self, day):
        self.backdrop = None
        self.colors = DAY if day else NIGHT
        apply_theme(self.colors)
        self.update()

    def change_settings(self):
        values = configure(vars(self.args), self)
        if values:
            self.next_config = values
            self.close()

    def resizeEvent(self, event):
        self.backdrop = None
        self.scale = min(self.width()/1200, self.height()/780)
        y = int(39*self.scale)-19
        self.day.setGeometry(self.width()-271, y, 59, 38)
        self.night.setGeometry(self.width()-209, y, 68, 38)
        self.settings.setGeometry(self.width()-130, y, 106, 38)
        self.record_button.setGeometry(round(152*self.scale), round(108*self.scale)-18, 128, 36)
        self.send_button.setGeometry(self.width()-round(46*self.scale)-116,
                                     round(108*self.scale)-18, 116, 36)
        self.refresh.setGeometry(self.width()-round(46*self.scale)-140,
                                 round(356*self.scale)-18, 140, 36)
        self.mars_button.setGeometry(self.refresh.x()-116, self.refresh.y(), 106, 36)

    def paintEvent(self, event):
        c = self.colors
        p = QPainter(self)
        w, h = self.width()/self.scale, self.height()/self.scale
        split = round(w*.48)
        panels = [(24, 80, split-34, h-104, "Site map"),
                  (split+8, 80, w-split-32, 230, "Vehicle B state machine"),
                  (split+8, 328, w-split-32, h-352, "3D point cloud")]
        if self.backdrop is None or self.backdrop.devicePixelRatio() != self.devicePixelRatioF():
            self.backdrop = backdrop(self.size(), self.devicePixelRatioF(), self.scale, panels, c is DAY)
        p.drawPixmap(0, 0, self.backdrop)
        p.setRenderHint(QPainter.Antialiasing)
        p.scale(self.scale, self.scale)
        msg, freshness, age, _ = self.car.snapshot()
        sample = self.frames[-1] if self.frames else None
        error = self.radar_error
        stale = sample and time.monotonic()-sample[0] > self.args.max_frame_gap
        radar = None if stale or error else sample
        status = "Retrying" if error else "Timed out" if stale else "Live" if radar else "Waiting"
        if radar and radar[4].get("udp_failed"):
            status = "UDP error"
        for i in range(3):
            box(p, 26+i*9, 45-7*i, 6, 10+7*i, c.teal)
        label(p, 68, 49, "V2V   /   Crosswalk monitor", c.text, 23, True)
        for x, name, ok in [(w-760, "Radar A   "+status, status == "Live"),
                            (w-540, "Vehicle B   "+{"WAITING":"Waiting", "STALE":"Timed out", "LIVE":"Live"}[freshness], freshness == "LIVE")]:
            box(p, x, 35, 9, 9, c.teal if ok else c.stop, r=5)
            label(p, x+18, 45, name, c.text if ok else c.amber)
        for x, y, _, _, title in panels:
            label(p, x+21, y+35, title, c.text, 18, True)
        pose = pose_for_map(msg, freshness, self.args.status_timeout, age)
        self.draw_map(p, split-10, h-24, pose, radar, projected_endpoint(msg, pose))
        self.draw_fsm(p, split+30, w-46, msg, freshness, age)
        self.viewport = QRectF(split+25, 424, w-split-66, h-510)
        self.draw_cloud(p, radar, status, error)
        p.end()

    def draw_map(self, p, right, bottom, pose, radar, endpoint):
        c = self.colors
        a = self.args
        rec = self.recorder
        if rec.active:
            label(p, right-185, 114, f"REC  {time.perf_counter()-rec.start_time:.1f}s   B: {rec.vehicles}", c.stop, 14, True)
        elif rec.folder and self.record_button.isEnabled():
            label(p, right-186, 114, "Save failed" if rec.error else f"Saved   B: {rec.vehicles}", c.stop if rec.error else c.normal, 14, True)
        else:
            label(p, right-172, 114, "+X ↑    +Y ←    Meters", c.muted, 14)
        rect = QRectF(40, 136, right-56, bottom-244)
        xmin, xmax = min(0, a.x_min, a.radar_x), max(0, a.x_max, a.radar_x)
        ymin, ymax = min(0, a.y_min, a.radar_y), max(0, a.y_max, a.radar_y)
        s = min((rect.width()-78)/(ymax-ymin), (rect.height()-68)/(xmax-xmin))
        cx = rect.center().x() + (ymax+ymin)*s/2
        cy = rect.center().y() + (xmax+xmin)*s/2
        p.save()
        plot_background(p, rect, c.field, c is DAY)
        # Reference crossing and lane in world metres, independent of B's raw odom.
        box(p, cx-.55*s, rect.top(), 1.1*s, rect.height(), c.road)
        for side in (-1, 1):
            x = cx+side*.55*s
            line(p, x, rect.top(), x, rect.bottom(), c.curb, 3)
        for i in range(10):
            box(p, cx-.72*s, cy-(1.56+i*.085)*s, 1.44*s, .045*s, c.stripe)
        for i in range(-9, 10):
            line(p, cx+i*s/2, rect.top(), cx+i*s/2, rect.bottom(), "#224e667a")
            line(p, rect.left(), cy+i*s/2, rect.right(), cy+i*s/2, "#224e667a")
            if i % 2 == 0 and rect.top()+12 < cy+i*s/2 < rect.bottom()-4:
                label(p, 49, cy+i*s/2+5, f"{-i//2} m", c.muted, 12)
        if endpoint:
            start = QPointF(*world_xy(pose["x"], pose["y"], cx, cy, s))
            end = QPointF(*world_xy(*endpoint, cx, cy, s))
            tint = c.blue
            path = QLinearGradient(start, end)
            path.setColorAt(0, QColor("#90"+tint[1:]))
            path.setColorAt(1, QColor("#12"+tint[1:]))
            p.setPen(QPen(path, 17, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(start, end)
            line(p, start.x(), start.y(), end.x(), end.y(), tint, 3)
            box(p, end.x()-4, end.y()-4, 8, 8, c.bg, tint, 4)
            box(p, 53, rect.top()+13, 123, 25, c.panel, r=12)
            line(p, 64, rect.top()+26, 80, rect.top()+26, tint, 3)
            label(p, 87, rect.top()+30, "5 s projection", c.text, 12, True)
        line(p, cx-.5*s, cy-1.5*s, cx+.5*s, cy-1.5*s, c.stop_line, 4)
        for i in range(12):
            box(p, cx+(i-6)*6, cy-6, 6, 6, c.text if i%2 else c.bg)
            box(p, cx+(i-6)*6, cy, 6, 6, c.bg if i%2 else c.text)
        label(p, cx-84, cy+6, "Start", c.text, 14, True)
        rx, ry = world_xy(a.radar_x, a.radar_y, cx, cy, s)
        p.save()
        p.translate(rx, ry)
        p.rotate(-a.heading_deg)
        p.setBrush(QColor(c.beam))
        p.setPen(Qt.NoPen)
        p.drawPie(QRectF(-s, -s, 2*s, 2*s), 60*16, 60*16)
        p.setPen(QPen(QColor(c.teal), 2))
        for r in (20, 28, 36):
            p.drawArc(QRectF(-r, -r, 2*r, 2*r), 55*16, 70*16)
        box(p, -11, -11, 22, 22, c.teal, r=4)
        p.restore()
        label(p, rx, ry+5, "A", c.bg, 14, True, True)
        label(p, rx, ry-20, "Radar", c.teal, 14, True, True)
        if radar:
            for track in radar[4]["tracks"]:
                if not track["pos"] or track["tracking_state"] in ("EXITED", "LOST"):
                    continue
                x, y = world_xy(*track["pos"], cx, cy, s)
                color = c.amber if track["confidence"]["presence"] == "confirmed" else c.muted
                box(p, x-8, y-8, 16, 16, c.bg, color, 8)
                box(p, x-4, y-4, 8, 8, color, r=4)
                activity = track["activity_state"]
                desc = activity if activity != "UNKNOWN" else track["tracking_state"]
                label(p, x+12, y+5, f"#{track['id']}  {desc}", color, 13, True)
        yaw = pose.get("yaw_deg") if pose else None
        if pose:
            x, y = world_xy(pose["x"], pose["y"], cx, cy, s)
            p.save()
            p.translate(x, y)
            if yaw is not None:
                p.rotate(-yaw)
                for side in (-19, 13):
                    for top in (-17, 7):
                        box(p, side, top, 6, 12, NIGHT.bg)
                box(p, -15, -23, 30, 46, c.blue, c.text, 6)
                box(p, -11, -16, 22, 7, "#173452" if c is NIGHT else "#b8e3ff", r=2)
                box(p, -10, 12, 20, 5, "#235988" if c is NIGHT else "#80baff")
                p.setBrush(QColor(c.text))
                p.setPen(Qt.NoPen)
                p.drawPolygon(QPolygonF([QPointF(0,-44), QPointF(12,-27),
                                         QPointF(0,-31), QPointF(-12,-27)]))
            else:
                box(p, -14, -14, 28, 28, c.blue, c.text, 14)
            p.restore()
            label(p, x, y+6, "B", c.bg, 15, True, True)
        p.restore()
        label(p, 47, bottom-82, "●  Confirmed", c.amber, 13)
        label(p, 177, bottom-82, "●  Tentative or uncertain", c.muted, 13)
        label(p, right-180, bottom-82, "Position valid" if pose else "Position unavailable", c.blue if pose else c.muted, 13)
        for i, (name, value) in enumerate([
                ("B  ·  X", f"{pose['x']:.2f} m" if pose else "—"),
                ("B  ·  Y", f"{pose['y']:+.2f} m" if pose else "—"),
                ("Heading", f"{yaw:.1f}°" if yaw is not None else "—")]):
            x = 48+i*(right-56)/3
            label(p, x, bottom-49, name, c.muted, 13)
            label(p, x, bottom-19, value, c.text, 21, True)

    def draw_fsm(self, p, left, right, msg, freshness, age):
        c = self.colors
        live = msg if freshness == "LIVE" else None
        if age is not None:
            label(p, right-116/self.scale-65, 114, f"{age:.2f} s ago", c.muted, 13, center=True)
        step = (right-left)/3
        mid = (right+left)/2
        for x in (mid-step/2, mid+step/2):
            line(p, x-step*.12, 172, x+step*.12, 172, c.muted)
            for d in (-1, 1):
                for dy in (-5, 5):
                    line(p, x+d*13, 172, x+d*7, 172+dy, "#93a9bb", 2)
        # Direct NORMAL <-> STOP is also possible.
        line(p, mid-step, 218, mid+step, 218, "#617d98")
        for x in (mid-step, mid+step):
            line(p, x, 218, x, 198, "#617d98")
            for dx in (-4, 4):
                line(p, x, 198, x+dx, 204, "#93a9bb", 2)
        for i, (state, color) in enumerate((("NORMAL", c.normal), ("SLOW", c.amber), ("STOP", c.stop))):
            x = mid+(i-1)*step
            active = live and live["state"] == state
            fill, ink = (color, c.bg) if active else (c.bg, color)
            if c is DAY and active and state == "SLOW":
                fill, ink = "#ffc14a", c.text
            if not active:
                fill = "#adffffff" if c is DAY else "#55091227"
            box(p, x-step*.38, 146, step*.76, 52, fill, color, 14)
            label(p, x, 179, state, ink, 19, True, True)
        reason = "Waiting for Vehicle B" if msg is None else "Telemetry or controller timed out"
        if live:
            code = live.get("reason", live["state"])
            reason = REASONS.get(code, code)
            speed = live["velocity"]["actual_vx"]
            label(p, right-178, 260, f"Actual speed   {speed:+.2f} m/s", c.blue, 15, True)
        label(p, left, 260, reason, c.text, 18, True)
        if live:
            quality = {True: "Valid", False: "Invalid", None: "Unknown"}[live.get("data_valid")]
            label(p, left, 289, f"Risk   {live.get('risk', '—')}       Vehicle B data   {quality}", c.muted, 14)

    def reset_view(self):
        self.azimuth, self.pitch, self.zoom = -.78, .49, 1.0
        self.span_x, self.span_y = 3.0, 1.9
        self.update()

    def mousePressEvent(self, event):
        if self.viewport.contains(event.position()/self.scale):
            self.drag = event.position()

    def mouseReleaseEvent(self, event):
        self.drag = None

    def mouseMoveEvent(self, event):
        if self.drag is not None:
            delta = (event.position()-self.drag)/self.scale
            self.azimuth += delta.x()*.009
            self.pitch = max(-1.57, min(1.57, self.pitch+delta.y()*.009))
            self.drag = event.position()
            self.update()

    def wheelEvent(self, event):
        if self.viewport.contains(event.position()/self.scale):
            self.zoom = max(.3, min(6, self.zoom*1.12**(event.angleDelta().y()/120)))
            self.update()

    def mouseDoubleClickEvent(self, event):
        if self.viewport.contains(event.position()/self.scale):
            self.reset_view()

    def draw_cloud(self, p, radar, status, error):
        c = self.colors
        rect = self.viewport
        x, y = rect.left(), rect.top()
        if rect.width()-256/self.scale > 360:
            label(p, x+154, 362, "Drag to rotate  ·  Scroll to zoom", c.muted, 12)
        points, targets, height, mars_poses = None, [], 0, []
        if radar:
            _, fn, points, targets, processed, height = radar
            if self.mars_session and processed.get("mars_session") is self.mars_session:
                mars_poses = processed.get("mars_poses")
                # Keep old recorded samples usable while the live sender
                # migrates from the original one-pose field.
                if mars_poses is None:
                    old_pose = processed.get("mars_pose")
                    mars_poses = [old_pose] if old_pose else []
            now = time.monotonic()
            mars_poses = [pose for pose in mars_poses
                          if now-pose.get("completed_at", 0) <= 0.5]
            mars_poses.sort(key=lambda pose: pose.get("track_id", -1))
            status = f"{len(targets)} target{'s' if len(targets) != 1 else ''} detected" if targets else "No targets detected"
            assoc = "Associated" if processed["association_valid"] else "No association"
            count = "No point cloud" if points is None else f"{len(points)} pts"
            label(p, rect.right()-357, y-19, f"Frame {fn}   /   {count}   /   {assoc}", c.muted, 13)
        label(p, x+5, y-19, status, c.teal if radar else c.amber, 16, True)
        p.save()
        plot_background(p, rect, c.cloud, c is DAY)
        ca, sa = math.cos(self.azimuth), math.sin(self.azimuth)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        def rotate(u, v, z):
            v -= 2
            return u*ca-v*sa, (u*sa+v*ca)*sp+(z-height/2)*cp

        # Expand to include distant returns without zooming in and out each frame.
        xy = [rotate(u, v, z) for u, v, z, _ in points or ()]
        centers = [rotate(u, v, z) for _, u, v, z in targets]
        pose_colors = (c.blue, c.stop)
        visible_poses = []
        for index, pose in enumerate(mars_poses):
            joints = pose.get("joints") if pose.get("valid") else None
            if joints is not None:
                visible_poses.append((pose, joints,
                                      [rotate(*joint) for joint in joints],
                                      pose_colors[index % len(pose_colors)]))
        all_pose_xy = [coords for _, _, pose_xy, _ in visible_poses
                       for coords in pose_xy]
        for dx, dy in xy + centers + all_pose_xy + [rotate(0, 0, height)]:
            self.span_x = max(self.span_x, abs(dx))
            self.span_y = max(self.span_y, abs(dy))
        scale = min((rect.width()/2-16)/self.span_x, (rect.height()/2-16)/self.span_y)*self.zoom
        cx, cy = rect.center().x(), rect.center().y()

        def screen(dx, dy):
            return cx+scale*dx, cy-scale*dy

        def project(u, v, z):
            return screen(*rotate(u, v, z))

        for i in range(-4, 5):
            line(p, *project(i, 0, 0), *project(i, 8, 0), c.line)
            line(p, *project(-4, i+4, 0), *project(4, i+4, 0), c.line)
        ox, oy = project(0, 0, height)
        line(p, *project(0, 0, 0), ox, oy, c.muted)
        box(p, ox-5, oy-5, 10, 10, c.text, r=2)
        ax, ay = x+48, rect.bottom()-46
        for axis, dx, dy, color in [("X", ca, -sa*sp, c.blue), ("Y", -sa, -ca*sp, c.teal),
                                     ("Z", 0, -cp, c.amber)]:
            line(p, ax, ay, ax+dx*26, ay+dy*26, color, 2)
            label(p, ax+dx*37, ay+dy*37+4, axis, color, 12, True, True)
        for coords, (_, _, _, snr) in zip(xy, points or ()):
            px, py = screen(*coords)
            box(p, px-2, py-2, 4, 4, c.teal if snr >= 10 else c.blue, r=2)
        for pose, pose_joints, pose_xy, pose_color in visible_poses:
            for start, end in MARS_CONNECTIONS:
                line(p, *screen(*pose_xy[start]), *screen(*pose_xy[end]),
                     pose_color, 2)
            for coords in pose_xy:
                px, py = screen(*coords)
                box(p, px-3, py-3, 6, 6, pose_color, c.text, 3)
            anchor_x, anchor_y = screen(*pose_xy[18])
            state = " HOLD" if pose.get("held") else ""
            label(p, anchor_x+8, anchor_y-8,
                  f"MARS #{pose.get('track_id', '?')}{state}",
                  pose_color, 12, True)
        for coords, (tid, u, v, _) in zip(centers, targets):
            px, py = screen(*coords)
            line(p, px, py, *project(u,v,0), c.amber)
            box(p, px-10, py-10, 20, 20, "#33ffbe60", c.amber, 10)
            label(p, px+14 if px < rect.right()-52 else px-44, py+5, f"#{tid}", c.amber, 14, True)
        if error:
            p.fillRect(rect, QColor("#de" + c.cloud[1:]))
            p.setFont(self.font())
            p.setPen(QColor(c.amber))
            p.drawText(rect.adjusted(24, 10, -24, -10), Qt.AlignCenter | Qt.TextWordWrap,
                       f"Retrying radar connection. Check COM ports in Settings.\n{error}")
        p.restore()
        label(p, x, rect.bottom()+31, "●  Returns", c.teal, 13)
        label(p, x+102, rect.bottom()+31, "◎  TI targets", c.amber, 13)
        mars_status = None
        if (self.mars_session and radar and
                processed.get("mars_session") is self.mars_session):
            mars_status = processed.get("mars_status")
        if mars_status:
            label(p, x+217, rect.bottom()+31, mars_status, c.amber, 13)
        elif mars_poses:
            valid_poses = [pose for pose in mars_poses if pose.get("valid")]
            held_count = sum(bool(pose.get("held")) for pose in valid_poses)
            timings = [pose["inference_ms"] for pose in valid_poses
                       if pose.get("inference_ms") is not None]
            if valid_poses:
                timing = max(timings) if timings else None
                mars_text = f"●  MARS {len(valid_poses)}/{len(mars_poses)} poses"
                if held_count:
                    mars_text += f" · {held_count} hold"
                if timing is not None:
                    mars_text += f" · {timing:.0f} ms"
            else:
                mars_text = f"●  MARS 0/{len(mars_poses)} valid"
            label(p, x+217, rect.bottom()+31, mars_text,
                  c.blue if valid_poses else c.stop, 13)
        label(p, rect.right()-186, rect.bottom()+31, "Ground frame   /   1 m grid", c.muted, 13)
