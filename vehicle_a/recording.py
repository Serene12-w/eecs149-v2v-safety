"""Vehicle A experiment logs. Capture producers never wait for disk or plotting."""
import csv
from datetime import datetime
import json
from queue import SimpleQueue
import threading
import time


class Recorder:
    def __init__(self):
        self.lock = threading.Lock()
        self.active = False
        self.folder = self.worker = self.error = None

    def start(self, root, sending):
        folder = root / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        folder.mkdir(parents=True)
        self.folder, self.vehicles, self.error = folder, 0, None
        self.queue = SimpleQueue()
        self.worker = threading.Thread(target=self._save, name="experiment")
        with self.lock:
            self.start_time = time.perf_counter()
            self.active = True
            self.queue.put(("event", 0., "RECORD"))
            if sending:
                self.queue.put(("event", 0., "SEND_ON"))
        self.worker.start()
        print(f"Recording to {folder}", flush=True)

    def put(self, kind, now, value):
        with self.lock:
            if not self.active or now < self.start_time:
                return
            if self.queue.qsize() >= 512:
                self.error = "Disk writer fell behind. Recording stopped early."
                self.active = False
                self.queue.put(None)
                return
            self.queue.put((kind, round(now-self.start_time, 6), value))

    def stop(self):
        with self.lock:
            if self.active:
                self.active = False
                self.queue.put(("event", round(time.perf_counter()-self.start_time, 6), "STOP_RECORD"))
                self.queue.put(None)

    def _save(self):
        try:
            self._write_logs()
            if not self.error:
                plot_response(self.folder)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
            self.stop()
        if self.error:
            print(f"Recording incomplete: {self.error}", flush=True)
        else:
            print(f"Saved {self.folder} ({self.vehicles} vehicle packets)", flush=True)

    def _write_logs(self):
        def log(name):
            return (self.folder / name).open("x", newline="", encoding="utf-8", buffering=1)

        with log("events.csv") as e, log("vehicle.csv") as v, log("tracks.csv") as t, log("clouds.jsonl") as c:
            events, cars, tracks = map(csv.writer, (e, v, t))
            events.writerow(["time_s", "event"])
            fields = "state risk reason data_valid pose_valid controller_stale controller_age_ms odom_age_ms radar_age_ms session_id seq controller_seq".split()
            cars.writerow(["time_s", "car_x", "car_y", "actual_vx", "cmd_vx", *fields, "status_json"])
            tracks.writerow("time_s session_id sensor_epoch frame sent ped_id ped_x ped_y ped_vx ped_vy tracking_state position_source activity speed_change".split())
            while (item := self.queue.get()) is not None:
                kind, ts, data = item
                if kind == "event":
                    events.writerow([ts, data])
                elif kind == "vehicle":
                    pose, vel = data["pose"], data["velocity"]
                    cars.writerow([ts, pose["x"], pose["y"], vel["actual_vx"], vel.get("cmd_vx"),
                                   *(data.get(k) for k in fields), json.dumps(data, separators=(",", ":"))])
                    self.vehicles += 1
                else:
                    people = data.pop("tracks")
                    c.write(json.dumps(dict(time_s=ts, **data), separators=(",", ":"))+"\n")
                    for person in people:
                        tracks.writerow([ts, data["session_id"], data["sensor_epoch"], data["frame"],
                                         data["sent"], person["id"], *(person["pos"] or ("", "")),
                                         *person["vel"], person["tracking_state"], person["position_source"],
                                         person["activity_state"], person["speed_change"]])


def first_entry(rows):
    """First measured outside -> inside transition, never across tracks or radar resets."""
    previous = {}
    for row in rows:
        if row["position_source"] not in ("observed", "weak") or row["tracking_state"] not in ("OBSERVED", "WEAK"):
            continue
        key = row["session_id"], row["sensor_epoch"], row["ped_id"]
        inside = 1.50 < float(row["ped_x"]) < 2.40 and abs(float(row["ped_y"])) < .75
        if inside and previous.get(key) is False:
            return float(row["time_s"])
        previous[key] = inside


def plot_response(folder):
    # Load only after the logs are closed. No Qt or live samples on this thread.
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg

    def read(name):
        with (folder / name).open(encoding="utf-8", newline="") as f:
            return list(csv.DictReader(f))

    people, cars, events = map(read, ("tracks.csv", "vehicle.csv", "events.csv"))
    fig = Figure(figsize=(11, 8), dpi=150)
    FigureCanvasAgg(fig)
    axes = fig.subplots(4, sharex=True)
    fig.subplots_adjust(left=.14, right=.96, top=.86, bottom=.10, hspace=.22)
    fig.suptitle("End-to-end system response", x=.14, y=.96, ha="left", weight="bold", fontsize=18)
    pos, risk, speed, state = axes
    nan = float("nan")
    groups = {}
    for row in people:
        key = row["session_id"], row["sensor_epoch"], row["ped_id"]
        if row["ped_y"] and row["position_source"] in ("observed", "weak"):
            groups.setdefault(key, []).append((float(row["time_s"]), float(row["ped_y"])))
    pos.axhspan(-.75, .75, color="#e9ae43", alpha=.12)
    for key, points in groups.items():
        pos.plot(*zip(*points), ".", ms=4, label="ID "+key[-1])
    if groups:
        pos.legend(loc="upper right", ncol=min(4, len(groups)), fontsize=8)
    else:
        pos.text(.5, .5, "No measured tracks", transform=pos.transAxes, ha="center")

    # Break traces across telemetry outages. Keep actual odometry when radar alone is stale.
    times, actual, command, levels, states = [], [], [], [], []
    brake = None
    for row in cars:
        ts = float(row["time_s"])
        if times and ts-times[-1] > .3:
            times.append(times[-1]+.1)
            for values in (actual, command, levels, states):
                values.append(nan)
        times.append(ts)
        live = row["controller_stale"] != "True"
        valid = live and row["pose_valid"] != "False" and float(row["odom_age_ms"] or 0) <= 500
        actual.append(float(row["actual_vx"]) if valid else nan)
        command.append(float(row["cmd_vx"] or nan) if live else nan)
        levels.append({"LOW": 0, "MEDIUM": 1, "HIGH": 2}.get(row["risk"], nan) if live else nan)
        states.append({"NORMAL": 0, "SLOW": 1, "STOP": 2}[row["state"]] if live else nan)
        if brake is None and states[-1] == 2 and row["reason"] in (
                "YIELD_AT_STOP_LINE", "PEDESTRIAN_STARTING_OR_ACCELERATING"):
            brake = ts
    for ax, values, labels, color in [(risk, levels, ["LOW","MEDIUM","HIGH"], "#bd7e16"),
                                       (state, states, ["NORMAL","SLOW","STOP"], "#147664")]:
        ax.step(times, values, where="post", color=color, lw=2, marker=".", ms=3)
        ax.set_yticks(range(3), labels)
        ax.set_ylim(-.35, 2.35)
    if cars:
        speed.plot(times, actual, ".-", color="#276bac", lw=2, ms=3, label="Measured")
        speed.step(times, command, where="post", color="#526074", ls="--", label="Command")
        speed.legend(loc="upper right", ncol=2, fontsize=8)
    else:
        for ax in axes[1:]:
            ax.text(.5, .5, "No vehicle telemetry", transform=ax.transAxes, ha="center")
    sent = next((float(r["time_s"]) for r in events if r["event"] == "SEND_ON"), None)
    for x, (name, ts, color) in zip((.14,.39,.66), [("UDP enabled", sent, "#50657c"),
            ("Zone entry", first_entry(people), "#b66b00"), ("Pedestrian STOP", brake, "#bd3745")]):
        label = "unobserved" if ts is None else f"{ts:.3f} s"
        fig.text(x, .90, f"{name}   {label}", color=color, fontsize=10)
        if ts is not None:
            for ax in axes:
                ax.axvline(ts, color=color, ls="--", lw=1.3)
    for ax, title in zip(axes, ("Pedestrian Y (m)", "Risk", "Speed (m/s)", "Control")):
        ax.set_ylabel(title, labelpad=10)
        ax.grid(alpha=.18)
        ax.spines[["top","right"]].set_visible(False)
    state.set_xlim(0, max(.1, float(events[-1]["time_s"])))
    state.set_xlabel("Time since Record on Vehicle A (s)")
    fig.savefig(folder / "response.png")
