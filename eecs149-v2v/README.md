# EECS 149A — Collaborative Vehicular Perception

Hardware-free Python backbone for cooperative pedestrian collision avoidance.
Vehicle A generates mock radar tracks; a separate process sends JSON over real
localhost UDP to Vehicle B, which transforms tracks, predicts motion, evaluates
risk and commands a virtual robot through NORMAL / SLOW / STOP.

The original planning repository `../eecs149-v2v-safety` is preserved unchanged.
No TI radar, ROS 2, motor driver, pose model or HAR model is integrated.

## Windows setup

Run in PowerShell with Python 3.11 or newer:

```powershell
cd C:\VScode\eecs149-v2v
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m v2v demo --scenario crossing
```

The demo starts Vehicle A as a spawned process; Vehicle B runs in the parent.
Simulation uses fixed 0.1-second steps. UDP delivery is synchronized so repeated
demo runs produce identical logical results; GUI replay starts after simulation.
Close the plot to exit. Scenarios: `crossing`, `safe`, `standing`.

```powershell
python -m v2v demo --scenario safe
python -m v2v demo --scenario standing
python -m v2v demo --scenario crossing --delay 0.2
python -m v2v demo --headless --snapshot artifacts/crossing.png
python -m pytest -q
```

Use the virtual environment's Python in the above commands if it is not activated.
Each run writes `artifacts/run.json`; use `--log` for a different output path.
`--headless` runs without a plot; `--snapshot` exports an event frame to PNG.
The safe scenario reaches NORMAL; crossing and standing/walking produce HIGH
risk and STOP, then recover once the pedestrian has passed. All runs start in
STOP until fresh low-risk evidence satisfies the recovery and hold timers.

## Two independent terminals

For an unsynchronized real-time networking demonstration, choose a common future
Unix start time. In terminal B, compute it and start the receiver:

```powershell
$epoch = [DateTimeOffset]::UtcNow.ToUnixTimeSeconds() + 30
$epoch
python -m v2v receiver --epoch $epoch --session trial-1 --duration 12
```

Before that time, in terminal A substitute the printed number:

```powershell
python -m v2v sender --epoch 1790000000 --session trial-1 --scenario crossing --duration 12
```

Replace `1790000000` with the actual printed value. Both processes must use the
same `--epoch`, `--session`, `--dt`, `--duration` and `--port` (default 5005).
Start the receiver first. Receiver samples half a tick after the nominal sender
time to allow localhost delivery. OS scheduling and UDP loss may cause stale or
future packets to be rejected and the robot to stop; use `demo` for deterministic
results. `--delay` on the sender queues packets by logical time (rounded up to a
tick), without changing acquisition timestamps. Delay above 0.5s causes fail-safe
STOP. The networking host defaults to loopback; this unauthenticated prototype
is intended for local testing.

## Design and extension

Read [architecture](docs/architecture.md) and [message protocol](docs/message_protocol.md)
for interfaces, coordinate frames, timing and replacement points. Modules are
small and typed, with standard-library runtime logic and Matplotlib visualization.
NumPy is included in the requested dependency set for future adapters; the current
2D implementation uses scalar math.

This is a software simulation, not a validated vehicle safety controller. It uses
perfect tracks, known calibration, constant-velocity predictions, ideal immediate
braking, and no occlusion, sensor noise, braking distance or human intent model.
