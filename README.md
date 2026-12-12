# Collaborative Vehicular Perception

**EECS 149 · Fall 2026 · Group 14**  
Ke Geng · Xinyue Zhang · Katrina Zhu

> A cooperative V2V system that shares pedestrian motion data to help a mobile
> robot respond to collision risks beyond its own line of sight.

![Concept illustration of a vehicle blind spot and wireless sharing between two vehicles](docs/images/v2v-blind-spot-concept.png)

> **Status:** Pedestrian tracking is working with the TI IWR6843ISK radar. The
> tracker outputs track IDs, position and velocity estimates, and timestamps.
> The full pipeline from live radar input to physical braking on Robot B has
> not yet been validated end to end. A standalone Python simulation is available.

## Contents

- [Overview](#overview)
- [System architecture](#system-architecture)
- [Proposed hardware](#proposed-hardware)
- [Demo scenario](#demo-scenario)
- [Run the software prototype](#run-the-software-prototype)
- [Real hardware](#real-hardware)
- [Risks and validation](#risks-and-validation)
- [Schedule](#schedule)
- [Team](#team)

## Overview

When an obstacle blocks a robot's view of a pedestrian, a second sensing
platform can share the missing information. Vehicle A uses mmWave radar to
detect and track the pedestrian. Robot B receives the track, aligns it with its
own coordinate frame, predicts motion, and selects a safe speed.

The image above is a **concept illustration** of the visibility problem and
wireless sharing. It is not a photograph of the completed hardware demo.

## System architecture

| Stage | Function |
| --- | --- |
| **Sense** | Radar A captures timestamped point clouds or target observations. |
| **Estimate** | Track pedestrians and estimate track ID, position, and velocity. Pose estimation and human activity recognition (HAR) may provide activity cues such as standing or walking. |
| **Share** | Vehicle A sends UDP JSON over Wi-Fi; Vehicle B bridges it to ROS 2. |
| **Predict** | The simulation supports trajectory prediction; the real robot currently retains the original region/activity decision rules. |
| **Respond** | An FSM selects `NORMAL`, `SLOW`, or `STOP` and publishes to `/commands/velocity` (configurable). Wheel odometry provides world x/y/yaw and velocity feedback. |

## Proposed hardware

| Component | Role |
| --- | --- |
| TI IWR6843ISK mmWave radar | Stationary sensing at Vehicle A; UART/USB connection to a laptop or PC |
| Raspberry Pi 4 | Runs ROS 2 nodes on Robot B for coordinate transforms, prediction, risk assessment, and control |
| Kobuki mobile base | Executes velocity commands and provides wheel odometry |
| Wi-Fi LAN | Connects Vehicle A and Robot B |

Alternatives under consideration: IWR6843ISK-ODS or IWRL6432FSPEVM radar, and a
Pololu 3pi+ mobile base.

## Demo scenario

1. Place a cardboard occluder between a pedestrian and Robot B.
2. Radar A tracks the pedestrian despite Robot B's blocked view.
3. Vehicle A shares the pedestrian's motion state with Robot B.
4. Robot B changes between `NORMAL`, `SLOW`, and `STOP` as predicted risk changes.

The planned demo uses a physical mobile base. The current Python prototype is
simulation-only.

## Run the software prototype

The Python prototype has its own setup and command guide:

➡️ **[Software prototype: installation, scenarios, and networking demo](eecs149-v2v/README.md)**

The prototype exercises message transport, coordinate transforms, motion
prediction, collision-risk evaluation, and the `NORMAL` / `SLOW` / `STOP`
controller using simulated tracks. It does not currently connect to TI radar,
ROS 2, or a physical robot.

## Real hardware

- [`vehicle_a/`](vehicle_a/README.md): fixed radar station, filtering, world-frame
  tracks via UDP 5005, and Vehicle B status monitoring via UDP 5006.
- [`vehicle_b/`](vehicle_b/README.md): UDP/ROS bridge, world-pose feedback,
  original region/activity speed rules, explicit state labels and matching status return.
- [`docs/real_hardware_protocol.md`](docs/real_hardware_protocol.md): message
  fields, units, state transitions, reset and staleness semantics.
- [`docs/real_hardware_review.md`](docs/real_hardware_review.md): bugs found and
  verification limits. These changes have offline tests; physical response
  and stopping thresholds still need measurement.

The first odometry sample anchors B's world telemetry origin and initial heading.
Stopping still uses raw odom x, preserving the original controller. Place B at
its marked start and align/reset driver odom as before. Lateral position and
yaw are estimated from odometry; automatic steering correction is not enabled.

## Risks and validation

- **Radar and model compatibility:** Confirm radar inventory and test available
  pose-model weights and preprocessing offline before connecting live input.
- **Wireless timing:** Test two-device Wi-Fi / ROS 2 messaging, sequence order,
  clock offsets, and end-to-end latency.
- **Coordinate calibration:** Measure sensor and robot frames and compare
  transformed tracks with ground truth.
- **Stopping response:** Measure the Kobuki's reaction time and stopping
  distance, then validate risk thresholds and recovery behavior.

Open dependencies include radar access, a pretrained pose checkpoint and its
preprocessing settings, HAR classifier weights, and a Raspberry Pi / Kobuki
checkout.

## Schedule

| Dates | Planned work |
| --- | --- |
| Nov 13–20 | Parallel work on radar and pose weights, Wi-Fi / ROS 2 messaging, and Kobuki motor control / odometry |
| Nov 21–30 | Integrate Radar A and Robot B, calibrate frames, and run occlusion trials |
| Dec 1–11 | Milestone 2 review (Dec 3); measure timing and stopping behavior and fix integration issues |
| Dec 12–18 | Final demo (Dec 17) and report (Dec 18) |

Course checkpoints: Milestone 1 — Nov 12 · Milestone 2 — Dec 3 · Expo — Dec 17 ·
Final report — Dec 18.

## Team

- Ke Geng
- Xinyue Zhang
- Katrina Zhu
