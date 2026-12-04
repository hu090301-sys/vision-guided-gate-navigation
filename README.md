# Vision-Based Autonomous Ring Traversal for a Quadrotor

[![tests](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml/badge.svg)](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml)
[![license](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![python](https://img.shields.io/badge/python-3.10%20%7C%203.11%20%7C%203.12-blue.svg)](https://www.python.org/)

A layered, ROS-free autonomous navigation stack for a quadrotor — from perception to actuation on an embedded Linux platform.

> **Platform:** Raspberry Pi 5 (Ubuntu) · Holybro Kakute H7 V1.5 (STM32H743) · ArduPilot Copter **4.6** (hardware reads back 4.6.3 stable) · MAVLink · OpenCV
> **Focus:** vision-based autonomous navigation · embedded systems · control · computer vision
> **Evidence:** 1251-parameter read-back from the physical controller · 22 committed logs from 10 ArduPilot runs (MAVLink tlog, DataFlash, mission log) · 5/5 cold-start trials · 3/3 through-ring trials with ≥0.30 m clearance · tests that fail when a published number drifts from its log
> 中文版见 [README.zh-CN.md](README.zh-CN.md)

## Why this project matters

A complete **cyber-physical system** — not a scripted demo — spanning four ECE sub-domains:

- **Embedded systems** — layered STM32H743 flight controller ↔ Raspberry Pi 5 companion computer, UART/MAVLink heterogeneous communication, hardware selection driven by protocol/flash-capacity analysis (F722 → H743).
- **Control theory** — image-based visual servoing (IBVS) with a four-channel PID (anti-windup, derivative low-pass, deadband with derivative-kick reset) mapping pixel error straight to velocity setpoints, plus an 11-state navigation state machine.
- **Computer vision** — dual-window HSV segmentation (red spans the 0°/180° hue boundary) with contour/ellipse fitting (main stack); monocular PnP pose estimation with ambiguity resolution for GPS-denied navigation (early stack).
- **Systems integration** — three-tier safety gating, heartbeat/ACK-based fail-safe, and a mock hardware layer that lets the whole mission run without a vehicle.

### Main stack at a glance

```mermaid
flowchart TD
    P["01 Perception<br/>dual-window HSV red ring + ellipse fit<br/>→ pixel error ex, ey"] --> D["02 Decision<br/>11-state mission<br/>search → align → pass → land / abort"]
    D --> C["03 Control<br/>four-channel PID visual servoing<br/>→ vx, vy, vz, yaw_rate"]
    C --> A["04 Actuation<br/>MAVLink GUIDED setpoints<br/>→ ArduPilot 400 Hz inner loop → motors"]
    A -->|"pose → projected ring image (world camera, SITL measured)"| P
```

The feedback edge is measured, not assumed: the `world` camera renders the ring from the aircraft's actual position/attitude, so convergence can only come from the controller's own velocity commands. That loop handed over three defects in sequence — the pixel-error-to-velocity axis mapping, a vertical channel where one PID consumed both metres and pixels, and a pass phase that gave up on vision too early. With all three fixed, three cold starts cross the ring plane 0.013–0.054 m from its centre, leaving ≥0.30 m of single-side clearance after subtracting the airframe radius — see [results §9](docs/results.md) and [work queue 06](docs/work-queue/06-through-ring-accuracy.md).

| Metric | Value |
| :--- | :--- |
| Test suite | 200 unit tests, all passing |
| Perception latency | 1.2 ms/frame (synthetic) · 1.9 ms/frame (test gate image), 640×480¹ |
| Detection rate | 142/180 = 78.9% on the test gate video |
| End-to-end SITL | full 11-state path to `FINISH`, **5/5** cold-start trials |
| GPS-denied SITL (measured) | pre-arm check refuses arming (`Arm: AHRS: waiting for home`); mission aborts at `ARM`³ |
| Real perception in the loop | video → PID → velocity → flight controller, ~42 s full run |
| Line coverage | 79%² |
| Code quality | zero `ruff` violations |
| CI | 3 Python versions (3.10/3.11/3.12) + lint + coverage |
| Languages | ~3,700 lines Python + ~665 lines C++ |

¹ measured on an x86-64 dev machine; Raspberry Pi 5 figures pending.
² `python -m pytest tests/ --cov=. --cov-report=term` → `TOTAL ... 79%` (line-rate 0.7861 in `coverage.xml`); measured on Python 3.10. See [**Measured results**](docs/results.md).
³ `GPS1_TYPE=0` and everything else unchanged; 3/3 cold-start runs identical. See [`docs/results.md` §7](docs/results.md).

📚 **Deeper reading:** [**Measured results**](docs/results.md) · [System architecture](docs/architecture.md) · [Design decisions (ADR)](docs/design-decisions.md) · [Contributing](docs/contributing.md)

## Validation status

Each claim below maps to an artifact committed in this repository. Published numbers are
regenerated from those artifacts by `scripts/`, and `tests/` fails when a figure drifts from
its log (`tests/test_telemetry_tools.py`, `tests/test_analyze_gps_denied.py`,
`tests/test_world_camera_logs.py`).

| Layer | Verified | Method / evidence |
| :--- | :--- | :--- |
| Flight controller | Copter **4.6.3 stable**, sysid 1, 1251 parameters, `FS_GCS_ENABLE=0` | Read-only MAVLink session over USB (COM9); [`docs/hardware/`](docs/hardware/README.md) |
| Airframe | Assembled Kakute H7 quadrotor | Three photographs archived in [`docs/hardware/`](docs/hardware/README.md) |
| MAVLink link | Connect, mode switch, arm, take-off, land, self-disarm | ArduPilot instance (SITL), one `COMMAND_ACK` per command |
| Mission logic | 11-state path to `FINISH`, **5/5** cold starts, 426–445 steps | `main.py --sitl`; telemetry in [`docs/sitl/`](docs/sitl/README.md) |
| Visual servoing | Pixel error → velocity sign; convergence from feedback alone; 0.013–0.054 m from ring centre | `world` camera (pose-driven pinhole projection), before/after pair + 3 through-ring cold starts |
| Perception | 142/180 = 78.9% on the test-gate video, 1.2–1.9 ms/frame | `scripts/bench_perception.py`, 640×480 |
| Fail-safe | Pre-arm refusal without GPS; GCS failsafe → RTL when the heartbeat stops | 3 cold starts + control experiment |

Flight-side runs execute against an ArduPilot SITL instance (quad frame, simulated GPS);
the hardware rows above are identification and firmware state of the physical controller.
What remains before an airframe flight test is tracked in the [work queue](docs/work-queue/README.md).

One link layer, two transports: `SitlController` opens whatever `mavlink_connection` string it is
given, so the same command layer that drives the SITL runs over `udp:` drives a real aircraft over
`serial:/dev/ttyACM0` (`app.mode: real` refuses to start without one, in `src/controller_factory.py`).

### Two findings worth reading

- **Three real control defects, exposed only by closing the loop.** The `world` camera renders
  the ring from the aircraft's actual pose, so convergence can come from nothing but the controller.
  The loop gave them up one at a time: the pixel-error-to-velocity axis mapping (alignment
  20 s timeout → 8.21 s convergence, lateral miss 1.866 m → 0.252 m); a vertical channel where a
  single PID consumed both metres and pixels, driving height into a self-excited oscillation
  between 0.39 m and 1.73 m; and a `PASS_RING` phase that stopped looking at the ring and carried
  that oscillation peak into the gate. After all three, three cold starts cross the plane
  0.013–0.054 m from centre, with ≥0.30 m clearance left after the airframe radius
  ([results §9](docs/results.md), [work queue 06](docs/work-queue/06-through-ring-accuracy.md)).
  The earlier `mock` / `video` cameras could not expose any of them: their images do not respond to
  motion, and the state machine reached `FINISH` regardless.
  The earlier `mock` and `video` sources never exposed this: both render frames independently of
  motion, and the state machine reaches `FINISH` either way.
- **Parameters the firmware was silently dropping.** A read-back on a running instance showed
  `GPS_TYPE` and `FS_GCS_ENABL` being discarded under 4.6 (they are now `GPS1_TYPE` /
  `FS_GCS_ENABLE`), so every logged run had flown with GPS while the file claimed otherwise.
  With `GPS1_TYPE=0` the pre-arm check refuses to arm (`Arm: AHRS: waiting for home`) and the
  mission aborts at `ARM` — 3/3 runs identical, 521/521/520 refusals. A control experiment then
  established that `FS_GCS_ENABLE=1` is only checked once the controller has sent a heartbeat;
  the controller can now do so (`mavlink.send_heartbeat_hz`, default **0** = off), and with it
  enabled an interrupted heartbeat made the flight controller switch to RTL. See
  [results §7–§8.1](docs/results.md).

**Tests:** 200 unit tests pass on a hardware-less machine (`200 passed`; on a host with a real
`/dev/video*` the three no-hardware camera cases skip). CI covers 3 Python versions + lint + coverage.


![Demo: ring detection + PnP pose + four-state navigation + velocity commands](docs/demo.gif)

*This GIF demonstrates the **early (reference) stack**, not the main stack: the green ellipse is the detection output, the bottom bar shows live velocity commands and estimated distance, and the four states come from the PnP-based state machine (`scripts/make_demo.py` → `control/state_machine.py` + `perception/pose_estimator.py`). The main stack uses IBVS with an 11-state mission instead. The traverse distance threshold is relaxed in the demo so all four states appear in a short clip; see `config/gate_config.yaml` for production values.*

---

## Repository layout — which entry point is main?

This repository contains **two generations** of the project. Both are kept to show the engineering evolution. **The main stack is the primary entry point**: it carries the PID visual servoing, the 11-state mission and the safety gates. The early stack is kept as a reference implementation.

| Generation | Entry point | Scale | Role |
| :--- | :--- | :--- | :--- |
| **Main stack (primary entry point)** | `main.py` + `src/` + `vision/` + `mission/` | ~1,700 lines, 200 tests | Full 5-layer stack: PID visual servoing, dual-window red-ring HSV, 11-state SITL mission, safety gates, camera HAL. |
| Early stack (reference) | `scripts/run_navigation.py` + `perception/` + `control/` + `communication/` | ~1,400 lines; tests live in the main suite | Simpler PnP-based stack; kept because it documents the camera-to-body frame-convention fix and the MAVLink failsafe design. Not the main entry point. |
| Legacy C++ detector | `legacy/orbbec_circle_detection/` | 665 lines, 4 modules + CMake | Feb 2026 Orbbec-camera circle detector (`cv::HoughCircles`), preserved as historical code. |

The two stacks use separate configuration files — `config.yaml` for the main stack, `config/gate_config.yaml` for the early stack. Do not mix their Python modules.

### Main-stack module map

| Directory | File | Responsibility |
| :--- | :--- | :--- |
| root | `main.py` | CLI entry: three modes (`--demo` / `--config` / `--sitl`) |
| `src/` | `utils.py` | Logging, YAML loading, Clock, FPSLimiter |
| | `safety.py` | `SafetyConfig` (frozen) + `require_simulation` / `guard_arm` / `guard_takeoff` |
| | `pid_controller.py` | General PID: anti-windup, output clamp, derivative low-pass |
| | `visual_servo.py` | Four-channel PID visual servoing: pixel error → velocity setpoints |
| | `mavlink_controller.py` | Mock MAVLink controller (pure simulation) |
| | `mavlink_sitl.py` | SITL MAVLink controller: 10 s connect / 5 s ACK / telemetry thread lock |
| | `camera.py` | `Camera` Protocol + `MockCamera` + `VideoCamera` |
| | `sim_camera.py` | `PoseCamera`: ring rendered from aircraft pose (pinhole projection, SITL closed-loop test) |
| | `camera_real.py` | `RealCamera` (USB/CSI) + `OrbbecCamera` (RGB-D) |
| | `controller_factory.py`, `camera_factory.py` | Hardware abstraction factories |
| `vision/` | `ring_detector.py` | Dual-window HSV red-ring detection |
| | `hsv_calibrator.py` | 10 trackbars + 6 presets + JSON profile manager |
| `mission/` | `state_machine.py` | 10-state mission + `DemoSimulation` (Gaussian-random-walk wind model) |
| | `sitl_mission.py` | 11-state full SITL autonomous-flight state machine |
| `tests/` | 16 test files | 200 unit tests |

---

## System architecture

```
Ground station  Mission Planner / QGC
   │  MAVLink over USB-C (tuning) / telemetry
   ▼
Companion computer  Raspberry Pi 5 + Ubuntu
   ├─ vision/     OpenCV ring detection (dual-window HSV)
   ├─ mission/    11-state navigation state machine
   ├─ src/        Four-channel PID visual servoing + safety gates
   └─ src/        pymavlink ↔ flight controller
   │  MAVLink over UART (Telem2, 115200)
   ▼
Flight controller  Kakute H7 (STM32H743) + ArduPilot
   ├─ IMU + barometer altitude hold (no GPS)
   ├─ Attitude/position inner loop (400 Hz)
   └─ DShot ESC → four motors
```

**Layering principle:** the companion computer runs perception/decision at 20 Hz; the flight controller runs attitude stabilization at 400+ Hz. The companion only sends **velocity setpoints** — attitude estimation and motor mixing stay entirely inside ArduPilot, so the aircraft remains self-stabilizing even if the upper layer crashes.

### Why an H743 flight controller (hardware selection evolution)

The project started on a **RadioLink F722 (STM32F722) + Betaflight** for motor-direction tests and basic serial communication, but autonomous navigation required moving to **Kakute H7 (STM32H743) + ArduPilot** for three hard constraints:

| Constraint | F722 / Betaflight | Why the switch was necessary |
| :--- | :--- | :--- |
| **Protocol** | Betaflight speaks MSP; no MAVLink Offboard interface | Companion computer cannot send `SET_POSITION_TARGET_LOCAL_NED` velocity commands |
| **Flash** | STM32F722 has only 512 KB internal flash | Cannot fit ArduPilot firmware (the 16 MB on-board is blackbox logging, not firmware) |
| **UART** | Too few free UARTs; early workarounds used USB virtual serial | Unreliable under vibration; H743 has enough UARTs for receiver on UART1 and companion on Telem2 |

Moving to H743 enabled the GUIDED-mode MAVLink visual-servoing loop. **Lesson:** verify that a flight controller can carry the target protocol stack before committing to it — otherwise everything downstream is a patch.

### Project timeline

| Date | Milestone |
| :--- | :--- |
| 2025.07 | Purchased RadioLink F722 + 4-in-1 ESC; studied a PX4 + mavros + T265 indoor positioning reference |
| 2025.08.04–08 | Raspberry Pi Ubuntu + ROS2; Orbbec Astra Mini Pro camera driver working (rqt image output) |
| 2025.08.09 | Ran MAVLink code (`mavlink_venv`) |
| 2025.08.14 | Studied PX4-Avoidance open-source obstacle avoidance |
| **2025.08.17** | **Received Kakute H7 V1.5; flashed ArduPilot Copter stable-4.6.2 (from stock Betaflight) via Mission Planner** — flight-controller migration complete |
| 2025.11.01 | Battery charger (b6ac) setup for real-hardware power |
| 2026.01.16 | Ubuntu 22.04 dual-boot; full SITL chain (ArduPilot build + MAVProxy + pymavlink) |
| 2026.01.19 | Python control scripts: `takeoff_land.py`, `fly_square.py` (validated NED position control) |
| 2026.01.21–23 | ROS2 compatibility troubleshooting; switched to Orbbec SDK direct capture |
| 2026.02.03 | Reinstalled SDK1 (Astra Mini Pro does not support SDK2); `pyorbbecsdk` import verified |
| 2026.11–12 | Consolidated the navigation stack (PID visual servoing, 11-state mission, safety gates; 200 unit tests), English README, published on GitHub |

---

## Quick start

### 1. Install dependencies

```bash
python -m pip install -r requirements.txt
```

### 2. Zero-hardware self-check (run this first)

No camera, no flight controller, no simulator needed:

```bash
# Generate synthetic test media
python scripts/generate_test_gate.py

# Pure algorithm self-check: synthetic gate frames → detection → PnP → state machine → control
python scripts/run_navigation.py --source synthetic --no-link --duration 10

# Video replay test (gate approaches from far to near)
python scripts/run_navigation.py --source video --video data/test_gate.mp4 --no-link --duration 10
```

Detection boxes, current state, and velocity commands are displayed on screen; `[DRY-RUN]` logs print controller output.

### 3. Unit tests (200 tests)

```bash
python -m pytest tests/ -q
```

Covers: ring detection, false-positive suppression, frame-rescale coordinate recovery, PnP validity, velocity saturation, four-state transitions, PID anti-windup, deadzone derivative-kick fix, blind-pass forward feed, blind-search altitude hold, safety gates, six HSV presets, Gaussian wind walk, and the full 11-state mission (against a mock vehicle). The failure paths are tested too: stage timeouts, link loss mid-flight, disarm on touchdown, stale-command ACKs, telemetry-thread failure, and the blind-pass policy switch between simulation and real hardware. The numbers quoted from `docs/sitl/` — including the GPS-denied observation table — are pinned to the committed logs, so they cannot drift from the evidence.

> Note: in the synthetic video, even at maximum apparent size the PnP result bottoms out near 1.2 m (the gate is 0.5 m in radius), so replay reaches ALIGN but cannot trigger TRAVERSE (<0.35 m). This is geometrically consistent, not a bug; TRAVERSE is covered by unit tests and triggers naturally on real hardware.

### 4. Main-stack entry point (three modes)

```bash
python main.py --demo                  # Demo visualization (MockCamera + wind walk)
python main.py --config config.yaml    # Normal mode (command-line state transitions)
python main.py --sitl                  # SITL full autonomous flight (11-state machine)
```

### 5. SITL simulation (software-in-the-loop)

Requires Linux + ArduPilot development environment ([setup guide](https://ardupilot.org/dev/docs/building-setup-linux.html)):

```bash
# Terminal 1: start the flight-controller simulator
cd ~/ardupilot
sim_vehicle.py -v ArduCopter --console --map \
  --out udp:127.0.0.1:14550

# Terminal 2: configure config.yaml (app.mode: sitl, mavlink.mode: sitl), then run
python main.py --sitl
```

Alternative: connect the early stack to SITL with `simulation/sitl_launch.sh`.

### 6. Real-hardware deployment (Raspberry Pi 5)

```bash
python scripts/run_navigation.py --source camera --link serial --camera-index 0
```

Wiring (companion computer ↔ flight controller Telem2):

| Signal | FC Telem2 | Raspberry Pi |
| :--- | :--- | :--- |
| TX | TX2 | RX (GPIO15) |
| RX | RX2 | TX (GPIO14) |
| GND | GND | GND |
| 5V | 5V | 5V (optional; leave unconnected if Pi is powered separately) |

The receiver remains on UART1 (`RX1`) and does not conflict with Telem2.

---

## ⚠️ Real-hardware safety checklist

1. **Propellers-off ground test:** use Mission Planner's `MAV_CMD_DO_MOTOR_TEST` to verify each motor's direction, including the `SERVO*_REVERSED` correction on motors 2 and 4.
2. **RC override:** the receiver (CRSF/SBUS over UART1) must be able to switch back to manual mode at any time.
3. **Failsafe:** configure `FS_GCS_ENABLE=1` (Copter 4.6 name, not `FS_GCS_ENABL`) and low-battery return/land. The GCS failsafe is only checked after the flight controller has seen a heartbeat from `SYSID_MYGCS`: set `mavlink.send_heartbeat_hz: 1` to enable it (default 0 = off). **Only enable on a vehicle whose return-to-launch point, site and manual override are confirmed** — an onboard-computer freeze longer than `FS_GCS_TIMEOUT` (default 5 s) triggers RTL. Simulated and verified in [`docs/results.md` §8.1](docs/results.md); see [work queue 05](docs/work-queue/05-gcs-heartbeat-failsafe.md).
4. **No automatic arming in the early-stack script:** arming is performed manually from the ground station or RC transmitter. The main stack gates real arming/takeoff behind `SafetyConfig` (`allow_real_arm`, `allow_real_takeoff`).
5. **Hover test in an open area first:** confirm that a forward velocity command actually produces forward flight before approaching a gate.

---

## Hardware list

| Part | Model / spec | Notes |
| :--- | :--- | :--- |
| Companion computer | Raspberry Pi 5, Ubuntu | Target deployment platform |
| Flight controller | Holybro Kakute H7 V1.5 (STM32H743) | ArduPilot Copter stable-4.6.2; GUIDED-mode MAVLink |
| Depth camera | Orbbec Astra Mini Pro | RGB-D; color+depth driver in `camera_real.py`; depth not yet in the control loop |
| General USB camera | Any UVC device | OpenCV `VideoCapture`; `vision.camera.mode: usb` |
| Pi CSI camera | picamera2 | `vision.camera.mode: csi` |
| ESCs / motors | 4-in-1 ESC + four brushless motors | Motor directions corrected via `SERVO*_REVERSED` |
| Propellers | — | Installed in archived photos; remove before any powered test |
| Battery | — | — |
| Receiver | Serial RC receiver (CRSF/SBUS) | On UART1; manual override |
| Telemetry link | MAVLink over UART Telem2, 115200 baud | Companion ↔ flight controller |

**Hardware photos are archived** in [`docs/hardware/`](docs/hardware/README.md): flight controller, board and assembled airframe, plus a 2026-12-04 read-only identification record (Copter 4.6.3, 1251 parameters). The photos establish that a physical platform exists; they are **not** evidence of a real flight.

---

## Configuration

All parameters are externalized:

- Main stack: `config.yaml` — `app`, `safety`, `mavlink`, `mission`, `demo`, `vision` sections.
- Early stack: `config/gate_config.yaml` — ring geometry, HSV window, PID gains, serial parameters.

| Section | Key parameters | Tuning guide |
| :--- | :--- | :--- |
| `vision.red_ring` | `h1_low/high`, `h2_low/high`, `s_low`, `v_low` | Dual H window for red; use the interactive HSV calibrator (`vision/hsv_calibrator.py`) and its 6 presets |
| `gate` / `vision.red_ring` | ring radius | Measure the physical gate radius; PnP accuracy depends on it |
| `camera` | `fx/fy/cx/cy` | Replace defaults with checkerboard calibration |
| `control` | PID gains | Increase in small steps; reduce if oscillation appears |
| `link` | `mode` | `sitl` / `serial` |

---

## Known limitations

Stated against the **main stack** (see [Validation status](#validation-status) for the evidence behind each row):

- **No validated lateral pose source on real hardware.** Body-frame velocity commands need a lateral position/velocity estimate. SITL has simulated GPS; the assembled vehicle has neither GPS nor optical flow, so real-world cross-track control is not a closed loop yet. In simulation, disabling GPS (`GPS1_TYPE=0`) stops the mission even earlier — the flight controller refuses to arm — which is measured, not inferred; whether the physical vehicle behaves the same is **not** known. See [architecture §9](docs/architecture.md) and [`docs/results.md` §7](docs/results.md).
- **Vision is validated to centimetres on synthetic imagery, not on a real camera.** The `world` camera renders the ring from the aircraft's true pose; three cold starts cross the plane 0.013–0.054 m from centre (≥0.30 m clearance after the airframe radius), after fixing the axis mapping, the vertical channel's mixed units and the blind pass phase. But that image is a pinhole projection with no lighting, texture or lens distortion, and the physical vehicle has neither GPS nor a validated lateral pose source, so this layer waits on hardware. See [results §9](docs/results.md).
- **Single gate.** `ALIGN_RING → PASS_RING` handles one ring; continuous multi-gate runs require resetting the state machine.
- **Color detection is lighting-sensitive.** The six HSV presets help, but strong outdoor sunlight may still require a polarizer or ArUco/AprilTag markers.
- **Depth is not fused.** The early stack captured Orbbec RGB-D data; the main stack does not feed depth into the guidance loop.
- **Raspberry Pi 5 figures are pending.** Latency numbers were measured on an x86-64 dev machine, not on the target platform.

Open work, in the order the repository treats it: bring the aircraft through the ring with the pose-aware camera (06), then fuse depth / add fiducial robustness. Queues 01 (re-fly on hardened code), 02 (GPS-denied behaviour), 03 (pose-aware camera + axis-mapping fix), 04 (consistency check) and 05 (optional GCS heartbeat) are done. See [work queue](docs/work-queue/README.md).

---

## License

See [LICENSE](LICENSE).
