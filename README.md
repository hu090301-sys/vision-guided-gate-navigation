# Vision-Based Autonomous Ring Traversal for a Quadrotor

[![tests](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml/badge.svg)](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml)
[![license](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![python](https://img.shields.io/badge/python-3.10%20%7C%203.11%20%7C%203.12-blue.svg)](https://www.python.org/)

Vision-guided ring traversal on a small quadrotor. Perception, mission logic and visual servoing run on a Raspberry Pi 5; attitude control stays in ArduPilot. No ROS.

> **Platform:** Raspberry Pi 5 (Ubuntu) · Holybro Kakute H7 V1.5 (STM32H743) · ArduPilot Copter **4.6** (hardware reads back 4.6.3 stable) · MAVLink · OpenCV
> **Evidence:** 1251-parameter read-back from the physical controller · 23 committed logs from 10 ArduPilot runs (MAVLink tlog, DataFlash, mission log) · 5/5 cold-start trials · 3/3 through-ring trials with ≥0.30 m clearance · tests that fail when a published number drifts from its log
> 中文版见 [README.zh-CN.md](README.zh-CN.md)

## What the aircraft does

The mission is fixed: take off to 1.5 m, find a red ring, align to it from the camera image,
fly through it, land. The Pi runs that loop at 15 Hz and sends body-frame velocity setpoints.
Attitude estimation and motor mixing stay inside ArduPilot, so the aircraft keeps hovering if
the companion process dies.

The code follows the loop:

- `vision/ring_detector.py` — dual-window HSV (red wraps the 0°/180° hue boundary), morphological
  cleanup, contour and ellipse fitting, ring centre in pixels.
- `mission/sitl_mission.py` — 11 states; every non-terminal one has a timeout and an edge to ABORT.
- `src/visual_servo.py` — four PID channels, pixel error to `vx, vy, vz, yaw_rate`, plus a constant
  forward feed for the pass.
- `src/mavlink_sitl.py` — pymavlink link: connect and ACK timeouts, telemetry thread, optional
  GCS heartbeat.

An older stack (`perception/`, `control/`, `communication/`) solves the same problem with monocular
PnP instead of pixel-error servoing. It is kept as a reference; the section on repository layout
below says which one is the entry point.

### Main stack at a glance

```mermaid
flowchart TD
    P["01 Perception<br/>dual-window HSV red ring + ellipse fit<br/>→ pixel error ex, ey"] --> D["02 Decision<br/>11-state mission<br/>search → align → pass → land / abort"]
    D --> C["03 Control<br/>four-channel PID visual servoing<br/>→ vx, vy, vz, yaw_rate"]
    C --> A["04 Actuation<br/>MAVLink GUIDED setpoints<br/>→ ArduPilot 400 Hz inner loop → motors"]
    A -->|"pose → projected ring image (world camera, SITL measured)"| P
```

The loop closes through the `world` camera. It draws the ring from the aircraft's own position and
attitude, so the only thing that can bring the ring to the centre of the frame is the velocity
command the controller just sent. Closing that loop exposed three defects in sequence; with all
three fixed, three cold starts cross the ring plane 0.013–0.054 m from its centre, which leaves
≥0.30 m of single-side clearance after subtracting the airframe radius
([results §9](docs/results.md), [work queue 06](docs/work-queue/06-through-ring-accuracy.md)).

| Metric | Value |
| :--- | :--- |
| Test suite | 203 unit tests, all passing |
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
² `python -m pytest tests/ --cov=. --cov-report=term` → `TOTAL ... 79%` (line-rate 0.7865 in `coverage.xml`); measured on Python 3.10. See [**Measured results**](docs/results.md).
³ `GPS1_TYPE=0` and everything else unchanged; 3/3 cold-start runs identical. See [`docs/results.md` §7](docs/results.md).

**Further reading:** [Measured results](docs/results.md) · [System architecture](docs/architecture.md) · [Design decisions (ADR)](docs/design-decisions.md) · [Contributing](docs/contributing.md)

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

Flight-side runs execute against an ArduPilot SITL instance (quad frame, simulated GPS); the
hardware rows are identification and firmware state of the physical controller. What stands
between this and an airframe flight test is listed under [known limitations](#known-limitations).

`SitlController` opens whatever `mavlink_connection` string it is given, so the same command path
that drives SITL over `udp:` drives an aircraft over `serial:/dev/ttyACM0`. `app.mode: real`
refuses to start without a connection string (`src/controller_factory.py`).

### What the closed loop exposed

- **Three control defects, all invisible until the loop was closed.** The `world` camera draws
  the ring from the aircraft's pose, so if the ring moves toward the centre of the frame, the
  controller moved it. The loop gave them up one at a time: `ex` and `ey` went to the wrong axes
  (alignment ran out its 20 s timeout, lateral miss 1.866 m; 8.21 s and 0.252 m after the fix);
  the vertical channel fed one PID both metres and pixels, which put height into a 0.39–1.73 m
  oscillation; `PASS_RING` then stopped looking at the ring altogether and carried that
  oscillation peak through the gate. The `mock` and `video` cameras show none of this — their
  frames ignore motion, and the state machine reaches `FINISH` either way.
- **Parameters the firmware was silently dropping.** A read-back on a running instance showed
  `GPS_TYPE` and `FS_GCS_ENABL` being discarded under 4.6 (they are now `GPS1_TYPE` /
  `FS_GCS_ENABLE`), so every logged run had flown with GPS while the file claimed otherwise.
  With `GPS1_TYPE=0` the pre-arm check refuses to arm (`Arm: AHRS: waiting for home`) and the
  mission aborts at `ARM` — 3/3 runs identical, 521/521/520 refusals. A control experiment then
  established that `FS_GCS_ENABLE=1` is only checked once the controller has sent a heartbeat;
  the controller can now do so (`mavlink.send_heartbeat_hz`, default **0** = off), and with it
  enabled an interrupted heartbeat made the flight controller switch to RTL. See
  [results §7–§8.1](docs/results.md).

**Tests:** 203 unit tests pass on a hardware-less machine (`203 passed`; on a host with a real
`/dev/video*` the three no-hardware camera cases skip). CI covers 3 Python versions + lint + coverage.


![Demo: ring detection + PnP pose + four-state navigation + velocity commands](docs/demo.gif)

*This clip is the early (reference) stack, not the main stack. The green ellipse is the detection
output, the bottom bar shows live velocity commands and estimated distance, and the four states come
from the PnP state machine (`scripts/make_demo.py` → `control/state_machine.py` +
`perception/pose_estimator.py`). The traverse threshold is relaxed so all four states fit in a short
clip; production values are in `config/gate_config.yaml`.*

---

## Repository layout — which entry point is main?

Two generations of the project live side by side. **The main stack is the entry point**: PID visual
servoing, the 11-state mission, the safety gates. The early stack is a reference implementation.

| Generation | Entry point | Scale | Role |
| :--- | :--- | :--- | :--- |
| **Main stack (primary entry point)** | `main.py` + `src/` + `vision/` + `mission/` | ~1,700 lines, 203 tests | Full 5-layer stack: PID visual servoing, dual-window red-ring HSV, 11-state SITL mission, safety gates, camera HAL. |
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
| `tests/` | 16 test files | 203 unit tests |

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

**Layering principle:** the companion computer runs perception and decision at 15 Hz; the flight controller runs attitude stabilization at 400+ Hz. The companion only sends **velocity setpoints** — attitude estimation and motor mixing stay inside ArduPilot, so the aircraft remains self-stabilizing even if the upper layer crashes.

### Why an H743 flight controller (hardware selection evolution)

The project started on a **RadioLink F722 (STM32F722) + Betaflight** for motor-direction tests and basic serial communication, but autonomous navigation required moving to **Kakute H7 (STM32H743) + ArduPilot** for three hard constraints:

| Constraint | F722 / Betaflight | Why the switch was necessary |
| :--- | :--- | :--- |
| **Protocol** | Betaflight speaks MSP; no MAVLink Offboard interface | Companion computer cannot send `SET_POSITION_TARGET_LOCAL_NED` velocity commands |
| **Flash** | STM32F722 has only 512 KB internal flash | Cannot fit ArduPilot firmware (the 16 MB on-board is blackbox logging, not firmware) |
| **UART** | Too few free UARTs; early workarounds used USB virtual serial | Unreliable under vibration; H743 has enough UARTs for receiver on UART1 and companion on Telem2 |

Moving to H743 is what made the GUIDED-mode visual-servoing loop possible. The constraint worth
checking before committing to a board is the protocol stack, not the clock speed.

### Project timeline

| Date | Milestone |
| :--- | :--- |
| 2025.07 | Purchased RadioLink F722 + 4-in-1 ESC; studied a PX4 + mavros + T265 indoor positioning reference |
| 2025.08.04–08 | Raspberry Pi Ubuntu + ROS2; Orbbec Astra Mini Pro camera driver working (rqt image output) |
| 2025.08.09 | Ran MAVLink code (`mavlink_venv`) |
| 2025.08.14 | Studied PX4-Avoidance open-source obstacle avoidance |
| **2025.08.17** | **Received Kakute H7 V1.5; flashed ArduPilot Copter (then stable-4.6.2) over the stock Betaflight firmware via Mission Planner** |
| 2025.11.01 | Battery charger (b6ac) setup for real-hardware power |
| 2026.01.16 | Ubuntu 22.04 dual-boot; full SITL chain (ArduPilot build + MAVProxy + pymavlink) |
| 2026.01.19 | Python control scripts: `takeoff_land.py`, `fly_square.py` (validated NED position control) |
| 2026.01.21–23 | ROS2 compatibility troubleshooting; switched to Orbbec SDK direct capture |
| 2026.02.03 | Reinstalled SDK1 (Astra Mini Pro does not support SDK2); `pyorbbecsdk` import verified |
| 2026.11–12 | Consolidated the navigation stack (PID visual servoing, 11-state mission, safety gates; 203 unit tests), English README, published on GitHub. The controller now reads back Copter 4.6.3 |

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

### 3. Unit tests (203 tests)

```bash
python -m pytest tests/ -q
```

The suite covers detection and its failure modes, four-state transitions, PnP validity, PID
anti-windup, the deadzone derivative reset, blind-pass feed-forward, blind-search altitude hold,
the safety gates, the HSV presets, the wind model, and the full 11-state mission against a mock
vehicle. Failure paths get the same treatment: stage timeouts, link loss mid-flight, disarm on
touchdown, stale ACKs, a telemetry thread that dies, and the pass policy switching between
simulation and hardware. Numbers quoted from `docs/sitl/` are pinned to the committed logs.

> In the synthetic video the PnP estimate bottoms out near 1.2 m even at maximum apparent size
> (the gate is 0.5 m in radius), so replay reaches ALIGN but never triggers TRAVERSE (<0.35 m).
> That is geometry, not a bug: TRAVERSE is covered by unit tests and triggers on hardware.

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

## Real-hardware safety checklist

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
| Flight controller | Holybro Kakute H7 V1.5 (STM32H743) | ArduPilot Copter 4.6, reads back 4.6.3; GUIDED-mode MAVLink |
| Depth camera | Orbbec Astra Mini Pro | RGB-D; color+depth driver in `camera_real.py`; depth not yet in the control loop |
| General USB camera | Any UVC device | OpenCV `VideoCapture`; `vision.camera.mode: usb` |
| Pi CSI camera | picamera2 | `vision.camera.mode: csi` |
| ESCs / motors | 4-in-1 ESC + four brushless motors | Motor directions corrected via `SERVO*_REVERSED` |
| Propellers | — | Installed in archived photos; remove before any powered test |
| Battery | — | — |
| Receiver | Serial RC receiver (CRSF/SBUS) | On UART1; manual override |
| Telemetry link | MAVLink over UART Telem2, 115200 baud | Companion ↔ flight controller |

Photos are archived in [`docs/hardware/`](docs/hardware/README.md) together with the 2026-12-04
read-only identification record (Copter 4.6.3, 1251 parameters, `FS_GCS_ENABLE=0`). They establish
that the airframe exists and what firmware it runs. They are not a flight record.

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

- **No validated lateral pose source on real hardware.** Body-frame velocity commands need a lateral position or velocity estimate. SITL has simulated GPS; the assembled vehicle has neither GPS nor optical flow, so cross-track control is not closed on hardware. Disabling GPS in simulation stops the mission earlier still: the flight controller refuses to arm. That is measured in SITL; whether the airframe behaves the same is unknown. See [architecture §9](docs/architecture.md) and [`docs/results.md` §7](docs/results.md).
- **Vision is validated to centimetres, but on synthetic imagery.** Three cold starts cross the ring plane 0.013–0.054 m from centre, ≥0.30 m of clearance after the airframe radius. The image behind those numbers is a pinhole projection: no lighting, no texture, no lens distortion. Camera mounting offset is a config field (`camera_offset_body_xyz`), left at zero here because it has not been measured on the airframe. See [results §9](docs/results.md).
- **Single gate.** `ALIGN_RING → PASS_RING` handles one ring; a multi-gate run means resetting the state machine.
- **Colour detection is lighting-sensitive.** The six HSV presets help; strong sunlight may still need a polarizer or ArUco/AprilTag markers.
- **Depth is not fused.** The early stack captured Orbbec RGB-D; the main stack does not feed depth into the guidance loop.
- **Raspberry Pi 5 figures are pending.** Latency was measured on an x86-64 dev machine, not on the target board.

The work queue (01–06) is closed. What is left needs hardware: a lateral pose source, a measured
camera mounting offset, and a flight test. Those are decisions and bench work, not code, so they
sit in the "out of scope" section of the [work queue](docs/work-queue/README.md).

---

## License

See [LICENSE](LICENSE).
