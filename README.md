# Vision-Based Autonomous Ring Traversal for a Quadrotor

[![tests](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml/badge.svg)](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml)
[![license](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![python](https://img.shields.io/badge/python-3.10%20%7C%203.11%20%7C%203.12-blue.svg)](https://www.python.org/)

A small quadrotor that finds a red ring with an onboard camera, aligns to it from the image, flies
through and lands. Perception, mission logic and visual servoing run on a Raspberry Pi 5; attitude
control stays in ArduPilot. No ROS.

<img src="docs/hardware/assembled-quadcopter.jpg" width="660" alt="Top-down photo of the assembled quadrotor: carbon frame, four motors with props fitted">

*The assembled airframe, props fitted: four motors on a carbon frame, flight controller and power
leads in the centre. The Pi 5 is not in this frame — the companion computer is still bench-mounted
rather than carried on the aircraft.*

Runs on a Raspberry Pi 5 with a Holybro Kakute H7 V1.5 flight controller (STM32H743) running
ArduPilot Copter 4.6, which reads back 4.6.3 stable. 中文版见 [README.zh-CN.md](README.zh-CN.md)

## What it does

Take off to 1.5 m, find the ring, align from the camera image, fly through it, land. The Pi closes
that loop at 15 Hz and sends body-frame velocity setpoints over MAVLink, so attitude estimation and
motor mixing stay inside ArduPilot. If the companion process dies, the aircraft still hovers.

The code follows the loop:

- `vision/ring_detector.py` — dual-window HSV (red wraps the 0°/180° hue boundary), morphological
  cleanup, contour and ellipse fitting, ring centre in pixels.
- `mission/sitl_mission.py` — 11 states; every non-terminal state has a timeout and an edge to ABORT.
- `src/visual_servo.py` — four PID channels, pixel error to `vx, vy, vz, yaw_rate`, plus a constant
  forward feed for the pass.
- `src/mavlink_sitl.py` — pymavlink link: connect and ACK timeouts, telemetry thread, optional GCS
  heartbeat.

An older stack (`perception/`, `control/`, `communication/`) solves the same problem with monocular
PnP instead of pixel-error servoing. It is kept as a reference; the section on repository layout
says which one is the entry point.

```mermaid
flowchart TD
    P["Perception<br/>dual-window HSV ring + ellipse fit<br/>→ pixel error ex, ey"] --> D["Mission<br/>11 states<br/>search → align → pass → land / abort"]
    D --> C["Control<br/>four-channel PID<br/>→ vx, vy, vz, yaw_rate"]
    C --> A["Actuation<br/>MAVLink GUIDED setpoints<br/>→ ArduPilot inner loop → motors"]
    A -->|"pose → projected ring image (world camera)"| P
```

The loop closes through the `world` camera, which draws the ring from the aircraft's own position
and attitude. Nothing else can move the ring toward the centre of the frame except the velocity
command the controller has just sent, which is why the defects in the next section showed up there
and nowhere else.

## Measurements

| Layer | Result | Where it comes from |
| :--- | :--- | :--- |
| Flight controller | Copter 4.6.3 stable, sysid 1, 1251 parameters, `FS_GCS_ENABLE=0` | Read-only MAVLink session over USB (COM9), [`docs/hardware/`](docs/hardware/README.md) |
| Airframe | Assembled Kakute H7 quadrotor; three photographs | [`docs/hardware/`](docs/hardware/README.md) |
| MAVLink link | Connect, mode switch, arm, take-off, land, self-disarm, one `COMMAND_ACK` per command | ArduPilot instance (SITL) |
| Mission logic | 11-state path to `FINISH`, 5/5 cold starts, 426–445 steps | `main.py --sitl`, telemetry in [`docs/sitl/`](docs/sitl/README.md) |
| Visual servoing | 0.013–0.054 m from ring centre at the crossing plane, ≥0.30 m clearance after the airframe radius | `world` camera, before/after pair plus 3 through-ring cold starts |
| Perception | 142/180 = 78.9% on the test-gate video; 1.2 ms/frame on synthetic frames, 1.9 ms/frame on that video, 640×480¹ | `scripts/bench_perception.py` |
| Fail-safe | Pre-arm refusal with no GPS; GCS failsafe switches to RTL when the heartbeat stops | 3 cold starts plus a control experiment |
| Test suite | 203 tests; 203 pass without a camera, 200 pass and 3 skip on a host that has a real `/dev/video*`. 79% line coverage² | `pytest`, CI on 3.10 / 3.11 / 3.12 + `ruff` |

¹ Latency measured on an x86-64 dev machine, not on the Pi 5.
² `python -m pytest tests/ --cov=. --cov-report=term` → `TOTAL ... 79%`, `line-rate 0.7865` in `coverage.xml`.

The flight-side rows run against an ArduPilot SITL instance (quad frame, simulated GPS). The two
hardware rows are identification and firmware state of the physical controller, not flight results.
Everything else can be re-derived from `docs/sitl/`: ten MAVLink telemetry logs, ten mission logs,
three DataFlash logs and three trial summaries, and `tests/` fails if a figure here drifts from them
(`test_telemetry_tools.py`, `test_analyze_gps_denied.py`, `test_world_camera_logs.py`).

## What closing the loop exposed

Three control defects, none of which the state machine could see. It reached `FINISH` in all three
cases, because a timeout sends the mission down its degradation path rather than aborting.

`ex` and `ey` were wired to the wrong axes. Alignment ran out its 20 s timeout with the aircraft
1.866 m off laterally; after the fix it converged in 8.21 s to 0.252 m. Separately, the vertical
channel fed one PID both metres (`alt_error`) and pixels (`ey`) — `kp = 0.5` is sensible for metres
and saturates for pixels — which put height into a 0.39–1.73 m oscillation, 1.34 m peak to peak
against an initial 0.5 m offset. Then `PASS_RING` stopped looking at the ring altogether, by design,
and carried that oscillation peak through the gate. The `mock` and `video` cameras show none of
this: their frames ignore motion.

A parameter read-back on a running instance then showed `GPS_TYPE` and `FS_GCS_ENABL` being
discarded under 4.6 — they are `GPS1_TYPE` and `FS_GCS_ENABLE` now — so every logged run had flown
with GPS while the file claimed otherwise. With `GPS1_TYPE=0` the pre-arm check refuses to arm
(`Arm: AHRS: waiting for home`) and the mission aborts at `ARM`; 3/3 runs identical, 521/521/520
refusals. A control experiment then showed `FS_GCS_ENABLE=1` is only ever checked once the
controller has sent a heartbeat. The controller can now do that (`mavlink.send_heartbeat_hz`,
default 0 = off); with it enabled, cutting the heartbeat made the flight controller switch to RTL.
Details in [results §7–§8.1](docs/results.md), reasoning in [ADR-10 to ADR-15](docs/design-decisions.md).

![Demo: ring detection, PnP pose, four-state navigation, velocity commands](docs/demo.gif)

*This clip is the early (reference) stack, not the main stack: green ellipse is the detection output,
the bottom bar shows live velocity commands and estimated distance, and the four states come from the
PnP state machine (`scripts/make_demo.py` → `control/state_machine.py` + `perception/pose_estimator.py`).
The traverse threshold is relaxed so all four states fit in a short clip; production values are in
`config/gate_config.yaml`.*

## Running it

### Dependencies

```bash
python -m pip install -r requirements.txt
```

### Zero-hardware self-check

No camera, no flight controller, no simulator:

```bash
python scripts/generate_test_gate.py
python scripts/run_navigation.py --source synthetic --no-link --duration 10
python scripts/run_navigation.py --source video --video data/test_gate.mp4 --no-link --duration 10
```

Detection boxes, current state and velocity commands render on screen; `[DRY-RUN]` lines print
controller output.

### Tests

```bash
python -m pytest tests/ -q
```

The suite covers detection and its failure modes, four-state transitions, PnP validity, PID
anti-windup, the deadzone derivative reset, blind-pass feed-forward, blind-search altitude hold, the
safety gates, the HSV presets, the wind model and the full 11-state mission against a mock vehicle.
Failure paths get the same treatment: stage timeouts, link loss mid-flight, disarm on touchdown,
stale ACKs, a telemetry thread that dies, and the pass policy switching between simulation and
hardware.

### Three modes

```bash
python main.py --demo                  # Demo visualization (MockCamera + wind walk)
python main.py --config config.yaml    # Normal mode (command-line state transitions)
python main.py --sitl                  # SITL full autonomous flight (11-state machine)
```

### SITL

Needs Linux and an ArduPilot development environment
([setup guide](https://ardupilot.org/dev/docs/building-setup-linux.html)):

```bash
# Terminal 1: flight-controller simulator
cd ~/ardupilot
sim_vehicle.py -v ArduCopter --console --map --out udp:127.0.0.1:14550

# Terminal 2: set app.mode: sitl and mavlink.mode: sitl in config.yaml, then
python main.py --sitl
```

### On the aircraft

```bash
python scripts/run_navigation.py --source camera --link serial --camera-index 0
```

Wiring between the Pi and the flight controller's Telem2 port:

| Signal | FC Telem2 | Raspberry Pi |
| :--- | :--- | :--- |
| TX | TX2 | RX (GPIO15) |
| RX | RX2 | TX (GPIO14) |
| GND | GND | GND |
| 5V | 5V | 5V (optional; leave unconnected if the Pi has its own supply) |

The receiver stays on UART1 (`RX1`) and does not conflict with Telem2.

## Repository layout

Two generations live side by side. The main stack is the entry point: PID visual servoing, the
11-state mission, the safety gates. The early stack is a reference implementation.

| Generation | Entry point | Scale | Role |
| :--- | :--- | :--- | :--- |
| Main stack | `main.py` + `src/` + `vision/` + `mission/` | ~1,700 lines, 203 tests | Full five layers: PID visual servoing, dual-window red-ring HSV, 11-state SITL mission, safety gates, camera HAL |
| Early stack (reference) | `scripts/run_navigation.py` + `perception/` + `control/` + `communication/` | ~1,400 lines, tests in the main suite | Simpler PnP scheme; kept for the camera-to-body frame-convention fix and the MAVLink failsafe design |
| Legacy C++ detector | `legacy/orbbec_circle_detection/` | 665 lines, 4 modules + CMake | February 2026 Orbbec circle detector (`cv::HoughCircles`), historical |

The two stacks use separate configuration (`config.yaml` for the main stack, `config/gate_config.yaml`
for the early one) and their Python modules should not be mixed.

Main-stack modules:

| Directory | File | Responsibility |
| :--- | :--- | :--- |
| root | `main.py` | CLI entry, three modes (`--demo` / `--config` / `--sitl`) |
| `src/` | `utils.py` | Logging, YAML loading, Clock, FPSLimiter |
| | `safety.py` | `SafetyConfig` (frozen) + `require_simulation` / `guard_arm` / `guard_takeoff` |
| | `pid_controller.py` | General PID: anti-windup, output clamp, derivative low-pass |
| | `visual_servo.py` | Four-channel PID visual servoing: pixel error → velocity setpoints |
| | `mavlink_controller.py` | Mock MAVLink controller (pure simulation) |
| | `mavlink_sitl.py` | SITL MAVLink controller: 10 s connect / 5 s ACK / telemetry thread lock |
| | `camera.py` | `Camera` Protocol + `MockCamera` + `VideoCamera` |
| | `sim_camera.py` | `PoseCamera`: ring rendered from aircraft pose (pinhole projection) |
| | `camera_real.py` | `RealCamera` (USB/CSI) + `OrbbecCamera` (RGB-D) |
| | `controller_factory.py`, `camera_factory.py` | Hardware abstraction factories |
| `vision/` | `ring_detector.py` | Dual-window HSV red-ring detection |
| | `hsv_calibrator.py` | 10 trackbars + 6 presets + JSON profile manager |
| `mission/` | `state_machine.py` | 10-state mission + `DemoSimulation` (Gaussian-random-walk wind) |
| | `sitl_mission.py` | 11-state full SITL autonomous-flight state machine |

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

The Pi runs perception and decision at 15 Hz; the flight controller stabilizes attitude at 400+ Hz
and only receives velocity setpoints, never a motor command.

### Why an H743 flight controller

The project started on a RadioLink F722 (STM32F722) + Betaflight for motor-direction tests and basic
serial work. Three constraints forced the move to Kakute H7 + ArduPilot:

| Constraint | F722 / Betaflight | Consequence |
| :--- | :--- | :--- |
| Protocol | Betaflight speaks MSP, with no MAVLink Offboard interface | The companion cannot send `SET_POSITION_TARGET_LOCAL_NED` |
| Flash | 512 KB internal flash on the F722 | ArduPilot does not fit (the 16 MB on the board is blackbox logging) |
| UARTs | Too few free; early workarounds used USB virtual serial | USB is unreliable under vibration; H743 has UART1 for the receiver and Telem2 for the companion |

### Timeline

| Date | Milestone |
| :--- | :--- |
| 2025.07 | Bought RadioLink F722 + 4-in-1 ESC; studied a PX4 + mavros + T265 indoor positioning setup |
| 2025.08.04–08 | Pi Ubuntu + ROS2; Orbbec Astra Mini Pro driver working (rqt image output) |
| 2025.08.09 | MAVLink code running (`mavlink_venv`) |
| 2025.08.14 | Read through PX4-Avoidance |
| 2025.08.17 | Kakute H7 V1.5 arrived; flashed ArduPilot Copter (then stable-4.6.2) over stock Betaflight via Mission Planner |
| 2025.11.01 | Battery charger (b6ac) for real-hardware power |
| 2026.01.16 | Ubuntu 22.04 dual-boot; full SITL chain (ArduPilot build + MAVProxy + pymavlink) |
| 2026.01.19 | `takeoff_land.py`, `fly_square.py` — NED position control validated |
| 2026.01.21–23 | ROS2 compatibility troubleshooting; switched to Orbbec SDK direct capture |
| 2026.02.03 | Reinstalled SDK1 (Astra Mini Pro does not support SDK2); `pyorbbecsdk` import verified |
| 2026.11–12 | Navigation stack consolidated (visual servoing, 11-state mission, safety gates), published. Controller reads back 4.6.3 |

## Real-hardware safety checklist

1. **Props off.** Verify each motor's direction with `MAV_CMD_DO_MOTOR_TEST`, including the
   `SERVO*_REVERSED` correction on motors 2 and 4.
2. **RC override.** The receiver (CRSF/SBUS on UART1) must be able to take the aircraft back to
   manual at any moment.
3. **Failsafe.** Set `FS_GCS_ENABLE=1` (4.6 name, not `FS_GCS_ENABL`) and low-battery return/land.
   The GCS failsafe is only checked after the flight controller has seen a heartbeat from
   `SYSID_MYGCS`; set `mavlink.send_heartbeat_hz: 1` to send one (default 0 = off). Only enable it
   where the RTL point, the site and manual override are all confirmed — a companion freeze longer
   than `FS_GCS_TIMEOUT` (default 5 s) triggers RTL. Verified in
   [`docs/results.md` §8.1](docs/results.md), see [work queue 05](docs/work-queue/05-gcs-heartbeat-failsafe.md).
4. **No automatic arming.** The early-stack script never arms; the main stack gates real
   arming and takeoff behind `SafetyConfig` (`allow_real_arm`, `allow_real_takeoff`).
5. **Hover first.** Confirm a forward velocity command actually produces forward flight in open
   space before flying at a gate.

## Hardware

| Part | Model / spec | Notes |
| :--- | :--- | :--- |
| Companion computer | Raspberry Pi 5, Ubuntu | Target deployment platform |
| Flight controller | Holybro Kakute H7 V1.5 (STM32H743) | ArduPilot Copter 4.6, reads back 4.6.3; GUIDED-mode MAVLink |
| Depth camera | Orbbec Astra Mini Pro | RGB-D; colour and depth in `camera_real.py`; depth not in the control loop |
| USB camera | Any UVC device | OpenCV `VideoCapture`; `vision.camera.mode: usb` |
| CSI camera | picamera2 | `vision.camera.mode: csi` |
| ESCs / motors | 4-in-1 ESC + four brushless motors | Directions corrected via `SERVO*_REVERSED` |
| Receiver | Serial CRSF/SBUS | On UART1, for manual override |
| Telemetry link | MAVLink over UART Telem2, 115200 | Companion ↔ flight controller |

Two more photographs are in [`docs/hardware/`](docs/hardware/README.md): the flight controller mounted
on the frame, and a second board with pin headers whose model cannot be identified from the photo.
They sit next to the 2026-12-04 read-only identification record.

## Configuration

Parameters are externalized: `config.yaml` carries `app`, `safety`, `mavlink`, `mission`, `demo` and
`vision`; the early stack uses `config/gate_config.yaml` for ring geometry, HSV windows, PID gains
and serial settings.

| Section | Key parameters | Tuning guide |
| :--- | :--- | :--- |
| `vision.red_ring` | `h1_low/high`, `h2_low/high`, `s_low`, `v_low` | Dual H window for red; use `vision/hsv_calibrator.py` and its 6 presets |
| `gate` / `vision.red_ring` | ring radius | Measure the physical gate; PnP accuracy depends on it |
| `camera` | `fx/fy/cx/cy` | Replace the defaults with a checkerboard calibration |
| `control` | PID gains | Raise in small steps, back off at the first sign of oscillation |
| `link` | `mode` | `sitl` / `serial` |

## Known limitations

- **No validated lateral pose source on real hardware.** Body-frame velocity commands need a lateral
  position or velocity estimate. SITL has simulated GPS; the assembled vehicle has neither GPS nor
  optical flow, so cross-track control is not closed on hardware. Disabling GPS in simulation stops
  the mission earlier still — the flight controller refuses to arm — but whether the airframe
  behaves the same is unknown. See [architecture §9](docs/architecture.md) and
  [`docs/results.md` §7](docs/results.md).
- **Vision is validated to centimetres, on synthetic imagery.** Those numbers come from
  pinhole-projected frames: no lighting, no texture, no lens distortion. Camera mounting offset is a
  config field (`camera_offset_body_xyz`), left at zero because it has not been measured on the
  airframe.
- **Single gate.** `ALIGN_RING → PASS_RING` handles one ring; a multi-gate run means resetting the
  state machine.
- **Colour detection is lighting-sensitive.** The six HSV presets help; strong sunlight may still
  need a polarizer or ArUco/AprilTag markers.
- **Depth is not fused.** The early stack captured Orbbec RGB-D; the main stack does not feed depth
  into the guidance loop.
- **Pi 5 figures are pending.** Latency was measured on an x86-64 dev machine.

The work queue (01–06) is closed. What is left needs hardware: a lateral pose source, a measured
camera mounting offset, a flight test. Those are decisions and bench work rather than code, and sit
in the "out of scope" section of the [work queue](docs/work-queue/README.md).

## License

MIT, see [LICENSE](LICENSE).
