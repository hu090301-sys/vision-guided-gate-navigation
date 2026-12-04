# 视觉引导的四旋翼自主穿环

[![tests](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml/badge.svg)](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml)
[![license](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

一架小型四旋翼，用机载相机找到红色圆环，靠画面对准它、穿过去、降落。感知、任务决策与视觉
伺服跑在树莓派 5 上，姿态控制留给 ArduPilot，不使用 ROS。

<img src="docs/hardware/assembled-quadcopter.jpg" width="660" alt="组装完成的四旋翼俯视图：碳纤维机架、四个电机与桨">

*组装完成的整机，桨已装上：碳纤维机架、四个电机，中间是飞控与电源线。这张照片里没有树莓派——
机载电脑还在桌面上，没有装到机架上。*

机载电脑是树莓派 5，飞控是 Holybro Kakute H7 V1.5（STM32H743），跑 ArduPilot Copter 4.6，
读回 4.6.3 stable。English version: [README.md](README.md)

## 它做什么

起飞到 1.5 m，找到圆环，只用相机画面对准它，穿过去，降落。树莓派以 15 Hz 跑这个闭环，通过
MAVLink 下发机体系速度设定点；姿态解算和电机混合全留在 ArduPilot 里，所以上位机进程死了飞机
仍然悬停。

代码按闭环的环节划分：

- `vision/ring_detector.py` —— 双段 HSV（红色跨 0°/180° 色相边界）、形态学清理、轮廓与椭圆
  拟合，输出环心像素坐标。
- `mission/sitl_mission.py` —— 11 个状态；每个非终态都有超时，且都有通往 ABORT 的边。
- `src/visual_servo.py` —— 四路 PID 把像素误差变成 `vx, vy, vz, yaw_rate`，穿环段另加一路
  常量前馈。
- `src/mavlink_sitl.py` —— pymavlink 链路：连接与 ACK 超时、遥测线程、可选的 GCS 心跳。

另有一套早期栈（`perception/`、`control/`、`communication/`），用单目 PnP 而不是像素误差伺服
解决同一个问题，作为参考实现保留。哪一套是主入口见下面的「仓库结构」。

```mermaid
flowchart TD
    P["感知<br/>双段 HSV 红环 + 椭圆拟合<br/>→ 像素误差 ex, ey"] --> D["决策<br/>11 状态任务机<br/>搜索 → 对准 → 穿环 → 降落 / 中止"]
    D --> C["控制<br/>四路 PID<br/>→ vx, vy, vz, yaw_rate"]
    C --> A["执行<br/>MAVLink GUIDED 速度设定点<br/>→ ArduPilot 内环 → 电机"]
    A -->|"位姿 → 投影环画面（world 相机）"| P
```

闭环合在 world 相机上：它按飞机自身的位置与姿态渲染环，除了控制器刚发出去的那条速度指令，
没有别的东西能让环朝画面中心移动。也正因如此，下一节那三个缺陷只在这里显形，在别处测不出来。

## 实测到什么

| 层次 | 结果 | 来源 |
| :--- | :--- | :--- |
| 飞控 | Copter 4.6.3 stable、sysid 1、1251 个参数、`FS_GCS_ENABLE=0` | USB（COM9）只读 MAVLink 会话，[`docs/hardware/`](docs/hardware/README.md) |
| 整机 | 组装完成的 Kakute H7 四旋翼，三张照片 | [`docs/hardware/`](docs/hardware/README.md) |
| MAVLink 链路 | 连接、切模式、解锁、起飞、降落、自行上锁，每条指令一个 `COMMAND_ACK` | ArduPilot 实例（SITL） |
| 任务逻辑 | 11 状态全路径到 `FINISH`，冷启动 5/5，426–445 步 | `main.py --sitl`，遥测见 [`docs/sitl/`](docs/sitl/README.md) |
| 视觉伺服 | 穿越环平面距环心 0.013–0.054 m，扣桨盘后净空 ≥0.30 m | world 相机，改前/改后对照 + 3 次穿环冷启动 |
| 感知 | 测试门视频 142/180 = 78.9%，合成画面 1.2 ms/帧、该视频 1.9 ms/帧，640×480¹ | `scripts/bench_perception.py` |
| 失效保护 | 无 GPS 时预检拒绝解锁；心跳中断后飞控切 RTL | 3 次冷启动 + 对照实验 |
| 测试 | 203 个用例；没有摄像头时 203 全通过，主机有真实 `/dev/video*` 时 200 passed + 3 skipped。行覆盖率 79%² | `pytest`，CI 跑 3.10 / 3.11 / 3.12 + `ruff` |

¹ 延迟在开发机 x86-64 上测得，不是树莓派 5。
² `python -m pytest tests/ --cov=. --cov-report=term` → `TOTAL ... 79%`，`coverage.xml` 中 `line-rate 0.7865`。

飞行侧的行跑在 ArduPilot SITL 实例上（quad 机型、仿真 GPS）。硬件那两行是实物飞控的识别与
固件状态，不是飞行结果。其余数字都能从 `docs/sitl/` 重新算出来——10 份 MAVLink 遥测日志、
10 份任务日志、3 份 DataFlash 日志、3 份试验汇总；表里的数字与这些文件不一致时 `tests/` 会
失败（`test_telemetry_tools.py`、`test_analyze_gps_denied.py`、`test_world_camera_logs.py`）。

## 合上闭环之后

三个控制缺陷，任务机全都没看出来——它三次都走到了 `FINISH`，因为超时会把任务导向降级路径，
而不是中止。

第一个是 `ex` 和 `ey` 接到了错误的轴上。对准跑满 20 s 超时，飞机横向偏 1.866 m；改对之后
8.21 s 进容差，偏差 0.252 m。第二个是垂直通道：一个 PID 同时吃米（`alt_error`）和像素（`ey`），
`kp = 0.5` 对米合理，对像素直接饱和，于是高度在 0.39–1.73 m 之间往复，峰峰值 1.34 m，是初始
0.5 m 偏差的 2.7 倍。第三个是 `PASS_RING` 按设计完全不看环，把这个振荡的峰值原样带进了穿环段。
`mock` 和 `video` 相机这三条一个都测不出来：它们的画面不随运动变化。

另外，在运行中的实例上读回参数时发现 `GPS_TYPE` 和 `FS_GCS_ENABL` 在 4.6 下被静默丢弃——
现在叫 `GPS1_TYPE` 和 `FS_GCS_ENABLE`——也就是说此前所有入库运行都是「文件写着无 GPS、实际
带着 GPS 在飞」。改成 `GPS1_TYPE=0` 后预检直接拒绝解锁（`Arm: AHRS: waiting for home`），
任务在 `ARM` 中止，3 次结果一致，解锁 521/521/520 次全被拒。之后的对照实验证明
`FS_GCS_ENABLE=1` 只有在控制器发过心跳之后才会被检查。控制器现在能发（`mavlink.send_heartbeat_hz`，
默认 0 = 关闭）；开启后中断心跳，飞控切了 RTL。细节见[结果 §7–§8.1](docs/results.md)，
推理过程见 [ADR-10 到 ADR-15](docs/design-decisions.md)。

![演示：环检测 + PnP 位姿 + 四状态导航 + 速度指令](docs/demo.gif)

*这段动图跑的是早期栈（参考实现），不是主栈：绿色椭圆为检测结果，底部为实时速度指令与估计
距离，四状态来自基于 PnP 的状态机（`scripts/make_demo.py` → `control/state_machine.py` +
`perception/pose_estimator.py`）。演示时放宽了穿越距离阈值，好让四个状态都出现在短片里；生产
参数见 `config/gate_config.yaml`。*

## 跑起来

### 依赖

```bash
python -m pip install -r requirements.txt
```

### 零硬件自检

不需要相机、飞控或仿真器：

```bash
python scripts/generate_test_gate.py
python scripts/run_navigation.py --source synthetic --no-link --duration 10
python scripts/run_navigation.py --source video --video data/test_gate.mp4 --no-link --duration 10
```

屏幕上会画出检测框、当前状态和速度指令，`[DRY-RUN]` 行打印控制器输出。

### 测试

```bash
python -m pytest tests/ -q
```

覆盖检测及其失效模式、四状态迁移、PnP 有效性、PID 抗饱和、死区微分复位、盲飞前馈、盲搜
定高、安全栅栏、HSV 预设、风扰模型，以及完整 11 状态任务（对 mock 载具）。失败路径同样在测：
阶段超时、飞行中链路丢失、触地上锁、过期 ACK、遥测线程死亡、仿真与真机之间的穿环策略切换。

### 三模式

```bash
python main.py --demo                  # Demo 可视化（MockCamera + 风扰随机游走）
python main.py --config config.yaml    # 普通模式（命令行触发状态迁移）
python main.py --sitl                  # SITL 完整自主飞行（11 状态机）
```

### SITL

需要 Linux 和 ArduPilot 开发环境（[安装指南](https://ardupilot.org/dev/docs/building-setup-linux.html)）：

```bash
# 终端 1：飞控仿真器
cd ~/ardupilot
sim_vehicle.py -v ArduCopter --console --map --out udp:127.0.0.1:14550

# 终端 2：config.yaml 里设 app.mode: sitl、mavlink.mode: sitl，然后
python main.py --sitl
```

### 上真机

```bash
python scripts/run_navigation.py --source camera --link serial --camera-index 0
```

树莓派与飞控 Telem2 的接线：

| 信号 | 飞控 Telem2 | 树莓派 |
| :--- | :--- | :--- |
| TX | TX2 | RX（GPIO15） |
| RX | RX2 | TX（GPIO14） |
| GND | GND | GND |
| 5V | 5V | 5V（可选；树莓派独立供电时不要接） |

接收机仍占 UART1（`RX1`），与 Telem2 不冲突。

## 仓库结构

仓库里并列放着两代代码。主栈是入口：PID 视觉伺服、11 状态任务机、安全栅栏都在这一代；早期栈
作为参考实现保留。

| 世代 | 入口 | 规模 | 角色 |
| :--- | :--- | :--- | :--- |
| 主栈 | `main.py` + `src/` + `vision/` + `mission/` | 约 1700 行、203 测试 | 完整五层：PID 视觉伺服、红环双段 HSV、11 状态 SITL 任务、安全栅栏、相机抽象层 |
| 早期栈（参考） | `scripts/run_navigation.py` + `perception/` + `control/` + `communication/` | 约 1400 行，单测并入主测试套件 | 更简单的 PnP 方案；保留是因为它记录了相机→机体系坐标约定的修复和 MAVLink failsafe 设计 |
| 遗留 C++ 检测器 | `legacy/orbbec_circle_detection/` | 665 行、4 模块 + CMake | 2026 年 2 月的奥比中光圆环检测器（`cv::HoughCircles`），历史代码 |

两套栈用各自的配置（主栈 `config.yaml`，早期栈 `config/gate_config.yaml`），Python 模块不要混用。

主栈模块：

| 目录 | 文件 | 职责 |
| :--- | :--- | :--- |
| 根目录 | `main.py` | 命令行入口，三模式（`--demo` / `--config` / `--sitl`） |
| `src/` | `utils.py` | 日志、YAML 加载、Clock、FPSLimiter |
| | `safety.py` | `SafetyConfig`（frozen）+ 三个守门函数 |
| | `pid_controller.py` | 通用 PID：抗积分饱和、输出限幅、微分低通 |
| | `visual_servo.py` | 四路 PID 视觉伺服：像素误差 → 速度设定点 |
| | `mavlink_controller.py` | Mock MAVLink 控制器（纯模拟） |
| | `mavlink_sitl.py` | SITL MAVLink 控制器：10 s 连接 / 5 s ACK / 遥测线程锁 |
| | `camera.py` | 相机 Protocol + `MockCamera` + `VideoCamera` |
| | `sim_camera.py` | `PoseCamera`：按飞机位姿渲染环（针孔投影） |
| | `camera_real.py` | `RealCamera`（USB/CSI）+ `OrbbecCamera`（RGB-D） |
| | `controller_factory.py` / `camera_factory.py` | 硬件抽象工厂 |
| `vision/` | `ring_detector.py` | 红环双段 HSV 检测 |
| | `hsv_calibrator.py` | 10 trackbar + 6 预设 + JSON 预设管理 |
| `mission/` | `state_machine.py` | 10 状态机 + DemoSimulation（高斯随机游走风扰） |
| | `sitl_mission.py` | 11 状态 SITL 完整自主飞行状态机 |

## 系统架构

```
地面站  Mission Planner / QGC
   │  MAVLink over USB-C（调参）/ 数传
   ▼
机载电脑  树莓派 5 + Ubuntu
   ├─ vision/     OpenCV 红环检测（双段 HSV）
   ├─ mission/    11 状态导航任务机
   ├─ src/        四路 PID 视觉伺服 + 安全栅栏
   └─ src/        pymavlink ↔ 飞控
   │  MAVLink over UART（Telem2, 115200）
   ▼
飞控  Kakute H7（STM32H743）+ ArduPilot
   ├─ IMU + 气压计定高（无 GPS）
   ├─ 姿态/位置内环（400 Hz）
   └─ DShot 电调 → 四个电机
```

树莓派以 15 Hz 跑感知与决策，飞控以 400 Hz 以上稳住姿态；上位机只下发速度设定点，从不下发
电机指令。

### 为什么是 H743

项目早期用 RadioLink F722（STM32F722）+ Betaflight 做电机转向测试和基础串口通信。三个约束逼着
换成 Kakute H7 + ArduPilot：

| 约束 | F722 / Betaflight | 后果 |
| :--- | :--- | :--- |
| 协议 | Betaflight 走 MSP，没有 MAVLink Offboard 接口 | 机载电脑发不了 `SET_POSITION_TARGET_LOCAL_NED` |
| Flash | F722 内部只有 512 KB | 装不下 ArduPilot（板上那颗 16 MB 是黑匣子存储，不是固件） |
| 串口 | 空闲 UART 不够，早期拿 USB 虚拟串口凑 | 振动下不可靠；H743 的 UART1 给接收机、Telem2 给机载电脑 |

### 时间线

| 时间 | 里程碑 |
| :--- | :--- |
| 2025.07 | 采购 RadioLink F722 + 四合一电调；研读 PX4 + mavros + T265 室内定点方案 |
| 2025.08.04–08 | 树莓派 Ubuntu + ROS2；奥比中光 Astra Mini Pro 驱动调通（rqt 出图） |
| 2025.08.09 | 跑通 MAVLink 代码（`mavlink_venv`） |
| 2025.08.14 | 研读 PX4-Avoidance |
| 2025.08.17 | 到手 Kakute H7 V1.5，从原装 Betaflight 刷成 ArduPilot Copter（当时 stable-4.6.2），Mission Planner 烧录 |
| 2025.11.01 | 电池充电器（b6ac）配置 |
| 2026.01.16 | Ubuntu 22.04 双系统；SITL 全链路（ArduPilot + MAVProxy + pymavlink） |
| 2026.01.19 | `takeoff_land.py`、`fly_square.py`，NED 位置控制验证通过 |
| 2026.01.21–23 | ROS2 适配排障；改走 Orbbec SDK 直读 |
| 2026.02.03 | 重装 SDK1（Astra Mini Pro 不支持 SDK2）；`pyorbbecsdk` 导入成功 |
| 2026.11–12 | 整合导航栈（视觉伺服、11 状态任务机、安全栅栏）并发布。飞控读回 4.6.3 |

## 真机安全清单

1. **拆桨。** 用 `MAV_CMD_DO_MOTOR_TEST` 逐个验证电机转向，注意 2/4 号的 `SERVO*_REVERSED`。
2. **遥控器接管。** UART1 上的 CRSF/SBUS 接收机必须能随时把飞机切回手动。
3. **失效保护。** 设 `FS_GCS_ENABLE=1`（4.6 的参数名，不是 `FS_GCS_ENABL`）和低电量返航/降落。
   地面站失联保护只有在飞控见过 `SYSID_MYGCS` 心跳之后才会被检查；设 `mavlink.send_heartbeat_hz: 1`
   让它发（默认 0 = 关闭）。只在返航点、场地、遥控器接管都确认过的机上开启——上位机卡死超过
   `FS_GCS_TIMEOUT`（默认 5 s）会触发 RTL。仿真验证见 [`docs/results.md` §8.1](docs/results.md)
   与[待办 05](docs/work-queue/05-gcs-heartbeat-failsafe.md)。
4. **不自动解锁。** 早期栈脚本从不自动 ARM；主栈把真实解锁与起飞挡在 `SafetyConfig`
   （`allow_real_arm`、`allow_real_takeoff`）后面。
5. **先悬停。** 在空旷场地确认前进指令真的往前飞，再去对着环飞。

## 硬件清单

| 部件 | 型号 / 规格 | 备注 |
| :--- | :--- | :--- |
| 机载电脑 | Raspberry Pi 5（Ubuntu） | 目标部署平台 |
| 飞控 | Holybro Kakute H7 V1.5（STM32H743） | ArduPilot Copter 4.6，读回 4.6.3；GUIDED 模式 MAVLink |
| 深度相机 | Orbbec Astra Mini Pro | RGB-D；彩色与深度在 `camera_real.py`；深度未进控制环 |
| USB 摄像头 | 任意 UVC 设备 | OpenCV `VideoCapture`；`vision.camera.mode: usb` |
| CSI 摄像头 | picamera2 | `vision.camera.mode: csi` |
| 电调 / 电机 | 四合一电调 + 四个无刷电机 | 转向经 `SERVO*_REVERSED` 修正 |
| 接收机 | 串行 CRSF/SBUS | 占 UART1，手动接管 |
| 遥测链路 | MAVLink over UART Telem2 @ 115200 | 机载电脑 ↔ 飞控 |

另外两张照片在 [`docs/hardware/`](docs/hardware/README.md)：装在机架上的飞控，以及另一块带排针
的板卡（型号从照片里认不出来，不做断言）。旁边是 2026-12-04 的只读识别记录。

## 配置

参数全部外置：主栈在 `config.yaml`（`app`、`safety`、`mavlink`、`mission`、`demo`、`vision`），
早期栈在 `config/gate_config.yaml`（环几何、HSV 窗口、PID 增益、串口参数）。

| 分段 | 关键参数 | 怎么调 |
| :--- | :--- | :--- |
| `vision.red_ring` | `h1_low/high`、`h2_low/high`、`s_low`、`v_low` | 红色的双段色相窗口；用 `vision/hsv_calibrator.py` 和它的 6 个预设 |
| `gate` / `vision.red_ring` | 环半径 | 量实物环；PnP 精度取决于这个数 |
| `camera` | `fx/fy/cx/cy` | 用棋盘标定值替换默认值 |
| `control` | PID 增益 | 小步往上加，一出现振荡就往回退 |
| `link` | `mode` | `sitl` / `serial` |

## 已知限制

- **真机没有经过验证的横向定位基准。** 机体系速度指令需要横向位置或速度估计。SITL 有仿真 GPS；
  组装好的整机既没有 GPS 也没有光流，真机横向控制没有闭合。仿真里关掉 GPS 会更早卡住——飞控
  预检直接拒绝解锁——但真机是否同样表现未知。见[架构 §9](docs/architecture.md) 与
  [`docs/results.md` §7](docs/results.md)。
- **视觉验证到厘米级，画面是合成的。** 这些数字来自针孔投影的帧：没有光照、没有纹理、没有
  镜头畸变。相机安装偏移是配置项（`camera_offset_body_xyz`），这里留 0，因为还没在机上量过。
- **单环。** `ALIGN_RING → PASS_RING` 只处理一个环；多环连续跑需要重置状态机。
- **颜色检测对光照敏感。** 6 个 HSV 预设能缓解，强光下可能仍要偏振片或 ArUco/AprilTag。
- **深度未融合。** 早期栈采集过 Orbbec RGB-D；主栈没有把深度送进引导环。
- **树莓派 5 数值待补。** 延迟在开发机 x86-64 上测得。

待办队列 01–06 已全部关闭。剩下来的都要硬件：横向定位方案、实测相机安装偏移、一次飞行测试。
这些是决策和台架工作，不是代码，列在[待办工作项](docs/work-queue/README.md)的「不在本队列里
的事项」。

## 许可证

MIT，见 [LICENSE](LICENSE)。
