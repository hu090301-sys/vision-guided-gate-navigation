# 无人机自主穿环 —— 基于视觉的四旋翼导航系统

[![tests](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml/badge.svg)](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml)

分层、不依赖 ROS 的四旋翼自主导航栈——从感知到嵌入式平台上的执行闭环。

> **平台**：树莓派 5（Ubuntu）· Holybro Kakute H7 V1.5（STM32H743）· ArduPilot Copter **4.6**（实物飞控读回 4.6.3 stable）· MAVLink · OpenCV
> **证据**：飞控 1251 个参数全量读回 · 10 次 ArduPilot 运行的 22 份日志（MAVLink tlog / DataFlash / 任务日志）· 冷启动 5/5 · 穿环试验 3/3（扣桨盘净空 ≥0.30 m）· 数字与日志不一致时测试会失败
> **方向**：基于视觉的自主导航 · 嵌入式系统 · 控制 · 计算机视觉
> English version: [README.md](README.md)

## 这个项目为什么值得关注

一个完整的**信息物理系统 (cyber-physical system)**，横跨 ECE 四个子领域：

- **嵌入式系统** —— STM32H743 飞控 ↔ Raspberry Pi 5 机载电脑分层协同，UART/MAVLink 异构通信，硬件选型由协议/Flash 容量分析驱动（F722 → H743）
- **控制理论** —— 基于图像的视觉伺服 IBVS（四路 PID：抗饱和、微分低通、死区复位，像素误差直接映射速度设定点），11 状态导航状态机
- **计算机视觉** —— 双段 HSV 分割（红色跨 0°/180° 色相边界）、轮廓/椭圆拟合（主栈）；单目 PnP 位姿估计含二义性消解（早期栈）
- **系统集成** —— 三级安全栅栏、心跳/ACK fail-safe、可脱离整车运行完整任务的 Mock 硬件层

### 主栈一览

```mermaid
flowchart TD
    P["01 感知<br/>双段 HSV 红环 + 椭圆拟合<br/>→ 像素误差 ex, ey"] --> D["02 决策<br/>11 状态任务机<br/>搜索 → 对准 → 穿环 → 降落 / 中止"]
    D --> C["03 控制<br/>四路 PID 视觉伺服<br/>→ vx, vy, vz, yaw_rate"]
    C --> A["04 执行<br/>MAVLink GUIDED 速度设定点<br/>→ ArduPilot 400 Hz 内环 → 电机"]
    A -->|"位姿 → 投影环画面（world 相机，SITL 已实测）"| P
```

反馈边是实测过的：world 相机按飞机真实位姿渲染环，收敛只能来自控制器自己的速度指令。这条回路先后暴露出三个缺陷——像素误差→速度的轴映射、垂直通道一个 PID 吃"米/像素"两种量纲、穿环段提前放弃视觉。逐个修完后，三次冷启动穿越环平面时距环心 0.013–0.054 m，扣桨盘后单边净空仍有 0.30 m 以上。见[结果 §9](docs/results.md)与[队列 06](docs/work-queue/06-through-ring-accuracy.md)。

| 指标 | 数值 |
| :--- | :--- |
| 测试 | 200 个单元测试全通过 |
| 感知延迟 | 1.2 ms/帧（合成）· 1.9 ms/帧（测试门图），640×480¹ |
| 检测率 | 测试门视频 142/180 = 78.9% |
| 端到端 SITL | 11 状态全路径到 `FINISH`，冷启动 **5/5** 成功 |
| 无 GPS 条件 SITL（实测） | 预检拒绝解锁（`Arm: AHRS: waiting for home`），任务在 `ARM` 阶段中止³ |
| 真实感知进闭环 | 视频源 → PID → 速度指令 → 飞控，~42 s 走完全程 |
| 行覆盖率 | 79%² |
| 代码质量 | 0 个 ruff 违规 |
| CI | 3 个 Python 版本 + lint + 覆盖率 |
| 语言 | ~3,700 行 Python + ~665 行 C++ |

¹ 开发机 x86-64 实测，树莓派 5 数值待补。
² `python -m pytest tests/ --cov=. --cov-report=term` → `TOTAL ... 79%`（`coverage.xml` 中 line-rate 0.7861）；Python 3.10 实测。详见[**测量结果**](docs/results.md)。
³ `GPS1_TYPE=0`、其余条件不变，3 次冷启动结果一致。见 [`docs/results.md` §7](docs/results.md)。

📚 **深入阅读**：[**测量结果**](docs/results.md) · [系统架构](docs/architecture.md) · [设计决策 ADR](docs/design-decisions.md) · [贡献指南](docs/contributing.md)

## 验证状态

下表每一项都对应仓库里的一份产物。文档里的数字由 `scripts/` 从这些产物重新生成，
`tests/` 会在数字与日志不一致时失败（`test_telemetry_tools.py`、
`test_analyze_gps_denied.py`、`test_world_camera_logs.py`）。

| 层次 | 已验证内容 | 方法 / 证据 |
| :--- | :--- | :--- |
| 飞控 | Copter **4.6.3 stable**、sysid 1、1251 个参数、`FS_GCS_ENABLE=0` | USB（COM9）只读 MAVLink 会话；[`docs/hardware/`](docs/hardware/README.md) |
| 整机 | 组装完成的 Kakute H7 四旋翼 | 三张照片入库 [`docs/hardware/`](docs/hardware/README.md) |
| MAVLink 链路 | 连接、切模式、解锁、起飞、降落、自行上锁 | ArduPilot 实例（SITL），每条指令都有 `COMMAND_ACK` |
| 任务逻辑 | 11 状态全路径到 `FINISH`，冷启动 **5/5**，426–445 步 | `main.py --sitl`；遥测见 [`docs/sitl/`](docs/sitl/README.md) |
| 视觉伺服 | 像素误差 → 速度方向；收敛只来自反馈；穿环距环心 0.013–0.054 m | `world` 相机（按位姿针孔投影），改前/改后对照 + 3 次穿环冷启动 |
| 感知 | 测试门视频 142/180 = 78.9%，1.2–1.9 ms/帧 | `scripts/bench_perception.py`，640×480 |
| 失效保护 | 无 GPS 时预检拒绝解锁；心跳中断后飞控切 RTL | 3 次冷启动 + 对照实验 |

飞行侧的运行跑在 ArduPilot SITL 实例上（quad 机型、仿真 GPS）；上表的硬件两行是
对实物飞控的识别与固件状态记录。距一次整机飞行还差什么，列在[待办工作项](docs/work-queue/README.md)里。

**同一层链路，两种传输**：`SitlController` 直接打开传入的 `mavlink_connection` 串，所以驱动 SITL 的那层指令，换成 `serial:/dev/ttyACM0` 就面向实物飞控（`app.mode: real` 缺串口会直接拒绝启动，见 `src/controller_factory.py`）。

### 两个值得细看的发现

- **三个只有闭合回路才能暴露的控制缺陷。** `world` 相机按飞机真实位姿渲染环，收敛不可能
  来自别处。这条回路逐个交出问题：先是像素误差→速度的轴映射（对准 20 s 超时 → 8.21 s 进容差，
  横向偏差 1.866 m → 0.252 m）；再是垂直通道一个 PID 同时吃"米"和"像素"两种量纲，
  高度在 0.39–1.73 m 之间自激振荡；最后是 `PASS_RING` 提前放弃视觉，把振荡峰值当成对准结果
  带进穿环段。三处修完，三次冷启动穿越环平面时距环心 0.013–0.054 m，扣掉桨盘半径后
  单边净空仍有 0.30 m 以上（[结果 §9](docs/results.md)、[队列 06](docs/work-queue/06-through-ring-accuracy.md)）。
  早先的 `mock` / `video` 相机一个都测不出来：它们的画面不随运动变化，而状态机在缺陷存在的
  情况下照样走到 `FINISH`。
- **被固件静默丢弃的参数。** 在运行中的实例上读回，发现 `GPS_TYPE` 与 `FS_GCS_ENABL`
  在 4.6 下被丢弃（现名 `GPS1_TYPE` / `FS_GCS_ENABLE`），也就是说此前所有入库运行都是
  "文件写着无 GPS、实际带着 GPS 在飞"。改 `GPS1_TYPE=0` 后预检直接拒绝解锁
  （`Arm: AHRS: waiting for home`），任务在 `ARM` 中止，3 次结果一致、解锁 521/521/520 次全被拒。
  随后的对照实验证明 `FS_GCS_ENABLE=1` 只有在控制器发过心跳之后才会被检查；控制器现已支持
  发送（`mavlink.send_heartbeat_hz`，默认 **0** = 关闭），开启后中断心跳会让飞控切 RTL。
  见[结果 §7–§8.1](docs/results.md)。

**测试**：200 个单元测试在无硬件环境下全部通过（`200 passed`；本机存在真实 `/dev/video*`
时 3 个「无硬件」用例跳过）。CI 覆盖 3 个 Python 版本 + lint + 覆盖率。


![演示：环检测 + PnP 位姿 + 四状态导航 + 速度指令](docs/demo.gif)

*这段动图演示的是**早期栈（参考实现）**，不是主栈：绿色椭圆为检测结果，底部为实时速度指令与估计距离，四状态来自基于 PnP 的状态机（`scripts/make_demo.py` → `control/state_machine.py` + `perception/pose_estimator.py`）。主栈采用 IBVS + 11 状态任务机。为在短片内走完四状态，演示时放宽了穿越距离阈值；生产参数见 `config/gate_config.yaml`。*

---

## 仓库结构 —— 哪个是主入口？

本仓库包含项目的**两代代码**，都保留以体现工程演进。**主栈是主入口**：PID 视觉伺服、11 状态任务机与安全栅栏都在这一代；早期栈作为参考实现保留。

| 世代 | 入口 | 规模 | 角色 |
| :--- | :--- | :--- | :--- |
| **主栈（主入口）** | `main.py` + `src/` + `vision/` + `mission/` | 约 1700 行、190 测试 | 完整五层栈：PID 视觉伺服、红环双段 HSV、11 状态 SITL 任务、安全栅栏、相机抽象层 |
| 早期栈（参考） | `scripts/run_navigation.py` + `perception/` + `control/` + `communication/` | 约 1400 行；单测并入主测试套件 | 更简单的 PnP 方案；保留因为它记录了相机→机体坐标系修复和 MAVLink failsafe 设计 |
| 遗留 C++ 检测器 | `legacy/orbbec_circle_detection/` | 665 行、4 模块 + CMake | 2026 年 2 月的奥比中光相机圆环检测器（`cv::HoughCircles`，历史代码） |

两套栈分别使用 `config.yaml`（主栈）和 `config/gate_config.yaml`（早期栈），不要混用其 Python 模块。

### 主栈模块图

| 目录 | 文件 | 职责 |
| :--- | :--- | :--- |
| 根目录 | `main.py` | 命令行入口，三模式（`--demo` / `--config` / `--sitl`） |
| `src/` | `utils.py` | 日志、YAML 加载、Clock、FPSLimiter |
| | `safety.py` | `SafetyConfig`（frozen）+ 三个守门函数 |
| | `pid_controller.py` | 通用 PID：抗积分饱和、输出限幅、微分低通 |
| | `visual_servo.py` | 四路 PID 视觉伺服：像素偏差 → 速度指令 |
| | `mavlink_controller.py` | Mock MAVLink 控制器（纯模拟） |
| | `mavlink_sitl.py` | SITL MAVLink 控制器：10 s 连接 / 5 s ACK / 遥测线程锁 |
| | `camera.py` / `camera_real.py` | 相机 Protocol + Mock / USB/CSI / Orbbec |
| | `controller_factory.py` / `camera_factory.py` | 硬件抽象工厂 |
| `vision/` | `ring_detector.py` | 红环双段 HSV 检测 |
| | `hsv_calibrator.py` | 10 trackbar + 6 预设 + JSON 预设管理 |
| `mission/` | `state_machine.py` | 10 状态机 + DemoSimulation（高斯随机游走风扰） |
| | `sitl_mission.py` | 11 状态 SITL 完整自主飞行状态机 |

---

## 系统架构

任务剖面：**自动起飞 → 搜索红色圆环 → 视觉对准 → 穿环 → 自动降落**，感知/控制/通信/任务/安全五层解耦，不用 ROS2（理由：想亲手实现每一层以真正理解系统；机载算力有限，轻量栈延迟更可控）。

闭环数据流：RGB-D 相机 640×480@30fps → 双段 HSV 红环检测 → 四路 PID 视觉伺服 → MAVLink `SET_POSITION_TARGET_LOCAL_NED` 速度设定点 → ArduPilot GUIDED 模式 → 四旋翼本体。

### 为什么选 H743 飞控（硬件选型演进）

项目早期用 RadioLink F722 + Betaflight 做电机转向测试和基础串口通信，但自主导航必须换 Kakute H7 + ArduPilot，三个硬约束：协议（Betaflight 走 MSP 无 MAVLink Offboard）、Flash（F722 内部 512KB 装不下 ArduPilot）、UART（F722 空闲串口不足）。换 H743 后才有 GUIDED 模式下的 MAVLink 视觉伺服闭环。

### 项目时间线

| 时间 | 里程碑 |
| :--- | :--- |
| 2025.07 | 采购 RadioLink F722 + 四合一电调；参考 PX4 + mavros + T265 室内定点飞行 |
| 2025.08.04–08 | 树莓派 Ubuntu + ROS2；奥比中光 Astra Mini Pro 摄像头驱动调通 |
| 2025.08.09 | 跑通 MAVLink 代码（mavlink_venv） |
| 2025.08.14 | 研读 PX4-Avoidance 开源避障 |
| **2025.08.17** | **到手 Kakute H7 V1.5，刷 ArduPilot Copter stable-4.6.2（原装 BF 固件），Mission Planner 烧录成功** —— 换板完成 |
| 2025.11.01 | 电池充电器（b6ac）配置 |
| 2026.01.16 | Ubuntu 22.04 双系统；SITL 全链路（ArduPilot + MAVProxy + pymavlink） |
| 2026.01.19 | Python 控制脚本：takeoff_land.py、fly_square.py（验证 NED 位置控制） |
| 2026.01.21–23 | ROS2 适配排障；改走 Orbbec SDK 直读 |
| 2026.02.03 | 重装 SDK1（Astra Mini Pro 不支持 SDK2）；pyorbbecsdk 导入成功 |
| 2026.11–12 | 整合导航栈（PID 视觉伺服、11 状态任务机、安全栅栏；200 个单元测试）、README 英文化、发布到 GitHub |

---

## 快速开始

### 1. 安装依赖

```bash
python -m pip install -r requirements.txt
```

### 2. 零硬件自检

```bash
python scripts/generate_test_gate.py
python scripts/run_navigation.py --source synthetic --no-link --duration 10
python scripts/run_navigation.py --source video --video data/test_gate.mp4 --no-link --duration 10
```

### 3. 单元测试（190 个）

```bash
python -m pytest tests/ -q
```

### 4. 主栈三模式

```bash
python main.py --demo                  # Demo 可视化（MockCamera + 风扰随机游走）
python main.py --config config.yaml    # 普通模式
python main.py --sitl                  # SITL 完整自主飞行（11 状态机）
```

### 5. SITL

见上文英文版第 5 节；或启动 `simulation/sitl_launch.sh` 跑早期栈。

### 6. 真机（树莓派 5）

```bash
python scripts/run_navigation.py --source camera --link serial --camera-index 0
```

接线：Telem2 TX2↔Pi RX(GPIO15)、RX2↔TX(GPIO14)、GND↔GND、5V 可选；接收机占 UART1，与 Telem2 不冲突。

---

## ⚠️ 真机安全清单

1. **拆桨地面测试**：用 `MAV_CMD_DO_MOTOR_TEST` 逐电机验证转向（尤其 2/4 号的 `SERVO*_REVERSED`）。
2. **遥控器接管**：UART1 上的 CRSF/SBUS 接收机必须能随时切回手动。
3. **失效保护**：`FS_GCS_ENABLE=1`（Copter 4.6 参数名，不是 `FS_GCS_ENABL`）、低电量返航/降落。地面站失联保护只有在飞控见过 `SYSID_MYGCS` 心跳后才会检查：设 `mavlink.send_heartbeat_hz: 1` 即可开启（默认 0 = 关闭）。**仅在返航点、场地、遥控器接管都确认过的真机上开启**——上位机卡死超过 `FS_GCS_TIMEOUT`（默认 5 s）会触发 RTL。仿真已验证，见 [`docs/results.md` §8.1](docs/results.md) 与[待办 05](docs/work-queue/05-gcs-heartbeat-failsafe.md)。
4. **不自动解锁**：早期脚本不自动 ARM；主栈由 `SafetyConfig` 守门（默认禁止真实 arm/takeoff）。
5. **先在空旷场地悬停**，确认前进指令真的往前飞，再靠近环。

---

## 硬件清单

| 部件 | 型号 / 规格 | 备注 |
| :--- | :--- | :--- |
| 计算平台 | Raspberry Pi 5（Ubuntu） | 目标部署平台 |
| 飞控 | Holybro Kakute H7 V1.5（STM32H743） | ArduPilot，GUIDED 模式 MAVLink |
| 深度相机 | Orbbec Astra Mini Pro | RGB-D；彩色+深度驱动在 `camera_real.py`；深度尚未进控制环 |
| USB 摄像头 | 任意 UVC 设备 | `vision.camera.mode: usb` |
| CSI 摄像头 | picamera2 | `vision.camera.mode: csi` |
| 电调 / 电机 | 四合一电调 + 四个无刷电机 | 转向经 `SERVO*_REVERSED` 修正 |
| 桨 / 电池 | — | 照片中已装桨；通电调试前必须拆桨 |
| 接收机 | 串行 CRSF/SBUS | 占 UART1，手动接管 |
| 遥测链路 | MAVLink over UART Telem2 @ 115200 | 机载电脑 ↔ 飞控 |

**实物照片已入库**：[`docs/hardware/`](docs/hardware/README.md) 含飞控、板卡与整机照片，以及 2026-12-04 的飞控只读识别记录（Copter 4.6.3、1251 参数）。照片仅证明硬件平台存在，**不构成真机飞行证据**。

---

## 已知限制

以下按**主栈**陈述；哪些结论已实测见上面的「验证状态」：

- **真机没有经过验证的横向定位基准。** 机体坐标系速度指令需要横向位置/速度估计。SITL 有仿真 GPS；组装好的整机既无 GPS 也无光流，真机横向控制尚未闭合。仿真里把 GPS 关掉（`GPS1_TYPE=0`）会更早卡住——飞控预检直接拒绝解锁，这是实测结论；真机是否同样表现**未知**。见[架构 §9](docs/architecture.md) 与 [`docs/results.md` §7](docs/results.md)。
- **视觉闭环在合成画面上验证到厘米级，真实相机还没有。** world 相机按真实位姿渲染，三次冷启动穿越环平面距环心 0.013–0.054 m（扣桨盘净空 ≥0.30 m），过程中修掉了轴映射、垂直量纲、穿环段盲飞三个缺陷。但画面是针孔投影，没有光照、纹理与镜头畸变；真机也没有 GPS 与横向定位基准，这一层要等硬件条件具备。见[结果 §9](docs/results.md)。
- **单环。** `ALIGN_RING → PASS_RING` 只处理一个环；连续多环需重置状态机。
- **颜色检测对光照敏感。** 6 个 HSV 预设可缓解，强光下仍可能需要偏振片或 ArUco/AprilTag。
- **深度未融合。** 早期栈采集过 Orbbec RGB-D 数据；主栈没有把深度送进引导环。
- **树莓派 5 数值待补。** 延迟数字在开发机 x86-64 上测得，不是目标平台。

后续工作按仓库里的顺序：让飞机真正穿过环（06）→ 再谈深度融合 / 视觉标记鲁棒性。待办 01（加固后重跑）、02（无 GPS 行为）、03（随位姿渲染相机 + 轴映射修复）、04（一致性核对）、05（可选的心跳发送）已完成。见[待办工作项](docs/work-queue/README.md)。

## 许可证

见 [LICENSE](LICENSE)。
