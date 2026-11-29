# Vision-Guided Autonomous Gate Navigation

[![tests](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml/badge.svg)](https://github.com/hu090301-sys/vision-guided-gate-navigation/actions/workflows/test.yml)

基于视觉伺服的四旋翼自主过环系统 —— 从感知到执行的完整嵌入式闭环。

> 平台：Holybro Kakute H7 V1.5 (STM32H7) · ArduPilot Copter · Mission Planner · MAVLink
> 用途：ECE 申请项目 / 自主无人机导航学习

![演示：环检测 + PnP 位姿 + 四状态导航 + 速度指令](docs/demo.gif)

*演示动图由真实算法管线逐帧生成（`scripts/make_demo.py`）：绿色椭圆为检测结果，
底部为实时速度指令与估计距离。为保证短片内走完四状态，演示时放宽了穿越距离阈值；
实际参数见 `config/gate_config.yaml`。*

---

## 系统架构

```
地面站  Mission Planner / QGC
   │  MAVLink over USB-C（调参） / 遥测
   ▼
机载电脑  Raspberry Pi 4B + Ubuntu
   ├─ perception/   OpenCV 环检测 + PnP 位姿估计
   ├─ control/      视觉伺服 (PBVS) + 导航状态机
   └─ communication/ pymavlink ↔ 飞控
   │  MAVLink over UART (Telem2, 115200)
   ▼
飞控  Kakute H7 (STM32H743) + ArduPilot
   ├─ IMU + 气压计定高（无 GPS）
   ├─ 姿态/位置内环 (400Hz)
   └─ DShot 电调 → 四电机
```

**分层原则**：机载电脑跑 20Hz 感知/决策，飞控跑 400Hz+ 姿态稳定。
机载只发**速度指令**，底层姿态解算与电机混合完全交给 ArduPilot —— 这样即使上层崩了，飞机仍能自稳。

### 为什么选 H743 飞控（硬件选型的演进）

项目早期用乐迪 **F722 (STM32F722) + Betaflight** 做电机转向测试和基础串口通信，
但要做自主导航就必须换到 **Kakute H7 (STM32H743) + ArduPilot**，三个硬约束：

| 约束 | F722 / Betaflight | 为什么必须换 |
| :--- | :--- | :--- |
| **协议** | Betaflight 走 MSP，无 MAVLink Offboard 接口 | 机载电脑无法发 `SET_POSITION_TARGET_LOCAL_NED` 速度指令 |
| **Flash** | STM32F722 内部 Flash 仅 512KB | 装不下 ArduPilot 固件（板上 16MB 是黑匣子日志，不跑固件） |
| **UART** | 空闲串口不足，早期靠 USB 虚拟串口绕路 | 震动下接触不良；H743 有充足 UART，接收机 UART1 / 机载电脑 Telem2 各司其职 |

换到 H743 后才有了 GUIDED 模式下的 MAVLink 视觉伺服闭环。
**教训**：选飞控前先核对它能不能撑起目标协议栈，否则后面全是补丁。

---

## 快速开始

### 1. 安装依赖

```bash
python -m pip install -r requirements.txt
```

### 2. 零硬件自检（推荐先跑这个）

不需要摄像头、不需要飞控、不需要仿真器：

```bash
# 生成合成测试素材
python scripts/generate_test_gate.py

# 纯算法自检：合成环画面 → 检测 → PnP → 状态机 → 控制指令
python scripts/run_navigation.py --source synthetic --no-link --duration 10

# 回放视频测试（模拟环由远及近）
python scripts/run_navigation.py --source video --video data/test_gate.mp4 --no-link --duration 10
```

屏幕会显示检测框、当前状态、速度指令。`[DRY-RUN]` 日志会打印控制器输出。

### 3. 单元测试

```bash
python -m pytest tests/ -v
```

覆盖：环检测、误检抑制、帧缩放坐标还原、PnP 合法性、速度限幅、状态机四状态迁移。

> 说明：合成视频里环画得再大，PnP 按"环实际半径 0.5m"反推的最短距离约 1.2m，
> 因此视频回放能走到 ALIGN，但触发不了 TRAVERSE（需 <0.35m）。
> 这是几何自洽的结果，不是 bug；TRAVERSE 逻辑由单元测试覆盖，真机飞近即可触发。

### 4. SITL 仿真（软件在环）

需要 Linux + ArduPilot 开发环境（[安装指南](https://ardupilot.org/dev/docs/building-setup-linux.html)）：

```bash
# 终端 1：启动飞控仿真
export ARDUPILOT_DIR=$HOME/ardupilot
./simulation/sitl_launch.sh

# 终端 2：跑导航算法，连到 SITL
python scripts/run_navigation.py --source video --video data/test_gate.mp4 --link sitl --duration 60
```

SITL 参数在 `simulation/gazebo_world/gate_sitl.parm`，Gazebo 场景在 `gates.world`
（三个橙色圆环沿 +X 排开）。

### 5. 真机部署（树莓派 4B）

```bash
# 硬件：USB 摄像头 + 飞控 Telem2(UART) → 树莓派 UART
python scripts/run_navigation.py --source camera --link serial --camera-index 0
```

接线（与您的档案一致）：

| 信号 | 飞控 Telem2 | 树莓派 |
| :--- | :--- | :--- |
| TX | TX2 | RX (GPIO15) |
| RX | RX2 | TX (GPIO14) |
| GND | GND | GND |
| 5V | 5V | 5V（可选，若树莓派单独供电则不接） |

接收机仍占 UART1（`RX1`），与 Telem2 互不冲突。

---

## ⚠️ 真机安全清单

1. **拆桨地面测试**：先拆螺旋桨，用 Mission Planner 的 `MAV_CMD_DO_MOTOR_TEST`
   逐电机验证转向，确认 2/4 号电机的 `SERVO*_REVERSED` 修正生效。
2. **遥控器接管**：接收机（CRSF/SBUS over UART1）必须能随时切回手动模式。
3. **失效保护**：配置 `FS_GCS_ENABL=1`、低电量降落/返航。
4. **本脚本不自动解锁**：ARM 由地面站或遥控器手动执行。
5. **先在空旷场地悬停测试**，确认 GUIDED 速度指令方向正确（前进指令真的往前飞），再靠近环。

---

## 配置说明

所有参数集中在 `config/gate_config.yaml`：

| 节 | 关键参数 | 真机调整指引 |
| :--- | :--- | :--- |
| `detection` | `hsv_lower/upper` | 用实际环颜色调；蓝色环改 `[90,100,100]`~`[130,255,255]` |
| `gate` | `radius_m` | **量准环的实际半径**，PnP 精度直接取决于它 |
| `camera` | `fx/fy/cx/cy` | 用棋盘格标定替换默认 640×480 典型值 |
| `control` | `kp_xy/kp_z/kp_yaw` | 从 0.5 开始小步上调，振荡就调小 |
| `link` | `mode` | `sitl` / `serial` 切换 |

---

## 模块说明

| 文件 | 职责 |
| :--- | :--- |
| `perception/gate_detector.py` | HSV 分割 → 轮廓筛选 → 椭圆拟合 → 输出四个端点 |
| `perception/pose_estimator.py` | `cv2.solvePnP` 解算环心 3D 位姿，相机→机体→NED 变换 |
| `control/visual_servo.py` | PBVS 控制律：位姿 → 速度指令（含限幅/死区） |
| `control/state_machine.py` | SEARCH/APPROACH/ALIGN/TRAVERSE 四状态导航 |
| `communication/mavlink_bridge.py` | pymavlink 连接、心跳保护、GUIDED 切换、速度指令下发 |
| `scripts/run_navigation.py` | 主循环，命令行切换数据源与链路模式 |
| `scripts/make_demo.py` | 调用真实管线生成 README 顶部的演示 GIF |
| `scripts/generate_test_gate.py` | 生成合成测试图与视频 |

---

## 已知限制

- 单目 PnP 在环严重倾斜时可能退化，需用 `plane_normal_hint` 消解二义性；
- 颜色检测对光照敏感，室外强光下建议加偏振片或改用 ArUco 标记；
- 目前是搜索单个环并穿越，多环连续导航通过状态机重置实现（穿越完成回到 SEARCH）。

后续可做：深度相机替换单目、Kalman 滤波平滑位姿、ArUco/AprilTag 增强鲁棒性。
