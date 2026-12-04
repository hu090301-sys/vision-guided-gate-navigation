# 系统架构

> `README.md` 架构图的展开。核心设计原则：**分层解耦 + 分层闭环**。
> 本文以主栈（`main.py` + `src/` + `vision/` + `mission/`）为准；早期栈（`perception/` `control/` `communication/`）的差异在 §8 单独说明。

## 1. 分层架构总览

系统按**时间尺度**与**抽象层次**分为五层，各层通过明确接口解耦：

```
┌────────────────────────────────────────────────────────────────┐
│ L5 地面站        Mission Planner / QGC（调参、遥测、飞行计划）   │
│                  MAVLink over USB-C / 433MHz 遥测                │
├────────────────────────────────────────────────────────────────┤
│ L4 机载决策      Raspberry Pi 5 + Ubuntu                         │
│                  ├─ 感知：vision/ring_detector（双段 HSV 红环）    │
│                  ├─ 任务：mission/sitl_mission（11 状态机）       │
│                  ├─ 控制：src/visual_servo（四路 PID）            │
│                  └─ 通讯：src/mavlink_sitl（pymavlink）           │
│                  MAVLink over UART (Telem2, 115200 baud)         │
├────────────────────────────────────────────────────────────────┤
│ L3 飞控          Kakute H7 (STM32H743) + ArduPilot               │
│                  ├─ 姿态/位置内环：400Hz                          │
│                  ├─ 传感器：IMU + 气压计（无 GPS 定高）           │
│                  └─ 执行：电调 → 四电机                            │
├────────────────────────────────────────────────────────────────┤
│ L2 执行层        四合一电调 + 四无刷电机                          │
├────────────────────────────────────────────────────────────────┤
│ L1 本体          四旋翼机架（含相机安装）                         │
└────────────────────────────────────────────────────────────────┘
```

**关键设计决策：机载电脑只发「速度指令」，不碰姿态内环。**
上层（L4）以固定频率（`mission.loop_hz`，默认 15 Hz）输出机体坐标系速度设定点 `(vx, vy, vz, yaw_rate)`，
姿态解算与电机混合完全由飞控（L3）以 400+ Hz 完成。
这样即使上层崩溃，飞机仍能自稳悬停——这是 fail-safe 的架构基础。

## 2. 数据流（一次完整闭环，主栈）

```
相机（MockCamera / VideoCamera / PoseCamera(world) / USB / CSI / Orbbec）→ 640×480 BGR 帧
   │
   ▼
[感知] vision/ring_detector
   │  双段 HSV 阈值并集 → 形态学 → 轮廓 → 筛选 → 选优
   │  RingDetection{found, center_xy, radius}
   ▼
[任务] mission/sitl_mission（11 状态）
   │  当前状态 + phase（'search' / 'align' / 'pass'）
   ▼
[控制] src/visual_servo（四路 PID）
   │  (vx, vy, vz, yaw_rate)   MAV_FRAME_BODY_NED
   ▼
[通讯] src/mavlink_sitl.send_velocity_body
   │  SET_POSITION_TARGET_LOCAL_NED, type_mask = 0x1C7
   │  MAVLink over UART Telem2
   ▼
[飞控] ArduPilot GUIDED 模式 → 姿态内环 → 电机
   │
   ▼
[反馈] 遥测守护线程：HEARTBEAT / ATTITUDE / 全球位置 / 相对高度 → 控制器（闭环）
```

## 3. 坐标系

| 坐标系 | 轴定义 | 用途 |
| :--- | :--- | :--- |
| 图像系 | x 右 / y 下（像素） | 环检测结果、视觉伺服误差输入 |
| 机体系 (FRD) | X 前 / Y 右 / Z 下 | 速度指令，`MAV_FRAME_BODY_NED` |
| 导航系 (NED) | X 北 / Y 东 / Z 下 | 飞控内部位置控制 |

主栈不显式解相机位姿：像素误差直接经 PID 映射为机体系速度，由飞控完成机体→导航系的转换。

早期栈多一个**相机系 → 机体系**的显式变换（X右/Y下/Z前 → X前/Y右/Z下）。两者是**坐标轴置换** `(x_c, y_c, z_c) → (z_c, x_c, y_c)` 而不是旋转；把置换误当俯仰旋转会让前向速度指令反向。实现见 `perception/pose_estimator.py`。

## 4. 控制策略

### 4.1 外环（机载，`mission.loop_hz`）

四路 PID 与一路常量前馈（`src/visual_servo.py`），输出语义为 MAV_FRAME_BODY_NED：

| 通道 | 误差输入 | 输出 | 说明 |
| :--- | :--- | :--- | :--- |
| `pid_x` | 环心的水平像素误差 `ex` | vy（机体右向速度） | 相机光轴沿机体 +x，图像 +u 即机体右；2026-12-04 由 world 相机实测纠正（ADR-11） |
| `pid_vert` | 环心的垂直像素误差 `ey` | vz（机体下向速度） | 图像 +v 即机体下；与 `pid_x` 同量纲同增益（ADR-14） |
| `pid_alt` | 高度误差 `alt_error`（**米**） | vz（机体下向速度） | 只在搜索/丢目标时用；与像素通道分开，避免一个 `kp` 迁就两种量纲（ADR-14） |
| — | 无 | vx（前向速度） | 常量前馈：`align` 用 `align_forward_vel`，`pass` 用 `pass_forward_vel`；不再由 `ex` 兼任 |
| `pid_yaw` | —（对准阶段停用时为 0） | yaw_rate（偏航角速度） | 搜索时状态机直接给固定 0.3 rad/s 扫描；对准靠平移完成，不再由 `ex` 驱动偏航 |

**轴映射的由来**：相机光轴沿机体 +x，图像 +u 对应机体右（+y）、+v 对应机体下（+z，NED）。
因此 `ex > 0`（环在画面右侧）必须让机体右移（vy>0），`ey > 0`（环在画面下方）必须让
机体下移（vz>0）。旧映射把 `ex→vx/vyaw`、`ey→vy`，使纵向误差没有消除通道；
world 相机实测中对准走满 20 s 超时、飞机从环侧 1.866 m 掠过。详见
[`docs/results.md` §9](results.md) 与 ADR-11。

无视觉时按阶段分支：
- `phase='pass'`：下发放前馈的前飞速度（穿环不依赖视觉）；
- `phase='search'`：只输出高度保持 vz；
- `phase='align'`（真正丢目标）：全零，失效安全。

### 4.2 PID 的工程化处理（`src/pid_controller.py`）

- **抗积分饱和 (anti-windup)**：积分项限幅
- **微分低通**：对误差差分做一阶低通，抑制噪声放大
- **死区 (deadband)**：误差小于阈值时输出 0；进入死区的瞬间复位对应 PID 的微分/积分记忆，避免边缘速度跳变
- **dt 钳位**：下限 0.001 s，防除零
- **限幅**：所有输出 clip 到安全速度范围

### 4.3 内环（飞控，400+ Hz）

ArduPilot 原生控制律接收速度指令后完成姿态解算与电机混合。本项目**不改内环**，只整定外环参数——这是"分层解耦"的工程体现。

## 5. 状态机：11 状态 SITL 任务（`mission/sitl_mission.py`）

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> CONNECT
    CONNECT --> SET_GUIDED
    SET_GUIDED --> ARM
    ARM --> TAKEOFF
    TAKEOFF --> SEARCH_RING
    SEARCH_RING --> ALIGN_RING
    ALIGN_RING --> PASS_RING
    PASS_RING --> LAND
    LAND --> FINISH
    FINISH --> [*]

    CONNECT --> ABORT
    SET_GUIDED --> ABORT
    ARM --> ABORT
    TAKEOFF --> ABORT
    SEARCH_RING --> ABORT
    ALIGN_RING --> ABORT
    LAND --> ABORT
    ABORT --> [*]
```

每个非终态都有到 `ABORT` 的边：异常、超时、链路丢失、安全栅栏触发都汇入同一终态，**状态机不会在任何阶段无限等待**。

| 状态 | 行为 | 迁移条件 |
| :--- | :--- | :--- |
| IDLE / CONNECT | 等待 HEARTBEAT（单次 10 s 超时） | 链路就绪；`connect_timeout_s` 内没连上 → ABORT |
| SET_GUIDED | 切 GUIDED 模式 | 模式确认；`set_guided_timeout_s` 内没确认 → ABORT |
| ARM | 解锁（经安全栅栏）；冷启动后被拒属正常，会重试 | 解锁成功；`arm_timeout_s` 内没成功 → ABORT |
| TAKEOFF | 下发起飞高度 `takeoff_alt_m` | 相对高度 ≥ 0.9 × 目标高度；`takeoff_timeout_s` 超时 → ABORT |
| SEARCH_RING | 检测环；未检出则以 0.3 rad/s 偏航扫描并保持高度 | 检出 → ALIGN_RING；重试次数用尽 → 仿真下 ALIGN_RING，真机下 ABORT |
| ALIGN_RING | 像素误差 → PID → 速度指令 | 连续 `align_consecutive_frames` 帧误差在容差内 → PASS_RING；对准中丢目标且超时 → 仿真下 PASS_RING，真机下 ABORT |
| PASS_RING | 前飞 + 视场内的视觉修正 | 环仍可见时按 `ex/ey` 闭环修残差，检测失效后退化为常量前馈；持续 `pass_duration_s` → LAND（ADR-15） |
| LAND | 下发一次 `NAV_LAND`，由飞控接管下降 | 飞控自行上锁（HEARTBEAT `armed=False`）→ FINISH；`land_timeout_s` 超时仍解锁 → ABORT 并再下一道降落 |
| FINISH / ABORT | 终态。ABORT 时进程以非零码退出 | — |

**超时兜底**：每个非终态阶段都有超时，状态机不会在任何阶段无限等待；超时后的迁移方向（继续推进或中止）由 `SitlMissionParams` 决定。冷启动 SITL 时解锁被拒十几秒（陀螺/EKF 稳定期）是正常现象，所以 `arm_timeout_s` 默认给到 60 s；但预检不过时它永远不会成功，到点就中止。

**丢目标后的去向由安全模式决定**（`blind_pass_on_lost_target`，`main.py` 用 `SafetyConfig.simulation_mode` 填）：仿真里没看到环也照样走完"对准超时 → 前馈前飞 → 降落"，用来观察感知失效后的降级路径；真机上没看到环还往前飞 `pass_duration_s`，就是闭着眼撞上去，所以直接 ABORT。

**着陆必须上锁，但交给飞控完成**：LAND 首帧下发一次 `MAV_CMD_NAV_LAND` 后不再下发速度设定点——手动速度指令会覆盖飞控的 LAND 控制器，使它无法进入 land_complete、进而拒绝显式 disarm（实测 `ACK=4`）。改为让出控制权后，飞控触地自行上锁，任务机从 HEARTBEAT 观察到 `armed=False` 才进 FINISH；`land_timeout_s` 超时仍解锁则转 ABORT。`disarm()` 保留普通上锁重试（不跳过安全检查）作兜底，但不是主路径。

**链路丢失**：飞行途中 `connected` 变假（心跳超时或遥测线程退出，见 §6），当步即转 ABORT 并下发自主降落，不等当前阶段的超时。

另有 `mission/state_machine.py`：10 状态的通用任务机 + `DemoSimulation`（环位置做高斯随机游走，用于零硬件演示，`python main.py --demo`）。

## 6. 安全设计（`src/safety.py`）

三道栅栏，默认保守：

1. **`require_simulation`**：demo / sitl 模式下 `simulation_mode=True`，禁止真实解锁
2. **`guard_arm`**：真实解锁前检查 `allow_real_arm` 显式开启
3. **`guard_takeoff`**：真实起飞前检查 `allow_real_takeoff` 显式开启

MAVLink 层配套：连接 10 s 超时、指令 ACK 5 s 超时、遥测快照读写加 `threading.Lock`。

**心跳失效保护**：`connected` 不只在收到 HEARTBEAT 时置真——超过 5 s 没有心跳就置假，心跳恢复后再置真。只有前者的话，链路一断上层会拿着一份冻住的遥测继续飞。

**遥测线程看门狗**：遥测线程是守护线程，单次收包异常不会把它带死（记一次告警后继续轮询）；线程无论以何种方式退出，`connected` 都会跟着置假。

**ACK 只认"发出之后"到达的**：每条 `COMMAND_LONG` 记下发出时刻，迟到的上一条 ACK 不会被当成本条的结果——否则一次超时之后紧跟的那条指令会被误判成功。

**日志是旁路**：遥测日志（tlog）打不开就降级为不记录并告警，不影响连接与指令链路。

## 7. 硬件抽象（`src/camera_factory.py` / `src/controller_factory.py`）

| 维度 | 可选实现 | 用途 |
| :--- | :--- | :--- |
| 相机 | `MockCamera` / `VideoCamera` / `PoseCamera`(world) / `RealCamera`(USB、CSI) / `OrbbecCamera` | 前两者按脚本/视频走帧；`PoseCamera` 按飞机位姿渲染（仿真闭环验证）；后两者真机 |
| 控制器 | `MavlinkController`(Mock) / `SitlController`(SITL 与真机串口) | 同一套任务机可分别对接 Mock、仿真器、真机 |

同一套任务机与控制代码能在三种目标上运行，是单元测试可以脱离硬件覆盖任务逻辑的前提。

## 8. 早期栈（`perception/` `control/` `communication/`）

早期栈走的是另一条感知路线，保留作参考：

```
GateDetector（橙色单段 HSV + 椭圆拟合）→ PoseEstimator（cv2.solvePnP）
   → 五状态机 SEARCH / APPROACH / ALIGN / TRAVERSE / HOLD
   → 纯比例视觉伺服 → mavlink_bridge（type_mask = 0x07C7）
```

| 维度 | 早期栈 | 主栈 |
| :--- | :--- | :--- |
| 感知 | PnP 解 3D 位姿与距离 | 像素误差直接入控制环 |
| 控制 | 纯比例 | 四路 PID + 前馈 + 死区复位 |
| 任务 | 五状态（含 HOLD） | 11 状态，含起飞/降落/ABORT |
| 安全 | 不自动解锁 | `SafetyConfig` 三道栅栏 |

## 9. 定位基准：控制环尚未闭合的那块地基

速度控制要有意义，飞控必须有**横向速度/位置估计**。本项目当前的定位基准状态：

| 来源 | 状态 | 说明 |
| :--- | :--- | :--- |
| GPS（真机） | ❌ 无硬件 | 整机没有 GPS；`GPS1_TYPE = 1` 只是固件默认的自动探测值，见 [`docs/hardware/README.md`](hardware/README.md) |
| GPS（SITL 默认条件） | ✅ 仿真 GPS | `gate_sitl.parm` 里原来的 `GPS_TYPE,0` 在 4.6 固件下**不生效**（正确名字是 `GPS1_TYPE`），仿真一直带着 GPS 在飞；现已改成注释说明实情 |
| GPS（SITL 无 GPS 实验） | ❌ 禁用 | `gate_sitl_nogps.parm` 的 `GPS1_TYPE,0`，只做实验用；实测行为见 [`docs/results.md` §7](results.md) |
| 气压计 | ✅ | 只给高度，横向无约束 |
| 光流 / 超声 | ❌ 无硬件 | 低空室内横向保持的常规方案 |
| 视觉里程计 | ❌ 未实现 | 相机在手，是自然的下一步 |

**后果**：`SET_POSITION_TARGET_LOCAL_NED` 的速度设定点在真机无 GPS 时缺少横向参照，
实际只会得到姿态倾角指令，**不是**可验证的轨迹控制。SITL 端到端运行因为有仿真 GPS，
**不能**外推到无 GPS 定点性能（见 `docs/sitl/README.md` 运行条件与环境）。

**仿真里实测到的更早一步**：把 GPS 关掉（`GPS1_TYPE,0`，其余条件不变）之后，飞控在预检
阶段就拒绝解锁——`STATUSTEXT` 一直是 `Arm: AHRS: waiting for home`，任务机在 `ARM` 阶段
60 s 超时后中止，飞机从未离地（[`docs/results.md` §7](results.md)）。也就是说，在当前
EKF 源配置下，"横向参照缺失"不是飞起来之后漂移，而是**任务根本起不来**。
这正是把"横向定位基准"列为待解决项的原因（见 §9 可选出路）。

**可选出路**（按工程代价排序）：

1. **加 GPS** —— 代价最低，但违背室内定位的目标，只适合先把外场链路跑通；
2. **加光流传感器**（如 PMW3901 + 超声测距）—— 低空室内标准做法，硬件改动小；
3. **视觉里程计 / 视差测速** —— 用现有 RGB-D 相机，研究价值最高，但需把深度真正接进估计器（呼应 ADR-2 尚未接入的深度流）。

在补上其中一条之前，真机「自主穿环」不具备可验证的横向控制语义。这是**已知未闭合项**，
不是疏漏；任何真机结论都必须以此为前提。

## 10. 为什么这个架构横跨 ECE 子领域

- **嵌入式系统**：STM32H743 飞控 + Raspberry Pi 5 机载电脑的分层协同，UART/MAVLink 异构通信
- **控制理论**：四路 PID 视觉伺服（抗饱和、微分低通、死区复位）+ 有限状态机
- **计算机视觉**：双段 HSV 分割、轮廓/椭圆拟合；（早期栈）单目 PnP 位姿估计与坐标变换
- **系统集成**：硬件选型（F722→H7 的协议/Flash 约束分析）、fail-safe、硬件抽象层

从感知到执行构成一个完整的信息物理系统 (cyber-physical system) 闭环。
