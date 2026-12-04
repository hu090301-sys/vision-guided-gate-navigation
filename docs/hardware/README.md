# Physical hardware / 实物平台

> English summary: Three photographs of the actual airframe and flight controllers are archived here. Only read-only identification was performed on the physical controller (board, firmware version, parameters). No real-flight test is claimed. All autonomous-flight evidence in this repository comes from SITL.

本目录存放**实物照片**与**只读识别记录**。用途是证明项目有真实硬件平台，而不是把 SITL 结果说成真机飞行。

## 照片清单

| 文件 | 内容 | 可核实信息 |
|---|---|---|
| [`kakute-flight-controller.jpg`](kakute-flight-controller.jpg) | 安装在机架上的飞控板特写 | 板上竖排丝印可读为 **Kakute**；USB-C 接口；主控芯片与 IMU 可见 |
| [`board-with-pin-headers.jpg`](board-with-pin-headers.jpg) | 另一块带排针的板卡 | 可见 `3.3V` / `GND` / `TX` / `RX` 等接口丝印；**型号无法从照片可靠辨认，不作断言** |
| [`assembled-quadcopter.jpg`](assembled-quadcopter.jpg) | 四旋翼整机俯视 | 四轴机架、四个电机、**四个螺旋桨已安装**、飞控与电源线可见 |

照片拍摄时螺旋桨已装在机上。**任何后续通电调试前必须先拆下螺旋桨。**

## 飞控只读识别记录（2026-12-04）

通过 USB 连接 Windows 主机，`COM9`，全程只读：仅发送心跳发现、`AUTOPILOT_VERSION_REQUEST` 与 `PARAM_REQUEST_LIST`，**未解锁、未写参数、未发送任何运动指令**。

| 项 | 实测值 |
|---|---|
| 枚举设备 | `ArduPilot (COM9)`，USB `VID_1209&PID_5741` |
| MAVLink | `autopilot=3` (ArduPilot), `vehicle=2` (Quadrotor), `sysid=1` |
| 固件 | `flight_sw_version=0x04060380` → **Copter 4.6.3 stable** |
| 固件 git hash | `3fc7011a` |
| 参数条数 | 1251（全部读到） |
| `GPS1_TYPE` | 1（默认值；该飞控型号无 GPS 硬件） |
| `FS_GCS_ENABLE` | 0（真机**未启用** GCS 失效保护） |
| `ARMING_CHECK` | 464 |

固件版本满足项目要求的不低于 Copter 4.6.0。真机 `FS_GCS_ENABLE=0` 保持不变；[`README.zh-CN.md` 真机安全清单](../../README.zh-CN.md) 只有在返航点、场地与遥控器接管都确认后才建议开启，并需同时设置 `mavlink.send_heartbeat_hz: 1`。这是真机调试待办项，本次未修改。

该飞控型号无 GPS 硬件，与[架构 §9](../architecture.md) 的"无 GPS 平台"设计目标一致——这也是横向定位尚未闭合、真机穿环未实现的原因。

## 证据边界

- 本目录**没有任何真机飞行日志**（tlog / DataFlash `.bin`），也没有真机飞行视频。
- 仓库内 `docs/sitl/` 的飞行数据全部来自 SITL 仿真，不得表述为真机飞行。
- 照片仅证明硬件平台存在与飞控型号/固件可核对，**不构成自主飞行闭环验证**。
- 若后续取得真实飞行日志，应单独存放并注明飞行日期、设备、条件，不得与 SITL 日志混用。
