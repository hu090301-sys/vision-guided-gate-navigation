# SITL 端到端遥测日志

这里保存 `main.py --sitl` 对**真实 ArduPilot SITL 实例**跑完整 11 状态任务时留下的遥测记录。

| 运行 | 感知源 | 条件 | 遥测 |
| :--- | :--- | :--- | :--- |
| 2026-12-04 端到端验证 | MockCamera（合成红环） | 默认（有仿真 GPS） | `2026-12-04_sitl_end_to_end.*` |
| 2026-12-04 真实感知进闭环 | `VideoCamera`（测试门视频） | 默认（有仿真 GPS） | `2026-12-04_sitl_real_perception.*` |
| 2026-12-04 无 GPS 实验 ×3 | MockCamera | 默认 + `gate_sitl_nogps.parm`（`GPS1_TYPE,0`） | `2026-12-04_sitl_gps_denied*` |
| 2026-12-04 视觉闭环（旧轴映射） | `PoseCamera`（world，按位姿渲染） | 默认 + `config/sitl_world_camera.yaml`，改控制律前 | `2026-12-04_sitl_world_camera_before.*` |
| 2026-12-04 视觉闭环（新轴映射） | `PoseCamera`（world，按位姿渲染） | 同一配置，唯一变量是轴映射 | `2026-12-04_sitl_world_camera_after.*` |

`world` 两次运行是**合成画面**（针孔投影），不是真实相机实拍；环由 `LOCAL_POSITION_NED`
+ `ATTITUDE` 实时渲染，飞机不动画面就不动。分析见
[`scripts/analyze_world_camera.py`](../../scripts/analyze_world_camera.py) 与
[`docs/results.md` §9](../results.md)。

本批日志在加固改动（阶段超时、断链中止、飞控接管降落）**之后**重跑得到；
`gate_sitl.parm` 的参数名按 4.6 固件修正（`FS_GCS_ENABL` → `FS_GCS_ENABLE`）**之后**
又重跑了一次，所以入库日志与当前参数文件一致——`.bin` 的 `PARM` 记录里
`FS_GCS_ENABLE = 1`、`GPS1_TYPE = 1`。
`trials.json` 是参数修正后的 5 次冷启动重复试验的结果（5/5 到 `FINISH`）；
`figures/` 由 [`scripts/analyze_telemetry.py`](../../scripts/analyze_telemetry.py) 从 tlog 生成。

## 2026-12-04：端到端验证运行

| 文件 | 内容 |
| :--- | :--- |
| `2026-12-04_sitl_end_to_end.tlog` | MAVLink 双向链路日志（11394 条报文：飞控遥测 + 本端下行指令） |
| `2026-12-04_sitl_end_to_end.bin` | ArduPilot DataFlash 机载日志（2.9 MB） |
| `2026-12-04_sitl_end_to_end.log` | 任务机状态迁移文本日志 |

### 状态路径

```
IDLE → CONNECT → SET_GUIDED → ARM → TAKEOFF → SEARCH_RING
     → ALIGN_RING → PASS_RING → LAND → FINISH
```

共 445 步、约 41 秒（其中 ARM 约 26.5 秒是陀螺稳定期，解锁被拒 229 次后通过）。
进入 `LAND` 后只下发一次 `NAV_LAND`，飞控接管下降并在触地后自行上锁；
tlog 的 HEARTBEAT 显示 `armed: True → False`，末态已解锁——收尾闭环成立。

### 遥测摘要

| 指标 | 数值 |
| :--- | :--- |
| 报文总数 | 11394 |
| `COMMAND_LONG` | `DO_SET_MODE`×1、`ARM_DISARM`×230（解锁重试）、`NAV_TAKEOFF`×1、`NAV_LAND`×1 |
| `SET_POSITION_TARGET_LOCAL_NED` | 42 条速度设定点 |
| `COMMAND_ACK` | 233 |
| `GLOBAL_POSITION_INT` | 409 |
| 相对高度剖面 | min −0.008 m → max 1.557 m → 末值 0.034 m |

起飞目标高度 1.5 m（`config.yaml` 的 `mission.takeoff_alt_m`），高度剖面与之吻合。
降落阶段不再下发速度设定点，`vz` 全程为 0。

### 曲线与指标

由 [`scripts/analyze_telemetry.py`](../../scripts/analyze_telemetry.py) 从 tlog 解出：

![altitude](figures/altitude.png)

![velocity](figures/velocity.png)

完整指标见 [`figures/metrics.json`](figures/metrics.json)，可读摘要见 [`figures/report.md`](figures/report.md)；
汇总与测量口径见 [`docs/results.md`](../results.md)。

复现：

```bash
python scripts/analyze_telemetry.py docs/sitl/<run>.tlog \
    --mission-log docs/sitl/<run>.log --mission-log-utc-offset 8 --out docs/sitl/figures
```

`--mission-log-utc-offset` 是任务日志写入机器的时区（小时）。日志里的时间是不带时区的本地时间，入库的这批日志写于 UTC+8；在与运行不同时区的机器上出图必须给出它，否则脚本会因任务日志与遥测对不上而告警并忽略任务日志。

### 复现

```bash
# 1. 编译 ArduPilot SITL（Copter-4.6.2）
git clone --recurse-submodules --branch Copter-4.6.2 https://github.com/ArduPilot/ardupilot.git
cd ardupilot && ./waf configure --board sitl && ./waf copter

# 2. 启动 SITL（注意必须带上 default_params/copter.parm，否则 FRAME_CLASS=0 无法解锁）
build/sitl/bin/arducopter --model quad -I0 --wipe \
  --defaults=Tools/autotest/default_params/copter.parm,<repo>/simulation/gazebo_world/gate_sitl.parm \
  --serial0=tcp:0 --serial1=udpclient:127.0.0.1:14550

# 3. 等陀螺/ EKF 稳定约 10~15 秒后跑任务
python main.py --sitl
```

无 GPS 条件只是多挂一个参数文件（放在最后，覆盖前面的同名参数）：

```bash
build/sitl/bin/arducopter --model quad -I0 --wipe \
  --defaults=Tools/autotest/default_params/copter.parm,<repo>/simulation/gazebo_world/gate_sitl.parm,<repo>/simulation/gazebo_world/gate_sitl_nogps.parm \
  --serial0=tcp:0 --serial1=udpclient:127.0.0.1:14550
```

`tlog` 路径由 `config.yaml` 的 `mavlink.telemetry_log_path` 指定；留空则不写。

## 2026-12-04：无 GPS 条件实验（3 次）

| 文件 | 内容 |
| :--- | :--- |
| `2026-12-04_sitl_gps_denied.tlog` / `.log` / `.bin` | 第 1 次：链路日志、任务日志、机载日志 |
| `2026-12-04_sitl_gps_denied_run2.tlog` / `.log` | 第 2 次（不含 `.bin`） |
| `2026-12-04_sitl_gps_denied_run3.tlog` / `.log` | 第 3 次（不含 `.bin`） |

三次结果一致：切 GUIDED 成功，解锁 521 / 521 / 520 次**全部被拒**（`COMMAND_ACK = FAILED`），
飞控自述 `Arm: AHRS: waiting for home`，任务机在 `ARM` 阶段 60 s 超时后 `ABORT`，
相对高度全程 0.000 m（从未离地），tlog 里没有 `LOCAL_POSITION_NED`。
完整观察表、复现命令与"这说明什么 / 不说明什么"见 [`docs/results.md` §7](../results.md)；
数字与日志的绑定由 [`tests/test_analyze_gps_denied.py`](../../tests/test_analyze_gps_denied.py) 守住。

### 范围界定

本次运行验证的是**任务机、PID 视觉伺服、安全栅栏与 MAVLink 控制链路**在真实飞控上的闭合。

- 相机用的是 MockCamera（合成红环），**不是**真实感知闭环（真实感知见上表第二行）；
- 默认条件使用仿真 GPS 定位，而实机是「IMU + 气压计、无 GPS」，故默认条件的数字
  **不能**外推到无 GPS；无 GPS 条件已单独实测（见上节与 `docs/results.md` §7），
  结论是**仿真里连解锁都被拒**，同样不能当作真机结论；
- 这**不是**实物自主穿环结果；
- 本批日志由本机现成的 ArduPilot SITL 二进制跑出，其版本为 **4.6.0-beta1**，
  而非复现步骤里的 Copter-4.6.2 stable。收尾行为在本版本上已闭环；在 4.6.2 上未另行复跑；
- 这份 SITL 二进制的参数表里**没有** `SYSID_THISMAV` / `SYSID_MYGCS` / `ARMING_CHECK`
  （飞控自述 1363 个参数，全量读回与 `.bin` 的 `PARM` 记录一致），而真机 4.6.3 有。
  所以这三项不能在这套仿真上调参验证——`docs/results.md` §8 关于地面站失效保护的
  实验只用到 `FS_GCS_ENABLE` 与 `FS_GCS_TIMEOUT`。
