# SITL 端到端遥测日志

这里保存 `main.py --sitl` 对**真实 ArduPilot SITL 实例**跑完整 11 状态任务时留下的遥测记录。

| 运行 | 感知源 | 遥测 |
| :--- | :--- | :--- |
| 2026-12-03 端到端验证 | MockCamera（合成红环） | `2026-12-03_sitl_end_to_end.*` |
| 2026-12-03 真实感知进闭环 | `VideoCamera`（测试门视频） | `2026-12-03_sitl_real_perception.*` |

`trials.json` 是 5 次冷启动重复试验的结果（5/5 到 `FINISH`）；
`figures/` 由 [`scripts/analyze_telemetry.py`](../../scripts/analyze_telemetry.py) 从 tlog 生成。

## 2026-12-03：端到端验证运行

| 文件 | 内容 |
| :--- | :--- |
| `2026-12-03_sitl_end_to_end.tlog` | MAVLink 双向链路日志（8872 条报文：飞控遥测 + 本端下行指令） |
| `2026-12-03_sitl_end_to_end.bin` | ArduPilot DataFlash 机载日志（3.4 MB） |
| `2026-12-03_sitl_end_to_end.log` | 任务机状态迁移文本日志 |

### 状态路径

```
IDLE → CONNECT → SET_GUIDED → ARM → TAKEOFF → SEARCH_RING
     → ALIGN_RING → PASS_RING → LAND → FINISH
```

共 392 步、约 32 秒（其中 ARM 约 15 秒是陀螺稳定期，解锁被拒 151 次后通过）。

### 遥测摘要

| 指标 | 数值 |
| :--- | :--- |
| 报文总数 | 8872 |
| `COMMAND_LONG` | `DO_SET_MODE`×1、`ARM_DISARM`×152、`NAV_TAKEOFF`×1 |
| `SET_POSITION_TARGET_LOCAL_NED` | 156 条速度设定点 |
| `COMMAND_ACK` | 154 |
| `GLOBAL_POSITION_INT` | 315 |
| 相对高度剖面 | min −0.01 m → max 1.56 m → 末值 0.10 m |

起飞目标高度 1.5 m（`config.yaml` 的 `mission.takeoff_alt_m`），高度剖面与之吻合。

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

`tlog` 路径由 `config.yaml` 的 `mavlink.telemetry_log_path` 指定；留空则不写。

### 范围界定

本次运行验证的是**任务机、PID 视觉伺服、安全栅栏与 MAVLink 控制链路**在真实飞控上的闭合。

- 相机用的是 MockCamera（合成红环），**不是**真实感知闭环；
- SITL 使用仿真 GPS 定位，而实机是「IMU + 气压计、无 GPS」，故本次**不能**外推无 GPS 定点性能；
- 这**不是**实物自主穿环结果；
- 这份记录早于后续的加固改动（阶段超时、触地上锁、断链中止）：那次运行结束时飞机落地但**未上锁**，
  这正是后来补上的缺口。当前代码的收尾行为由单元测试覆盖，待对 SITL 重跑后替换本目录的日志。
