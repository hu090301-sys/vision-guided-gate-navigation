# 测量结果

> 本文只放**测出来的数**，不放推断。每条都标注了测量环境与复现命令。
> 叙述性内容见 [README](../README.zh-CN.md)、[架构](architecture.md)、[设计决策](design-decisions.md)。

## 1. 感知延迟与帧率

`vision/ring_detector.py`（双段 HSV → 形态学 → 轮廓 → 椭圆筛选）单帧耗时，
640×480 输入。测量方法与复现：

```bash
python scripts/generate_test_gate.py   # 生成下面两条命令所需的素材
python scripts/benchmark_vision.py --source mock  --frames 300
python scripts/benchmark_vision.py --source image --input tests/gate_test.jpg --frames 300
python scripts/benchmark_vision.py --source video --input data/test_gate.mp4 --frames 300
```

`tests/gate_test.jpg` 与 `data/test_gate.mp4` 由生成脚本产出、按 `.gitignore` 不入库；
新克隆的仓库先跑生成脚本，否则 image/video 两条复现命令会因找不到文件而失败。

| 输入 | 帧数 | mean | median | p95 | max | 感知帧率上限¹ | 检测率 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 合成红环（纯算法） | 300 | 1.164 ms | 1.090 ms | 1.526 ms | 3.224 ms | 859 fps | 100% |
| 真实测试门图 | 300 | 1.943 ms | 1.933 ms | 2.681 ms | 4.781 ms | 515 fps | 1/1 |
| 测试视频（含解码） | 180 | 1.441 ms | 1.375 ms | 1.911 ms | 4.054 ms | 694 fps | 78.9%² |

¹ 仅 `detect()` 的理论上限 `1000/mean`，不含采集与控制。含视频解码的端到端为 **535 fps**。
² 素材模拟"由远及近"，尾段环半径超出检测范围/出框，属预期。

**测量环境**：x86-64 桌面 CPU（开发机），OpenCV 5.1.0，Python 3.10。
**这不代表树莓派 5 的性能**——必须在目标硬件上重测：

```bash
# 在树莓派 5 上
python scripts/benchmark_vision.py --source camera --frames 300 --json pi5.json
```

**能得出的结论**：在开发机上，感知本身相对 30 fps 相机帧率有 >15× 余量，
**算法不是瓶颈**；控制环 `mission.loop_hz = 15 Hz`（66.7 ms 周期）远大于单帧感知延迟，
感知延迟不会成为闭环延迟的主导项。目标硬件上的绝对值待补。

## 2. 端到端 SITL 任务：单次运行遥测

数据来源 [`sitl/`](sitl/README.md) 的 2026-12-04 运行（加固后重跑；参数文件按 4.6 固件
修正后又重跑一次，见 §7），用
[`scripts/analyze_telemetry.py`](../scripts/analyze_telemetry.py) 从 tlog 解出：

```bash
python scripts/analyze_telemetry.py docs/sitl/2026-12-04_sitl_end_to_end.tlog \
    --mission-log docs/sitl/2026-12-04_sitl_end_to_end.log --mission-log-utc-offset 8 \
    --out docs/sitl/figures
```

| 指标 | 数值 |
| :--- | :--- |
| 状态路径 | `CONNECT → SET_GUIDED → ARM → TAKEOFF → SEARCH_RING → ALIGN_RING → PASS_RING → LAND → FINISH` |
| 遥测跨度（首帧 → 末帧） | 41.09 s（图上时间轴从任务首个事件起算，为 41.60 s） |
| 链路报文 | 11394 条 |
| 速度设定点 | 42 条 |
| 解锁尝试 | 230 次（陀螺稳定期被拒后重试通过） |
| 相对高度 | −0.008 → **1.557** → 0.034 m |
| vx 设定 | 0 → **1.0 m/s**（穿环前馈） |
| vy 设定 | −0.01 → **0.536**（对准收敛） |

![altitude](sitl/figures/altitude.png)

![velocity](sitl/figures/velocity.png)

速度图可读出两个阶段：**对准段** vx/vy 收敛到环心、**穿环段** vx 饱和在前馈 1.0 m/s。
降落不再用速度设定点：进入 `LAND` 后下发一次 `NAV_LAND`（t=35.52 s），飞控接管下降，
并在触地后自行上锁——tlog 的 HEARTBEAT 显示 `armed: True → False`，末态已解锁。

## 3. 端到端可靠性（重复试验）

冷启动 SITL（新进程 + 清 eeprom）重复跑完整任务，包含"陀螺稳定期解锁被拒"这段真实行为：

```bash
python scripts/run_sitl_trials.py --trials 5 \
    --sitl-bin ~/ardupilot/build/sitl/bin/arducopter \
    --defaults <ardupilot>/Tools/autotest/default_params/copter.parm,simulation/gazebo_world/gate_sitl.parm
```

**结果：5/5 = 100%**（2026-12-04，数据 [`sitl/trials.json`](sitl/trials.json)；
本批在参数文件修正后重跑，`FS_GCS_ENABLE` 已按 4.6 固件真正打开）

| Trial | 末状态 | 步数 | 耗时 |
| :---: | :--- | ---: | ---: |
| 1 | `FINISH` | 426 | 41.13 s |
| 2 | `FINISH` | 435 | 41.15 s |
| 3 | `FINISH` | 435 | 41.14 s |
| 4 | `FINISH` | 436 | 41.20 s |
| 5 | `FINISH` | 436 | 41.14 s |

每次都是冷启动 SITL + 清 eeprom，所以**包含**"陀螺稳定期解锁被拒 → 重试通过"这段
真实行为（单次遥测里可见 230 次 `ARM_DISARM` 尝试），不是热启动刷出来的高成功率。
耗时为 `main.py --sitl` 子进程全程墙钟，含连接与解锁等待，与 §2 的 41.1 s 同量级
（§2 只算遥测首帧到末帧）。

**这个数字说明什么**：任务机 + MAVLink 控制链路在冷启动条件下是可重复的。
**不说明**可靠性在真机上的表现；无 GPS 条件另见 §7（仿真里连解锁都被拒），
真实感知进闭环见 §5。

## 4. 单元测试

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest tests/ -q
```

**203 个用例**：无摄像头环境下 203 passed；本机存在真实 `/dev/video*` 时
3 个「无硬件」用例按前提跳过（200 passed + 3 skipped）。CI 覆盖 3 个 Python 版本 + ruff + 覆盖率。

覆盖率按 CI 同款命令测（Python 3.10，x86-64 开发机）：

```bash
python -m pytest tests/ --cov=. --cov-report=term --cov-report=xml
```

`TOTAL 1288 行 / 275 未覆盖 → 79%`（`coverage.xml` 的 `line-rate` = 0.7865）。
分母含早期栈与硬件粘合层等未做单元覆盖的模块，不是只算主栈的覆盖率。

## 5. 测量抓到的真缺陷：测试素材与检测器颜色脱节

加了感知测量之后第一条跑出来的数就是 **0%**：

| 素材 | 检测率 |
| :--- | ---: |
| `tests/gate_test.jpg` | **0%**（`found=False`） |
| `data/test_gate.mp4` | **0/180 帧 = 0%** |

根因：`scripts/generate_test_gate.py` 画的是**橙色**环（BGR `(30,165,222)`，HSV H≈21），
而主栈 `vision/ring_detector.py` 是**红环**双段 HSV（H∈[0,10]∪[160,179]，ADR-3）。
两个窗口都不含 H≈21，所以一帧都检不出。

素材是给**早期栈**写的（`perception/gate_detector.py` 目标橙环，H∈[5,35]），
主栈改红环后素材没跟着改。单测一直全绿，因为单测用的是 `MockCamera` 的纯红合成环——
**测试素材和被测系统脱节了却无人发现**。

修复：环色做成显式参数（主栈默认红、早期栈显式要橙），并加两条守约用例
（`tests/test_ring_detector.py`）：

- `test_generated_gate_fixture_is_detectable` —— 素材必须能被主栈检出
- `test_orange_fixture_is_not_mistaken_for_red` —— 颜色契约不许含糊

**修复后的检测率**：

| 素材 | 检测率 |
| :--- | :--- |
| `tests/gate_test.jpg` | 1/1，环心 (320.0, 240.0) 与设定中心一致 |
| `data/test_gate.mp4` | **142/180 = 78.9%** |

视频尾段未命中是预期行为：素材模拟"由远及近"，环半径长到 300 px 后出框。
这批数据采集于 ADR-15 之前，当时的 `PASS_RING` 本来就按前馈速度跑；现在该阶段会先用视场内
的环闭环修正，检测失效再退回前馈，所以尾段未命中不影响任务完成。

### 真实感知进闭环（此前缺的那一格）

`main.py --sitl` 原先把相机写死成 `create_camera("mock", ...)`，真实感知永远进不了闭环。
现已改为读 `vision.camera.mode`，并新增 `video` 源（`src/camera.py::VideoCamera`），
于是可以这样验证"真实图像 → PID → 速度指令 → 飞控"：

```bash
python scripts/generate_test_gate.py          # 生成红色测试素材
# config.yaml: vision.camera.mode: video, vision.camera.path: data/test_gate.mp4
python main.py --sitl
```

**同一条链路、只换素材颜色**的前后对比（均冷启动 SITL + 视频源）：

| 阶段 | 橙色素材（检不出）¹ | 红色素材（检得出）² |
| :--- | ---: | ---: |
| `SEARCH_RING` | 30.03 s（跑满超时） | **0.09 s** |
| `ALIGN_RING` | 20.06 s（跑满超时） | **0.35 s** |
| 全程 | 95 s | **42.04 s** |
| 末状态 | `FINISH` | `FINISH` |

¹ 橙色列为 2026-12-03 的单次观测，未在加固后重跑（生成脚本未暴露颜色选项）。
² 红色列为本轮加固后重跑，遥测：[`sitl/2026-12-04_sitl_real_perception.tlog`](sitl/2026-12-04_sitl_real_perception.tlog)
（41.06 s 遥测跨度 / 42.04 s 时间轴 / 35 条速度设定点 / 高度 −0.008 → 1.556 → 0.036 m）。

对比里还有个附带结论：橙色那次虽然一帧没检出，状态机仍靠超时兜底走完全程到 `FINISH`——
**感知失效时的降级路径是有效的**，不会卡死。

## 6. 数字的适用边界

- **画面来源决定能验证什么。** §2/§3 用 MockCamera（合成红环），验证的是任务机与控制链路；
  §5 的"真实感知进闭环"用合成测试视频，像素走的是真实图像处理链，但不是现场实拍；
  §9 的 `world` 相机按飞机位姿渲染，能检验闭环符号与收敛，但没有真实光照与镜头畸变。
  三者回答的问题不同，对照表见 §9 末尾。
- **无 GPS 的结论到"拒绝解锁"为止。** §7 里飞控在预检阶段就没放行，"定点性能"这个话题
  还没展开；横向定位基准的缺口见[架构 §9](architecture.md)。
- **感知延迟是开发机 x86-64 上的数值**，不是树莓派 5 上的（见 §1 测量环境）。
- **飞行侧运行跑在 ArduPilot SITL 实例上**（quad 机型、仿真 GPS）。真机侧的对应证据是
  飞控识别与固件状态，见 [`docs/hardware/`](hardware/README.md)。

## 7. 无 GPS 条件下的行为（仿真）

**条件**：默认参数 + `simulation/gazebo_world/gate_sitl_nogps.parm`（只有一行
`GPS1_TYPE,0`），其余与 §2/§3 完全相同，所以差异只来自"有没有 GPS"这一个变量。
在运行中的 SITL 里把参数文件逐行读回核对：默认条件 7 行全部生效（`MISMATCHES = 0`），
无 GPS 条件 `GPS1_TYPE = 0` 生效；机载日志的 `PARM` 记录同样显示 `GPS1_TYPE = 0`。

复现：

```bash
build/sitl/bin/arducopter --model quad -I0 --wipe \
  --defaults=Tools/autotest/default_params/copter.parm,<repo>/simulation/gazebo_world/gate_sitl.parm,<repo>/simulation/gazebo_world/gate_sitl_nogps.parm \
  --serial0=tcp:0 --serial1=udpclient:127.0.0.1:14550
# 约 15 s 后
python main.py --sitl
python scripts/analyze_gps_denied.py docs/sitl/2026-12-04_sitl_gps_denied.tlog \
  --mission-log docs/sitl/2026-12-04_sitl_gps_denied.log \
  --bin docs/sitl/2026-12-04_sitl_gps_denied.bin
```

**实测结果（3 次冷启动，结果一致）**：

| 观察项 | 结果 | 出处 |
| :--- | :--- | :--- |
| 切 GUIDED 模式 | 成功：`COMMAND_ACK(176)` = `ACCEPTED`×1，模式序列只有 `GUIDED` | tlog |
| 解锁 | **全部被拒**：`COMMAND_ACK(400)` = `FAILED`×521 / 521 / 520 | tlog |
| 飞控给出的拒绝原因 | `Arm: AHRS: waiting for home`×521（另有 `Arm: Gyros inconsistent`×80） | tlog `STATUSTEXT` |
| 任务机停在哪 | `CONNECT → SET_GUIDED → ARM → ABORT`，中止原因 `arm timeout: 60s` | 任务日志 |
| 有没有离地 | 没有：`GLOBAL_POSITION_INT.relative_alt` 600 个采样，min = max = 0.000 m | tlog |
| 横向漂移 | 不适用：tlog 里没有 `LOCAL_POSITION_NED`（飞控没有给出局部位置估计） | tlog |
| 飞控定位状态 | `PARM GPS1_TYPE = 0`；`GPS` 报文 0 条；`XKF4` 首帧 `GPS = 0`，`SV/SP/SH/SM/SVT` 全为 0 | `.bin` |

入库文件：`2026-12-04_sitl_gps_denied.{tlog,log,bin}`（第 1 次，含机载日志），以及
`..._run2` / `..._run3` 的 tlog 与任务日志（第 2、3 次，不含 `.bin`）。
`tests/test_analyze_gps_denied.py` 把上表数字与入库日志锁在一起。
三次运行进程都以非零码退出（实测为 2；这个数字来自运行时的 shell 退出码，不在入库日志里）。

**这说明什么**：在这套仿真配置下，禁用 GPS 之后任务**没有起飞的机会**——飞控在预检
阶段就拒绝解锁，任务机 60 s 超时后按设计中止，不会挂死。对比默认条件（§2）：同样冷启动，
飞控在 EKF 收敛到 GPS（`EKF3 IMU0 is using GPS`）之后才允许解锁。

**结论边界**：本实验只把 `GPS1_TYPE` 设为 0，EKF 源（`EK3_SRC1_POSXY` 读回仍为 3 = GPS）
与预检项都没动；换一种定位源或放宽预检是另一组条件，本仓库没有测过。仿真里既没有光流也没有
视觉里程计（`FLOW_TYPE = 0`、`VISO_TYPE = 0`），真机的气压计特性、振动与安装误差另计。
定位方案选型属于硬件决定，见 [架构 §9](architecture.md)。

## 8. 地面站失效保护：配置已生效，但当前运行里不会触发

`gate_sitl.parm` 里原来的 `FS_GCS_ENABL,1` 在 4.6 固件下不生效（参数名已改为
`FS_GCS_ENABLE`）。修正后在运行中的 SITL 里读回 `FS_GCS_ENABLE = 1`，参数文件
每一行都逐行核对生效。

但"配置生效"不等于"保护生效"。对照实验（各一次，仓库外取证脚本，不经过项目代码）：

| 条件 | 操作 | 结果 |
| :--- | :--- | :--- |
| `FS_GCS_ENABLE = 1` | 以 sysid 255 发一次心跳后不再发 | 飞控判定 GCS 失效保护生效：解锁 45 次全部 `FAILED`，`STATUSTEXT` 出现 `PreArm: GCS failsafe on` |
| `FS_GCS_ENABLE = 0` | 同样操作 | 正常解锁（27 次后 `ACCEPTED`）、起飞、降落，无失效保护提示 |

结论与边界：

- 参数修正**行为上确实生效**：上表两行的差异只来自这一个参数。
- 飞控只有在**见过**地面站心跳之后才会检查这条保护（源码里 `sysid_mygcs_seen()` 只在
  `HEARTBEAT` / `RC_CHANNELS_OVERRIDE` / `MANUAL_CONTROL` 的处理中被调用）。本项目的
  机载控制器从不发 `HEARTBEAT`——入库 tlog 里 43 条 `HEARTBEAT` 全部来自飞控（sysid 1），
  本端 0 条，`RC_CHANNELS_OVERRIDE` 与 `MANUAL_CONTROL` 也都是 0 条。
  因此 §2/§3 的运行里这层保护**已配置但不触发**，这也解释了打开它之后 5 次试验结果不变。
- sysid 255 是 ArduPilot `SYSID_MYGCS` 的默认值；本机 SITL 二进制的参数表里没有这个
  参数（真机 4.6.3 有），实测 255 被当作地面站。
- 真机上这条参数目前是 `FS_GCS_ENABLE = 0`（见 [`docs/hardware/README.md`](hardware/README.md)），
  **本次没有改**。是否开启由仓库所有者按场地决定。

### 8.1 让保护真正生效：配置化 GCS 心跳（队列 05，2026-12-04）

`SitlConfig.send_heartbeat_hz`（`mavlink.send_heartbeat_hz`）默认 **0**：不发心跳，
保持上面 §8 描述的历史行为。设为 >0（建议 1 Hz）后，`SitlController` 的守护线程
按频率以 sysid 255、`MAV_TYPE_GCS` 发 `HEARTBEAT`，`release()` 后线程回收、不再发。

仿真实测（同一份 `gate_sitl.parm`，`FS_GCS_ENABLE=1`）：

| 条件 | 结果 |
| :--- | :--- |
| 默认配置（0 Hz，不发心跳） | 5/5 冷启动到 `FINISH`（沿用 §3 的 trials.json） |
| `send_heartbeat_hz: 1.0`，心跳持续（配置 [`config/sitl_heartbeat.yaml`](../config/sitl_heartbeat.yaml)、数据 [`sitl/trials_heartbeat.json`](sitl/trials_heartbeat.json)） | **5/5** 到 `FINISH`，42.11–43.12 s，步数 439–464；持续心跳不误触发保护 |
| 发心跳 → 解锁起飞 → 停发心跳 | 停发前 rel_alt **1.20 m**、`GUIDED`、`armed=True`；停发后飞控 **自动切 RTL**（`armed=True`），`MODE -> RTL` |

第三行由 [`scripts/probe_gcs_heartbeat.py`](../scripts/probe_gcs_heartbeat.py) 实测：
它直接用本项目的 `SitlController` 发心跳，先验证飞控认可（切 GUIDED、解锁、起飞成功），
再 `release()` 停发，观察 25 s 内的 `HEARTBEAT` 模式与 `STATUSTEXT`。
另一次未解锁条件下的探针里，停发心跳后飞控给出 `GCS Failsafe` 与
`PreArm: GCS failsafe on`——未解锁时只报预检告警、不切 RTL，符合预期。

**边界**：以上全部是**仿真**行为。真机 `FS_GCS_ENABLE` 仍为 0，本次没有开启；
真机开启前必须确认返航点、场地与遥控器接管，否则上位机卡死超过 `FS_GCS_TIMEOUT`
（默认 5 s）就会触发 RTL。见 ADR-13 与
[`docs/work-queue/05-gcs-heartbeat-failsafe.md`](work-queue/05-gcs-heartbeat-failsafe.md)。

## 9. 视觉伺服闭环：按位姿渲染的相机与轴映射缺陷

前面 §2/§5 里的相机（MockCamera 向中心挪、VideoCamera 按视频时间走）都不看飞机的
实际运动——它们检验的是"图像→检测→PID→速度指令→飞控"这条**通路**通不通，
不是"视觉伺服作为闭环控制是否有效"。队列 03 新增 `world` 相机（`src/sim_camera.py`）：
环由飞机的 `LOCAL_POSITION_NED` + `ATTITUDE` 经针孔投影实时渲染，飞机不动画面不动。
它是**合成画面**（无真实光照、无镜头畸变），但正是它让闭环符号成为可测量的量。

环放在世界系 `(3.0, 1.0, −1.0)` m（前方 3 m、右侧 1 m、比相机低 0.5 m），
半径 0.5 m、管径 0.04 m。纵向偏置是刻意的：环若正在相机高度上，`ey≈0`，
下面这个缺陷就测不出来。前向 3 m 也是刻意的：0.04 m 管径在此处投影约 7 px，
刚好越过检测器形态学的侵蚀阈值——没有调检测阈值或 PID 增益来凑。

两次运行配置完全相同，唯一变量是 `src/visual_servo.py` 的像素误差→速度映射。
日志 [`before`](sitl/2026-12-04_sitl_world_camera_before.tlog) /
[`after`](sitl/2026-12-04_sitl_world_camera_after.tlog)，用
[`scripts/analyze_world_camera.py`](../scripts/analyze_world_camera.py) 从 tlog 解出：

| 指标 | 改前（旧映射） | 改后（新映射） |
| :--- | :--- | :--- |
| `ALIGN_RING` 离开方式 | 走满 20.05 s **超时** | 8.21 s **误差进容差** |
| 末状态 / 步数 | `FINISH` / 760 | `FINISH` / 602 |
| 穿越环平面 | 是（x 跨 3.0 m） | 是 |
| 穿越时横向偏差 | 1.866 m | **0.252 m** |
| 穿越时纵向偏差 | 0.545 m | 0.712 m |
| 距环心 | 1.944 m | **0.756 m** |
| 进入环内（半径 0.5 m） | 否 | **否** |

**旧映射的缺陷**：`ex`（水平像素误差）接到 `vx`/`vyaw`，`ey`（垂直误差）接到 `vy`
（横向平移），`vz` 只吃 `alt_error`（对准阶段传 0）。横向平移不改变环在画面里的高低，
所以 `ey` 没有消除通道：对准只能 20 s 超时离开，飞机从环的**左侧 1.866 m** 掠过。
两次运行状态机都到了 `FINISH`——`FINISH` 完全掩盖了这个缺陷。

**修复**：`ex → vy`（机体右移）、`ey → vz`（机体下移），`vx` 用常量前馈，`vyaw` 不再由
`ex` 驱动；并把 world 配置的对准前馈设为 0（先悬停对准、再在 `PASS_RING` 前飞穿环）。
横向偏差从 1.866 m 降到 0.252 m，证实符号修正起作用。

**当时没有解决的部分**：纵向偏差从 0.545 m 增到 0.712 m，飞机距环心 0.756 m，
仍大于 0.5 m 环半径——**没有真正穿过环**。这一项没有靠调 PID 增益或检测阈值去凑，
而是作为开放问题留在 `docs/work-queue/06`，随后分成两步闭合。

### 9.1 闭合：垂直通道的量纲，与穿环段的视觉窗口

两步改动的根因都不是"参数不对"，而是两处结构缺陷：

1. **垂直通道一 PID 两量纲**。`pid_z` 同时接收搜索阶段的 `alt_error`（米）与对准阶段的
   `ey`（像素）。`kp=0.5` 对米合理，对像素则是 10 px 死区外任何误差都饱和到
   `max_vel_z=1.0`（横向同量纲的 `pid_x` 只有 0.008，差 62 倍）。结果是高度在
   0.39–1.73 m 之间自激振荡，幅度 1.34 m——初始偏差 0.5 m 的 2.7 倍。对准判据被
   振荡扫过就离开，于是把 1.73 m 的高度带进了穿环段（ADR-14）。
2. **穿环段提前放弃视觉**。`PASS_RING` 一律按 `ring_visible=False` 盲飞，可环在 3 m 外、
   半径 0.5 m，前飞全程都在视场内；对准判据留下的 30 px 残差（3 m 处约 0.16 m）
   会被航向偏差放大成几十厘米（ADR-15）。

| 配置 | 横向偏差 | 纵向偏差 | 距环心 | 单边净空（扣机体 0.15 m） |
| :--- | :--- | :--- | :--- | :--- |
| 旧轴映射 | 1.866 m | 0.545 m | 1.944 m | — |
| 新轴映射（§9 上表） | 0.252 m | 0.712 m | 0.756 m | 无 |
| + 垂直通道拆量纲（未入库，3 次） | 0.111 / 0.319 / 0.288 | 0.009 / 0.043 / 0.022 | 0.111 / 0.322 / 0.289 | 0.239 / 0.028 / 0.061 |
| + 穿环段保留视觉（入库，3 次） | 0.053 / 0.043 / 0.001 | 0.009 / 0.007 / 0.013 | **0.054 / 0.044 / 0.013** | **0.296 / 0.306 / 0.337** |

最后一行是队列 06 的验收数据：三次冷启动（`--wipe`，每次新 SITL）全部 `FINISH`，
步数 458/458/459，状态路径都是完整 11 态。证据
[`pass1`](sitl/2026-12-04_sitl_world_camera_pass1.tlog) /
[`pass2`](sitl/2026-12-04_sitl_world_camera_pass2.tlog) /
[`pass3`](sitl/2026-12-04_sitl_world_camera_pass3.tlog)，汇总
[`trials_world_camera.json`](sitl/trials_world_camera.json)：

```bash
python scripts/analyze_world_camera.py docs/sitl/2026-12-04_sitl_world_camera_pass1.tlog \
    --mission-log docs/sitl/2026-12-04_sitl_world_camera_pass1.log \
    --ring-xyz 3.0,1.0,-1.0 --ring-radius 0.5 --vehicle-radius 0.15
```

**判据不再是"环心到机体中心小于环半径"**。四轴有桨盘，中心对准了桨也可能撞管：
`clearance = ring_radius − radial_offset − vehicle_radius`，只有 ≥0 才算整机通过。
三次的净空 0.296/0.306/0.337 m，最差一次仍留 0.30 m 单边余量。

**这不是"真实视觉穿环"**：画面是针孔合成的，没有光照、纹理、镜头畸变，检测器吃到的是
理想化的环轮廓。它证明的是"控制律在闭环里能把残差压到厘米级"，不是"真实相机在真实场地上
能穿环"。真机没有 GPS、没有横向定位基准（`docs/architecture.md` §9），这一层验证要等硬件
条件具备。相机安装偏移已做成配置项（`vision.camera.world.camera_offset_body_xyz`，机体系、
米，默认 0），入库的三次运行是光心与机体重合的假设；真机上的实际安装位置尚未测量。

三层相机来源各自验证了什么：

| 相机 | 画面来源 | 验证了什么 | 没验证什么 |
| :--- | :--- | :--- | :--- |
| `MockCamera` | 脚本每帧向中心挪 8 px | 检测→PID→指令→飞控的**通路**，无硬件单测 | 闭环符号；收敛是脚本写死的 |
| `VideoCamera` | 预录合成测试视频 | 真实像素进闭环的通路（§5） | 飞机运动对画面的影响；真实光照 |
| `PoseCamera`（world） | 飞机位姿经针孔投影 | **闭环符号与收敛、穿环精度**：误差随指令变化、冻结位姿不收敛、三次冷启动整机净空 ≥0.29 m | 真实相机/光照/畸变；真机定位基准 |

数字由入库日志绑定：`tests/test_sim_camera.py`（投影解析、方向符号、冻结不收敛）、
`tests/test_analyze_world_camera.py`（穿越偏差插值、净空判定）、`tests/test_world_camera_logs.py`
（本节所有数字钉在三份 before/after tlog 与三份 pass tlog 上）、`tests/test_control.py`
（垂直/横向同量纲、米通道不被牵连）。MockCamera 5 次冷启动复测仍 5/5（43.07–43.15 s），
轴映射修复没有副作用。
