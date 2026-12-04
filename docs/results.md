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
² 素材模拟"由远及近"，尾段环半径超出检测范围/出框，属预期；穿环阶段本就不依赖视觉。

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

数据来源 [`sitl/`](sitl/README.md) 的 2026-12-03 运行，用
[`scripts/analyze_telemetry.py`](../scripts/analyze_telemetry.py) 从 tlog 解出：

```bash
python scripts/analyze_telemetry.py docs/sitl/2026-12-03_sitl_end_to_end.tlog \
    --mission-log docs/sitl/2026-12-03_sitl_end_to_end.log --mission-log-utc-offset 8 \
    --out docs/sitl/figures
```

| 指标 | 数值 |
| :--- | :--- |
| 状态路径 | `CONNECT → SET_GUIDED → ARM → TAKEOFF → SEARCH_RING → ALIGN_RING → PASS_RING → LAND → FINISH` |
| 遥测跨度（首帧 → 末帧） | 31.67 s（图上时间轴从任务首个事件起算，为 31.91 s） |
| 链路报文 | 8872 条 |
| 速度设定点 | 156 条 |
| 解锁尝试 | 152 次（陀螺稳定期被拒后重试通过） |
| 相对高度 | −0.006 → **1.557** → 0.098 m |
| vx 设定 | 0 → **1.0 m/s**（穿环前馈） |
| vy 设定 | 0.536 → **0**（对准收敛） |

![altitude](sitl/figures/altitude.png)

![velocity](sitl/figures/velocity.png)

速度图可直接读出三个阶段：**对准段** vx/vy 同时衰减（PID 收敛到环心）、
**穿环段** vx 饱和在前馈 1.0 m/s、**降落段** vz 恒定 0.2 m/s 下降。

## 3. 端到端可靠性（重复试验）

冷启动 SITL（新进程 + 清 eeprom）重复跑完整任务，包含"陀螺稳定期解锁被拒"这段真实行为：

```bash
python scripts/run_sitl_trials.py --trials 5 \
    --sitl-bin ~/ardupilot/build/sitl/bin/arducopter \
    --defaults <ardupilot>/Tools/autotest/default_params/copter.parm,simulation/gazebo_world/gate_sitl.parm
```

**结果：5/5 = 100%**（2026-12-03，数据 [`sitl/trials.json`](sitl/trials.json)）

| Trial | 末状态 | 步数 | 耗时 |
| :---: | :--- | ---: | ---: |
| 1 | `FINISH` | 489 | 42.11 s |
| 2 | `FINISH` | 490 | 42.21 s |
| 3 | `FINISH` | 489 | 42.62 s |
| 4 | `FINISH` | 489 | 42.64 s |
| 5 | `FINISH` | 488 | 42.08 s |

每次都是冷启动 SITL + 清 eeprom，所以**包含**"陀螺稳定期解锁被拒 → 重试通过"这段
真实行为（单次遥测里可见 152 次 `ARM_DISARM` 尝试），不是热启动刷出来的高成功率。
耗时为 `main.py --sitl` 子进程全程墙钟，含连接与解锁等待，故长于 §2 的 31.7 s
（§2 只算遥测首帧到末帧）。

**这个数字说明什么**：任务机 + MAVLink 控制链路在冷启动条件下是可重复的。
**不说明**可靠性在真机、真实感知、无 GPS 条件下的表现——那些条件下一次都没跑过。

## 4. 单元测试

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest tests/ -q
```

**156 个用例**：无摄像头环境下 156 passed；本机存在真实 `/dev/video*` 时
3 个「无硬件」用例按前提跳过（153 passed + 3 skipped）。CI 覆盖 3 个 Python 版本 + ruff + 覆盖率。

覆盖率按 CI 同款命令测（Python 3.10，x86-64 开发机）：

```bash
python -m pytest tests/ --cov=. --cov-report=term --cov-report=xml
```

`TOTAL 1187 行 / 262 未覆盖 → 78%`（`coverage.xml` 的 `line-rate` = 0.7793）。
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

视频尾段未命中是预期行为：素材模拟"由远及近"，环半径长到 300 px 后出框；
而**穿环阶段本来就不依赖视觉**（`_do_pass` 用前馈速度），架构上是自洽的。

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

| 阶段 | 橙色素材（检不出） | 红色素材（检得出） |
| :--- | ---: | ---: |
| `SEARCH_RING` | 30.03 s（跑满超时） | **0.09 s** |
| `ALIGN_RING` | 20.06 s（跑满超时） | **0.35 s** |
| 全程 | 95 s | **27.4 s** |
| 末状态 | `FINISH` | `FINISH` |

遥测：[`sitl/2026-12-03_sitl_real_perception.tlog`](sitl/2026-12-03_sitl_real_perception.tlog)
（27.45 s / 150 条速度设定点 / 高度 −0.006 → 1.551 → 0.081 m）。

对比里还有个附带结论：橙色那次虽然一帧没检出，状态机仍靠超时兜底走完全程到 `FINISH`——
**感知失效时的降级路径是有效的**，不会卡死。

## 6. 这些数字不说明什么

- **不是**实物自主穿环结果。所有 SITL 运行都跑在仿真飞控上。
- §2/§3 的运行**早于**后续的加固改动（阶段超时、触地上锁、断链中止）。这些路径目前由单元测试覆盖，
  对 SITL 重跑之前，本页数字不代表当前代码的飞行收尾行为。
- §2/§3 用的是 MockCamera（合成红环），验证的是任务机与控制链路；
  §5 的"真实感知进闭环"用的是**合成测试视频**，比 MockCamera 强一档，
  但仍不是真实相机在真实场地的图像。
- **不是**树莓派 5 上的感知性能（见 §1 测量环境）。
- **不是**无 GPS 定点性能。速度控制依赖横向位置/速度估计，当前真机配置下尚未闭合，
  详见 [架构 §9 定位基准](architecture.md)。
- 常规实物飞行 ≠ 自主穿环；本项目不声称任何实物自主穿环结果。
