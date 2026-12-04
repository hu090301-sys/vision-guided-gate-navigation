# 04 收尾一致性核对

**状态：未开始**（在 [`01`](01-rerun-sitl-after-hardening.md)、[`02`](02-gps-denied-behaviour.md)、
[`03`](03-camera-that-sees-the-simulation.md) 全部完成之后做）

## 背景

前三项任务都会改日志、改数字、改文档。这类改动最容易留下的毛病是：同一个量在两处写着不同的数，
或者文档描述的是改之前的行为。这个仓库已经出过几次——测试个数曾在同一份仓库里有 96 / 100 / 103 三种写法，
时长因为两个口径共用一个名字而在两份文档里对不上。

## 完成标准

下面的清单逐条核对，全部成立才算完成。发现不一致就改掉，并把发现的问题写进结果记录。

## 核对清单

### 1. 每个数字都能重新生成

```bash
python scripts/analyze_telemetry.py docs/sitl/<当前入库的端到端 tlog> \
    --mission-log docs/sitl/<对应的 .log> --mission-log-utc-offset <运行机器的时区> \
    --out /tmp/regen
diff -r /tmp/regen docs/sitl/figures          # 应当没有差异（PNG 若因 matplotlib 版本不同而不同，只比 metrics.json 和 report.md）
```

stderr 上不能出现 `warning: 任务日志与遥测对不上`。
然后看 `docs/results.md`、`docs/sitl/README.md`、`docs/sitl/figures/report.md` 三处，
报文数、设定点数、解锁尝试数、高度剖面（min / max / final）、两个时长、状态路径必须完全一致。

### 2. 测试个数只有一种写法

```bash
python -m pytest tests/ -q --collect-only 2>/dev/null | tail -1     # 实际个数
grep -rnE "\b[0-9]+ (unit )?tests|[0-9]+ 个(单元)?(测试|用例)|[0-9]+ passed" \
    README.md README.zh-CN.md docs/contributing.md docs/results.md
```

四处引用必须等于实际个数。

覆盖率同理。`README.md` 与 `README.zh-CN.md` 的表格写 78%，`docs/results.md` §4 写
`TOTAL ... 78%`（line-rate 0.7846）。换代码后按 §4 的 CI 同款命令重测，三处同步更新。

### 3. 没有遗留的过渡性声明

```bash
grep -rnE "早于|predate|hardening pass|重跑后|re-flown|not been re-flown" README.md README.zh-CN.md docs/
```

这些声明的删除条件是"新日志已入库且核实清单成立"。核对 `01` 的结果记录，确认条件当时确实成立，
再确认文档里已经没有残留；也确认没有哪一处反过来**声称**了未经验证的东西，比如"SITL 已验证上锁"，
而对应日志里并没有被接受的上锁确认。

### 4. 文档描述与代码一致

逐项对照，以代码为准：

- `docs/architecture.md` §5 的状态表里，每个超时值、迁移条件与 `mission/sitl_mission.py`、`config.yaml` 一致。
- `docs/architecture.md` §9 的定位基准表与 `02` 的实测结果一致。
- README（中英）"验证状态"里对各种 SITL 运行的描述与 `docs/sitl/README.md` 的运行表一致，
  每一次入库的运行都在表里、都写明了相机来源和定位条件。
- 三层相机来源（脚本合成、预录视频、按位姿渲染）在 README、`docs/architecture.md`、
  `docs/design-decisions.md` 里的叫法统一。

### 5. 文档里的命令能跑

`docs/results.md` 和 `docs/sitl/README.md` 里出现的每一条 `python scripts/...` 命令，
按文档原样复制执行一遍。需要的素材先跑生成脚本；不需要 SITL 的命令必须成功。

### 6. 测试与 CI

```bash
python -m ruff check .
python -m pytest tests/ -q
TZ=UTC python -m pytest tests/ -q
```

然后看最近一次推送的 CI，三个 Python 版本都是绿的。

### 7. 仓库里没有孤儿文件

`find` 列出的每个文件，要么被代码引用，要么被文档引用。重点是 `simulation/`、`scripts/`、`config/` 下的文件。

## 禁止事项

- 发现不一致时，改的是**文档或数据里错的那一边**，不是把两个数改成一样就完事。
  先确定哪个是对的（以入库日志和代码为准），再改另一边。
- 不要在这一步新增功能。

## 结果记录（完成后填写）

- 完成日期 / 提交哈希：
- 第 1 步重新生成的差异：
- 第 2 步实际测试个数与四处引用：
- 第 3 步查出的残留：
- 第 4 步查出的不一致：
- 第 5 步跑不通的命令：
- 第 7 步查出的孤儿文件：

## 结果记录（已完成）

- 完成日期 / 提交哈希：2026-12-04
- 第 1 步重新生成的差异：0。`analyze_telemetry.py` 对入库端到端 tlog 重跑，`metrics.json` 与 `report.md` 逐字一致，stderr 无"任务日志与遥测对不上"告警
- 第 2 步实际测试个数与四处引用：`collect-only` = **195**，README 中英、contributing、results §4 四处均为 195（跳过场景下 192 passed + 3 skipped）
- 第 3 步查出的残留：README 与正式 docs 里 0 处；"日志早于加固"等仅存在于 work-queue 任务书的历史记录与检查清单里，属于合法历史
- 第 4 步查出的不一致并已修：架构 §2 相机列表与 §7 硬件抽象表缺 `VideoCamera`/`PoseCamera`；README 文件树缺 `sim_camera.py`；两处已补
- 第 5 步跑不通的命令：0。三条 `scripts/analyze_*.py` 命令按文档原样执行成功
- 第 6 步：`ruff` All checks passed；`pytest` 195 passed；`TZ=UTC pytest` 195 passed；覆盖率 `TOTAL 1272/274 → 78%`（line-rate 0.7846），三处文档已同步；CI 推送后确认
- 第 7 步查出的孤儿文件：`config/sitl_heartbeat.yaml`（0 引用）→ 已在 results §8.1 引用并入库；`docs/sitl/2026-12-04_sitl_real_perception.bin` 当时未跟踪，后来并入仓库（它是 §5 那次运行的机载日志，`.gitignore` 本就显式允许 `docs/sitl/*.bin`）
- 覆盖率口径变化：77% → 78%，原因是本轮新增心跳/相机/分析代码有测试覆盖；不是放宽阈值

**后续变化**：队列 `06` 修完垂直量纲与穿环段视觉后，测试数 195 → **200**，覆盖率
78% → **79%**（`TOTAL 1281/274`，line-rate 0.7861）。之后给 `PoseCamera` 加了相机安装偏移
配置项与其 3 个用例，现在是 **203** 个用例、`TOTAL 1288/275`、line-rate 0.7865。

本文件上面记录的是 04 收口当时的一致状态，不是当前状态；当前数字以 `README`、
`docs/results.md` §4 为准。
