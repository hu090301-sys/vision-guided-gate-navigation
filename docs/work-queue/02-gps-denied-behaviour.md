# 02 修正失效的仿真参数，测出无 GPS 条件下的真实行为

**状态：已完成**（2026-12-04）

## 背景：一个已经查实的事实

`simulation/gazebo_world/gate_sitl.parm` 是 SITL 的参数覆盖文件，里面有两行**在当前固件下没有生效**。

证据来自任务创建时入库的飞控日志（`2026-12-03_sitl_end_to_end.bin`，ArduPilot DataFlash 格式）。
`01` 已于 2026-12-04 完成，该文件已被 `2026-12-04_sitl_end_to_end.bin` 替换；
下表的数值是**当时那份旧日志**的实测结论（参数生效性与固件版本相关，不随重跑改变），
旧文件仍可用 `git show def0e37:docs/sitl/2026-12-03_sitl_end_to_end.bin > old.bin` 取回。
用 pymavlink 解析它的参数表（1397 条 `PARM` 记录）：

| 参数 | 日志里的值 | 参数文件里写的 | 结论 |
| :--- | ---: | :--- | :--- |
| `AHRS_GPS_GAIN` | 0 | `AHRS_GPS_GAIN,0` | 生效（默认值是 1） |
| `WPNAV_SPEED` | 200 | `WPNAV_SPEED,200` | 生效（默认值是 500） |
| `WPNAV_SPEED_UP` / `_DN` / `WPNAV_ACCEL` | 100 / 80 / 100 | 同 | 生效 |
| `BATT_FS_LOW_ACT` | 2 | `BATT_FS_LOW_ACT,2` | 生效 |
| `GPS1_TYPE` | **1**（自动检测） | `GPS_TYPE,0`（注释写"无 GPS"） | **没有生效** |
| `FS_GCS_ENABLE` | **0** | `FS_GCS_ENABL,1`（注释写"地面站失联保护"） | **没有生效** |

同一个文件里别的行都生效了，说明文件确实被加载。只有这两行被静默丢弃，因为 Copter 4.6 的参数名是
`GPS1_TYPE` 和 `FS_GCS_ENABLE`，日志的参数表里也只有这两个名字。

GPS 当时确实在工作的直接证据：`GPS` 报文 230 个采样全部是 `Status = 6`（3D 定位）、10 颗星；
`EK3_SRC1_POSXY = 3`、`EK3_SRC1_VELXY = 3`（3 = GPS）；`FLOW_TYPE = 0`、`VISO_TYPE = 0`（没有光流、没有视觉里程计）。

**也就是说，仓库里所有 SITL 运行都是"有 GPS 的飞机"飞出来的。** 而 `docs/architecture.md` §9 写的是
"`gate_sitl.parm` 里 `GPS_TYPE,0`"对应"GPS 禁用"，读者会以为仿真复现了真机的无 GPS 条件。实际没有。
真机没有 GPS 也没有光流，而无 GPS 条件下这套任务机会怎样，**一次都没有测过**。

## 本任务的目的

1. 在真机上（指 SITL 进程里）读参数，复核上面两条确实没生效，然后修正。
2. 在真正的无 GPS 条件下跑一次完整任务，**测出并如实记录**会发生什么。

本任务**不**为真机选定位方案——那是硬件决定，见 `docs/architecture.md` §9 和队列首页"不在本队列里的事项"。

## 完成标准

1. 修正后的参数文件里每一行都在 SITL 里读回并确认生效，读数记在结果记录里。
2. 参数文件的注释与实际行为一致，不再出现"无 GPS"这种与事实相反的说明。
3. 修正参数后重跑 5 次冷启动试验，结果与 `01` 的结论一致（或把差异如实写明）。
4. 一份无 GPS 条件下的完整运行记录入库，并在 `docs/results.md` 新增一节写清观察到的事实。
5. `docs/architecture.md` §9 与 `docs/sitl/README.md` 的范围界定按实测结果改写。
6. 测试全部通过（含 `TZ=UTC`）；CI 通过。

## 步骤

### 1. 复核：在运行中的 SITL 里读参数

先按 `01` 第 4 步的终端 A 起 SITL，然后：

```python
from pymavlink import mavutil
conn = mavutil.mavlink_connection("udp:0.0.0.0:14550")
conn.wait_heartbeat(timeout=30)
for name in ("GPS1_TYPE", "FS_GCS_ENABLE", "AHRS_GPS_GAIN", "WPNAV_SPEED", "EK3_SRC1_POSXY"):
    conn.mav.param_request_read_send(conn.target_system, conn.target_component, name.encode(), -1)
    msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=5)
    print(name, msg.param_value if msg else "NO REPLY")
```

期望读到 `GPS1_TYPE = 1`、`FS_GCS_ENABLE = 0`。如果读到的不是这两个值，先停下把实际读数记下来，
后面的步骤要按实际读数重新判断。

### 2. 修正参数文件

对 `simulation/gazebo_world/gate_sitl.parm`：

- **`FS_GCS_ENABL,1` 改成 `FS_GCS_ENABLE,1`。** 这行的本意是打开地面站失联保护，现在让它真的打开。
  改完后做第 3 步之前，先跑一次单次运行，看它对任务运行有没有可见的影响
  （SITL 控制台有没有 failsafe 提示、任务是否照常走完）。
- **`GPS_TYPE,0` 那一行不要简单改名为 `GPS1_TYPE,0`。** 默认的 SITL 条件应该保持"有仿真 GPS"，
  因为 GUIDED 模式的速度控制需要飞控有横向位置估计，`01` 的全部结果也是在这个条件下得到的。
  把这一行改成注释，说明实际情况：SITL 运行使用仿真 GPS，真机没有 GPS，二者的差距见 `docs/architecture.md` §9。
- 把文件头"通过 sim_vehicle.py --add-param-file 加载"下面那句"为视觉导航准备"的说明补全，
  让读的人知道这个文件建立的是什么条件。

### 3. 新建无 GPS 条件的参数文件

新建 `simulation/gazebo_world/gate_sitl_nogps.parm`，只放本实验需要的覆盖项，至少包括：

```
GPS1_TYPE,0
```

加载时放在最后，让它覆盖前面的文件：
`--defaults=copter.parm,gate_sitl.parm,gate_sitl_nogps.parm`。
SITL 启动后用第 1 步的方法读回，确认 `GPS1_TYPE = 0`，并读 `EK3_SRC1_POSXY`。

### 4. 在无 GPS 条件下跑一次完整任务

```bash
# 终端 A
build/sitl/bin/arducopter --model quad -I0 --wipe \
  --defaults=Tools/autotest/default_params/copter.parm,<本仓库>/simulation/gazebo_world/gate_sitl.parm,<本仓库>/simulation/gazebo_world/gate_sitl_nogps.parm \
  --serial0=tcp:0 --serial1=udpclient:127.0.0.1:14550

# 终端 B，约 15 秒后
python main.py --sitl 2>&1 | tee docs/sitl/<日期>_sitl_gps_denied.log; echo "exit=${PIPESTATUS[0]}"
mv docs/sitl/sitl.tlog docs/sitl/<日期>_sitl_gps_denied.tlog
cp ~/ardupilot/logs/<最新生成的>.BIN docs/sitl/<日期>_sitl_gps_denied.bin
```

记录以下各项。**结果是"起飞后漂移"还是"根本解锁不了"都照实记，不要预设**：

| 观察项 | 从哪里看 |
| :--- | :--- |
| 切 GUIDED 模式是否成功 | 任务日志里 `[SET_GUIDED] -> ` 那一行；`COMMAND_ACK`（command 176）的 `result` |
| 解锁是否被接受；若被拒，拒绝原因 | `COMMAND_ACK`（command 400）的 `result`；tlog 里的 `STATUSTEXT` 报文，飞控会把预检失败的原因写在这里 |
| 任务机停在哪一步、以什么原因中止 | 任务日志里形如 `<原因> -> ABORT` 的那一行，以及 `SITL 任务中止:` 那一行；退出码 |
| 飞机有没有离地 | `GLOBAL_POSITION_INT.relative_alt` 的最大值 |
| 若起飞了，横向漂了多远 | `LOCAL_POSITION_NED` 的 x / y 范围 |
| 飞控自己的定位状态 | `.bin` 里的 `XKF4`（EKF 状态标志）和 `GPS` 报文 |

解析 DataFlash 的 `.bin` 用 `mavutil.mavlink_connection(path, robust_parsing=True)`，注意它的报文名和
MAVLink 不同：参数是 `PARM`（字段 `Name` / `Value`），GPS 是 `GPS`（字段 `Status` / `NSats`）。

跑 3 次。如果 3 次结果不一样，把 3 次都记下来。

### 5. 写文档

- `docs/results.md` 新增"§7 无 GPS 条件下的行为（仿真）"：条件（用了哪些参数）、步骤 4 表格的实测结果、
  复现命令、以及一段"这说明什么 / 不说明什么"。只写观察到的，推断要标明是推断。
- `docs/architecture.md` §9：把"GPS 禁用 … `gate_sitl.parm` 里 `GPS_TYPE,0`"这一行改成实际情况——
  参数文件里的那一行在 4.6 固件下没有生效，SITL 运行有仿真 GPS；再补上步骤 4 测到的无 GPS 行为。
  "可选出路"那部分保持为待决定事项，不要写成已有结论。
- `docs/sitl/README.md`：运行表里加上无 GPS 那次；"范围界定"里把 SITL 与真机在定位基准上的差别写准确。
- `scripts/run_sitl_trials.py` 和 `docs/results.md` §3 的 `--defaults` 示例保持与新的参数文件一致。

## 禁止事项

- 不要把默认条件改成无 GPS 之后，把 `01` 的数字沿用。条件变了，数字就得重跑。
- 不要因为无 GPS 下跑不通就调任务机代码去"适配"它。本任务是测量，不是修复；
  怎么解决由仓库所有者按 `docs/architecture.md` §9 决定。
- 不要在文档里把"仿真里测到的行为"写成"真机会怎样"。仿真没有光流、没有视觉里程计，
  真机也还没有，但真机的气压计、振动、安装误差都与仿真不同。

## 结果记录（完成后填写）

- 完成日期 / 提交哈希：2026-12-04；提交哈希见 `git log -- docs/work-queue/02-gps-denied-behaviour.md`
- 修正前读数：`GPS1_TYPE` = **1**，`FS_GCS_ENABLE` = **0**（与本任务书背景一致）
- 修正后读数：`FS_GCS_ENABLE` = **1**；参数文件 7 行逐行读回全部生效（`MISMATCHES = 0`）。
  打开地面站失联保护后对任务运行的影响：**没有可见影响**——单次运行与 5 次试验都照常走完。
  原因已查明并写入 `docs/results.md` §8：飞控只在见过地面站心跳之后才检查这条保护，
  而本项目的机载控制器从不发 `HEARTBEAT`（入库 tlog 里本端 0 条）。
  对照实验（`FS_GCS_ENABLE` = 1 vs 0，各一次）证明参数本身确实生效。
- 修正参数后的 5 次试验：成功 **5/5**（41.13 / 41.15 / 41.14 / 41.20 / 41.14 s，步数 426–436），
  与 `01` 的结论一致；`docs/sitl/trials.json` 已替换为这一批。
  因为默认条件变了（`FS_GCS_ENABLE` 0 → 1），`01` 入库的单次运行与真实感知两份日志也按新条件重跑替换，
  数字同步更新（见 `docs/results.md` §2/§5）。
- 无 GPS 条件下读数：`GPS1_TYPE` = **0**，`EK3_SRC1_POSXY` = **3**（EKF 源未改，仍指向 GPS）
- 无 GPS 条件下的行为（3 次，结果一致）：
  - 切模式：成功（`COMMAND_ACK(176)` = `ACCEPTED`×1，模式序列只有 `GUIDED`）
  - 解锁：**全部被拒**（`COMMAND_ACK(400)` = `FAILED`×521 / 521 / 520），飞控自述 `Arm: AHRS: waiting for home`
  - 末状态：`ABORT`，状态路径 `CONNECT → SET_GUIDED → ARM → ABORT`
  - 中止原因：`arm timeout: 60s`（任务机 60 s 超时兜底，进程以非零码退出）
  - 最大高度：**0.000 m**（600 个采样，min = max = 0）
  - 横向漂移：**不适用**——tlog 里没有 `LOCAL_POSITION_NED`，飞控没有给出局部位置估计
  - 飞控定位状态（`.bin`）：`PARM GPS1_TYPE = 0`、`GPS` 报文 0 条、`XKF4` 首帧 `GPS = 0`
- 与本文件预期不符的地方：
  1. 任务书预判"起飞后漂移"或"根本解锁不了"两种可能，实测是后者（3/3 一致）。
  2. 本机 SITL 二进制的参数表里**没有** `SYSID_THISMAV` / `SYSID_MYGCS` / `ARMING_CHECK`
     （飞控自述 1363 个参数，全量读回与 `.bin` 的 `PARM` 记录一致），真机 4.6.3 有。
     因此这三项无法在这套仿真上调参验证；已写入 `docs/sitl/README.md` 范围界定。
  3. 参数修正后默认条件发生变化，所以 `01` 的两份入库日志按新条件重跑并替换——
     这超出了本任务书字面要求，但不做就会留下"日志与当前参数文件不一致"的痕迹。
  4. 新增 `scripts/analyze_gps_denied.py` 与 `tests/test_analyze_gps_denied.py`（6 个用例），
     让 §7 的每个数字都能由"入库日志 + 仓库脚本"重新生成；测试总数 158 → 164。
