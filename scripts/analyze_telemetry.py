#!/usr/bin/env python3
"""
analyze_telemetry.py —— 把 tlog 遥测变成可量化的指标与图

用途：把一次 `main.py --sitl` 运行的原始链路日志，收敛成可以直接写进
文档的数字与曲线，避免"只有叙述、没有测量"。

    python scripts/analyze_telemetry.py docs/sitl/xxx.tlog \
        --mission-log docs/sitl/xxx.log --mission-log-utc-offset 8 --out docs/sitl/figures

    --mission-log-utc-offset 是任务日志写入机器的时区（小时）。日志里的时间是
    不带时区的本地时间，分析与运行不在同一时区时必须给出；对不上时脚本会
    告警并忽略任务日志，而不是画出一张状态标记错位的图。

输出：
    <out>/metrics.json      全部指标（机器可读）
    <out>/altitude.png      相对高度剖面（含状态迁移竖线）
    <out>/velocity.png      速度设定点 vx/vy/vz + yaw_rate
    <out>/report.md         一段可直接粘贴的结果摘要

指标口径：
    - 报文统计按 tlog 原始记录计数（含本端下行指令）
    - 高度取 GLOBAL_POSITION_INT.relative_alt
    - 速度设定点取 SET_POSITION_TARGET_LOCAL_NED（MAV_FRAME_BODY_NED）
    - 状态迁移取 mission 文本日志里 "[X] -> X" 那行的时间戳（本地时间，时区由 --mission-log-utc-offset 指明）
"""

from __future__ import annotations

import argparse
import json
import re
import struct
import sys
from collections import Counter
from datetime import datetime, timedelta, timezone, tzinfo
from pathlib import Path

# 任务文本日志里的时间戳不带时区。它和 tlog 记录的是同一次运行，所以首个状态
# 事件与遥测首帧本该只差零点几秒；相差超过这个数，一定是时区解释错了或者
# 两个文件不是同一次运行，不能当成立对齐后的结果画出来。
_MAX_LOG_SKEW_S = 600.0

# COMMAND_LONG.command → 可读名（本项目实际用到的）
CMD_NAMES = {
    176: "DO_SET_MODE",
    400: "COMPONENT_ARM_DISARM",
    22: "NAV_TAKEOFF",
    21: "NAV_LAND",
}

_STATE_RE = re.compile(
    r"^(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}),(\d{3}) \[INFO\] drone: \[(\w+)\] -> (\w+)"
)


def read_tlog(path: Path):
    """按 tlog 格式逐条读出 (timestamp_usec, raw_bytes)。"""
    data = path.read_bytes()
    off = 0
    n = len(data)
    while off + 8 <= n:
        ts = struct.unpack(">Q", data[off:off + 8])[0]
        off += 8
        if off >= n:
            break
        magic = data[off]
        if magic == 0xFE:          # MAVLink1: magic len seq sys comp msgid + payload + crc
            ln = data[off + 1]
            frame = data[off:off + 6 + ln + 2]
            off += 6 + ln + 2
        elif magic == 0xFD:        # MAVLink2: magic len ... msgid3 + payload + crc [+sig]
            ln = data[off + 1]
            # MAVLink2 对 0 字节载荷用 255 表示（字节截断规则）
            if ln == 255:
                ln = 0
            incompat = data[off + 2]
            # 签名位（0x01）置位时额外 13 字节
            sig = 13 if (incompat & 0x01) else 0
            frame = data[off:off + 10 + ln + 2 + sig]
            off += 10 + ln + 2 + sig
        else:
            off += 1
            continue
        if frame:
            yield ts, frame
    return


def parse_messages(path: Path):
    """把 tlog 解析成 MAVLink 消息列表（带绝对时间戳）。

    时间戳直接取 pymavlink 为每条报文记录的 `_timestamp`，也就是 tlog 帧头里的时间。
    不再"自己按字节解析一遍、再按下标与解析结果配对"：两边只要对一条坏帧的
    处理不同，后面所有时间戳就整体错位，而这种错位从图上是看不出来的。

    注意单位：pymavlink 的 `_timestamp` 是**秒**（浮点），本模块全文按**微秒**
    处理（与 tlog 帧头的 usec 一致），所以在这里统一换算成微秒再返回。
    单位搞错不会报错，只会让"时长"变成 0.0、状态事件漂到一小时开外。

    用 mavlogfile 直接打开文件，而不是 mavlink_connection()：后者按字符串猜类型，
    文件名不带 .tlog/.bin/.log 后缀时会被当成串口或网络地址去连。
    """
    from pymavlink import mavutil

    conn = mavutil.mavlogfile(str(path), robust_parsing=True)
    out = []
    try:
        while True:
            msg = conn.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_type() == "BAD_DATA":
                continue
            ts_s = getattr(msg, "_timestamp", 0) or 0
            out.append((int(round(ts_s * 1.0e6)), msg))
    finally:
        conn.close()
    return out


def parse_mission_log(path: Path, tz: tzinfo | None = None):
    """从任务文本日志抽出状态迁移时刻（→ 状态名）。

    日志里的时间是**写入机器的本地时间，且不带时区**。tz 指明它是哪个时区的
    时间，例如 timezone(timedelta(hours=8))。不给则按本机时区解释——只有
    "分析与运行在同一台机器、同一时区"时才成立；换一台机器出图就会整体错位。
    """
    events = []
    for line in path.read_text(encoding="utf-8").splitlines():
        m = _STATE_RE.match(line.strip())
        if not m:
            continue
        t = datetime.strptime(f"{m.group(1)}.{m.group(2)}", "%Y-%m-%d %H:%M:%S.%f")
        events.append((t.replace(tzinfo=tz), m.group(4)))
    return events


def analyse(tlog: Path, mission_log: Path | None = None,
            mission_log_tz: tzinfo | None = None) -> dict:
    """mission_log_tz：任务日志时间戳所在的时区（见 parse_mission_log）。"""
    msgs = parse_messages(tlog)
    if not msgs:
        raise SystemExit(f"no messages parsed from {tlog}")

    counts: Counter = Counter()
    cmds = []
    alts, alt_ts = [], []
    vel, vel_ts = [], []

    events = (parse_mission_log(mission_log, mission_log_tz)
              if (mission_log and mission_log.exists()) else [])
    warnings: list[str] = []

    # 任务日志是本地时间、tlog 是 epoch 微秒，必须用绝对时间对齐，
    # 不能各自从 0 起算，否则状态带会相对曲线整体错位。
    # 对齐之前先核对两者确实是同一次运行；对不上就只当没有任务日志，
    # 并把原因说出来——悄悄画一张状态标记飞到几小时外的图，比没有图更糟。
    aligned = bool(events)
    if events:
        skew = events[0][0].timestamp() - msgs[0][0] / 1.0e6
        if abs(skew) > _MAX_LOG_SKEW_S:
            aligned = False
            side = "晚于" if skew > 0 else "早于"
            warnings.append(
                f"任务日志与遥测对不上：首个状态事件{side}遥测首帧 {abs(skew):.0f} s，"
                "已忽略任务日志。两者应来自同一次运行；若只是时区不对，用 "
                "--mission-log-utc-offset 指明日志所在时区（如 UTC+8 传 8）。")

    # t=0 取"遥测首帧"与"任务首事件"中更早者。
    # 任务先打一行状态迁移、再开 tlog，两者会差零点几秒，
    # 否则图例里会出现 CONNECT @ -0.2s 这种像是出错的负时间。
    t0 = msgs[0][0] / 1.0e6
    if aligned:
        t0 = min(t0, events[0][0].timestamp())

    for ts, msg in msgs:
        t = ts / 1.0e6 - t0
        typ = msg.get_type()
        counts[typ] += 1
        if typ == "GLOBAL_POSITION_INT":
            alts.append(msg.relative_alt / 1000.0)
            alt_ts.append(t)
        elif typ == "COMMAND_LONG":
            cmds.append((t, msg.command, msg.param1))
        elif typ == "SET_POSITION_TARGET_LOCAL_NED":
            vel.append((msg.vx, msg.vy, msg.vz, msg.yaw_rate))
            vel_ts.append(t)

    # 两个时长口径不同，各有用处，必须分开命名——曾经它们共用一个名字，
    # 两份文档各引用一个，看起来就像数字对不上。
    #   duration_s       图上时间轴的总长：t=0（见上）到末帧
    #   telemetry_span_s  遥测首帧到末帧，只反映链路本身
    dur = msgs[-1][0] / 1.0e6 - t0
    span = msgs[-1][0] / 1.0e6 - msgs[0][0] / 1.0e6
    arm_attempts = sum(1 for _, c, _ in cmds if c == 400)

    metrics: dict = {
        # as_posix：报告与 metrics.json 里只出现正斜杠，Windows 上跑出来的
        # 文件不能带着反斜杠路径进仓库
        "source": tlog.as_posix(),
        "duration_s": round(dur, 2),
        "telemetry_span_s": round(span, 2),
        "total_messages": sum(counts.values()),
        "message_types": dict(counts.most_common()),
        "commands": [
            {"t_s": round(t, 2), "name": CMD_NAMES.get(c, str(c)), "command": c,
             "param1": p}
            for t, c, p in cmds
        ],
        "arm_attempts": arm_attempts,
        "velocity_setpoints": len(vel),
    }

    if alts:
        metrics["altitude_m"] = {
            "min": round(min(alts), 3),
            "max": round(max(alts), 3),
            "final": round(alts[-1], 3),
            "samples": len(alts),
        }

    if vel:
        cols = list(zip(*vel, strict=True))
        metrics["velocity_cmd"] = {
            "vx_m_s": {"min": round(min(cols[0]), 3), "max": round(max(cols[0]), 3)},
            "vy_m_s": {"min": round(min(cols[1]), 3), "max": round(max(cols[1]), 3)},
            "vz_m_s": {"min": round(min(cols[2]), 3), "max": round(max(cols[2]), 3)},
            "yaw_rate_rad_s": {"min": round(min(cols[3]), 3), "max": round(max(cols[3]), 3)},
        }

    states = []
    if aligned:
        for t_abs, name in events:
            states.append({
                "t_s": round(t_abs.timestamp() - t0, 2),
                "state": name,
            })
        metrics["state_path"] = [name for _, name in events]
        metrics["state_count"] = len(events)

    return {
        "metrics": metrics,
        "warnings": warnings,
        "series": {
            "alt_t": alt_ts, "alt": alts,
            "vel_t": vel_ts, "vel": vel,
            "states": states,
        },
    }


def plot(result: dict, out_dir: Path) -> list[Path]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    out_dir.mkdir(parents=True, exist_ok=True)
    s = result["series"]
    m = result["metrics"]
    written = []

    # ---- 高度剖面 + 状态带（双子图，避免竖线标签互相压住）----
    fig, (ax, ax_state) = plt.subplots(
        2, 1, figsize=(9, 6.4), sharex=True,
        gridspec_kw={"height_ratios": [4, 1.3]})

    ax.plot(s["alt_t"], s["alt"], color="#1f6feb", lw=1.8,
            label="rel_alt (GLOBAL_POSITION_INT)")
    ax.set_ylabel("relative altitude [m]")
    ax.set_title("Altitude profile and mission state — end-to-end SITL run")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)

    # 状态带：每段 [t_i, t_i+1] 画成色块，名字放图例。
    # 不在带内/带上方写文字：CONNECT→SET_GUIDED→ARM 只隔零点几秒，
    # 旋转标签在这个高度的子图里必然叠在一起，图例才是稳的。
    states = s["states"]
    ax_state.set_ylim(0.0, 1.0)
    if states:
        from matplotlib.patches import Patch

        cmap = plt.get_cmap("tab20")
        t_end = (s["alt_t"][-1] if s["alt_t"] else states[-1]["t_s"])
        bounds = [st["t_s"] for st in states] + [t_end]
        handles = []
        for k, st in enumerate(states):
            x0, x1 = bounds[k], bounds[k + 1]
            ax_state.axvspan(x0, x1, ymin=0.15, ymax=0.85,
                             color=cmap(k % 20), alpha=0.85)
            ax.axvline(x0, color="#8b949e", lw=0.8, ls="--", alpha=0.6)
            handles.append(Patch(facecolor=cmap(k % 20), alpha=0.85,
                                 label=f"{st['state']} @ {st['t_s']:.1f}s"))
        ax_state.legend(handles=handles, loc="upper center",
                        bbox_to_anchor=(0.5, -0.55), ncol=5, fontsize=7,
                        frameon=False, handlelength=1.4, columnspacing=1.2)
    ax_state.set_yticks([])
    ax_state.set_xlabel("t [s]")
    ax_state.set_xlim(left=0)
    for spine in ("top", "right", "left"):
        ax_state.spines[spine].set_visible(False)

    # tight_layout 不知道 legend 在坐标轴外，会把它裁掉，故手动留白
    fig.subplots_adjust(left=0.09, right=0.97, top=0.93, bottom=0.24)
    p = out_dir / "altitude.png"
    fig.savefig(p, dpi=150)
    plt.close(fig)
    written.append(p)

    # ---- 速度设定点 ----
    fig, ax = plt.subplots(figsize=(9, 4.2))
    if s["vel"]:
        cols = list(zip(*s["vel"], strict=True))
        ax.plot(s["vel_t"], cols[0], lw=1.4, label="vx [m/s]")
        ax.plot(s["vel_t"], cols[1], lw=1.4, label="vy [m/s]")
        ax.plot(s["vel_t"], cols[2], lw=1.4, label="vz [m/s]")
    ax.set_xlabel("t [s]")
    ax.set_ylabel("body-NED velocity setpoint [m/s]")
    ax.set_title(f"Velocity commands — {m['velocity_setpoints']} setpoints")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    p = out_dir / "velocity.png"
    fig.savefig(p, dpi=150)
    plt.close(fig)
    written.append(p)

    return written


def write_text(path: Path, text: str) -> None:
    """以 LF 写文本。否则 Windows 上 write_text 会写出 CRLF，同一份遥测在
    两个平台生成的报告就不是同一串字节。"""
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)


def write_report(result: dict, out_dir: Path) -> Path:
    m = result["metrics"]
    # 任务日志对齐上时，t=0 取"任务首事件"与"遥测首帧"中更早者；
    # 否则只有遥测可用。报告里必须写明是哪一种，两个口径的数值不同。
    aligned = "state_path" in m
    origin = "从任务首个事件与遥测首帧中更早者起算" if aligned else "遥测首帧到末帧"
    lines = [
        "# 遥测量化结果",
        "",
        f"- 来源：`{m['source']}`",
        f"- 时间轴时长：**{m['duration_s']} s**（{origin}）",
        f"- 遥测跨度：**{m['telemetry_span_s']} s**（遥测首帧到末帧），报文 **{m['total_messages']}** 条",
        f"- 速度设定点：**{m['velocity_setpoints']}** 条",
        f"- 解锁尝试：**{m['arm_attempts']}** 次（含陀螺稳定期的拒绝重试）",
    ]
    if "altitude_m" in m:
        a = m["altitude_m"]
        lines.append(
            f"- 相对高度：min **{a['min']} m** → max **{a['max']} m** → 末值 **{a['final']} m**")
    if "state_path" in m:
        lines.append(f"- 状态路径：`{' → '.join(m['state_path'])}`")
    for w in result.get("warnings", []):
        lines += ["", f"> ⚠️ {w}"]
    lines += ["", "## 指令序列", ""]
    # 连续同名指令合并，避免 150 条 ARM_DISARM 刷屏
    i = 0
    cmds = m["commands"]
    while i < len(cmds):
        j = i
        while j + 1 < len(cmds) and cmds[j + 1]["name"] == cmds[i]["name"]:
            j += 1
        n = j - i + 1
        tail = f"  ×{n}" if n > 1 else ""
        lines.append(f"- t={cmds[i]['t_s']:>7.2f}s  {cmds[i]['name']}{tail}")
        i = j + 1
    # report.md 与图同级，链接用文件名即可，不带 figures/ 前缀
    lines += ["", "## 图", "",
              "![altitude](altitude.png)", "",
              "![velocity](velocity.png)", ""]
    p = out_dir / "report.md"
    write_text(p, "\n".join(lines))
    return p


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="tlog 遥测 → 指标 + 曲线")
    ap.add_argument("tlog", type=Path)
    ap.add_argument("--mission-log", type=Path, default=None,
                    help="任务文本日志，用于在图上标状态迁移")
    ap.add_argument("--mission-log-utc-offset", type=float, default=None,
                    help="任务日志时间戳所在的时区，单位小时（UTC+8 传 8，"
                         "UTC-5 传 -5）。不给则按本机时区解释；分析与运行不在"
                         "同一时区时必须指明，否则状态标记会整体错位而被忽略")
    ap.add_argument("--out", type=Path, default=Path("docs/sitl/figures"))
    args = ap.parse_args(argv)

    tz = (timezone(timedelta(hours=args.mission_log_utc_offset))
          if args.mission_log_utc_offset is not None else None)
    result = analyse(args.tlog, args.mission_log, tz)
    for w in result["warnings"]:
        print(f"warning: {w}", file=sys.stderr)
    args.out.mkdir(parents=True, exist_ok=True)

    write_text(args.out / "metrics.json",
               json.dumps(result["metrics"], indent=2, ensure_ascii=False))
    figures = plot(result, args.out)
    report = write_report(result, args.out)

    print(f"metrics -> {args.out / 'metrics.json'}")
    for f in figures:
        print(f"figure  -> {f}")
    print(f"report  -> {report}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
