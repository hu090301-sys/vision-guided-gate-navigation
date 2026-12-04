#!/usr/bin/env python3
"""
analyze_gps_denied.py —— 无 GPS 条件运行的行为观察表

用途：`docs/work-queue/02` 要求把"无 GPS 条件下会发生什么"测出来并如实记录。
这些观察项不能靠任务日志的最后一行推断，必须从链路日志与机载日志里数出来：

    python scripts/analyze_gps_denied.py docs/sitl/2026-12-04_sitl_gps_denied.tlog \
        --mission-log docs/sitl/2026-12-04_sitl_gps_denied.log \
        --bin docs/sitl/2026-12-04_sitl_gps_denied.bin

观察项与出处：
    切 GUIDED 是否成功      tlog 的 COMMAND_ACK(176)
    解锁是否被接受/拒绝原因  tlog 的 COMMAND_ACK(400) 与 STATUSTEXT（飞控把预检失败原因写在这里）
    任务机停在哪一步        任务文本日志的状态迁移与 "SITL 任务中止" 行
    飞机有没有离地          tlog 的 GLOBAL_POSITION_INT.relative_alt
    横向漂移                tlog 的 LOCAL_POSITION_NED x/y 范围（没有该报文就是"飞控没有给出局部位置"）
    飞控自己的定位状态      DataFlash .bin 的 PARM(GPS1_TYPE)、GPS 报文、XKF4 首帧

本脚本只读日志，不产生任何遥测；`--json` 可把结果落盘供复核。
"""

from __future__ import annotations

import argparse
import json
import re
from collections import Counter
from pathlib import Path

# 本项目实际用到的 MAVLink 命令与结果码（可读名只用于报告，不参与判断）
CMD_NAMES = {
    176: "DO_SET_MODE",
    400: "COMPONENT_ARM_DISARM",
    22: "NAV_TAKEOFF",
    21: "NAV_LAND",
}
RESULT_NAMES = {
    0: "ACCEPTED",
    1: "TEMPORARILY_REJECTED",
    2: "DENIED",
    3: "UNSUPPORTED",
    4: "FAILED",
    5: "IN_PROGRESS",
}

_STATE_RE = re.compile(r"\[(\w+)\] -> (\w+)")
_END_RE = re.compile(r"SITL 结束: state=(\w+) steps=(\d+)")
_ABORT_RE = re.compile(r"SITL 任务中止: (.+)$", re.MULTILINE)


def _decode(value) -> str:
    if isinstance(value, bytes):
        return value.decode("utf-8", "replace")
    return str(value)


def summarize_tlog(path: Path) -> dict:
    """把 tlog 收敛成观察表需要的几项计数。

    用 mavlogfile 而不是 mavlink_connection：后者按字符串猜连接类型，
    路径不规整时会被当成串口或网络地址去连（与 analyze_telemetry.py 同口径）。
    """
    from pymavlink import mavutil

    conn = mavutil.mavlogfile(str(path), robust_parsing=True)
    types: Counter = Counter()
    acks: dict[int, Counter] = {}
    statustext: Counter = Counter()
    rel_alts: list[float] = []
    lpn: list[tuple[float, float]] = []
    armed_seq: list[bool] = []
    mode_seq: list[str] = []
    try:
        while True:
            msg = conn.recv_match(blocking=False)
            if msg is None:
                break
            typ = msg.get_type()
            if typ == "BAD_DATA":
                continue
            types[typ] += 1
            if typ == "COMMAND_ACK":
                acks.setdefault(int(msg.command), Counter())[int(msg.result)] += 1
            elif typ == "STATUSTEXT":
                statustext[_decode(msg.text).strip()] += 1
            elif typ == "GLOBAL_POSITION_INT":
                rel_alts.append(msg.relative_alt / 1000.0)
            elif typ == "LOCAL_POSITION_NED":
                lpn.append((float(msg.x), float(msg.y)))
            elif typ == "HEARTBEAT":
                armed = bool(
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                if not armed_seq or armed_seq[-1] != armed:
                    armed_seq.append(armed)
                try:
                    mode = mavutil.mode_string_v10(msg)
                except Exception:
                    mode = f"custom_mode={msg.custom_mode}"
                if not mode_seq or mode_seq[-1] != mode:
                    mode_seq.append(mode)
    finally:
        conn.close()

    out: dict = {
        "source": path.as_posix(),
        "total_messages": sum(types.values()),
        "command_acks": {
            CMD_NAMES.get(cmd, str(cmd)): {
                "command": cmd,
                "count": sum(results.values()),
                "results": {RESULT_NAMES.get(r, str(r)): n
                            for r, n in sorted(results.items())},
            }
            for cmd, results in sorted(acks.items())
        },
        "statustext": dict(statustext.most_common()),
        "armed_sequence": armed_seq,
        "mode_sequence": mode_seq,
    }
    out["relative_alt_m"] = (
        {"samples": len(rel_alts),
         "min": round(min(rel_alts), 3),
         "max": round(max(rel_alts), 3)}
        if rel_alts else None)
    out["local_position_ned"] = (
        {"samples": len(lpn),
         "x_min": round(min(p[0] for p in lpn), 3),
         "x_max": round(max(p[0] for p in lpn), 3),
         "y_min": round(min(p[1] for p in lpn), 3),
         "y_max": round(max(p[1] for p in lpn), 3)}
        if lpn else None)
    return out


def parse_mission_log(text: str) -> dict:
    """从任务文本日志抽出状态路径、末状态与中止原因（纯函数，便于单测）。"""
    state_path = [dst for _, dst in _STATE_RE.findall(text)]
    end = _END_RE.search(text)
    abort = _ABORT_RE.search(text)
    return {
        "state_path": state_path,
        "final_state": end.group(1) if end else None,
        "steps": int(end.group(2)) if end else None,
        "abort_reason": abort.group(1).strip() if abort else None,
    }


def summarize_mission_log(path: Path) -> dict:
    out = parse_mission_log(path.read_text(encoding="utf-8", errors="replace"))
    out["source"] = path.as_posix()
    return out


def summarize_bin(path: Path) -> dict:
    """DataFlash 机载日志：参数表里的 GPS1_TYPE、GPS 报文、EKF 状态首帧。

    这里用 mavlink_connection 而不是 mavlogfile：.bin 是 DataFlash 格式，
    pymavlink 按扩展名走 DFReader，实测可读出 PARM/GPS/XKF4/ERR。
    """
    from pymavlink import mavutil

    conn = mavutil.mavlink_connection(str(path), robust_parsing=True)
    gps_status: Counter = Counter()
    nsats: list[int] = []
    parm_gps1_type = None
    xkf4_first: dict | None = None
    err: Counter = Counter()
    try:
        while True:
            msg = conn.recv_match(type=["PARM", "GPS", "XKF4", "ERR"],
                                  blocking=False)
            if msg is None:
                break
            typ = msg.get_type()
            if typ == "PARM":
                if _decode(msg.Name).strip("\x00").strip() == "GPS1_TYPE":
                    parm_gps1_type = float(msg.Value)
            elif typ == "GPS":
                gps_status[int(msg.Status)] += 1
                nsats.append(int(msg.NSats))
            elif typ == "XKF4":
                if xkf4_first is None:
                    xkf4_first = {
                        name: getattr(msg, name)
                        for name in msg.get_fieldnames()
                    }
            elif typ == "ERR":
                err[f"Subsys={int(msg.Subsys)},ECode={int(msg.ECode)}"] += 1
    finally:
        conn.close()

    return {
        "source": path.as_posix(),
        "parm_gps1_type": parm_gps1_type,
        "gps_records": sum(gps_status.values()),
        "gps_status": dict(sorted(gps_status.items())),
        "nsats_max": max(nsats) if nsats else None,
        "xkf4_first": xkf4_first,
        "err": dict(err.most_common()),
    }


def format_report(tlog: dict, mission: dict | None, binf: dict | None) -> str:
    lines = ["# 无 GPS 条件运行观察表", "", f"- tlog：`{tlog['source']}`",
             f"- 报文总数：**{tlog['total_messages']}**"]
    lines += ["", "## 指令应答（COMMAND_ACK）", ""]
    if tlog["command_acks"]:
        for name, info in tlog["command_acks"].items():
            results = "、".join(f"{k}×{v}" for k, v in info["results"].items())
            lines.append(f"- `{name}`（command={info['command']}）："
                         f"共 {info['count']} 次 → {results}")
    else:
        lines.append("- 无 COMMAND_ACK")

    lines += ["", "## 飞控自述（STATUSTEXT）", ""]
    if tlog["statustext"]:
        for text, n in tlog["statustext"].items():
            lines.append(f"- ×{n}  {text}")
    else:
        lines.append("- 无 STATUSTEXT")

    lines += ["", "## 飞行器状态", ""]
    alt = tlog["relative_alt_m"]
    lines.append(f"- 相对高度：{alt}" if alt else "- 相对高度：无 GLOBAL_POSITION_INT")
    lpn = tlog["local_position_ned"]
    lines.append(f"- 局部位置：{lpn}" if lpn
                 else "- 局部位置：tlog 里没有 LOCAL_POSITION_NED（飞控未给出局部位置估计）")
    lines.append(f"- armed 变化：{tlog['armed_sequence']}")
    lines.append(f"- 模式变化：{tlog['mode_sequence']}")

    if mission:
        lines += ["", "## 任务机", "",
                  f"- 状态路径：`{' → '.join(mission['state_path'])}`",
                  f"- 末状态：**{mission['final_state']}**，步数 {mission['steps']}",
                  f"- 中止原因：{mission['abort_reason'] or '（无）'}"]

    if binf:
        lines += ["", "## 机载日志（DataFlash）", "",
                  f"- `PARM GPS1_TYPE` = {binf['parm_gps1_type']}",
                  f"- GPS 报文：{binf['gps_records']} 条，Status={binf['gps_status']}，"
                  f"最多卫星数={binf['nsats_max']}",
                  f"- XKF4 首帧：{binf['xkf4_first']}"]
        if binf["err"]:
            lines.append(f"- ERR：{binf['err']}")
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="无 GPS 条件运行 → 行为观察表")
    ap.add_argument("tlog", type=Path)
    ap.add_argument("--mission-log", type=Path, default=None)
    ap.add_argument("--bin", type=Path, default=None)
    ap.add_argument("--json", type=Path, default=None,
                    help="把三份汇总写成 JSON（LF 换行），便于复核")
    args = ap.parse_args(argv)

    tlog = summarize_tlog(args.tlog)
    mission = summarize_mission_log(args.mission_log) if args.mission_log else None
    binf = summarize_bin(args.bin) if args.bin else None

    print(format_report(tlog, mission, binf))
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        payload = {"tlog": tlog, "mission": mission, "bin": binf}
        with open(args.json, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(json.dumps(payload, indent=2, ensure_ascii=False))
        print(f"json -> {args.json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
