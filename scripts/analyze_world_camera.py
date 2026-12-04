#!/usr/bin/env python3
"""
analyze_world_camera.py —— world 相机（按位姿渲染）运行的观察表

回答 docs/work-queue/03 的第 6 步：
  1) 对准阶段靠"误差进容差"还是靠超时离开；
  2) 误差是不是随速度指令变化（反馈是否真的起作用）；
  3) 飞机有没有真的穿过环：穿越环平面那一刻离环心多远；
  4) 三层相机来源各自验证了什么（写在 docs/results.md，这里只给数字）。

用法：
    python scripts/analyze_world_camera.py <tlog> \
        --mission-log <log> --ring-xyz 3.0,1.0,-1.0 --ring-radius 0.5

位姿取自 tlog 的 LOCAL_POSITION_NED（NED，相对起飞点）；
速度指令取自 SET_POSITION_TARGET_LOCAL_NED 的 vx/vy/vz。
两者都是链路里真实记录下来的，不是任务机自报。
"""

from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path

_STATE_RE = re.compile(r"\[(\w+)\] -> (\w+)")
_END_RE = re.compile(r"SITL 结束: state=(\w+) steps=(\d+)")
_ABORT_RE = re.compile(r"SITL 任务中止: (.+)$", re.MULTILINE)


def parse_mission_log(text: str) -> dict:
    """纯函数：状态路径、末状态、步数、中止原因。"""
    end = _END_RE.search(text)
    abort = _ABORT_RE.search(text)
    return {
        "state_path": [dst for _, dst in _STATE_RE.findall(text)],
        "final_state": end.group(1) if end else None,
        "steps": int(end.group(2)) if end else None,
        "abort_reason": abort.group(1).strip() if abort else None,
    }


def summarize_tlog(path: Path, ring_xyz: tuple[float, float, float],
                   ring_radius: float, vehicle_radius: float = 0.15) -> dict:
    """从链路日志算：别名序列、位置轨迹、速度指令、穿越环平面的偏差。

    `vehicle_radius` 是机体半宽：只把"环心到机体中心"的距离跟环半径比，
    等于默认机体是一个点。真实的四轴有桨盘，中心对准了桨也可能撞管。
    净空 `clearance = ring_radius - radial - vehicle_radius` 才是
    "整机从环内通过"的判据；给 0 就退化成点机体的宽松口径。
    """
    from pymavlink import mavutil

    conn = mavutil.mavlogfile(str(path), robust_parsing=True)
    positions: list[tuple[float, float, float]] = []
    setpoints: list[tuple[float, float, float]] = []
    try:
        while True:
            msg = conn.recv_match(blocking=False)
            if msg is None:
                break
            typ = msg.get_type()
            if typ == "LOCAL_POSITION_NED":
                positions.append((float(msg.x), float(msg.y), float(msg.z)))
            elif typ == "SET_POSITION_TARGET_LOCAL_NED":
                # MAVLink 的局部位置速度设定点：vx/vy/vz 在 body 系（本项目用 BODY_NED）
                setpoints.append((float(msg.vx), float(msg.vy), float(msg.vz)))
    finally:
        conn.close()

    rx, ry, rz = ring_xyz
    crossing = None
    for i in range(1, len(positions)):
        x0, y0, z0 = positions[i - 1]
        x1, y1, z1 = positions[i]
        # 环平面垂直于世界 x 轴，飞机沿 +x 穿越
        if x0 < rx <= x1:
            t = (rx - x0) / (x1 - x0)
            yc = y0 + t * (y1 - y0)
            zc = z0 + t * (z1 - z0)
            lateral = abs(yc - ry)   # 横向偏差
            vertical = abs(zc - rz)  # 纵向偏差（NED z 向下为正）
            radial = math.hypot(lateral, vertical)
            clearance = ring_radius - radial - vehicle_radius
            crossing = {
                "crossed": True,
                "y_at_plane_m": round(yc, 3),
                "z_at_plane_m": round(zc, 3),
                "lateral_error_m": round(lateral, 3),
                "vertical_error_m": round(vertical, 3),
                "radial_offset_m": round(radial, 3),
                "vehicle_radius_m": vehicle_radius,
                "clearance_m": round(clearance, 3),
                "inside_clearance": radial <= ring_radius,
                "fits_through": clearance >= 0.0,
            }
            break

    out = {
        "source": path.as_posix(),
        "local_position_samples": len(positions),
        "velocity_setpoints": len(setpoints),
        "x_range_m": [round(min(p[0] for p in positions), 3),
                      round(max(p[0] for p in positions), 3)] if positions else None,
        "y_range_m": [round(min(p[1] for p in positions), 3),
                      round(max(p[1] for p in positions), 3)] if positions else None,
        "z_range_m": [round(min(p[2] for p in positions), 3),
                      round(max(p[2] for p in positions), 3)] if positions else None,
        "ring_center_xyz": list(ring_xyz),
        "ring_radius_m": ring_radius,
        "crossing": crossing if crossing else {
            "crossed": False,
            "reason": "LOCAL_POSITION_NED 的 x 序列没有跨越环平面",
        },
    }
    return out


def format_report(tele: dict, mission: dict | None) -> str:
    lines = ["# world 相机运行观察表", "", f"- tlog：`{tele['source']}`",
             f"- `LOCAL_POSITION_NED`：{tele['local_position_samples']} 条",
             f"- 速度设定点：{tele['velocity_setpoints']} 条",
             f"- x 范围：{tele['x_range_m']} m，环平面 x={tele['ring_center_xyz'][0]} m",
             f"- y 范围：{tele['y_range_m']} m，环心 y={tele['ring_center_xyz'][1]} m",
             f"- z 范围：{tele['z_range_m']} m，环心 z={tele['ring_center_xyz'][2]} m",
             "", "## 穿越环平面", ""]
    c = tele["crossing"]
    if c["crossed"]:
        lines += [
            "- 是否穿越环平面：**是**",
            f"- 穿越时 y = {c['y_at_plane_m']} m，z = {c['z_at_plane_m']} m",
            f"- 横向偏差：{c['lateral_error_m']} m；纵向偏差：{c['vertical_error_m']} m",
            f"- 距环心 {c['radial_offset_m']} m（环半径 {tele['ring_radius_m']} m）",
            f"- 环心到机体中心进入环内（点机体口径）："
            f"**{'是' if c['inside_clearance'] else '否'}**",
            f"- 扣除机体半径 {c['vehicle_radius_m']} m 后的单边净空："
            f"{c['clearance_m']} m → 整机通过："
            f"**{'是' if c['fits_through'] else '否'}**",
        ]
    else:
        lines.append(f"- **{c['reason']}**")

    if mission:
        lines += ["", "## 任务机", "",
                  f"- 状态路径：`{' → '.join(mission['state_path'])}`",
                  f"- 末状态：**{mission['final_state']}**，步数 {mission['steps']}",
                  f"- 中止原因：{mission['abort_reason'] or '（无）'}"]
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="world 相机运行 → 观察表")
    ap.add_argument("tlog", type=Path)
    ap.add_argument("--mission-log", type=Path, default=None)
    ap.add_argument("--ring-xyz", default="3.0,1.0,-1.0",
                    help="环心世界系坐标，逗号分隔的 x,y,z")
    ap.add_argument("--ring-radius", type=float, default=0.5)
    ap.add_argument("--vehicle-radius", type=float, default=0.15,
                    help="机体半宽（m），用于扣净空；0 表示按点机体判定")
    ap.add_argument("--json", type=Path, default=None)
    args = ap.parse_args(argv)

    ring_xyz = tuple(float(v) for v in args.ring_xyz.split(","))
    if len(ring_xyz) != 3:
        ap.error("--ring-xyz 必须是三个数 x,y,z")

    tele = summarize_tlog(args.tlog, ring_xyz, args.ring_radius,
                          args.vehicle_radius)
    mission = (parse_mission_log(args.mission_log.read_text(
        encoding="utf-8", errors="replace")) if args.mission_log else None)
    print(format_report(tele, mission))
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        with open(args.json, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(json.dumps({"tlog": tele, "mission": mission},
                                indent=2, ensure_ascii=False))
        print(f"json -> {args.json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
