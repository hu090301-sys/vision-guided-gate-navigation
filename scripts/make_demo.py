"""
make_demo.py —— 生成 README 用的演示动图 (GIF)

调用**真实的**感知/决策/控制管线，逐帧处理合成画面，把检测框、
状态、速度指令、位姿距离画到画面上，拼成 GIF。

注意：为了让 GIF 在短时间内展示完整四状态流转（SEARCH→APPROACH→
ALIGN→TRAVERSE），演示时用一个放宽了距离阈值的配置副本。
真实配置 config/gate_config.yaml 不受影响。

用法：
    python scripts/make_demo.py
    python scripts/make_demo.py --out docs/demo.gif
"""

from __future__ import annotations

import argparse
import os
import sys
import time

import cv2
import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from communication.mavlink_bridge import MAVLinkBridge  # noqa: E402,F401
from control.state_machine import FlightState, NavigationStateMachine  # noqa: E402
from control.visual_servo import VisualServo  # noqa: E402
from perception.gate_detector import GateDetector  # noqa: E402
from perception.pose_estimator import PoseEstimator  # noqa: E402
from scripts.generate_test_gate import make_gate_image  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# 演示用的放宽阈值：让合成环能触发 TRAVERSE
DEMO_OVERRIDES = {
    "state_machine": {
        "align_dist_m": 2.0,
        "traverse_dist_m": 1.5,
        "traverse_duration_s": 0.15,
        "lost_target_grace_s": 0.4,
    },
    "control": {"rate_hz": 30},
}


def get_font(size: int):
    """尽量加载等宽字体，失败则用默认字体。"""
    candidates = [
        "C:/Windows/Fonts/consola.ttf",
        "C:/Windows/Fonts/cour.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
    ]
    for path in candidates:
        if os.path.exists(path):
            try:
                return ImageFont.truetype(path, size)
            except Exception:               # noqa: BLE001
                pass
    return ImageFont.load_default()


def draw_hud(frame_bgr: np.ndarray, state: FlightState, gates: int,
             cmd, distance: float | None, conf: float | None,
             det=None) -> np.ndarray:
    """把 HUD 信息画到 BGR 帧上，返回 BGR。"""
    # 画椭圆检测框（比四端点菱形更直观）
    if det is not None:
        cv2.ellipse(frame_bgr,
                    (int(det.center[0]), int(det.center[1])),
                    (int(det.axes[0] / 2), int(det.axes[1] / 2)),
                    det.angle, 0, 360, (0, 255, 0), 2)
        cv2.circle(frame_bgr, (int(det.center[0]), int(det.center[1])),
                   4, (0, 0, 255), -1)

    vis = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
    img = Image.fromarray(vis)
    draw = ImageDraw.Draw(img)
    font_big = get_font(20)
    font_small = get_font(15)

    # 顶部状态条
    draw.rectangle([0, 0, img.width, 34], fill=(18, 18, 24))
    color = {
        FlightState.SEARCH: (255, 200, 60),
        FlightState.APPROACH: (90, 220, 120),
        FlightState.ALIGN: (90, 180, 255),
        FlightState.TRAVERSE: (255, 120, 120),
        FlightState.HOLD: (200, 200, 200),
    }.get(state, (255, 255, 255))
    draw.text((12, 6), f"STATE: {state.name}", font=font_big, fill=color)
    draw.text((img.width - 170, 8), f"GATES: {gates}", font=font_small,
              fill=(230, 230, 230))

    # 底部指令条
    draw.rectangle([0, img.height - 30, img.width, img.height],
                   fill=(18, 18, 24))
    dist_txt = f"{distance:.2f}m" if distance is not None else "--"
    conf_txt = f"{conf:.2f}" if conf is not None else "--"
    draw.text((12, img.height - 25),
              f"vx={cmd.vx:+.2f} vy={cmd.vy:+.2f} vz={cmd.vz:+.2f} "
              f"yaw={cmd.yaw_rate:+.2f}", font=font_small, fill=(220, 220, 220))
    draw.text((img.width - 210, img.height - 25),
              f"dist={dist_txt} conf={conf_txt}", font=font_small,
              fill=(180, 220, 255))

    return cv2.cvtColor(np.array(img), cv2.COLOR_RGB2BGR)


def build_frames(cfg: dict, total_frames: int = 150):
    """生成演示帧序列（BGR）。"""
    detector = GateDetector(cfg["detection"])
    estimator = PoseEstimator(cfg["camera"], cfg["gate"])
    servo = VisualServo(cfg["control"])
    fsm = NavigationStateMachine(cfg["state_machine"], servo)

    w, h = cfg["camera"]["width"], cfg["camera"]["height"]
    frames = []

    for i in range(total_frames):
        t = i / max(total_frames - 1, 1)

        # 场景：环由远及近；中段短暂消失（模拟穿越完成）；后半段再来一个环
        # 让状态机有机会走完四状态并计数
        cycle = (t * 2.0) % 1.0                  # 两个周期
        if 0.45 < cycle < 0.55:
            frame = np.full((h, w, 3), 28, dtype=np.uint8)  # 环消失（穿越中）
            det = None
            pose = None
        else:
            sub = cycle if cycle < 0.45 else (cycle - 0.55) / 0.45
            radius = 45 + 165 * sub
            cx = w / 2 + 18 * np.sin(sub * 4.0)
            cy = h / 2 + 10 * np.cos(sub * 3.0)
            frame = make_gate_image(w, h, radius, (cx, cy))
            det = detector.detect(frame)
            pose = estimator.estimate(det) if det else None

        cmd = fsm.update(pose)
        vis = draw_hud(frame, fsm.ctx.state, fsm.ctx.gates_passed, cmd,
                       pose.distance if pose else None,
                       det.confidence if det else None,
                       det=det)
        frames.append(cv2.cvtColor(vis, cv2.COLOR_BGR2RGB))

    return frames


def save_gif(frames, out_path: str, duration_ms: int = 70) -> None:
    """保存为 GIF，量化减小体积。"""
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    pil_frames = [Image.fromarray(f).quantize(colors=128) for f in frames]
    pil_frames[0].save(
        out_path,
        save_all=True,
        append_images=pil_frames[1:],
        duration=duration_ms,
        loop=0,
        optimize=True,
    )
    print(f"已生成 DEMO GIF: {out_path} ({len(frames)} 帧)")


def main() -> None:
    parser = argparse.ArgumentParser(description="生成 README 演示动图")
    parser.add_argument("--config", default=os.path.join(ROOT, "config", "gate_config.yaml"))
    parser.add_argument("--out", default=os.path.join(ROOT, "docs", "demo.gif"))
    parser.add_argument("--frames", type=int, default=150)
    args = parser.parse_args()

    with open(args.config, "r", encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh)

    # 应用演示覆盖（深拷贝式合并）
    for section, overrides in DEMO_OVERRIDES.items():
        cfg.setdefault(section, {}).update(overrides)

    frames = build_frames(cfg, args.frames)
    save_gif(frames, args.out)


if __name__ == "__main__":
    main()
