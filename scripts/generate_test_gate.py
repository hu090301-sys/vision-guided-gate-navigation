"""
generate_test_gate.py —— 生成合成测试素材

用途：
1. 生成一张带**红色**圆环的测试图（tests 用）；
2. 生成一段"环由远及近"的视频（无摄像头时验证检测+控制模块）。

环色必须与主栈检测目标一致：主栈 `vision/ring_detector.py` 是**红环**
双段 HSV（H∈[0,10]∪[160,179]，见 ADR-3）。
早期栈（`perception/`）才是橙色单段 HSV。本素材过去画的是橙环，
导致主栈检测器在自家素材上 0% 命中却无人发现——现已改为红环，
并由 tests/test_detector.py 的素材↔检测器一致性用例守住。

不需要真实硬件，也不需要真实场地，随时可跑。
"""

from __future__ import annotations

import argparse
import math
import os

import cv2
import numpy as np

# BGR 红色，落在主栈 H 窗口 [0,10]∪[160,179] 内
RING_COLOR_BGR = (0, 0, 255)
# BGR 橙色，落在早期栈 perception/gate_detector 的 H 窗口 [5,35] 内
RING_COLOR_ORANGE_BGR = (30, 165, 222)


def make_gate_image(width: int = 640, height: int = 480,
                    radius: float = 120.0,
                    center: tuple = (320, 240),
                    color: tuple = RING_COLOR_BGR) -> np.ndarray:
    """生成一张暗背景 + 圆环的图，`color` 为 BGR 环色。

    两代检测器目标颜色不同（主栈红环 / 早期栈橙环），故颜色必须显式传入或
    用默认值对应主栈——不要在调用处硬编码，否则素材会再次和检测器脱节。
    """
    img = np.zeros((height, width, 3), dtype=np.uint8)
    img[:] = (30, 30, 30)                       # 深灰背景
    cv2.circle(img, (int(center[0]), int(center[1])), int(radius),
               color, 18, lineType=cv2.LINE_AA)
    return img


def make_gate_video(path: str, width: int = 640, height: int = 480,
                    frames: int = 180, fps: int = 30,
                    color: tuple = RING_COLOR_BGR) -> None:
    """生成环从远及近再穿过的视频，便于端到端回放测试。"""
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(path, fourcc, fps, (width, height))
    if not writer.isOpened():
        raise RuntimeError(f"无法写入视频: {path}")

    for i in range(frames):
        t = i / max(frames - 1, 1)
        # 半径从 40 增长到 220，模拟接近；到 0.35m 触发 TRAVERSE
        # PnP 距离 ≈ fx*r_m/pixels，r=0.5m,fx=554 时 pixels=220 对应 1.26m
        radius = 40 + 260 * t
        # 环心轻微左右摆动，模拟对准误差
        cx = width / 2 + 25 * math.sin(t * 3.0)
        cy = height / 2 + 15 * math.cos(t * 2.0)
        img = make_gate_image(width, height, radius, (cx, cy), color)
        writer.write(img)
    writer.release()
    print(f"已生成视频: {path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="生成合成测试素材")
    parser.add_argument("--image", default="tests/gate_test.jpg")
    parser.add_argument("--video", default="data/test_gate.mp4")
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()

    os.makedirs(os.path.dirname(args.image) or ".", exist_ok=True)
    img = make_gate_image()
    cv2.imwrite(args.image, img)
    print(f"已生成测试图: {args.image}")

    if not args.no_video:
        os.makedirs(os.path.dirname(args.video) or ".", exist_ok=True)
        make_gate_video(args.video)


if __name__ == "__main__":
    main()
