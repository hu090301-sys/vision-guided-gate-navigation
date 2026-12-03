#!/usr/bin/env python3
"""
benchmark_vision.py —— 测感知链路的延迟与帧率

README 一直写"不声称实测感知帧率"。这个脚本把这个数字测出来：
在**目标硬件**上跑一次，就有可写进文档的延迟/吞吐指标。

    # 合成画面（零硬件，验证算法链本身）
    python scripts/benchmark_vision.py --source mock --frames 300

    # 真实图片 / 视频（贴近实机）
    python scripts/benchmark_vision.py --source image --input ring.jpg
    python scripts/benchmark_vision.py --source video --input flight.mp4

    # 摄像头（在树莓派上跑）
    python scripts/benchmark_vision.py --source camera --frames 300

口径：
    latency_ms  = 单帧 RingDetector.detect() 耗时（仅感知，不含采集与控制）
    fps         = 1000 / mean(latency_ms)   —— 感知自身能达到的上限
    pipeline_fps= 含采集在内的端到端帧率（仅 camera/video 源）
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from pathlib import Path

# 允许 `python scripts/benchmark_vision.py` 直接运行
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from vision.ring_detector import RingDetector  # noqa: E402


def _stats(lat_ms: list[float]) -> dict:
    if not lat_ms:
        # 视频能打开但一帧都读不出、摄像头被占用等，都会走到这里；
        # 让它报一句人话，而不是在 statistics.fmean 里抛一个看不懂的异常。
        raise SystemExit("no frames measured: check the input file or camera")
    s = sorted(lat_ms)
    n = len(s)
    pct = lambda p: s[min(n - 1, int(round(p * (n - 1))))]  # noqa: E731
    return {
        "frames": n,
        "mean_ms": round(statistics.fmean(s), 3),
        "median_ms": round(statistics.median(s), 3),
        "p95_ms": round(pct(0.95), 3),
        "max_ms": round(s[-1], 3),
        "fps_from_mean": round(1000.0 / statistics.fmean(s), 2),
    }


def run_mock(det: RingDetector, frames: int, size: tuple[int, int]) -> dict:
    """合成红环画面，测纯算法链延迟。"""
    import numpy as np

    w, h = size
    lat = []
    for _ in range(frames):
        img = np.zeros((h, w, 3), dtype=np.uint8)
        img[:] = (30, 30, 30)
        # 画一个红环（BGR 红）
        yy, xx = np.ogrid[:h, :w]
        r = np.sqrt((xx - w // 2) ** 2 + (yy - h // 2) ** 2)
        img[(r > h // 5) & (r < h // 5 + h // 18)] = (0, 0, 255)

        t0 = time.perf_counter()
        det.detect(img)
        lat.append((time.perf_counter() - t0) * 1000.0)
    return {"source": "mock", "latency": _stats(lat)}


def run_image(det: RingDetector, path: Path, repeat: int) -> dict:
    """同一张真实图片重复测，隔离算法延迟。"""
    import cv2

    img = cv2.imread(str(path))
    if img is None:
        raise SystemExit(f"cannot read image: {path}")
    lat = []
    for _ in range(repeat):
        t0 = time.perf_counter()
        det.detect(img)
        lat.append((time.perf_counter() - t0) * 1000.0)
    return {"source": "image", "input": str(path), "latency": _stats(lat)}


def run_video(det: RingDetector, path: Path, max_frames: int) -> dict:
    """视频逐帧测，同时给出含解码的端到端帧率。"""
    import cv2

    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise SystemExit(f"cannot open video: {path}")
    lat, wall0, n = [], None, 0
    while n < max_frames:
        ok, frame = cap.read()
        if not ok:
            break
        if wall0 is None:
            wall0 = time.perf_counter()
        t0 = time.perf_counter()
        det.detect(frame)
        lat.append((time.perf_counter() - t0) * 1000.0)
        n += 1
    cap.release()
    out = {"source": "video", "input": str(path), "latency": _stats(lat)}
    if n and wall0 is not None:
        out["pipeline_fps"] = round(n / (time.perf_counter() - wall0), 2)
    return out


def run_camera(det: RingDetector, index: int, size: tuple[int, int],
               max_frames: int) -> dict:
    """摄像头实时测——这才是"实测感知帧率"该跑的地方。"""
    import cv2

    cap = cv2.VideoCapture(index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
    if not cap.isOpened():
        raise SystemExit(f"cannot open camera index {index}")
    lat, wall0, n = [], None, 0
    while n < max_frames:
        ok, frame = cap.read()
        if not ok:
            break
        if wall0 is None:
            wall0 = time.perf_counter()
        t0 = time.perf_counter()
        det.detect(frame)
        lat.append((time.perf_counter() - t0) * 1000.0)
        n += 1
    cap.release()
    out = {"source": "camera", "index": index, "latency": _stats(lat)}
    if n and wall0 is not None:
        out["pipeline_fps"] = round(n / (time.perf_counter() - wall0), 2)
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="感知链路延迟/帧率测量")
    ap.add_argument("--source", choices=["mock", "image", "video", "camera"],
                    default="mock")
    ap.add_argument("--input", type=Path, default=None,
                    help="image/video 源文件")
    ap.add_argument("--index", type=int, default=0, help="摄像头序号")
    ap.add_argument("--frames", type=int, default=300)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--json", type=Path, default=None, help="写出 JSON 结果")
    args = ap.parse_args(argv)

    det = RingDetector()
    size = (args.width, args.height)

    if args.source == "mock":
        res = run_mock(det, args.frames, size)
    elif args.source == "image":
        if not args.input:
            raise SystemExit("--source image 需要 --input")
        res = run_image(det, args.input, args.frames)
    elif args.source == "video":
        if not args.input:
            raise SystemExit("--source video 需要 --input")
        res = run_video(det, args.input, args.frames)
    else:
        res = run_camera(det, args.index, size, args.frames)

    res["frame_size"] = {"width": size[0], "height": size[1]}
    res["platform"] = sys.platform

    lat = res["latency"]
    print(f"source          : {res['source']}  ({size[0]}x{size[1]})")
    print(f"frames          : {lat['frames']}")
    print(f"latency mean    : {lat['mean_ms']} ms")
    print(f"latency median  : {lat['median_ms']} ms")
    print(f"latency p95     : {lat['p95_ms']} ms")
    print(f"latency max     : {lat['max_ms']} ms")
    print(f"perception fps  : {lat['fps_from_mean']} (上限，仅 detect)")
    if "pipeline_fps" in res:
        print(f"pipeline fps    : {res['pipeline_fps']} (含采集)")

    if args.json:
        args.json.write_text(json.dumps(res, indent=2, ensure_ascii=False),
                             encoding="utf-8")
        print(f"json -> {args.json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
