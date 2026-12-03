"""
ring_detector.py —— 红色圆环检测

红色在 HSV 色环上跨越 0°/180° 边界，单段 H 阈值无法覆盖，
因此取低 H 段与高 H 段的并集（双段窗口）；单段窗口只适合不跨边界的
颜色（如橙色）。

流水线：空帧保护 → BGR2HSV → 双段阈值并集 → 形态学 → 轮廓 → 筛选 → 选优。
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class RedRingHSVConfig:
    h1_low: int = 0
    h1_high: int = 10
    h2_low: int = 160
    h2_high: int = 179
    s_low: int = 80
    v_low: int = 80
    min_radius_px: float = 10.0
    max_radius_px: float = 400.0
    min_circularity: float = 0.65
    morph_kernel: int = 5
    debug_draw: bool = True


@dataclass(frozen=True)
class RingDetection:
    found: bool
    center_xy: tuple[float, float] | None = None
    radius_px: float = 0.0
    circularity: float = 0.0


def _circularity(contour: np.ndarray) -> float:
    area = cv2.contourArea(contour)
    perimeter = cv2.arcLength(contour, True)
    if perimeter <= 1e-6:
        return 0.0
    return float(4.0 * np.pi * area / (perimeter * perimeter))


class RingDetector:
    """双段 HSV 红环检测器。"""

    def __init__(self, cfg: RedRingHSVConfig | None = None):
        self.cfg = cfg or RedRingHSVConfig()
        k = max(1, int(self.cfg.morph_kernel) | 1)  # 强制奇数
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))

    def detect(self, frame: np.ndarray | None) -> RingDetection:
        if frame is None or getattr(frame, "size", 0) == 0:
            return RingDetection(found=False)
        c = self.cfg
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        lower1 = np.array([c.h1_low, c.s_low, c.v_low], dtype=np.uint8)
        upper1 = np.array([c.h1_high, 255, 255], dtype=np.uint8)
        lower2 = np.array([c.h2_low, c.s_low, c.v_low], dtype=np.uint8)
        upper2 = np.array([c.h2_high, 255, 255], dtype=np.uint8)
        mask = cv2.bitwise_or(cv2.inRange(hsv, lower1, upper1),
                              cv2.inRange(hsv, lower2, upper2))

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        best: RingDetection = RingDetection(found=False)
        best_area = 1.0
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area <= best_area:
                continue
            circ = _circularity(cnt)
            if circ < c.min_circularity:
                continue
            (cx, cy), radius = cv2.minEnclosingCircle(cnt)
            if not (c.min_radius_px <= radius <= c.max_radius_px):
                continue
            best_area = area
            best = RingDetection(found=True,
                                 center_xy=(float(cx), float(cy)),
                                 radius_px=float(radius),
                                 circularity=circ)
        return best

    def annotate(self, frame: np.ndarray, det: RingDetection) -> np.ndarray:
        """调试叠加层：绿色圆环 + 中心点 + R/C 文本。"""
        out = frame.copy()
        if not det.found or det.center_xy is None:
            return out
        cx, cy = det.center_xy
        cv2.circle(out, (int(cx), int(cy)), int(det.radius_px), (0, 255, 0), 2)
        cv2.circle(out, (int(cx), int(cy)), 3, (0, 0, 255), -1)
        cv2.putText(out, f"R={det.radius_px:.0f} C={det.circularity:.2f}",
                    (int(cx) + 8, int(cy) - 8), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 255, 0), 1, cv2.LINE_AA)
        return out
