"""
gate_detector.py —— 基于颜色的圆环检测

管线：高斯模糊 -> HSV 阈值 -> 形态学开闭 -> 轮廓筛选 -> 最小外接椭圆拟合

设计要点：
1. 支持帧缩放提速，检测结果自动还原到原分辨率坐标；
2. 轮廓筛选同时用「面积」「圆度」「短轴长度」三重条件，抑制地面纹理/灯光误检；
3. 输出椭圆的四个 cardinal points（上下左右端点），供 PnP 使用 —— 比只用质心稳定得多。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np


@dataclass
class GateDetection:
    """单帧检测结果。所有坐标均为原图分辨率下的像素坐标。"""

    center: Tuple[float, float]          # 椭圆中心 (u, v)
    axes: Tuple[float, float]            # (长轴, 短轴) 像素
    angle: float                         # 椭圆旋转角（度）
    area: float                          # 轮廓面积（像素）
    circularity: float                   # 轮廓圆度 0~1
    box_points: np.ndarray               # 4x2 浮点，椭圆四个端点 [右, 下, 左, 上]
    confidence: float = 0.0              # 综合置信度 0~1（面积+圆度）

    @property
    def valid(self) -> bool:
        return self.area > 0 and self.axes[1] > 0


class GateDetector:
    """HSV 颜色分割 + 轮廓筛选 + 椭圆拟合的圆环检测器。"""

    def __init__(self, cfg: dict):
        """
        Parameters
        ----------
        cfg : dict
            配置字典中 `detection` 一节。
        """
        self.lower = np.array(cfg["hsv_lower"], dtype=np.uint8)
        self.upper = np.array(cfg["hsv_upper"], dtype=np.uint8)
        self.kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE,
            (int(cfg["morph_kernel"]), int(cfg["morph_kernel"])),
        )
        self.min_area = float(cfg["min_contour_area"])
        self.min_circularity = float(cfg["min_circularity"])
        self.min_minor_axis = float(cfg["min_minor_axis"])
        self.scale = float(cfg.get("frame_scale", 1.0))
        if not (0 < self.scale <= 1.0):
            raise ValueError("frame_scale 必须在 (0, 1] 区间")

        self._last_mask: Optional[np.ndarray] = None

    # ------------------------------------------------------------------
    @staticmethod
    def _circularity(contour: np.ndarray) -> float:
        """4πA/P²，圆为 1，越细长越小。"""
        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, True)
        if perimeter <= 1e-6:
            return 0.0
        return float(4.0 * np.pi * area / (perimeter * perimeter))

    # ------------------------------------------------------------------
    def detect(self, image_bgr: np.ndarray) -> Optional[GateDetection]:
        """
        检测单帧中**最像环**的一个目标。

        Returns
        -------
        GateDetection or None —— 未检测到有效目标时返回 None。
        """
        h_orig, w_orig = image_bgr.shape[:2]

        # --- 缩放提速 ---
        if self.scale < 1.0:
            small = cv2.resize(image_bgr, None, fx=self.scale, fy=self.scale,
                               interpolation=cv2.INTER_AREA)
        else:
            small = image_bgr

        # --- 预处理 ---
        blurred = cv2.GaussianBlur(small, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)

        # 开运算去噪点，闭运算填小孔
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel, iterations=2)
        self._last_mask = mask

        # --- 找轮廓 ---
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        candidates: List[GateDetection] = []
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < self.min_area:
                continue
            circ = self._circularity(cnt)
            if circ < self.min_circularity:
                continue
            if len(cnt) < 5:
                continue

            ellipse = cv2.fitEllipse(cnt)           # ((cx,cy),(MA,ma),angle)
            (cx, cy), (ma, ma_minor), angle = ellipse
            if ma_minor < self.min_minor_axis:
                continue

            # 椭圆四个端点（缩放后坐标系）
            # 注意：OpenCV 椭圆 angle 是长轴方向，端点顺序 [右, 下, 左, 上] 需按 angle 旋转
            a = np.deg2rad(angle)
            major = ma / 2.0
            minor = ma_minor / 2.0
            dir_major = np.array([np.cos(a), np.sin(a)])
            dir_minor = np.array([-np.sin(a), np.cos(a)])
            c = np.array([cx, cy])
            pts_small = np.array([
                c + major * dir_major,
                c + minor * dir_minor,
                c - major * dir_major,
                c - minor * dir_minor,
            ], dtype=np.float32)

            # 还原到原图分辨率
            if self.scale < 1.0:
                c = c / self.scale
                pts_small = pts_small / self.scale
                ma /= self.scale
                ma_minor /= self.scale
                area /= (self.scale * self.scale)

            # 置信度：面积归一化 + 圆度
            area_score = min(area / (w_orig * h_orig) * 10.0, 1.0)
            confidence = 0.5 * area_score + 0.5 * circ

            candidates.append(GateDetection(
                center=(float(c[0]), float(c[1])),
                axes=(float(ma), float(ma_minor)),
                angle=float(angle),
                area=float(area),
                circularity=float(circ),
                box_points=pts_small.astype(np.float32),
                confidence=float(confidence),
            ))

        if not candidates:
            return None

        # 选置信度最高的；同分时选面积最大的（离得更近/更清晰）
        best = max(candidates, key=lambda d: (d.confidence, d.area))
        return best

    # ------------------------------------------------------------------
    @property
    def last_mask(self) -> Optional[np.ndarray]:
        """调试用：最近一帧的二值掩码。"""
        return self._last_mask

    # ------------------------------------------------------------------
    def annotate(self, image_bgr: np.ndarray,
                 det: Optional[GateDetection]) -> np.ndarray:
        """在原图上画出检测结果，用于可视化/录屏。"""
        out = image_bgr.copy()
        if det is None:
            cv2.putText(out, "NO GATE", (20, 40), cv2.FONT_HERSHEY_SIMPLEX,
                        1.0, (0, 0, 255), 2)
            return out

        pts = det.box_points.astype(int)
        for i in range(4):
            cv2.line(out, tuple(pts[i]), tuple(pts[(i + 1) % 4]),
                     (0, 255, 0), 2)
        cv2.circle(out, tuple(int(v) for v in det.center), 5,
                   (0, 0, 255), -1)
        cv2.putText(out, f"gate c={det.confidence:.2f} a={det.axes[0]:.0f}",
                    (20, 40), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (0, 255, 0), 2)
        return out
