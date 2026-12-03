"""
camera.py —— 相机 Protocol + MockCamera + VideoCamera

MockCamera：黑色背景 + 红色空心圆环（抗锯齿），圆环每帧向中心靠近 8 px，
模拟"无人机逐渐对准圆环"。release() 后 get_frame() 抛 RuntimeError。

VideoCamera：从视频文件取帧（可循环），用于把真实/录制画面接入闭环。
"""

from __future__ import annotations

from typing import Protocol

import cv2
import numpy as np


class Camera(Protocol):
    def get_frame(self) -> np.ndarray:
        """返回 BGR 帧，shape (H, W, 3)，dtype uint8。"""
        ...

    def release(self) -> None:
        ...


class MockCamera:
    """合成红色圆环的相机，无需硬件。"""

    def __init__(self, width: int = 640, height: int = 480,
                 move_step_px: float = 8.0):
        self.width = width
        self.height = height
        self.move_step = move_step_px
        self._released = False
        short = min(width, height)
        self.radius = int(short * 0.20)
        self.thickness = 18
        # 初始偏离中心约短边 15%
        self.cx = float(width / 2 + short * 0.15)
        self.cy = float(height / 2 - short * 0.15)

    def get_frame(self) -> np.ndarray:
        if self._released:
            raise RuntimeError("camera released")
        frame = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        cx, cy = int(self.cx), int(self.cy)
        cv2.circle(frame, (cx, cy), self.radius, (0, 0, 255),
                   self.thickness, cv2.LINE_AA)
        # 每帧向中心靠近
        dx = self.width / 2 - self.cx
        dy = self.height / 2 - self.cy
        dist = (dx * dx + dy * dy) ** 0.5
        if dist > 1e-3:
            step = min(self.move_step, dist)
            self.cx += dx / dist * step
            self.cy += dy / dist * step
        return frame

    def release(self) -> None:
        self._released = True


class VideoCamera:
    """从视频文件取帧的相机，可循环。

    把录制画面接入闭环而不需要硬件：感知走**真实图像**，
    后端仍可对接 SITL 或 Mock 飞控。这是"全 Mock"与"真机"之间
    缺的那一格验证——感知→控制整条链用真实像素跑通。
    """

    def __init__(self, path, loop: bool = True):
        self.path = str(path)
        self.loop = loop
        self._released = False
        self._cap = cv2.VideoCapture(self.path)
        if not self._cap.isOpened():
            raise RuntimeError(f"cannot open video: {self.path}")

    def get_frame(self) -> np.ndarray:
        if self._released:
            raise RuntimeError("camera released")
        ok, frame = self._cap.read()
        if not ok and self.loop:
            self._cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self._cap.read()
        if not ok:
            raise RuntimeError(f"cannot read frame from video: {self.path}")
        return frame

    def release(self) -> None:
        self._released = True
        self._cap.release()
