"""
camera_real.py —— RealCamera（USB/CSI）+ OrbbecCamera

无硬件环境下这些类可导入，但实例化/open() 会调用真实设备接口。
OrbbecSDK 为可选依赖：未安装时导入不失败，open() 时给出明确提示。
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class RealCameraConfig:
    device_type: str = "usb"       # usb / csi / auto
    index: int = 0
    width: int = 640
    height: int = 480
    fps: int = 30
    auto_reconnect: bool = True
    read_timeout: float = 5.0
    max_retries: int = 3


class RealCamera:
    """OpenCV 通用 USB / 树莓派 CSI 相机，带自动重连。"""

    def __init__(self, cfg: RealCameraConfig | None = None):
        self.cfg = cfg or RealCameraConfig()
        self._cap: cv2.VideoCapture | None = None
        self._released = False
        self._stats = {"frames": 0, "reconnects": 0, "failures": 0}

    def open(self) -> None:
        cfg = self.cfg
        index = cfg.index
        if cfg.device_type == "csi":
            # picamera2 通过 GStreamer pipeline 接入时索引约定不同；
            # 这里保留 OpenCV 索引路径，具体管道由部署环境配置。
            pass
        self._cap = cv2.VideoCapture(index)
        if not self._cap.isOpened() and cfg.device_type == "auto":
            for i in range(1, 5):
                self._cap = cv2.VideoCapture(i)
                if self._cap.isOpened():
                    index = i
                    break
        if self._cap is None or not self._cap.isOpened():
            raise RuntimeError(f"cannot open camera index={index}")
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.height)
        self._cap.set(cv2.CAP_PROP_FPS, cfg.fps)

    def get_frame(self) -> np.ndarray:
        if self._released:
            raise RuntimeError("camera released")
        if self._cap is None:
            self.open()
        ok, frame = self._cap.read()
        if not ok and self.cfg.auto_reconnect:
            self._reconnect()
            ok, frame = self._cap.read()
        if not ok:
            self._stats["failures"] += 1
            raise RuntimeError("failed to read frame")
        self._stats["frames"] += 1
        return frame

    def _reconnect(self) -> None:
        self._stats["reconnects"] += 1
        if self._cap is not None:
            self._cap.release()
        time.sleep(0.2)
        self.open()

    def get_stats(self) -> dict:
        return dict(self._stats)

    def release(self) -> None:
        self._released = True
        if self._cap is not None:
            self._cap.release()
            self._cap = None


@dataclass
class OrbbecConfig:
    device_id: str = ""
    color_width: int = 640
    color_height: int = 480
    color_fps: int = 30
    depth_width: int = 640
    depth_height: int = 480
    depth_fps: int = 30
    auto_reconnect: bool = True
    max_retries: int = 3


class OrbbecCamera:
    """Orbbec Astra 系列 RGB-D 相机（彩色+深度双流）。

    OrbbecSDK 是可选依赖：未安装时 open() 抛 RuntimeError，
    但不影响模块导入与其它相机模式。
    """

    def __init__(self, cfg: OrbbecConfig | None = None):
        self.cfg = cfg or OrbbecConfig()
        self._pipeline = None
        self._released = False

    def _find_device_by_id(self):
        from libobsensor import Context  # 可选依赖
        ctx = Context()
        devices = ctx.query_devices()
        if self.cfg.device_id:
            for dev in devices:
                if dev.get_serial_number() == self.cfg.device_id:
                    return dev
            raise RuntimeError(f"Orbbec device not found: {self.cfg.device_id}")
        return devices[0] if devices else None

    def open(self) -> None:
        try:
            from libobsensor import Config, Pipeline
        except ImportError as exc:
            raise RuntimeError(
                "OrbbecSDK (libobsensor) not installed; "
                "use mock/usb camera mode instead"
            ) from exc
        cfg = self.cfg
        pipeline = Pipeline()
        config = Config()
        config.enable_video_stream()
        config.set_video_size(cfg.color_width, cfg.color_height, cfg.color_fps)
        config.enable_depth_stream()
        config.set_depth_size(cfg.depth_width, cfg.depth_height, cfg.depth_fps)
        pipeline.start(config)
        self._pipeline = pipeline

    def get_frame(self) -> np.ndarray:
        if self._released:
            raise RuntimeError("camera released")
        if self._pipeline is None:
            self.open()
        frames = self._pipeline.wait_for_frames()
        color = frames.get_color_frame()
        if color is None:
            raise RuntimeError("no color frame from Orbbec")
        return np.asarray(color.get_data())

    def release(self) -> None:
        self._released = True
        if self._pipeline is not None:
            self._pipeline.stop()
            self._pipeline = None


def list_available_cameras(max_index: int = 10) -> list[int]:
    """扫描可用摄像头索引。"""
    found = []
    for i in range(max_index):
        cap = cv2.VideoCapture(i)
        if cap.isOpened():
            found.append(i)
        cap.release()
    return found


def check_camera_works(index: int, frames: int = 5) -> bool:
    """读取 N 帧自检相机是否可用。"""
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        return False
    ok_all = True
    for _ in range(frames):
        ok, _ = cap.read()
        if not ok:
            ok_all = False
            break
    cap.release()
    return ok_all
