"""
camera_factory.py —— 相机工厂

按 vision.camera.mode 分发：mock / video / world / usb / csi / auto / orbbec；
其他模式抛 ValueError。

world 模式需要注入位姿源（pose_provider），由 main.py 从 SitlController 取得。
"""

from __future__ import annotations

from collections.abc import Callable

from .camera import Camera, MockCamera, VideoCamera
from .camera_real import OrbbecCamera, OrbbecConfig, RealCamera, RealCameraConfig
from .sim_camera import PoseCamera, RingWorld


def create_camera(mode: str, cfg: dict | None = None,
                  pose_provider: Callable | None = None) -> Camera:
    """按 mode 创建相机实例。cfg 为 vision.camera 一节配置。"""
    cfg = cfg or {}
    if mode == "world":
        if pose_provider is None:
            raise ValueError(
                "world camera requires a pose_provider (flight controller pose)")
        world = cfg.get("world", {})
        center = world.get("ring_center_xyz", (3.0, 1.0, -1.0))
        offset = world.get("camera_offset_body_xyz", (0.0, 0.0, 0.0))
        return PoseCamera(
            pose_provider=pose_provider,
            width=int(cfg.get("width", 640)),
            height=int(cfg.get("height", 480)),
            fx=float(world.get("fx", 554.0)),
            fy=float(world.get("fy", 554.0)),
            ring=RingWorld(
                center_xyz=tuple(float(v) for v in center),
                radius_m=float(world.get("ring_radius_m", 0.5)),
                tube_m=float(world.get("ring_tube_m", 0.04)),
            ),
            camera_offset_body_xyz=tuple(float(v) for v in offset),
        )
    if mode == "mock":
        return MockCamera(
            width=int(cfg.get("width", 640)),
            height=int(cfg.get("height", 480)),
        )
    if mode == "video":
        path = cfg.get("path") or cfg.get("video_path")
        if not path:
            raise ValueError(
                "video mode requires vision.camera.path (video file)")
        return VideoCamera(path, loop=bool(cfg.get("loop", True)))
    if mode in ("usb", "csi", "auto"):
        cam = RealCamera(RealCameraConfig(
            device_type=mode,
            index=int(cfg.get("index", 0)),
            width=int(cfg.get("width", 640)),
            height=int(cfg.get("height", 480)),
            fps=int(cfg.get("fps", 30)),
        ))
        cam.open()
        return cam
    if mode == "orbbec":
        o = cfg.get("orbbec", {})
        cam = OrbbecCamera(OrbbecConfig(
            device_id=o.get("device_id", ""),
            color_width=int(o.get("color_width", 640)),
            color_height=int(o.get("color_height", 480)),
            color_fps=int(o.get("color_fps", 30)),
            depth_width=int(o.get("depth_width", 640)),
            depth_height=int(o.get("depth_height", 480)),
            depth_fps=int(o.get("depth_fps", 30)),
        ))
        cam.open()
        return cam
    raise ValueError(f"unknown camera mode: {mode}")
