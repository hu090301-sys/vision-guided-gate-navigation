"""
sim_camera.py —— 按飞行器位姿渲染环的仿真相机

与 MockCamera（每帧向中心挪 8 px）和 VideoCamera（按视频时间走）不同，
这个相机的画面由飞机在仿真里的**实际位姿**决定：环心从世界系（NED）
变换到机体系，再按针孔模型投影到像素。飞机不动，环在画面里就不动；
只有飞控真的移动，环才会在画面里移动。

坐标约定（与 src/visual_servo.py、src/mavlink_sitl.py 完全一致）：
- 世界系：NED，x 北、y 东、z 向下，单位 m；
- 机体系：x 前、y 右、z 下（MAV_FRAME_BODY_NED）；
- 相机光轴沿机体 +x，图像 +u 对应机体 +y（右），图像 +v 对应机体 +z（下）；
- 姿态四元数 q = (w, x, y, z) 是 body→NED，转到机体系用它的转置（共轭）。

这不是真实图像：它是针孔投影合成的，没有光照、纹理、镜头畸变。
它比 MockCamera 多验证了一件事——视觉伺服是不是一个真闭环。
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field

import cv2
import numpy as np

# (position_xyz_ned, quaternion_wxyz_body_to_ned)
Pose = tuple[Sequence[float], Sequence[float]]


def body_to_ned_matrix(q: Sequence[float]) -> np.ndarray:
    """四元数 (w,x,y,z) → 3×3 旋转矩阵（body → NED）。

    退化输入（全零、未归一化）返回单位阵，避免渲染线程里抛出
    异常把整个任务机带进 ABORT。
    """
    w, x, y, z = (float(v) for v in q)
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < 1e-9:
        return np.eye(3)
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


@dataclass
class RingWorld:
    """环在世界系（NED）里的位置与尺寸。

    默认值刻意带偏置：横向 +1.0 m（机体右侧），比相机高度低 0.5 m。
    若把这个纵向偏置去掉，对准阶段的轴映射疑点就被藏住了——
    环正好在相机高度上时 ey ≈ 0，永远不会调用到有问题的那条通道。

    前向 3.0 m 也是刻意的：0.04 m 管径在 3 m 处投影约 7 px，刚好越过
    检测器形态学（kernel 5、开闭各 2 次）的侵蚀阈值。这不是为了跑通
    端到端而调检测阈值，而是让物理尺寸真实的环在合理距离上可见。
    """
    center_xyz: tuple[float, float, float] = (3.0, 1.0, -1.0)
    radius_m: float = 0.5
    tube_m: float = 0.04


@dataclass
class PoseCamera:
    """针孔相机：环的画面位置完全由 pose_provider() 的位姿决定。

    camera_offset_body_xyz 是相机光心相对机体原点的位置（机体系，米）。
    默认 0 表示光心与机体重合——入库的三次穿环运行就是这个假设。
    真机把相机前置或抬高时填这个值，投影会跟着平移；只建模平移，
    不建模相机相对机体的俯仰/偏航安装角。
    """

    pose_provider: Callable[[], Pose]
    width: int = 640
    height: int = 480
    fx: float = 554.0   # 640 px / (2 tan 30°) ≈ 554，水平视场约 60°
    fy: float = 554.0
    ring: RingWorld = field(default_factory=RingWorld)
    camera_offset_body_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    samples: int = 48       # 环的圆采样点数，投影后自然成为透视椭圆
    min_stroke_px: int = 3  # 环管径远处的投影会小于 1 px，给检测器留可见宽度
    _released: bool = field(default=False, init=False, repr=False)

    @property
    def cx(self) -> float:
        return self.width / 2.0

    @property
    def cy(self) -> float:
        return self.height / 2.0

    def camera_position_ned(self, pos: Sequence[float],
                            q: Sequence[float]) -> np.ndarray:
        """光心在世界系（NED）里的位置：机体位置 + 机体系偏移转到世界系。"""
        offset = np.asarray(self.camera_offset_body_xyz, dtype=float)
        if not offset.any():
            return np.asarray(pos, dtype=float)
        return np.asarray(pos, dtype=float) + body_to_ned_matrix(q) @ offset

    def world_to_camera(self, point_xyz: Sequence[float], pos: Sequence[float],
                        q: Sequence[float]) -> np.ndarray:
        """世界系点 → 相机系（=机体系，两轴平行）向量。"""
        d_world = np.asarray(point_xyz, dtype=float) - self.camera_position_ned(pos, q)
        # body→NED 的矩阵是 R，世界向量转回机体要用 Rᵀ（正交阵即逆）
        return body_to_ned_matrix(q).T @ d_world

    def project_point(self, point_xyz: Sequence[float], pos: Sequence[float],
                      q: Sequence[float]) -> tuple[float, float, float] | None:
        """投影一个世界点，返回 (u_px, v_px, depth_m)；在相机后方返回 None。"""
        d = self.world_to_camera(point_xyz, pos, q)
        if d[0] <= 1e-3:  # 光轴后方或贴在镜头上，针孔模型无定义
            return None
        u = self.cx + self.fx * d[1] / d[0]
        v = self.cy + self.fy * d[2] / d[0]
        return (float(u), float(v), float(d[0]))

    def ring_pixels(self, pos: Sequence[float], q: Sequence[float]):
        """返回 (环心投影 (u,v,depth) 或 None, 环轮廓的像素点列表)。"""
        cx, cy, cz = self.ring.center_xyz
        r = self.ring.radius_m
        # 环平面垂直于世界 x 轴，飞机沿 +x 穿环
        contour = []
        for k in range(self.samples):
            theta = 2.0 * math.pi * k / self.samples
            p = (cx, cy + r * math.cos(theta), cz + r * math.sin(theta))
            proj = self.project_point(p, pos, q)
            if proj is not None:
                contour.append((proj[0], proj[1]))
        return self.project_point((cx, cy, cz), pos, q), contour

    def get_frame(self) -> np.ndarray:
        if self._released:
            raise RuntimeError("camera released")
        pos, q = self.pose_provider()
        center, contour = self.ring_pixels(pos, q)
        frame = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        if center is not None and len(contour) >= 3:
            depth = center[2]
            stroke = max(self.min_stroke_px,
                         int(round(self.fx * self.ring.tube_m / depth)))
            pts = np.asarray(contour, dtype=np.int32).reshape((-1, 1, 2))
            cv2.polylines(frame, [pts], True, (0, 0, 255), stroke, cv2.LINE_AA)
        return frame

    def release(self) -> None:
        self._released = True
