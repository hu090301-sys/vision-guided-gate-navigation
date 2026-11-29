"""
pose_estimator.py —— 单目圆环 PnP 位姿估计

用检测到的椭圆四个端点 + 已知的环实际半径，通过 cv2.solvePnP 解算
环心在**相机坐标系**下的 3D 位置和环面朝向，再变换到机体 NED 坐标系。

坐标系约定
----------
- 相机坐标系：X 右、Y 下、Z 前（标准针孔模型）
- 机体坐标系：X 前、Y 右、Z 下（ArduPilot / MAVLink FRD↔NED 惯例）
- NED 导航系：X 北、Y 东、Z 下

solvePnP 的二义性：单个平面圆可能解出前后两个位置。这里用
「Z 必须为正（环在相机前方）」和「深度在合理范围内」两条先验来消解。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np

from .gate_detector import GateDetection


@dataclass
class GatePose:
    """环相对机体的位姿估计结果。"""

    # 环心在机体坐标系的位置 (m)，FRD：前、右、下
    position_body: np.ndarray
    # 环心在 NED 导航系的位置 (m)；仅有姿态遥测时才有意义
    position_ned: Optional[np.ndarray]
    # 环面法向量在机体坐标系的单位向量
    normal_body: np.ndarray
    # 到环心的欧氏距离 (m)
    distance: float
    # 重投影误差（像素），越小越可信
    reprojection_error: float

    @property
    def valid(self) -> bool:
        return bool(np.all(np.isfinite(self.position_body))) and self.distance > 0


class PoseEstimator:
    """用 solvePnP 从单帧检测估计环的 3D 位姿。"""

    def __init__(self, cfg: dict, gate_cfg: dict):
        """
        Parameters
        ----------
        cfg : dict
            `camera` 一节配置。
        gate_cfg : dict
            `gate` 一节配置。
        """
        self.fx = float(cfg["fx"])
        self.fy = float(cfg["fy"])
        self.cx = float(cfg["cx"])
        self.cy = float(cfg["cy"])
        self.radius = float(gate_cfg["radius_m"])

        self.camera_matrix = np.array([
            [self.fx, 0.0, self.cx],
            [0.0, self.fy, self.cy],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)

        self.distortion = np.array(cfg.get("distortion", [0, 0, 0, 0, 0]),
                                   dtype=np.float64)

        # 相机在机体系的偏移与俯仰
        self.cam_offset = np.array(cfg.get("cam_offset_body", [0, 0, 0]),
                                   dtype=np.float64)
        self.cam_pitch = float(cfg.get("cam_pitch_down_rad", 0.0))

        # 环平面上的 3D 点：与 box_points 顺序 [右, 下, 左, 上] 对应
        # 环在自身平面内，Z=0
        r = self.radius
        self.object_points = np.array([
            [r, 0.0, 0.0],
            [0.0, r, 0.0],
            [-r, 0.0, 0.0],
            [0.0, -r, 0.0],
        ], dtype=np.float64)

        # 相机 -> 机体 (FRD) 的旋转
        # 标准针孔相机系：X右, Y下, Z前
        # 机体 FRD 系：    X前, Y右, Z下
        # 因此基础变换是坐标轴置换：(x_c,y_c,z_c) -> (z_c, x_c, y_c)
        R_perm = np.array([
            [0.0, 0.0, 1.0],   # body_x(前) = cam_z(前)
            [1.0, 0.0, 0.0],   # body_y(右) = cam_x(右)
            [0.0, 1.0, 0.0],   # body_z(下) = cam_y(下)
        ], dtype=np.float64)

        # 相机下倾 pitch（绕机体右轴）。FRD 中 Z 向下，
        # 让"正前方"的点向下偏需用 -pitch。
        cp, sp = np.cos(self.cam_pitch), np.sin(self.cam_pitch)
        R_tilt = np.array([
            [cp, 0.0, -sp],
            [0.0, 1.0, 0.0],
            [sp, 0.0, cp],
        ], dtype=np.float64)

        self.R_cam_to_body = R_tilt @ R_perm

    # ------------------------------------------------------------------
    def estimate(self, det: GateDetection,
                 attitude_quaternion: Optional[np.ndarray] = None) -> Optional[GatePose]:
        """
        从检测结果估计环位姿。

        Parameters
        ----------
        det : GateDetection
            检测器输出，box_points 顺序必须为 [右, 下, 左, 上]。
        attitude_quaternion : np.ndarray, optional
            机体四元数 [w, x, y, z]，用于把位置转到 NED。
            不提供时 position_ned 为 None。

        Returns
        -------
        GatePose or None —— PnP 失败或解不满足先验时返回 None。
        """
        image_points = det.box_points.astype(np.float64)

        ok, rvec, tvec = cv2.solvePnP(
            self.object_points, image_points,
            self.camera_matrix, self.distortion,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not ok:
            return None

        # --- 消解二义性：环必须在相机前方（相机系 Z>0） ---
        if tvec[2, 0] <= 0:
            # PnP 可能给出环在相机后方的镜像解。翻转 180° 使 Z 变正：
            # 绕 X 轴转 π 会让 (Y,Z) 同时取反，正好把 tvec 翻到前方。
            flip = np.array([[1.0, 0.0, 0.0],
                             [0.0, -1.0, 0.0],
                             [0.0, 0.0, -1.0]])
            R_flip, _ = cv2.Rodrigues(flip)
            rvec, _ = cv2.Rodrigues(R_flip @ cv2.Rodrigues(rvec)[0])
            tvec = flip @ tvec
            if tvec[2, 0] <= 0:
                return None

        # 深度合理性：0.1m ~ 20m
        depth = float(tvec[2, 0])
        if not (0.1 < depth < 20.0):
            return None

        # --- 重投影误差 ---
        projected, _ = cv2.projectPoints(
            self.object_points, rvec, tvec,
            self.camera_matrix, self.distortion,
        )
        err = float(np.linalg.norm(projected.reshape(-1, 2) -
                                   image_points, axis=1).mean())
        if err > 30.0:   # 像素，滤掉拟合很差的帧
            return None

        # --- 相机系 -> 机体系 ---
        # tvec 是环心在相机系的坐标；先加俯仰旋转，再加安装偏移
        t_cam = tvec.reshape(3)
        t_body_rot = self.R_cam_to_body @ t_cam
        # 相机装在机体前方/上方：环在相机系的位置要加上相机相对机体的偏移的逆
        position_body = t_body_rot + self.cam_offset

        R_cam, _ = cv2.Rodrigues(rvec)
        R_body = self.R_cam_to_body @ R_cam
        # 环平面法向 = 环自身 +Z 轴在机体系的表示
        normal_body = (R_body @ np.array([0.0, 0.0, 1.0]))
        normal_body /= np.linalg.norm(normal_body)

        # --- 机体系 -> NED（如有姿态） ---
        position_ned = None
        if attitude_quaternion is not None:
            q = np.asarray(attitude_quaternion, dtype=np.float64)
            R_ned_to_body = self._quat_to_rotation_matrix(q)
            # R_ned_to_body 把 NED 向量转到机体；逆变换把机体向量转回 NED
            position_ned = R_ned_to_body.T @ position_body

        distance = float(np.linalg.norm(position_body))
        return GatePose(
            position_body=position_body,
            position_ned=position_ned,
            normal_body=normal_body,
            distance=distance,
            reprojection_error=err,
        )

    # ------------------------------------------------------------------
    @staticmethod
    def _quat_to_rotation_matrix(q: np.ndarray) -> np.ndarray:
        """四元数 [w,x,y,z] -> 旋转矩阵（把 NED 向量转到机体 FRD）。"""
        w, x, y, z = q
        n = np.sqrt(w * w + x * x + y * y + z * z)
        if n < 1e-9:
            return np.eye(3)
        w, x, y, z = w / n, x / n, y / n, z / n
        return np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ], dtype=np.float64)
