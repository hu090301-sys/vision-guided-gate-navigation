"""
visual_servo.py —— 基于位置的视觉伺服 (Position-Based Visual Servoing)

输入：环心相对机体的位置 + 环面法向（来自 PnP）
输出：机体坐标系速度指令 (vx, vy, vz, yaw_rate)

控制律：
    vx = kp_xy * (x_error)     # 前向：飞到环心前 standoff 处
    vy = kp_xy * y_error       # 横向：对准环心中线
    vz = kp_z  * z_error       # 垂直：对准环心高度
    yaw_rate = kp_yaw * angle_to_gate

所有输出都做限幅和死区处理，避免指令突变导致飞控内环振荡。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from perception.pose_estimator import GatePose


@dataclass
class VelocityCommand:
    """机体系速度指令。FRD：vx 前, vy 右, vz 下；yaw_rate 正为顺时针。"""

    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0

    def clip(self, max_xy: float, max_z: float, max_yaw: float) -> "VelocityCommand":
        """限幅，返回 self 便于链式调用。"""
        self.vx = float(np.clip(self.vx, -max_xy, max_xy))
        self.vy = float(np.clip(self.vy, -max_xy, max_xy))
        self.vz = float(np.clip(self.vz, -max_z, max_z))
        self.yaw_rate = float(np.clip(self.yaw_rate, -max_yaw, max_yaw))
        return self

    def as_list(self) -> list:
        return [self.vx, self.vy, self.vz, self.yaw_rate]


class VisualServo:
    """PBVS 控制器：环位姿 -> 速度指令。"""

    def __init__(self, cfg: dict):
        self.kp_xy = float(cfg["kp_xy"])
        self.kp_z = float(cfg["kp_z"])
        self.kp_yaw = float(cfg["kp_yaw"])
        self.max_xy = float(cfg["max_speed_xy"])
        self.max_z = float(cfg["max_speed_z"])
        self.max_yaw = float(cfg["max_yaw_rate"])
        self.deadband = float(cfg["deadband_m"])
        self.standoff = float(cfg["standoff_m"])

    # ------------------------------------------------------------------
    @staticmethod
    def _apply_deadband(value: float, band: float) -> float:
        return 0.0 if abs(value) < band else value

    # ------------------------------------------------------------------
    def approach(self, pose: GatePose) -> VelocityCommand:
        """
        接近模式：飞到环心前方 standoff 距离，同时对准高度与横向。

        position_body 是环心在机体系 (前,右,下) 的位置：
          - x>0 表示环在前方 -> 需要前进
          - y>0 表示环在右侧 -> 需要右移
          - z<0 表示环在上方 -> 需要上升（vz 为负即上升）
        """
        x, y, z = pose.position_body

        x_err = float(x) - self.standoff      # 前向：停在 standoff 处
        y_err = float(y)                      # 横向：对准中线
        z_err = float(z)                      # 垂直：对准环心高度

        # 偏航误差：环心在视野中的方位角
        yaw_err = np.arctan2(y, max(x, 1e-3))

        cmd = VelocityCommand(
            vx=self.kp_xy * self._apply_deadband(x_err, self.deadband),
            vy=self.kp_xy * self._apply_deadband(y_err, self.deadband),
            vz=self.kp_z * self._apply_deadband(z_err, self.deadband),
            yaw_rate=self.kp_yaw * yaw_err,
        )
        return cmd.clip(self.max_xy, self.max_z, self.max_yaw)

    # ------------------------------------------------------------------
    def align(self, pose: GatePose) -> VelocityCommand:
        """
        对准模式：距离已经很近，主要修正横向偏差与偏航，
        让机体轴线穿过环心并垂直于环面。
        """
        x, y, z = pose.position_body
        # 环面法向在机体系的横向分量越大，说明机体越没对准环面
        normal = pose.normal_body
        align_yaw = np.arctan2(normal[1], max(normal[0], 1e-3))

        cmd = VelocityCommand(
            vx=0.15,                                        # 缓慢前进
            vy=self.kp_xy * 0.5 * self._apply_deadband(y, self.deadband),
            vz=self.kp_z * 0.5 * self._apply_deadband(z, self.deadband),
            yaw_rate=self.kp_yaw * 0.8 * align_yaw,
        )
        return cmd.clip(self.max_xy, self.max_z, self.max_yaw)

    # ------------------------------------------------------------------
    def traverse(self) -> VelocityCommand:
        """穿越模式：直直加速穿过，不再修正。"""
        return VelocityCommand(
            vx=self.max_xy, vy=0.0, vz=0.0, yaw_rate=0.0
        )

    # ------------------------------------------------------------------
    def search(self, elapsed_s: float) -> VelocityCommand:
        """搜索模式：原地缓慢偏航扫描，找环。"""
        return VelocityCommand(
            vx=0.0, vy=0.0, vz=0.0,
            yaw_rate=0.5 * np.sin(elapsed_s * 0.5),
        )

    # ------------------------------------------------------------------
    @staticmethod
    def hover() -> VelocityCommand:
        """悬停 / 安全停速指令。"""
        return VelocityCommand()
