"""
visual_servo.py —— 视觉伺服：像素偏差 → 四轴速度指令

输出语义（MAV_FRAME_BODY_NED）：
    vx   前向速度  m/s  正=向前
    vy   右向速度  m/s  正=向右
    vz   垂直速度  m/s  正=向下
    vyaw 偏航角速  rad/s 正=顺时针

三个关键行为：
- 穿环阶段：ring_visible=False 不再返回全零，phase='pass' 时下发给
      前馈前飞速度（pass_forward_vel）；目标丢失与"主动穿环不依赖视觉"
      用 ring_visible 与 phase 两个参数区分。
- 搜索阶段：ring_visible=False 但提供 alt_error 与 phase='search' 时，
      仍输出高度保持 vz（不再空操作）。
- 死区微分冲击：进入死区瞬间复位 PID 微分/积分记忆，避免
      kd·(0−100)/dt 造成的反向饱和冲击。
"""

from __future__ import annotations

from dataclasses import dataclass

from .pid_controller import PIDController, PIDGains


@dataclass
class VisualServoConfig:
    fx: float = 500.0
    fy: float = 500.0
    max_vel_xy: float = 1.5
    max_vel_z: float = 1.0
    max_yaw_rate: float = 0.5
    align_forward_vel: float = 0.3
    pass_forward_vel: float = 1.0
    deadzone_px: float = 10.0
    converge_gain: float = 1.0
    # 允许在无视觉时按阶段下发前馈/高度保持
    allow_blind_pass: bool = True
    allow_blind_alt_hold: bool = True


class VisualServoController:
    """四路 PID 视觉伺服控制器。"""

    def __init__(self, cfg: VisualServoConfig | None = None):
        self.cfg = cfg or VisualServoConfig()
        c = self.cfg
        self.pid_x = PIDController(PIDGains(
            kp=0.008, ki=0.0001, kd=0.001,
            integral_limit=0.5, output_limit=c.max_vel_xy,
        ))
        self.pid_y = PIDController(PIDGains(
            kp=0.008, ki=0.0001, kd=0.001,
            integral_limit=0.5, output_limit=c.max_vel_xy,
        ))
        self.pid_yaw = PIDController(PIDGains(
            kp=0.002, ki=0.0, kd=0.0005,
            integral_limit=0.0, output_limit=c.max_yaw_rate,
        ))
        # 两个高度通道，输入量纲不同，不能共用一个 PID（见 ADR-14）：
        #   pid_alt  输入是米（搜索/丢失目标时的高度误差）；
        #   pid_vert 输入是像素（对准时画面里的 ey）。
        # 共用时 kp 只能迁就其中一个：取 0.5（米）让 1 px 误差就 0.5 m/s，
        # 任何超过死区的垂直误差都直接饱和；取 0.008（像素）又让 1 m 高度
        # 误差只输出 8 mm/s，高度保持失效。
        self.pid_alt = PIDController(PIDGains(
            kp=0.5, ki=0.05, kd=0.1,
            integral_limit=0.0, output_limit=c.max_vel_z,
        ))
        # 与 pid_x 同量纲、同增益：像素→m/s 的斜率与横向一致，
        # 1 m 横向/垂直偏差都对应约 1.5 m/s，不再出现单轴提前饱和。
        self.pid_vert = PIDController(PIDGains(
            kp=0.008, ki=0.0001, kd=0.001,
            integral_limit=0.5, output_limit=c.max_vel_z,
        ))
        self._deadzone_active = {"x": False, "y": False}

    def reset(self) -> None:
        for pid in (self.pid_x, self.pid_y, self.pid_yaw,
                    self.pid_alt, self.pid_vert):
            pid.reset()
        self._deadzone_active = {"x": False, "y": False}

    @staticmethod
    def _apply_deadzone(value: float, band: float) -> float:
        return 0.0 if abs(value) < band else value

    def pixel_to_angle(self, px: float) -> float:
        """小角度近似：像素偏差 → 弧度（预留角度控制接口）。"""
        import math
        return math.atan2(px, self.cfg.fx)

    def compute_velocity(self, ex: float, ey: float, dt: float,
                         alt_error: float = 0.0,
                         ring_visible: bool = True,
                         phase: str = "align") -> tuple[float, float, float, float]:
        """
        返回 (vx, vy, vz, vyaw)。

        误差进入死区时，若上一帧不在死区，复位对应 PID 的
        微分/积分记忆，避免误差突变产生微分冲击。
        """
        c = self.cfg

        # --- 死区处理 + 进入瞬间复位 ---
        in_x = abs(ex) < c.deadzone_px
        in_y = abs(ey) < c.deadzone_px
        if in_x and not self._deadzone_active["x"]:
            self.pid_x.reset()
            self.pid_yaw.reset()
        if in_y and not self._deadzone_active["y"]:
            self.pid_vert.reset()
        self._deadzone_active["x"] = in_x
        self._deadzone_active["y"] = in_y

        ex = self._apply_deadzone(ex, c.deadzone_px) * c.converge_gain
        ey = self._apply_deadzone(ey, c.deadzone_px) * c.converge_gain

        # --- 前馈速度（blind 阶段仍给前馈）---
        if phase == "pass":
            forward = c.pass_forward_vel
        elif phase == "align":
            forward = c.align_forward_vel
        else:  # search / 其它
            forward = 0.0

        # --- 无视觉时的分支 ---
        if not ring_visible:
            if phase == "pass" and c.allow_blind_pass:
                # 穿环中不依赖视觉，但要持续前飞
                return (forward, 0.0, 0.0, 0.0)
            if phase == "search" and c.allow_blind_alt_hold:
                # 搜索阶段保持高度：只输出 vz（这里是米，走 pid_alt）
                vz = max(-c.max_vel_z,
                         min(c.max_vel_z, self.pid_alt.compute(alt_error, dt)))
                return (0.0, 0.0, vz, 0.0)
            # 真正目标丢失（align 阶段）→ 失效安全，全零
            return (0.0, 0.0, 0.0, 0.0)

        # --- 正常闭环 ---
        # 轴映射（2026-12-04 由 world 相机 SITL 实测纠正，见 ADR-11）：
        # 相机光轴沿机体 +x，图像 +u 对应机体右(+y)、+v 对应机体下(+z)。
        # 因此 ex（环偏右）必须驱动 vy，ey（环偏下）必须驱动 vz。
        # 旧映射把 ex 接到 vx/vyaw、ey 接到 vy，导致 ey 没有消除通道：
        # world 相机下对准阶段 20 s 超时才离开，且从未真正穿过环。
        # 前向速度用常量前馈（由 phase 决定），不再由 ex 兼任。
        vx = forward
        vy = self.pid_x.compute(ex, dt)   # 横向像素误差 → 机体右向
        vz = self.pid_vert.compute(ey, dt)  # 纵向像素误差 → 机体向下（像素量纲）
        # 对准靠平移完成；vyaw 由 ex 驱动会在接近时把光轴甩偏，故停用。
        vyaw = 0.0

        vx = max(-c.max_vel_xy, min(c.max_vel_xy, vx))
        vy = max(-c.max_vel_xy, min(c.max_vel_xy, vy))
        vz = max(-c.max_vel_z, min(c.max_vel_z, vz))
        vyaw = max(-c.max_yaw_rate, min(c.max_yaw_rate, vyaw))
        return (vx, vy, vz, vyaw)
