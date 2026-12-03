"""
pid_controller.py —— 通用 PID 控制器

    P  = kp · e
    I  = ki · clamp(Σ(e·dt), ±integral_limit)
    D  = kd · LPF( (e − e_prev)/dt, α )
    u  = clamp(P + I + D, ±output_limit)

关键工程处理：
- dt 下限钳位（0.001 s）防除零；
- 积分限幅防 windup；
- 微分低通滤波抑制噪声放大；
- reset() 清空积分与微分记忆（用于死区进入时复位，避免速度跳变）。
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class PIDGains:
    kp: float = 0.008
    ki: float = 0.0001
    kd: float = 0.001
    integral_limit: float = 0.5
    output_limit: float = 1.5
    derivative_alpha: float = 1.0  # 1.0 = 不过滤；越小滤波越强


class PIDController:
    """带抗积分饱和、输出限幅与微分低通的 PID。"""

    def __init__(self, gains: PIDGains | None = None, **kwargs):
        if gains is None:
            gains = PIDGains(**kwargs)
        self.g = gains
        self.reset()

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_error: float | None = None
        self.prev_derivative = 0.0
        self.last_output = 0.0

    def compute(self, error: float, dt: float) -> float:
        dt = max(float(dt), 0.001)  # 防除零

        # 积分 + 抗饱和
        self.integral += error * dt
        if self.g.integral_limit > 0:
            self.integral = max(-self.g.integral_limit,
                                min(self.g.integral_limit, self.integral))
        i_term = self.g.ki * self.integral

        # 微分（首次调用无前值，微分取 0）
        d_raw = 0.0
        if self.prev_error is not None:
            d_raw = (error - self.prev_error) / dt
        alpha = min(1.0, max(0.0, self.g.derivative_alpha))
        derivative = alpha * d_raw + (1.0 - alpha) * self.prev_derivative
        self.prev_derivative = derivative
        self.prev_error = error

        p_term = self.g.kp * error
        d_term = self.g.kd * derivative
        out = p_term + i_term + d_term

        if self.g.output_limit > 0:
            out = max(-self.g.output_limit, min(self.g.output_limit, out))
        self.last_output = out
        return out
