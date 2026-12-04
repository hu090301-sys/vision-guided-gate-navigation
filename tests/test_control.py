"""test_control.py —— PID / 视觉伺服"""
import math

import pytest
from src.pid_controller import PIDController, PIDGains
from src.visual_servo import VisualServoController

# ---- PIDController (10) ----

def test_pid_proportional_only():
    pid = PIDController(PIDGains(kp=2.0, ki=0, kd=0, output_limit=0))
    assert pid.compute(1.0, 0.1) == pytest.approx(2.0)

def test_pid_dt_clamp():
    pid = PIDController(PIDGains(kp=1.0, ki=0, kd=0, output_limit=0))
    assert pid.compute(1.0, 0.0) == pytest.approx(1.0)

def test_pid_integral_accumulates():
    pid = PIDController(PIDGains(kp=0, ki=1.0, kd=0, integral_limit=10, output_limit=0))
    pid.compute(1.0, 0.1)
    assert pid.compute(1.0, 0.1) == pytest.approx(0.2)

def test_pid_anti_windup():
    pid = PIDController(PIDGains(kp=0, ki=1.0, kd=0, integral_limit=0.5, output_limit=0))
    for _ in range(100):
        pid.compute(10.0, 0.1)
    assert pid.integral <= 0.5 + 1e-9

def test_pid_output_limit():
    pid = PIDController(PIDGains(kp=10.0, ki=0, kd=0, output_limit=1.5))
    assert abs(pid.compute(100.0, 0.1)) <= 1.5

def test_pid_derivative_first_call_zero():
    pid = PIDController(PIDGains(kp=0, ki=0, kd=1.0, output_limit=0))
    assert pid.compute(100.0, 0.01) == pytest.approx(0.0)

def test_pid_derivative_second_call():
    pid = PIDController(PIDGains(kp=0, ki=0, kd=1.0, output_limit=0, derivative_alpha=1.0))
    pid.compute(0.0, 0.01)
    assert pid.compute(1.0, 0.01) == pytest.approx(100.0)

def test_pid_derivative_lowpass():
    pid = PIDController(PIDGains(kp=0, ki=0, kd=1.0, output_limit=0, derivative_alpha=0.5))
    pid.compute(0.0, 0.01)
    assert pid.compute(1.0, 0.01) == pytest.approx(50.0)

def test_pid_reset_clears_state():
    pid = PIDController(PIDGains(kp=0, ki=1.0, kd=1.0, integral_limit=10, output_limit=0))
    pid.compute(5.0, 0.1)
    pid.reset()
    assert pid.integral == 0 and pid.prev_error is None

def test_pid_negative_error():
    pid = PIDController(PIDGains(kp=2.0, ki=0, kd=0, output_limit=0))
    assert pid.compute(-1.0, 0.1) == pytest.approx(-2.0)

# ---- VisualServoController (8) ----

def test_servo_normal_closed_loop():
    svc = VisualServoController()
    cmd = svc.compute_velocity(100.0, 0.0, 0.05, phase="align")
    assert cmd[0] > 0

def test_servo_deadzone_zero():
    svc = VisualServoController()
    cmd = svc.compute_velocity(svc.cfg.deadzone_px - 1, 0, 0.05, phase="align")
    assert cmd[0] == pytest.approx(svc.cfg.align_forward_vel)

def test_servo_blind_align_failsafe():
    svc = VisualServoController()
    assert svc.compute_velocity(0, 0, 0.05, ring_visible=False, phase="align") == (0, 0, 0, 0)

def test_servo_blind_pass_forward():
    """blind 穿环必须下发前飞速度。"""
    svc = VisualServoController()
    cmd = svc.compute_velocity(0, 0, 0.05, ring_visible=False, phase="pass")
    assert cmd[0] == pytest.approx(svc.cfg.pass_forward_vel)

def test_servo_blind_search_alt_hold():
    """blind 搜索必须输出高度保持 vz。"""
    svc = VisualServoController()
    cmd = svc.compute_velocity(0, 0, 0.05, alt_error=0.5,
                               ring_visible=False, phase="search")
    assert cmd[2] > 0

def test_servo_blind_search_no_alt_error():
    svc = VisualServoController()
    cmd = svc.compute_velocity(0, 0, 0.05, ring_visible=False, phase="search")
    assert cmd[2] == pytest.approx(0.0)

def test_servo_deadzone_no_derivative_kick():
    """进入死区瞬间不得有反向微分冲击。"""
    svc = VisualServoController()
    svc.compute_velocity(100.0, 0, 0.05, phase="align")
    cmd = svc.compute_velocity(5.0, 0, 0.05, phase="align")
    assert cmd[0] >= 0

def test_servo_output_saturation():
    svc = VisualServoController()
    cmd = svc.compute_velocity(100000.0, 100000.0, 0.05, phase="align")
    assert abs(cmd[0]) <= svc.cfg.max_vel_xy + 1e-6
    assert abs(cmd[1]) <= svc.cfg.max_vel_xy + 1e-6


def test_servo_vertical_axis_shares_the_lateral_scale():
    """垂直与横向同为"像素 → m/s"，同样 100 px 应给出同一量级的速度。

    两条通道共用过一个 PID 时，垂直 kp 是横向的 62 倍，100 px 直接顶到
    max_vel_z，SITL 里表现为 ±0.7 m 的高度极限环（ADR-14）。
    """
    lateral = VisualServoController().compute_velocity(100.0, 0.0, 0.05, phase="align")
    vertical = VisualServoController().compute_velocity(0.0, 100.0, 0.05, phase="align")
    assert abs(vertical[2]) == pytest.approx(abs(lateral[1]), rel=0.05)
    assert abs(vertical[2]) < 1.0 - 1e-3, "100 px 不应直接饱和到 max_vel_z"


def test_servo_alt_hold_still_uses_metre_scale():
    """搜索阶段的 alt_error 单位是米：1 m 误差要给到半速量级。

    这条守住另一个方向——不能为了让像素通道好看，把米通道的增益一起调小，
    否则搜索/丢目标时的高度保持只剩 8 mm/s。
    """
    svc = VisualServoController()
    cmd = svc.compute_velocity(0, 0, 0.05, alt_error=1.0,
                               ring_visible=False, phase="search")
    assert 0.4 < cmd[2] <= svc.cfg.max_vel_z

# ---- pixel_to_angle，参数化补足到 18 ----

@pytest.mark.parametrize("px", [0, 10, 50, 100])
def test_pixel_to_angle_finite(px):
    svc = VisualServoController()
    a = svc.pixel_to_angle(px)
    assert math.isfinite(a) and abs(a) < math.pi / 2
