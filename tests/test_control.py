"""控制器与状态机逻辑测试。"""

import numpy as np

from control.state_machine import FlightState, NavigationStateMachine
from control.visual_servo import VisualServo
from perception.pose_estimator import GatePose

SERVO_CFG = {
    "kp_xy": 0.9, "kp_z": 0.8, "kp_yaw": 1.2,
    "max_speed_xy": 1.5, "max_speed_z": 0.8, "max_yaw_rate": 1.0,
    "deadband_m": 0.05, "standoff_m": 0.8,
}
FSM_CFG = {
    "search_yaw_rate": 0.6, "search_timeout_s": 30.0,
    "lost_target_grace_s": 0.3, "approach_dist_m": 3.0,
    "align_dist_m": 1.2, "traverse_dist_m": 0.35,
    "traverse_duration_s": 0.2, "total_timeout_s": 120.0,
}


def make_pose(x=5.0, y=0.0, z=0.0):
    return GatePose(
        position_body=np.array([x, y, z]),
        position_ned=None,
        normal_body=np.array([1.0, 0.0, 0.0]),
        distance=float(np.linalg.norm([x, y, z])),
        reprojection_error=2.0,
    )


def test_velocity_limits():
    """速度指令必须限幅。"""
    servo = VisualServo(SERVO_CFG)
    cmd = servo.approach(make_pose(x=100.0, y=100.0, z=100.0))
    assert abs(cmd.vx) <= 1.5 + 1e-6
    assert abs(cmd.vy) <= 1.5 + 1e-6
    assert abs(cmd.vz) <= 0.8 + 1e-6
    assert abs(cmd.yaw_rate) <= 1.0 + 1e-6


def test_approach_moves_forward():
    """环在前方时 vx 应为正（前进）。"""
    cmd = VisualServo(SERVO_CFG).approach(make_pose(x=5.0))
    assert cmd.vx > 0


def test_state_machine_transitions():
    """SEARCH -> APPROACH -> ALIGN -> TRAVERSE 的主链路。"""
    fsm = NavigationStateMachine(FSM_CFG, VisualServo(SERVO_CFG))
    assert fsm.ctx.state == FlightState.SEARCH

    fsm.update(make_pose(x=5.0))
    assert fsm.ctx.state == FlightState.APPROACH

    fsm.update(make_pose(x=1.0))
    assert fsm.ctx.state == FlightState.ALIGN

    fsm.update(make_pose(x=0.2))
    assert fsm.ctx.state == FlightState.TRAVERSE
