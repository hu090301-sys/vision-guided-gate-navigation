"""test_sim_camera.py —— 按位姿渲染的相机：投影解析、方向符号与闭环依赖

方向符号是闭环能不能收敛的最低保障：符号反了闭环会发散。
这里用解析针孔模型逐项核对，不靠"看起来对不对"。
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from mission.sitl_mission import SitlMission, SitlMissionParams, SitlMissionState
from src.sim_camera import PoseCamera, RingWorld, body_to_ned_matrix
from src.visual_servo import VisualServoController
from vision.ring_detector import RingDetector

RING = (3.0, 1.0, -1.0)  # 前方 3 m、右侧 1 m、比相机（z≈−1.5）低 0.5 m
IDENTITY_Q = (1.0, 0.0, 0.0, 0.0)


def _camera(pos=(0.0, 0.0, 0.0), q=IDENTITY_Q):
    return PoseCamera(lambda: (pos, q), ring=RingWorld(center_xyz=RING))


def _yaw_quat(deg: float):
    h = math.radians(deg) / 2.0
    return (math.cos(h), 0.0, 0.0, math.sin(h))


# ---- 旋转矩阵 ----

def test_identity_quaternion_matrix():
    assert body_to_ned_matrix(IDENTITY_Q).tolist() == [[1, 0, 0], [0, 1, 0], [0, 0, 1]]


def test_degenerate_quaternion_does_not_explode():
    assert body_to_ned_matrix((0, 0, 0, 0)).tolist() == [[1, 0, 0], [0, 1, 0], [0, 0, 1]]


def test_yaw90_maps_body_forward_to_ned_east():
    """机头朝东（yaw=90°）：机体 +x 对应世界 +y。"""
    r = body_to_ned_matrix(_yaw_quat(90.0))
    fwd = r @ [1.0, 0.0, 0.0]
    assert fwd == pytest.approx([0.0, 1.0, 0.0], abs=1e-9)


# ---- 投影解析核对 ----

def test_ring_center_projects_to_analytic_pinhole_position():
    cam = _camera()
    proj = cam.project_point(RING, (0, 0, 0), IDENTITY_Q)
    assert proj is not None
    u, v, depth = proj
    assert depth == pytest.approx(3.0)
    assert u == pytest.approx(320.0 + 554.0 * 1.0 / 3.0)
    assert v == pytest.approx(240.0 + 554.0 * (-1.0) / 3.0)


def test_ring_projected_extent_matches_fx_r_over_depth():
    """正对时机体系里环半径 0.5 m → 像素半径 fx*r/z = 34.625 px。"""
    cam = _camera()
    center, contour = cam.ring_pixels((0, 0, 0), IDENTITY_Q)
    assert center is not None
    us = [p[0] for p in contour]
    vs = [p[1] for p in contour]
    assert (max(us) - min(us)) / 2.0 == pytest.approx(554.0 * 0.5 / 3.0, abs=0.5)
    assert (max(vs) - min(vs)) / 2.0 == pytest.approx(554.0 * 0.5 / 3.0, abs=0.5)


# ---- 相机安装偏移 ----

def test_camera_offset_moves_the_optical_centre_forward():
    """相机前置 0.5 m → 深度少 0.5 m，横向像素按新深度变大。"""
    cam = PoseCamera(lambda: ((0, 0, 0), IDENTITY_Q),
                     ring=RingWorld(center_xyz=RING),
                     camera_offset_body_xyz=(0.5, 0.0, 0.0))
    u, _, depth = cam.project_point(RING, (0, 0, 0), IDENTITY_Q)
    assert depth == pytest.approx(2.5)
    assert u == pytest.approx(320.0 + 554.0 * 1.0 / 2.5)


def test_camera_offset_is_expressed_in_the_body_frame():
    """机头朝东时，机体系 +x 的偏移落在世界 +y 上。"""
    q = _yaw_quat(90.0)
    cam = PoseCamera(lambda: ((0, 0, 0), q),
                     ring=RingWorld(center_xyz=RING),
                     camera_offset_body_xyz=(0.5, 0.0, 0.0))
    cam_pos = cam.camera_position_ned((0, 0, 0), q)
    assert cam_pos == pytest.approx([0.0, 0.5, 0.0], abs=1e-9)


def test_zero_offset_keeps_the_committed_runs_reproducible():
    """默认偏移为 0 时，投影与入库运行用的完全一致。"""
    a = _camera().project_point(RING, (0, 0, 0), IDENTITY_Q)
    b = PoseCamera(lambda: ((0, 0, 0), IDENTITY_Q),
                   ring=RingWorld(center_xyz=RING),
                   camera_offset_body_xyz=(0.0, 0.0, 0.0)
                   ).project_point(RING, (0, 0, 0), IDENTITY_Q)
    assert a == b


def test_point_behind_camera_is_not_projected():
    cam = _camera()
    assert cam.project_point((-3.0, 1.0, -1.0), (0, 0, 0), IDENTITY_Q) is None


# ---- 方向符号（闭环符号正确的最低保障）----

def test_vehicle_moves_left_ring_moves_right():
    """机体左移（−y）→ 环在画面里右移（u 增大）。"""
    base = _camera().project_point(RING, (0, 0, 0), IDENTITY_Q)[0]
    moved = _camera(pos=(0, -1, 0)).project_point(RING, (0, -1, 0), IDENTITY_Q)[0]
    assert moved > base


def test_vehicle_yaws_right_ring_moves_left():
    """机头右转（yaw 增大）→ 环向画面左侧移（u 减小）。"""
    base = _camera().project_point(RING, (0, 0, 0), IDENTITY_Q)[0]
    q = _yaw_quat(30.0)
    moved = _camera(q=q).project_point(RING, (0, 0, 0), q)[0]
    assert moved < base


def test_vehicle_climbs_ring_moves_down():
    """飞机上升（NED z 减小）→ 环在画面里下移（v 增大）。"""
    base = _camera().project_point(RING, (0, 0, 0), IDENTITY_Q)[1]
    pos = (0, 0, -1.0)
    moved = _camera(pos=pos).project_point(RING, pos, IDENTITY_Q)[1]
    assert moved > base


# ---- 视场边界 ----

def test_ring_out_of_view_is_not_detected():
    """环在相机后方 → 画面全黑 → 检测器未检出。"""
    behind = (-3.0, 1.0, -1.0)
    cam = PoseCamera(lambda: ((0, 0, 0), IDENTITY_Q), ring=RingWorld(center_xyz=behind))
    frame = cam.get_frame()
    det = RingDetector().detect(frame)
    assert det.found is False


def test_release_stops_frame_generation():
    cam = _camera()
    cam.release()
    with pytest.raises(RuntimeError):
        cam.get_frame()


def test_pose_provider_is_called_every_frame_not_frozen_at_creation():
    """位姿必须在每帧重新读取；把快照定死会让相机退化成脚本合成器。"""
    calls = []

    def provider():
        calls.append(len(calls))
        return ((0.0, 0.0, -1.5), IDENTITY_Q)

    cam = PoseCamera(provider, ring=RingWorld(center_xyz=RING))
    cam.get_frame()
    cam.get_frame()
    cam.get_frame()
    assert calls == [0, 1, 2], "每帧都应重新取一次位姿"


# ---- 冻结位姿不收敛：与 MockCamera 的本质区别 ----

class _FrozenController:
    def __init__(self):
        self.telemetry = SimpleNamespace(connected=True, armed=True, rel_alt_m=1.5)
        self.velocities = []

    def send_velocity_body(self, vx, vy, vz, vyaw):
        self.velocities.append((vx, vy, vz, vyaw))
        return True

    def land(self):
        return True

    def release(self):
        pass


def test_frozen_pose_cannot_converge_align_by_feedback():
    """位姿冻结 → 误差恒定 → 对准只能靠超时离开，不能靠进容差。

    MockCamera 在同样的冻结下画面会自己向中心挪，因而会收敛；
    这个相机不会——这正是它能检验闭环的原因。
    """
    ctl = _FrozenController()
    cam = PoseCamera(lambda: ((0.0, 0.0, -1.5), IDENTITY_Q),
                     ring=RingWorld(center_xyz=RING))
    now = [0.0]
    mission = SitlMission(
        ctl, cam, VisualServoController(),
        SitlMissionParams(align_timeout_s=2.0, align_consecutive_frames=5),
        clock=lambda: now[0])
    mission.state = SitlMissionState.ALIGN_RING
    mission._state_since = 0.0
    mission.path = ["ALIGN_RING"]

    for _ in range(200):
        now[0] += 1.0 / 15.0
        mission.step()
        if mission.state != SitlMissionState.ALIGN_RING:
            break

    assert mission.state == SitlMissionState.PASS_RING, "超时降级，不是收敛"
    assert mission._align_streak == 0, "位姿没动，误差不可能进容差"
    assert len(ctl.velocities) > 0, "确实下发了速度指令，但画面不跟着变"


# ---- 用新相机复现轴映射疑点（改控制律之前固定当时的行为）----

class _KinematicController:
    """把机体速度按 y 角积分成世界位置，构成最小闭环。"""

    def __init__(self, dt: float = 1.0 / 15.0):
        self.dt = dt
        self.pos = [0.0, 0.0, -1.5]
        self.yaw = 0.0
        self.telemetry = SimpleNamespace(connected=True, armed=True, rel_alt_m=1.5)

    def send_velocity_body(self, vx, vy, vz, vyaw):
        q = _yaw_quat(math.degrees(self.yaw))
        body = [vx, vy, vz, 0.0]
        xyz = body_to_ned_matrix(q) @ body[:3]
        for i in range(3):
            self.pos[i] += xyz[i] * self.dt
        self.yaw += vyaw * self.dt
        return True

    def land(self):
        return True

    def release(self):
        pass

    @property
    def pose(self):
        return (tuple(self.pos), _yaw_quat(math.degrees(self.yaw)))


def _errors_from_pose(pose):
    cam = PoseCamera(lambda: pose, ring=RingWorld(center_xyz=RING))
    det = RingDetector().detect(cam.get_frame())
    if not det.found:
        return None
    u, v = det.center_xy
    return (u - 320.0, v - 240.0)


def test_align_converges_with_correct_axis_mapping():
    """修复后：带纵向偏置时，对准应靠误差进容差离开，而不是超时。

    正确的物理映射（相机光轴 = 机体 +x，图像 +u 右、+v 下，机体 z 向下）：
      ex（环偏右）→ vy（机体右移）
      ey（环偏下）→ vz（机体下移）
      vx：常量前馈；vyaw：不再由 ex 驱动（平移已能对准，转身会带偏光轴）
    """
    from src.visual_servo import VisualServoConfig

    ctl = _KinematicController()
    servo = VisualServoController(VisualServoConfig(align_forward_vel=0.0))
    cam = PoseCamera(lambda: ctl.pose, ring=RingWorld(center_xyz=RING))
    now = [0.0]
    params = SitlMissionParams(align_timeout_s=20.0, align_consecutive_frames=5)
    mission = SitlMission(ctl, cam, servo, params, clock=lambda: now[0])
    mission.state = SitlMissionState.ALIGN_RING
    mission._state_since = 0.0
    mission.path = ["ALIGN_RING"]

    first_err = _errors_from_pose(ctl.pose)
    assert first_err is not None and abs(first_err[1]) > 25.0, "初始就该带纵向偏置"

    for _ in range(300):  # 20 s @ 15 Hz
        now[0] += 1.0 / 15.0
        mission.step()
        if mission.state != SitlMissionState.ALIGN_RING:
            break

    assert mission.state == SitlMissionState.PASS_RING
    assert now[0] < params.align_timeout_s, "必须靠进容差离开，不能靠超时"
    assert mission._align_streak >= params.align_consecutive_frames


def test_compute_velocity_maps_vertical_error_to_vz_not_vy():
    """轴映射的契约测试：ey 只进 vz，ex 只进 vy，vyaw 与 ex 无关。"""
    from src.visual_servo import VisualServoConfig

    servo = VisualServoController(VisualServoConfig(align_forward_vel=0.0))

    vx, vy, vz, vyaw = servo.compute_velocity(0.0, 100.0, 1.0 / 15.0, phase="align")
    assert vz > 0.1, "环在画面下方（ey>0）→ 机体向下（vz>0）"
    assert abs(vy) < 1e-9, "纵向误差不该再驱动横向平移"

    servo.reset()
    vx2, vy2, vz2, vyaw2 = servo.compute_velocity(100.0, 0.0, 1.0 / 15.0, phase="align")
    assert vy2 > 0.1, "环在画面右侧（ex>0）→ 机体向右（vy>0）"
    assert abs(vz2) < 1e-9, "横向误差不该驱动垂直速度"
    assert abs(vyaw2) < 1e-9, "vyaw 不再由 ex 驱动"
