"""环检测与 PnP 位姿估计单元测试（合成图，无需硬件）。

本文件测的是**早期栈** perception/gate_detector，它的 HSV 目标是**橙环**
（见下方 DET_CFG 的 H∈[5,35]）。素材必须显式要橙色，否则会拿主栈的红环
素材去测橙色检测器——两代检测器目标颜色不同，共用一份素材会互相打架。
"""

import numpy as np
from perception.gate_detector import GateDetector
from perception.pose_estimator import PoseEstimator
from scripts.generate_test_gate import RING_COLOR_ORANGE_BGR, make_gate_image

DET_CFG = {
    "hsv_lower": [5, 120, 120],
    "hsv_upper": [35, 255, 255],
    "morph_kernel": 5,
    "min_contour_area": 300,
    "min_circularity": 0.65,
    "min_minor_axis": 10.0,
    "frame_scale": 1.0,
}

CAM_CFG = {
    "width": 640, "height": 480, "fps": 30,
    "fx": 554.26, "fy": 554.26, "cx": 320.0, "cy": 240.0,
    "distortion": [0, 0, 0, 0, 0],
    "cam_offset_body": [0.05, 0.0, -0.02],
    "cam_pitch_down_rad": 0.0,
}
GATE_CFG = {"radius_m": 0.5, "plane_normal_hint": [0, 0, 1]}


def test_detects_orange_gate():
    """合成橙色环应能被检测到，且中心接近图像中心。"""
    img = make_gate_image(640, 480, radius=120, center=(320, 240),
                          color=RING_COLOR_ORANGE_BGR)
    det = GateDetector(DET_CFG).detect(img)
    assert det is not None, "未检测到环"
    assert abs(det.center[0] - 320) < 15
    assert abs(det.center[1] - 240) < 15
    assert det.confidence > 0.5


def test_no_gate_on_empty_scene():
    """纯背景图不应误检。"""
    img = np.full((480, 640, 3), 30, dtype=np.uint8)
    det = GateDetector(DET_CFG).detect(img)
    assert det is None


def test_detection_scaled_frame():
    """帧缩放 0.5 后，检测坐标应还原到原分辨率。"""
    cfg = dict(DET_CFG)
    cfg["frame_scale"] = 0.5
    img = make_gate_image(640, 480, radius=120, center=(320, 240),
                          color=RING_COLOR_ORANGE_BGR)
    det = GateDetector(cfg).detect(img)
    assert det is not None
    assert abs(det.center[0] - 320) < 25   # 缩放带来少量误差


def test_pnp_pose_reasonable():
    """PnP 应解出正深度、距离合理的位姿。"""
    img = make_gate_image(640, 480, radius=120, center=(320, 240),
                          color=RING_COLOR_ORANGE_BGR)
    det = GateDetector(DET_CFG).detect(img)
    assert det is not None

    pose = PoseEstimator(CAM_CFG, GATE_CFG).estimate(det)
    assert pose is not None, "PnP 解算失败"
    assert pose.position_body[0] > 0, "环应在相机前方"
    assert 0.3 < pose.distance < 10.0
    assert pose.reprojection_error < 30.0
    assert np.isclose(np.linalg.norm(pose.normal_body), 1.0)
