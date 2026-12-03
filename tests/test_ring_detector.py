"""test_ring_detector.py —— 红环双段 HSV 检测"""
import numpy as np
from scripts.generate_test_gate import RING_COLOR_ORANGE_BGR, make_gate_image
from vision.ring_detector import RingDetector


def test_double_hue_window_detects_red():
    """红色跨越 0/180 边界，双段窗口必须能检测到环。"""
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    # 深红 (H≈175) 与亮红 (H≈5) 两段都画
    import cv2
    cv2.circle(frame, (200, 240), 60, (0, 0, 200), 20, cv2.LINE_AA)   # 深红
    cv2.circle(frame, (450, 240), 60, (0, 0, 255), 20, cv2.LINE_AA)   # 亮红
    det = RingDetector().detect(frame)
    assert det.found
    assert det.radius_px > 0


def test_generated_gate_fixture_is_detectable():
    """生成的测试素材必须能被主栈检测器检出。

    这条守的是"素材↔检测器"一致性：素材曾画橙环（早期栈的目标色），
    主栈红环检测器在自家素材上 0% 命中，单测全绿却无人发现。
    谁改了环色或改了 HSV 窗口，这里都会红。
    """
    det = RingDetector().detect(make_gate_image())
    assert det.found, "测试素材与检测器颜色目标已脱节"
    assert det.radius_px > 0


def test_orange_fixture_is_not_mistaken_for_red():
    """橙色素材不该被红环检测器误检——颜色契约要明确。"""
    det = RingDetector().detect(
        make_gate_image(color=RING_COLOR_ORANGE_BGR))
    assert not det.found
