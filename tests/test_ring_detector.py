"""test_ring_detector.py —— 红环双段 HSV 检测"""
import numpy as np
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
