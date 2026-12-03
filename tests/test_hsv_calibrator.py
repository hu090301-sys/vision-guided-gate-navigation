"""test_hsv_calibrator.py —— HSV 校准器 / 6 预设 / 预设管理"""
import numpy as np
import pytest
from vision.hsv_calibrator import (
    BUILTIN_PROFILES,
    TRACKBAR_SPECS,
    HSVProfile,
    HSVProfileManager,
    apply_debug_overlay,
)
from vision.ring_detector import RingDetection


def test_builtin_profiles_count():
    assert len(BUILTIN_PROFILES) == 6

@pytest.mark.parametrize("name", list(BUILTIN_PROFILES))
def test_builtin_profile_loads(name, tmp_path):
    mgr = HSVProfileManager(tmp_path)
    assert mgr.load(name).name == name

def test_profile_to_config():
    p = BUILTIN_PROFILES["outdoor_sunny"]
    c = p.to_config()
    assert c.s_low == 100 and c.v_low == 100

def test_manager_save_load(tmp_path):
    mgr = HSVProfileManager(tmp_path)
    p = HSVProfile(name="myprofile", s_low=123)
    mgr.save(p)
    assert mgr.load("myprofile").s_low == 123

def test_manager_list_includes_builtin(tmp_path):
    mgr = HSVProfileManager(tmp_path)
    assert "indoor_default" in mgr.list_profiles()

def test_manager_delete(tmp_path):
    mgr = HSVProfileManager(tmp_path)
    mgr.save(HSVProfile(name="tmp"))
    assert mgr.delete("tmp")
    assert not (tmp_path / "tmp.json").exists()

def test_manager_delete_missing(tmp_path):
    assert HSVProfileManager(tmp_path).delete("nope") is False

def test_manager_load_missing(tmp_path):
    with pytest.raises(FileNotFoundError):
        HSVProfileManager(tmp_path).load("missing")

def test_trackbar_specs_count():
    assert len(TRACKBAR_SPECS) == 10

def test_overlay_no_detection():
    frame = np.zeros((100, 100, 3), dtype=np.uint8)
    out = apply_debug_overlay(frame, RingDetection(found=False))
    assert np.array_equal(out, frame)

def test_overlay_with_detection():
    frame = np.zeros((100, 100, 3), dtype=np.uint8)
    det = RingDetection(found=True, center_xy=(50, 50), radius_px=20, circularity=0.9)
    out = apply_debug_overlay(frame, det)
    assert not np.array_equal(out, frame)
