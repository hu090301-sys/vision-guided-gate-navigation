"""test_camera_factory.py —— 相机工厂 / MockCamera"""
import numpy as np
import pytest
from src.camera import MockCamera
from src.camera_factory import create_camera
from src.camera_real import RealCameraConfig, check_camera_works, list_available_cameras


def test_create_mock_camera():
    cam = create_camera("mock")
    assert isinstance(cam, MockCamera)

def test_create_mock_with_size():
    cam = create_camera("mock", {"width": 320, "height": 240})
    frame = cam.get_frame()
    assert frame.shape == (240, 320, 3)

def test_mock_frame_uint8_bgr():
    frame = MockCamera().get_frame()
    assert frame.dtype == np.uint8

def test_mock_ring_is_red():
    frame = MockCamera(width=200, height=200).get_frame()
    # 红色环 BGR=(0,0,255)，红通道应有非零像素
    assert frame[:, :, 2].max() > 0

def test_mock_moves_to_center():
    cam = MockCamera()
    f1 = cam.get_frame()
    for _ in range(20):
        cam.get_frame()
    assert not np.array_equal(f1, cam.get_frame())

def test_mock_release_raises():
    cam = MockCamera()
    cam.release()
    with pytest.raises(RuntimeError):
        cam.get_frame()

def test_unknown_mode_raises():
    with pytest.raises(ValueError):
        create_camera("bogus")

def test_real_config_defaults():
    c = RealCameraConfig()
    assert c.width == 640 and c.fps == 30 and c.auto_reconnect

def _has_real_camera() -> bool:
    """本机是否存在真实视频设备。"""
    import glob
    return bool(glob.glob("/dev/video*"))


@pytest.mark.parametrize("mode", ["usb", "csi", "auto"])
def test_real_modes_need_hardware(mode):
    # 无硬件环境下 open() 应抛 RuntimeError（不崩溃、不挂起）
    # 有硬件时 auto 会扫到设备而不抛异常，故按用例前提跳过
    if _has_real_camera():
        pytest.skip("本机存在 /dev/video*，不满足该用例的'无硬件'前提")
    with pytest.raises(RuntimeError):
        create_camera(mode, {"index": 99})

def test_list_cameras_returns_list():
    result = list_available_cameras(max_index=2)
    assert isinstance(result, list)

def test_check_camera_works_invalid():
    assert check_camera_works(999) is False


# ---- VideoCamera：真实画面接入闭环而不需要硬件 ----

def _write_tiny_video(path, frames=6):
    """写一个几帧的小视频，供 VideoCamera 读取。"""
    import cv2
    w = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), 10.0, (64, 48))
    assert w.isOpened()
    for _ in range(frames):
        w.write(np.zeros((48, 64, 3), dtype=np.uint8))
    w.release()
    return path

def test_video_camera_reads_and_loops(tmp_path):
    from src.camera import VideoCamera
    p = _write_tiny_video(tmp_path / "clip.mp4", frames=6)
    cam = VideoCamera(p, loop=True)
    # 取超过总帧数的帧，验证能回绕而不是抛异常
    for _ in range(15):
        frame = cam.get_frame()
    assert frame.shape == (48, 64, 3)
    cam.release()
    with pytest.raises(RuntimeError):
        cam.get_frame()

def test_video_camera_no_loop_ends(tmp_path):
    from src.camera import VideoCamera
    p = _write_tiny_video(tmp_path / "clip.mp4", frames=3)
    cam = VideoCamera(p, loop=False)
    for _ in range(3):
        cam.get_frame()
    with pytest.raises(RuntimeError):
        cam.get_frame()

def test_video_camera_missing_file_raises(tmp_path):
    from src.camera import VideoCamera
    with pytest.raises(RuntimeError):
        VideoCamera(tmp_path / "nope.mp4")

def test_factory_video_without_path_raises():
    with pytest.raises(ValueError):
        create_camera("video", {})

def test_factory_video_with_path(tmp_path):
    p = _write_tiny_video(tmp_path / "clip.mp4", frames=3)
    cam = create_camera("video", {"path": str(p)})
    assert cam.get_frame().shape == (48, 64, 3)
    cam.release()
