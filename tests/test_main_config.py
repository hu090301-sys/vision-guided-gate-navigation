"""test_main_config.py —— 配置到对象的注入必须真的生效。

队列 02 的教训是"参数文件里的注释不是行为"。这里直接验证
main.py 读到的 servo 配置会落到 VisualServoConfig 上，
而不是写进 YAML 后被忽略。
"""

from __future__ import annotations

import main
from src.visual_servo import VisualServoConfig


def test_servo_config_override_lands_on_dataclass():
    """main.py 的注入逻辑：只覆盖认识的字段，且真的改到值。"""
    cfg = VisualServoConfig()
    out = main.apply_servo_config(cfg, {
        "align_forward_vel": 0.0, "pass_forward_vel": 1.2,
        "not_a_field": 999})
    assert out is cfg
    assert cfg.align_forward_vel == 0.0
    assert cfg.pass_forward_vel == 1.2
    assert not hasattr(cfg, "not_a_field")


def test_world_camera_config_file_is_loadable_and_has_expected_values():
    cfg = main.load_yaml("config/sitl_world_camera.yaml")
    assert cfg["vision"]["camera"]["mode"] == "world"
    assert cfg["servo"]["align_forward_vel"] == 0.0
    assert cfg["vision"]["camera"]["world"]["ring_center_xyz"] == [3.0, 1.0, -1.0]
