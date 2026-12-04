"""test_analyze_world_camera.py —— world 相机运行分析器的纯逻辑测试。

用合成 tlog（pymavlink 写）验证"穿越环平面"的插值计算，
不依赖 SITL；真实日志的数字由入库 tlog + 仓库脚本共同保证。
"""

from __future__ import annotations

import struct
import time

import pytest
from pymavlink import mavutil
from scripts.analyze_world_camera import parse_mission_log, summarize_tlog


def _write_tlog(path, messages):
    """按 tlog 格式落盘：8 字节大端 usec + MAVLink 完整帧。"""
    link = mavutil.mavlink.MAVLink(None)
    with open(path, "wb") as fh:
        for i, msg in enumerate(messages):
            msg.pack(link)
            fh.write(struct.pack(">Q", int(time.time() * 1e6) + i) + msg.get_msgbuf())


def _lpn(link, x, y, z):
    return link.local_position_ned_encode(
        int(time.time() * 1000) & 0xFFFFFFFF, x, y, z, 0.0, 0.0, 0.0)


def test_parse_mission_log_extracts_path_and_end(tmp_path):
    text = (
        "info: [CONNECT] -> CONNECT\n"
        "info: [ALIGN_RING] -> ALIGN_RING\n"
        "info: SITL 结束: state=FINISH steps=432\n")
    out = parse_mission_log(text)
    assert out["state_path"] == ["CONNECT", "ALIGN_RING"]
    assert out["final_state"] == "FINISH"
    assert out["steps"] == 432
    assert out["abort_reason"] is None


def test_parse_mission_log_records_abort_reason():
    out = parse_mission_log("x: [ARM] -> ARM\ny: SITL 任务中止: link lost\n")
    assert out["abort_reason"] == "link lost"


def test_crossing_interpolates_y_and_z_at_ring_plane(tmp_path):
    """x 从 2.5 跨到 3.5，环平面 x=3：y/z 应取中点。"""
    link = mavutil.mavlink.MAVLink(None)
    msgs = [_lpn(link, 2.5, 0.4, -1.6), _lpn(link, 3.5, 1.2, -0.8)]
    path = tmp_path / "synthetic.tlog"
    _write_tlog(path, msgs)

    out = summarize_tlog(path, (3.0, 1.0, -1.0), 0.5)
    c = out["crossing"]
    assert c["crossed"] is True
    assert c["y_at_plane_m"] == pytest.approx(0.8)
    assert c["z_at_plane_m"] == pytest.approx(-1.2)
    assert c["lateral_error_m"] == pytest.approx(0.2)
    assert c["vertical_error_m"] == pytest.approx(0.2)
    assert c["radial_offset_m"] == pytest.approx(
        (0.2 ** 2 + 0.2 ** 2) ** 0.5, abs=1e-3)
    assert c["inside_clearance"] is True


def test_no_crossing_reports_explicitly(tmp_path):
    link = mavutil.mavlink.MAVLink(None)
    path = tmp_path / "no_cross.tlog"
    _write_tlog(path, [_lpn(link, 0.0, 0.0, -1.5), _lpn(link, 1.0, 0.0, -1.5)])
    out = summarize_tlog(path, (3.0, 1.0, -1.0), 0.5)
    assert out["crossing"]["crossed"] is False
    assert "没有跨越" in out["crossing"]["reason"]


def test_outside_clearance_is_reported_false(tmp_path):
    link = mavutil.mavlink.MAVLink(None)
    path = tmp_path / "miss.tlog"
    _write_tlog(path, [_lpn(link, 2.5, 0.0, -2.0), _lpn(link, 3.5, 0.0, -2.0)])
    out = summarize_tlog(path, (3.0, 1.0, -1.0), 0.5)
    assert out["crossing"]["radial_offset_m"] > 0.5
    assert out["crossing"]["inside_clearance"] is False
