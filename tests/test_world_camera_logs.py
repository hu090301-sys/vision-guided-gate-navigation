"""test_world_camera_logs.py —— 把 world 相机两节引用的数字钉在入库日志上。

改前（旧轴映射）与改后（新轴映射）必须用同一套分析器、同一组参数重算，
结论才能比较。这里不允许"文档写什么测试就断言什么"——脚本重算日志，
测试断言脚本的输出，文档再引用同一组数字。
"""

from __future__ import annotations

from pathlib import Path

import pytest
from scripts.analyze_world_camera import parse_mission_log, summarize_tlog

SITL = Path(__file__).resolve().parents[1] / "docs" / "sitl"
RING = (3.0, 1.0, -1.0)
RADIUS = 0.5


def _summarize(basename: str) -> dict:
    tlog = summarize_tlog(SITL / f"{basename}.tlog", RING, RADIUS)
    mission = parse_mission_log(
        (SITL / f"{basename}.log").read_text(encoding="utf-8", errors="replace"))
    return {"tlog": tlog, "mission": mission}


@pytest.fixture(scope="module")
def before():
    return _summarize("2026-12-04_sitl_world_camera_before")


@pytest.fixture(scope="module")
def after():
    return _summarize("2026-12-04_sitl_world_camera_after")


def test_before_old_mapping_misses_ring(before):
    t, m = before["tlog"], before["mission"]
    assert m["final_state"] == "FINISH"
    assert m["steps"] == 760
    assert t["crossing"]["crossed"] is True
    assert t["crossing"]["lateral_error_m"] == pytest.approx(1.866, abs=0.01)
    assert t["crossing"]["radial_offset_m"] == pytest.approx(1.944, abs=0.01)
    assert t["crossing"]["inside_clearance"] is False


def test_after_new_mapping_reduces_lateral_error_by_over_a_meter(after, before):
    """修复的判据是横向偏差显著下降，不是'跑通到 FINISH'——两次都是 FINISH。"""
    assert after["mission"]["final_state"] == "FINISH"
    assert after["tlog"]["crossing"]["lateral_error_m"] == pytest.approx(0.252, abs=0.01)
    improvement = (before["tlog"]["crossing"]["lateral_error_m"]
                   - after["tlog"]["crossing"]["lateral_error_m"])
    assert improvement > 1.5, f"横向偏差应下降 >1.5 m，实际 {improvement:.3f} m"


def test_after_still_does_not_enter_ring_honestly(after):
    """修复没有解决全部问题：纵向偏差还在，不能写成'穿环成功'。"""
    c = after["tlog"]["crossing"]
    assert c["crossed"] is True
    assert c["vertical_error_m"] == pytest.approx(0.712, abs=0.01)
    assert c["radial_offset_m"] == pytest.approx(0.756, abs=0.01)
    assert c["inside_clearance"] is False


def test_both_runs_share_the_same_config_events(before, after):
    """两次都跑完 11 状态、都进过 ALIGN_RING，差异只应体现在偏差上。"""
    path = before["mission"]["state_path"]
    assert path == after["mission"]["state_path"]
    assert "ALIGN_RING" in path and "PASS_RING" in path
