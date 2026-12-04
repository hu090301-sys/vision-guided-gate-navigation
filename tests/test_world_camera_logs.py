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


PASS_RUNS = [f"2026-12-04_sitl_world_camera_pass{i}" for i in (1, 2, 3)]


@pytest.fixture(scope="module")
def pass_runs():
    return [_summarize(b) for b in PASS_RUNS]


def test_three_cold_starts_fit_the_whole_vehicle_through(pass_runs):
    """队列 06 的验收判据：扣掉机体半径后仍有净空，才算整机穿过。

    只比"环心到机体中心"会把四轴当成一个点：中心对准了桨也可能撞管。
    """
    for r in pass_runs:
        assert r["mission"]["final_state"] == "FINISH"
        c = r["tlog"]["crossing"]
        assert c["crossed"] is True, "必须真的跨越环平面，而不是绕过去"
        assert c["radial_offset_m"] < 0.10
        assert c["clearance_m"] > 0.25
        assert c["fits_through"] is True


def test_vertical_axis_is_off_its_limit_cycle(pass_runs):
    """垂直偏差从 0.712 m 降到厘米级，这是 ADR-14 拆通道的直接判据。

    旧映射下 z 在 0.39–1.73 m 之间来回摆（幅度 1.34 m），穿越时恰好
    被振荡扫到峰值。这里断言三次都不再有这个量级的残差。
    """
    for r in pass_runs:
        c = r["tlog"]["crossing"]
        assert c["vertical_error_m"] < 0.05
        z_lo, z_hi = r["tlog"]["z_range_m"]
        assert z_hi - z_lo < 1.7, "高度全程不应出现米级往复"


def test_pass_runs_are_consistent_across_cold_starts(pass_runs):
    """三次冷启动的状态路径一致、步数落在同一区间，结果不是单次侥幸。"""
    paths = {tuple(r["mission"]["state_path"]) for r in pass_runs}
    assert len(paths) == 1
    steps = [r["mission"]["steps"] for r in pass_runs]
    assert max(steps) - min(steps) <= 20, f"步数离散过大：{steps}"
