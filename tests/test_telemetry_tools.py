"""test_telemetry_tools.py —— 遥测分析脚本对仓库自带 tlog 的回归

`docs/sitl/` 里的日志是文档和申请材料引用的证据。这些用例把
`docs/results.md` / `docs/sitl/README.md` 里写出来的数字和日志本身锁在一起：
谁改了分析脚本、或换了日志，对不上的数字会在这里先红。
"""

from pathlib import Path

import pytest
from scripts.analyze_telemetry import analyse, parse_mission_log, read_tlog

ROOT = Path(__file__).resolve().parent.parent
SITL = ROOT / "docs" / "sitl"
TLOG = SITL / "2026-12-03_sitl_end_to_end.tlog"
MISSION_LOG = SITL / "2026-12-03_sitl_end_to_end.log"

pytestmark = pytest.mark.skipif(not TLOG.exists(), reason="telemetry log not present")


def _analyse(name="end_to_end", with_mission_log=True):
    tlog = SITL / f"2026-12-03_sitl_{name}.tlog"
    mlog = SITL / f"2026-12-03_sitl_{name}.log"
    return analyse(tlog, mlog if with_mission_log else None)


def test_end_to_end_message_counts_match_published_numbers():
    m = _analyse()["metrics"]
    assert m["total_messages"] == 8872
    assert m["velocity_setpoints"] == 156
    assert m["arm_attempts"] == 152
    assert m["message_types"]["COMMAND_ACK"] == 154
    assert m["message_types"]["GLOBAL_POSITION_INT"] == 315


def test_end_to_end_altitude_profile_matches_published_numbers():
    a = _analyse()["metrics"]["altitude_m"]
    assert (a["min"], a["max"], a["final"]) == (-0.006, 1.557, 0.098)


def test_end_to_end_state_path_is_full_mission():
    m = _analyse()["metrics"]
    assert m["state_path"] == [
        "CONNECT", "SET_GUIDED", "ARM", "TAKEOFF", "SEARCH_RING",
        "ALIGN_RING", "PASS_RING", "LAND", "FINISH"]


def test_two_duration_definitions_are_reported_separately():
    """曾经两个口径共用"时长"一个名字，两份文档各引用一个，看起来像对不上。
    telemetry_span_s 只算遥测首帧到末帧；duration_s 从任务首个事件起算，
    比前者长一段（CONNECT 那行日志先于 tlog 的第一条报文）。"""
    m = _analyse()["metrics"]
    assert m["telemetry_span_s"] == pytest.approx(31.67, abs=0.05)
    assert m["duration_s"] == pytest.approx(31.91, abs=0.05)
    assert 0.0 < m["duration_s"] - m["telemetry_span_s"] < 1.0


def test_real_perception_run_counts_match_published_numbers():
    m = _analyse("real_perception")["metrics"]
    assert m["velocity_setpoints"] == 150
    a = m["altitude_m"]
    assert (a["min"], a["max"], a["final"]) == (-0.006, 1.551, 0.081)


def test_state_events_line_up_with_telemetry_clock():
    """任务日志是本地时间、tlog 是 epoch 微秒；两者按绝对时间对齐后，
    所有状态事件都必须落在遥测时间轴之内，不能漂到负时间或末尾之后。"""
    r = _analyse()
    states = r["series"]["states"]
    assert states
    assert states[0]["t_s"] >= -0.05
    assert states[-1]["t_s"] <= r["metrics"]["duration_s"]


def test_works_without_mission_log():
    m = _analyse(with_mission_log=False)["metrics"]
    assert "state_path" not in m
    assert m["total_messages"] == 8872


def test_timestamps_match_the_log_header_in_microseconds():
    """pymavlink 给的 `_timestamp` 单位是秒，本模块全文按微秒处理。
    这条用例守住换算：解析出的时间戳必须与帧头里的 usec 逐条对齐（容 1 ms），
    否则"时长"会悄悄变成 0.0。"""
    from scripts.analyze_telemetry import parse_messages

    header = [ts for ts, _ in read_tlog(TLOG)]
    parsed = [ts for ts, _ in parse_messages(TLOG)]
    assert len(parsed) == len(header) == 8872
    assert all(abs(a - b) <= 1000 for a, b in zip(parsed, header, strict=True))
    assert parsed[-1] - parsed[0] == pytest.approx(31.67e6, abs=5.0e4)


def test_parse_mission_log_reads_state_transitions():
    events = parse_mission_log(MISSION_LOG)
    assert len(events) == 9
    assert [name for _, name in events][:3] == ["CONNECT", "SET_GUIDED", "ARM"]


def test_parser_handles_file_without_tlog_extension(tmp_path):
    """文件名不决定类型：换成 .bak 后缀也要按日志文件解析，不能被当成网络地址。"""
    from scripts.analyze_telemetry import parse_messages

    copied = tmp_path / "run1.tlog.bak"
    copied.write_bytes(TLOG.read_bytes())
    assert len(parse_messages(copied)) == 8872
