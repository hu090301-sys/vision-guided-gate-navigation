"""test_telemetry_tools.py —— 遥测分析脚本对仓库自带 tlog 的回归

`docs/sitl/` 里的日志是文档引用的证据。这些用例把 `docs/results.md` /
`docs/sitl/README.md` 里写出来的数字和日志本身锁在一起：谁改了分析脚本、
或换了日志，对不上的数字会在这里先红。

任务日志的时间戳是**不带时区的本地时间**，本仓库这份日志写在一台 UTC+8 的
机器上。下面的用例一律显式给出这个时区，所以结果与分析机所在的时区无关：
按本机时区解释的话，同一份日志在 UTC 的 CI 上状态事件会整体偏 8 小时。
"""

from datetime import timedelta, timezone
from pathlib import Path

import pytest
from scripts.analyze_telemetry import analyse, parse_mission_log, read_tlog

ROOT = Path(__file__).resolve().parent.parent
SITL = ROOT / "docs" / "sitl"
TLOG = SITL / "2026-12-04_sitl_end_to_end.tlog"
MISSION_LOG = SITL / "2026-12-04_sitl_end_to_end.log"
LOG_TZ = timezone(timedelta(hours=8))   # 任务日志写入机器的时区

pytestmark = pytest.mark.skipif(not TLOG.exists(), reason="telemetry log not present")


def _analyse(name="end_to_end", with_mission_log=True, tz=LOG_TZ):
    tlog = SITL / f"2026-12-04_sitl_{name}.tlog"
    mlog = SITL / f"2026-12-04_sitl_{name}.log"
    return analyse(tlog, mlog if with_mission_log else None, tz)


def test_end_to_end_message_counts_match_published_numbers():
    m = _analyse()["metrics"]
    assert m["total_messages"] == 11394
    assert m["velocity_setpoints"] == 42
    assert m["arm_attempts"] == 230
    assert m["message_types"]["COMMAND_ACK"] == 233
    assert m["message_types"]["GLOBAL_POSITION_INT"] == 409


def test_end_to_end_altitude_profile_matches_published_numbers():
    a = _analyse()["metrics"]["altitude_m"]
    assert (a["min"], a["max"], a["final"]) == (-0.008, 1.557, 0.034)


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
    assert m["telemetry_span_s"] == pytest.approx(41.09, abs=0.05)
    assert m["duration_s"] == pytest.approx(41.6, abs=0.05)
    assert 0.0 < m["duration_s"] - m["telemetry_span_s"] < 1.0


def test_real_perception_run_counts_match_published_numbers():
    m = _analyse("real_perception")["metrics"]
    assert m["velocity_setpoints"] == 35
    a = m["altitude_m"]
    assert (a["min"], a["max"], a["final"]) == (-0.008, 1.556, 0.036)


def test_state_events_line_up_with_telemetry_clock():
    """任务日志是本地时间、tlog 是 epoch 微秒；按日志所在时区换算成绝对
    时间对齐后，所有状态事件都必须落在遥测时间轴之内，不能漂到负时间或末尾之后。"""
    r = _analyse()
    states = r["series"]["states"]
    assert states
    assert states[0]["t_s"] >= -0.05
    assert states[-1]["t_s"] <= r["metrics"]["duration_s"]
    assert r["warnings"] == []


def test_wrongly_assumed_timezone_is_caught_not_plotted():
    """把这份 UTC+8 的日志当成别的时区（这里当成 UTC，就像在 UTC 的机器上
    不指定时区）去解释，状态事件会偏 8 小时。脚本必须发现对不上、说清原因、
    忽略任务日志，而不是画一张状态标记飞到几小时外的图。"""
    r = _analyse(tz=timezone.utc)
    assert r["series"]["states"] == []
    assert "state_path" not in r["metrics"]
    assert "state_count" not in r["metrics"]
    assert len(r["warnings"]) == 1
    assert "--mission-log-utc-offset" in r["warnings"][0]
    # 偏差应为一整个时区偏移（8 h = 28800 s），允许差几秒：
    # 任务首个事件与遥测首帧本来就有零点几秒的先后差，不是固定的整 28800。
    import re

    skew = re.search(r"(\d+) s", r["warnings"][0])
    assert skew is not None
    assert abs(int(skew.group(1)) - 28800) <= 5
    # 时间轴零点退回遥测首帧：两个时长口径此时相等
    m = r["metrics"]
    assert m["duration_s"] == m["telemetry_span_s"] == pytest.approx(41.09, abs=0.05)
    # 遥测本身的统计不受影响
    assert m["total_messages"] == 11394
    assert m["velocity_setpoints"] == 42


def test_parse_mission_log_marks_the_given_timezone():
    naive = parse_mission_log(MISSION_LOG)
    aware = parse_mission_log(MISSION_LOG, LOG_TZ)
    assert naive[0][0].utcoffset() is None
    assert aware[0][0].utcoffset() == timedelta(hours=8)
    assert naive[0][0].replace(tzinfo=LOG_TZ) == aware[0][0]
    assert [name for _, name in naive] == [name for _, name in aware]


def test_cli_passes_the_utc_offset_through(tmp_path, monkeypatch):
    import scripts.analyze_telemetry as tool

    seen = {}

    def fake_analyse(tlog, mlog, tz):
        seen["tz"] = tz
        return {"metrics": {"commands": [],
                            "source": "x", "duration_s": 1.0,
                            "telemetry_span_s": 1.0, "total_messages": 0,
                            "velocity_setpoints": 0, "arm_attempts": 0},
                "warnings": [],
                "series": {}}

    monkeypatch.setattr(tool, "analyse", fake_analyse)
    monkeypatch.setattr(tool, "plot", lambda result, out: [])
    out = ["--out", str(tmp_path)]
    assert tool.main(["a.tlog", "--mission-log", "b.log",
                      "--mission-log-utc-offset", "5.5", *out]) == 0
    assert seen["tz"].utcoffset(None) == timedelta(hours=5.5)

    # 不给偏移量：按本机时区解释（tz=None），与原有行为一致
    seen.clear()
    assert tool.main(["a.tlog", "--mission-log", "b.log", *out]) == 0
    assert seen["tz"] is None


def test_report_names_the_origin_of_the_time_axis(tmp_path):
    import scripts.analyze_telemetry as tool

    aligned = _analyse()
    tool.write_report(aligned, tmp_path)
    text = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert "从任务首个事件与遥测首帧中更早者起算" in text
    assert "⚠️" not in text

    mismatched = _analyse(tz=timezone.utc)
    tool.write_report(mismatched, tmp_path)
    text = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert "遥测首帧到末帧" in text
    assert "⚠️" in text and "--mission-log-utc-offset" in text
    assert "状态路径" not in text


def test_works_without_mission_log():
    m = _analyse(with_mission_log=False)["metrics"]
    assert "state_path" not in m
    assert m["total_messages"] == 11394


def test_timestamps_match_the_log_header_in_microseconds():
    """pymavlink 给的 `_timestamp` 单位是秒，本模块全文按微秒处理。
    这条用例守住换算：解析出的时间戳必须与帧头里的 usec 逐条对齐（容 1 ms），
    否则"时长"会悄悄变成 0.0。"""
    from scripts.analyze_telemetry import parse_messages

    header = [ts for ts, _ in read_tlog(TLOG)]
    parsed = [ts for ts, _ in parse_messages(TLOG)]
    assert len(parsed) == len(header) == 11394
    assert all(abs(a - b) <= 1000 for a, b in zip(parsed, header, strict=True))
    assert parsed[-1] - parsed[0] == pytest.approx(41.09e6, abs=5.0e4)


def test_parse_mission_log_reads_state_transitions():
    events = parse_mission_log(MISSION_LOG)
    assert len(events) == 9
    assert [name for _, name in events][:3] == ["CONNECT", "SET_GUIDED", "ARM"]


def test_parser_handles_file_without_tlog_extension(tmp_path):
    """文件名不决定类型：换成 .bak 后缀也要按日志文件解析，不能被当成网络地址。"""
    from scripts.analyze_telemetry import parse_messages

    copied = tmp_path / "run1.tlog.bak"
    copied.write_bytes(TLOG.read_bytes())
    assert len(parse_messages(copied)) == 11394
