"""test_analyze_gps_denied.py —— 无 GPS 观察表与入库日志绑定

`docs/results.md` §7 写的"无 GPS 条件下会发生什么"，每一个数都来自
`docs/sitl/2026-12-04_sitl_gps_denied.*`。这些用例把脚本、文档数字与日志锁在一起：
换日志或改脚本，数字对不上会先在这里红。

日志本身是仿真（无 GPS 的 SITL），不是真机——用例名与注释都按这个口径写。
"""

from pathlib import Path

import pytest
from scripts.analyze_gps_denied import (
    format_report,
    parse_mission_log,
    summarize_bin,
    summarize_mission_log,
    summarize_tlog,
)

ROOT = Path(__file__).resolve().parent.parent
SITL = ROOT / "docs" / "sitl"
TLOG = SITL / "2026-12-04_sitl_gps_denied.tlog"
MISSION_LOG = SITL / "2026-12-04_sitl_gps_denied.log"
BIN = SITL / "2026-12-04_sitl_gps_denied.bin"
TLOG2 = SITL / "2026-12-04_sitl_gps_denied_run2.tlog"
TLOG3 = SITL / "2026-12-04_sitl_gps_denied_run3.tlog"

pytestmark = pytest.mark.skipif(not TLOG.exists(),
                                reason="GPS-denied telemetry log not present")


def test_parse_mission_log_extracts_state_path_and_abort_reason():
    text = (
        "2026-12-04 17:29:41,766 [INFO] drone: [CONNECT] -> CONNECT\n"
        "2026-12-04 17:29:42,326 [INFO] drone: [SET_GUIDED] -> SET_GUIDED\n"
        "2026-12-04 17:30:42,532 [INFO] drone: [ARM] arm timeout: 60s -> ABORT\n"
        "2026-12-04 17:30:42,533 [INFO] drone: [ABORT] -> ABORT\n"
        "2026-12-04 17:30:42,533 [INFO] drone: SITL 结束: state=ABORT steps=523\n"
        "2026-12-04 17:30:42,534 [ERROR] drone: SITL 任务中止: arm timeout: 60s\n"
    )
    out = parse_mission_log(text)
    # "[ARM] arm timeout: 60s -> ABORT" 这一行不是状态迁移（中间有文字），
    # 所以状态路径里只有真正带 "[X] -> X" 形式的三条
    assert out["state_path"] == ["CONNECT", "SET_GUIDED", "ABORT"]
    assert out["final_state"] == "ABORT"
    assert out["steps"] == 523
    assert out["abort_reason"] == "arm timeout: 60s"


def test_gps_denied_tlog_matches_published_observation_table():
    s = summarize_tlog(TLOG)
    # 切 GUIDED 被接受，解锁全部被拒
    assert s["command_acks"]["DO_SET_MODE"]["results"] == {"ACCEPTED": 1}
    arm = s["command_acks"]["COMPONENT_ARM_DISARM"]
    assert arm["count"] == 521
    assert arm["results"] == {"FAILED": 521}
    # 飞控把预检失败原因写在 STATUSTEXT 里
    assert s["statustext"]["Arm: AHRS: waiting for home"] == 521
    # 从未离地、从未解锁、也没有局部位置估计
    assert s["relative_alt_m"]["max"] == 0.0
    assert s["local_position_ned"] is None
    assert s["armed_sequence"] == [False]
    assert s["mode_sequence"] == ["GUIDED"]


def test_gps_denied_mission_aborts_at_arm():
    m = summarize_mission_log(MISSION_LOG)
    assert m["final_state"] == "ABORT"
    assert m["state_path"] == ["CONNECT", "SET_GUIDED", "ARM", "ABORT"]
    assert m["abort_reason"] == "arm timeout: 60s"


def test_gps_denied_bin_shows_gps_disabled_and_no_gps_records():
    b = summarize_bin(BIN)
    assert b["parm_gps1_type"] == 0.0
    assert b["gps_records"] == 0
    assert b["nsats_max"] is None
    # EKF 首帧：位置/速度方差来源全为 0，没有 GPS 参与
    xkf4 = b["xkf4_first"]
    assert xkf4 is not None
    assert xkf4["GPS"] == 0
    for field in ("SV", "SP", "SH", "SM", "SVT"):
        assert xkf4[field] == 0.0


def test_two_more_runs_reproduced_the_same_outcome():
    """任务书要求跑 3 次。三次结果一致才敢写"无 GPS 下解锁被拒"这句话。"""
    for tlog in (TLOG2, TLOG3):
        if not tlog.exists():
            pytest.skip(f"{tlog.name} not present")
        s = summarize_tlog(tlog)
        arm = s["command_acks"]["COMPONENT_ARM_DISARM"]
        assert arm["results"] == {"FAILED": arm["count"]}
        assert arm["count"] >= 500
        assert s["relative_alt_m"]["max"] == 0.0
        assert s["armed_sequence"] == [False]
        assert "Arm: AHRS: waiting for home" in s["statustext"]


def test_report_states_that_local_position_is_absent():
    text = format_report(summarize_tlog(TLOG), summarize_mission_log(MISSION_LOG),
                         None)
    assert "没有 LOCAL_POSITION_NED" in text
    assert "COMPONENT_ARM_DISARM" in text
    assert "arm timeout: 60s" in text
