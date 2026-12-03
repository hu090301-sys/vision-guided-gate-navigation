"""test_sitl_mission.py —— SITL 11 状态机"""

from pathlib import Path

from mission.sitl_mission import SitlMission, SitlMissionParams, SitlMissionState
from src.camera import MockCamera
from src.mavlink_controller import MavlinkController
from src.visual_servo import VisualServoController

from tests.conftest import FakeClock


def make_mission(clock=None):
    clk = clock or FakeClock()
    ctl = MavlinkController()
    cam = MockCamera()
    params = SitlMissionParams(
        takeoff_alt_m=1.5, search_timeout_s=1.0, search_retry_max=1,
        align_timeout_s=1.0, pass_duration_s=0.2, land_timeout_s=0.5)
    return SitlMission(ctl, cam, VisualServoController(), params, clock=clk), clk, ctl


def advance_to(mission, target, max_steps=100):
    for _ in range(max_steps):
        if mission.state == target:
            return True
        mission.step()
    return mission.state == target


def test_initial_state():
    m, _, _ = make_mission()
    assert m.state == SitlMissionState.IDLE

def test_idle_to_connect():
    m, _, _ = make_mission()
    m.step()
    assert m.state == SitlMissionState.CONNECT

def test_connect_to_guided():
    m, _, _ = make_mission()
    advance_to(m, SitlMissionState.SET_GUIDED)
    assert "SET_GUIDED" in m.path

def test_guided_to_arm():
    m, _, _ = make_mission()
    advance_to(m, SitlMissionState.ARM)
    assert m.controller.telemetry.mode == "GUIDED"

def test_arm_to_takeoff():
    m, _, _ = make_mission()
    advance_to(m, SitlMissionState.TAKEOFF)
    assert m.controller.telemetry.armed

def test_takeoff_to_search():
    m, _, ctl = make_mission()
    advance_to(m, SitlMissionState.TAKEOFF)
    ctl.telemetry.rel_alt_m = 1.5
    m.step()
    assert m.state == SitlMissionState.SEARCH_RING

def test_search_sends_yaw():
    m, _, ctl = make_mission()
    advance_to(m, SitlMissionState.SEARCH_RING)
    ctl.velocity_history.clear()
    m.step()
    # SEARCH 阶段应发速度指令（偏航扫描或高度保持），不能是空操作
    if m.state == SitlMissionState.SEARCH_RING:
        assert ctl.velocity_history
    else:
        # 检测到环进入 ALIGN 也是合法路径
        assert m.state == SitlMissionState.ALIGN_RING

def test_search_to_align():
    m, _, _ = make_mission()
    advance_to(m, SitlMissionState.SEARCH_RING)
    advance_to(m, SitlMissionState.ALIGN_RING)
    assert "ALIGN_RING" in m.path

def test_align_to_pass():
    m, clk, _ = make_mission()
    advance_to(m, SitlMissionState.ALIGN_RING)
    clk.advance(2.0)  # 触发 align 超时强制穿越
    advance_to(m, SitlMissionState.PASS_RING)
    assert "PASS_RING" in m.path

def test_pass_sends_forward():
    """PASS 阶段实际下发前飞速度，不全零。"""
    m, clk, ctl = make_mission()
    advance_to(m, SitlMissionState.PASS_RING)
    ctl.velocity_history.clear()
    m.step()
    assert ctl.velocity_history[-1][0] > 0

def test_pass_to_land():
    m, clk, _ = make_mission()
    advance_to(m, SitlMissionState.PASS_RING)
    clk.advance(1.0)
    advance_to(m, SitlMissionState.LAND)
    assert "LAND" in m.path

def test_land_to_finish():
    m, clk, ctl = make_mission()
    # 直接把状态机置于 LAND 状态，避免路径推进的时序耦合
    m._transition(SitlMissionState.LAND)
    ctl.telemetry.rel_alt_m = 0.0
    m.step()
    assert m.state == SitlMissionState.FINISH

def test_exception_goes_abort():
    m, _, _ = make_mission()
    m.controller.connect = lambda: (_ for _ in ()).throw(RuntimeError("boom"))
    advance_to(m, SitlMissionState.CONNECT)
    m.step()
    assert m.state == SitlMissionState.ABORT
    assert "boom" in m._abort_reason


def test_shipped_config_builds_both_mission_params():
    """仓库自带 config.yaml 必须能喂进两个任务参数类。

    mission: 一节同时被 MissionParams 与 SitlMissionParams 消费，
    字段名曾不一致（pass_duration_s vs pass_timeout_s），
    直接 **config 会让 main.py --sitl 起步即 TypeError。
    """
    from mission.state_machine import MissionParams
    from src.utils import dataclass_params, load_yaml

    root = Path(__file__).resolve().parent.parent
    cfg = load_yaml(root / "config.yaml")["mission"]
    normal = dataclass_params(MissionParams, cfg)
    sitl = dataclass_params(SitlMissionParams, cfg)
    assert normal.takeoff_alt_m == sitl.takeoff_alt_m == 1.5
    assert normal.pass_duration_s == 2.0
    assert sitl.pass_duration_s == 2.0
