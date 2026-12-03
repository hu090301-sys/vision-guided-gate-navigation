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
    jump(m, ctl, SitlMissionState.LAND)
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


# ---------------------------------------------------------------------------
# 超时与收尾：对着真 SITL 很难稳定复现的边界，但真机上会出事
# ---------------------------------------------------------------------------

class _BlankCamera:
    """一帧都看不到环的相机。"""

    def get_frame(self):
        import numpy as np
        return np.zeros((480, 640, 3), dtype=np.uint8)

    def release(self):
        pass


def jump(m, ctl, state):
    """直接把状态机置于某个飞行阶段（跳过前置迁移）。

    能走到飞行阶段，说明链路早已建好；Mock 控制器只有 connect() 之后才是
    "已连接"，这里补上，免得被链路检查判成 link lost。
    """
    ctl.telemetry.connected = True
    m._transition(state)


def test_connect_timeout_aborts_instead_of_retrying_forever():
    m, clk, _ = make_mission()
    m.controller.connect = lambda: False
    m.params.connect_timeout_s = 30.0
    advance_to(m, SitlMissionState.CONNECT)
    for _ in range(20):
        m.step()
    assert m.state == SitlMissionState.CONNECT, "超时之前应继续重试"
    clk.advance(31.0)
    m.step()
    assert m.state == SitlMissionState.ABORT
    assert "connect timeout" in m.abort_reason


def test_arm_timeout_aborts_instead_of_retrying_forever():
    """解锁被拒通常是预检不过（未校准、EKF 未就绪），等下去不会自己好。"""
    m, clk, _ = make_mission()
    advance_to(m, SitlMissionState.ARM)
    m.controller.arm = lambda: False
    clk.advance(59.0)
    m.step()
    assert m.state == SitlMissionState.ARM
    clk.advance(2.0)
    m.step()
    assert m.state == SitlMissionState.ABORT
    assert "arm timeout" in m.abort_reason


def test_set_guided_timeout_aborts():
    m, clk, _ = make_mission()
    advance_to(m, SitlMissionState.SET_GUIDED)
    m.controller.set_mode = lambda mode: False
    clk.advance(16.0)
    m.step()
    assert m.state == SitlMissionState.ABORT


def test_takeoff_timeout_aborts():
    m, clk, ctl = make_mission()
    advance_to(m, SitlMissionState.TAKEOFF)
    # Mock 飞控一收到起飞指令高度就到位，这里让它"指令已发但高度不动"
    m.controller.takeoff = lambda alt_m: True
    ctl.telemetry.rel_alt_m = 0.0
    clk.advance(26.0)
    m.step()
    assert m.state == SitlMissionState.ABORT
    assert "takeoff timeout" in m.abort_reason


def test_landing_disarms_before_finish():
    """触地后必须上锁：不能把一台已解锁的飞行器留在地面。"""
    m, _, ctl = make_mission()
    jump(m, ctl, SitlMissionState.LAND)
    ctl.telemetry.rel_alt_m = 0.0
    ctl.commands.clear()
    m.step()
    assert m.state == SitlMissionState.FINISH
    assert ("disarm",) in ctl.commands
    assert ctl.telemetry.armed is False
    # 触地那一步只发零速度，不能再下下降指令
    assert ctl.velocity_history[-1] == (0.0, 0.0, 0.0, 0.0)


def test_landing_in_air_descends_without_disarming():
    m, _, ctl = make_mission()
    jump(m, ctl, SitlMissionState.LAND)
    ctl.telemetry.rel_alt_m = 0.8
    ctl.commands.clear()
    m.step()
    assert m.state == SitlMissionState.LAND
    assert ("disarm",) not in ctl.commands
    assert ctl.velocity_history[-1][2] > 0, "机体 NED 下正 vz 即下降"


def test_land_timeout_while_airborne_aborts_and_issues_land():
    """降落超时还在空中，不能报 FINISH 后关闭链路把飞机留在空中。"""
    m, clk, ctl = make_mission()
    jump(m, ctl, SitlMissionState.LAND)
    ctl.telemetry.rel_alt_m = 0.8
    clk.advance(1.0)
    ctl.commands.clear()
    m.step()
    assert m.state == SitlMissionState.ABORT
    assert "land timeout" in m.abort_reason
    assert ("land",) in ctl.commands
    assert ("disarm",) not in ctl.commands


def test_disarm_failure_still_finishes_and_is_recorded():
    """上锁指令没被确认时任务照样结束，但日志里要留痕。"""
    m, _, ctl = make_mission()
    messages = []
    m.log = type("L", (), {"info": lambda self, fmt, *a: messages.append(fmt % a)})()
    jump(m, ctl, SitlMissionState.LAND)
    ctl.telemetry.rel_alt_m = 0.0
    ctl.disarm = lambda: False
    m.step()
    assert m.state == SitlMissionState.FINISH
    assert any("disarm not acknowledged" in s for s in messages)


def test_disarm_exception_does_not_abort_mission():
    m, _, ctl = make_mission()
    jump(m, ctl, SitlMissionState.LAND)
    ctl.telemetry.rel_alt_m = 0.0
    ctl.disarm = lambda: (_ for _ in ()).throw(RuntimeError("link down"))
    m.step()
    assert m.state == SitlMissionState.FINISH


# ---- 丢目标后盲飞只限仿真 ----

def test_sim_blind_pass_falls_through_to_pass_ring():
    """仿真：对准阶段丢目标 → 超时后仍转 PASS（感知失效的降级路径）。"""
    m, clk, ctl = make_mission()
    m.camera = _BlankCamera()
    # 空白相机下进不了 ALIGN，直接置位以隔离被测的那一步
    jump(m, ctl, SitlMissionState.ALIGN_RING)
    clk.advance(2.0)
    m.step()
    assert m.state == SitlMissionState.PASS_RING


def test_real_mode_lost_target_aborts_instead_of_blind_pass():
    m, clk, ctl = make_mission()
    m.camera = _BlankCamera()
    m.params.blind_pass_on_lost_target = False
    jump(m, ctl, SitlMissionState.ALIGN_RING)
    clk.advance(2.0)
    m.step()
    assert m.state == SitlMissionState.ABORT
    assert "ring lost" in m.abort_reason


def _exhaust_search(m, clk):
    """搜索超时 search_timeout_s=1.0、retry_max=1：两次超时判定即耗尽重试。"""
    advance_to(m, SitlMissionState.SEARCH_RING)
    m._search_retries = 0
    clk.advance(100.0)
    m.step()          # 第 1 次超时：计一次重试
    clk.advance(100.0)
    m.step()          # 第 2 次超时：重试耗尽


def test_real_mode_search_exhaustion_aborts():
    m, clk, _ = make_mission()
    m.camera = _BlankCamera()
    m.params.blind_pass_on_lost_target = False
    _exhaust_search(m, clk)
    assert m.state == SitlMissionState.ABORT
    assert "search retries exhausted" in m.abort_reason


def test_sim_mode_search_exhaustion_falls_through_to_align():
    m, clk, _ = make_mission()
    m.camera = _BlankCamera()
    _exhaust_search(m, clk)
    assert m.state == SitlMissionState.ALIGN_RING


def test_mission_kwarg_does_not_mutate_shared_params():
    params = SitlMissionParams()
    SitlMission(MavlinkController(), MockCamera(), VisualServoController(),
                params, blind_pass_on_lost_target=False)
    assert params.blind_pass_on_lost_target is True


# ---- 入口退出码 ----

def test_run_sitl_returns_nonzero_on_abort(tmp_path, monkeypatch):
    """ABORT 必须以非零码退出，重复试验脚本靠退出码区分成功与失败。"""
    import main as entry

    class _NeverConnects(MavlinkController):
        def connect(self):
            return False

    monkeypatch.setattr(entry, "create_controller", lambda *a, **k: _NeverConnects())
    cfg = {"app": {}, "mission": {"connect_timeout_s": 0.05},
           "vision": {"camera": {}}, "mavlink": {}}
    from src.safety import SafetyConfig
    from src.utils import setup_logger
    rc = entry.run_sitl(cfg, SafetyConfig(simulation_mode=True), setup_logger("test-sitl"))
    assert rc != 0


def test_run_sitl_returns_zero_on_finish(monkeypatch):
    """对照：正常走到 FINISH 返回 0。"""

    class _Descends(MavlinkController):
        """Mock 飞控不会因为速度指令改变高度；这里让"下降"真的下降，才能落地。"""

        def send_velocity_body(self, vx, vy, vz, vyaw):
            super().send_velocity_body(vx, vy, vz, vyaw)
            if vz > 0:
                self.telemetry.rel_alt_m = max(0.0, self.telemetry.rel_alt_m - 0.5)

    import main as entry
    monkeypatch.setattr(entry, "create_controller", lambda *a, **k: _Descends())
    cfg = {"app": {}, "mission": {"pass_duration_s": 0.05},
           "vision": {"camera": {}}, "mavlink": {}}
    from src.safety import SafetyConfig
    from src.utils import setup_logger
    rc = entry.run_sitl(cfg, SafetyConfig(simulation_mode=True), setup_logger("test-sitl"))
    assert rc == 0


# ---- 链路丢失 ----

def test_link_loss_mid_flight_aborts_immediately():
    """飞行途中链路掉了，要当步就中止并尝试自主降落，而不是等下一阶段的超时。"""
    m, clk, ctl = make_mission()
    advance_to(m, SitlMissionState.SEARCH_RING)
    ctl.commands.clear()
    ctl.telemetry.connected = False
    m.step()
    assert m.state == SitlMissionState.ABORT
    assert m.abort_reason == "link lost"
    assert ("land",) in ctl.commands


def test_link_loss_aborts_even_with_no_time_advancing():
    """和阶段超时无关：时钟一秒没走也要立刻中止。"""
    m, clk, ctl = make_mission()
    advance_to(m, SitlMissionState.ALIGN_RING)
    ctl.telemetry.connected = False
    assert m._elapsed() == 0.0, "假时钟没走过，任何阶段超时都远未到"
    m.step()
    assert m.state == SitlMissionState.ABORT


def test_connect_phase_tolerates_link_down():
    """CONNECT 阶段本来就在建链，不能因为还没连上就判链路丢失。"""
    m, clk, ctl = make_mission()
    m.step()                                  # IDLE → CONNECT
    ctl.telemetry.connected = False
    m.controller.connect = lambda: False
    m.step()
    assert m.state == SitlMissionState.CONNECT
    assert "link lost" not in m.abort_reason
