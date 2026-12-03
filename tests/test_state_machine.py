"""test_state_machine.py —— 通用状态机 + DemoSimulation"""
from mission.state_machine import DemoConfig, DemoSimulation, MissionStateMachine
from src.camera import MockCamera
from src.mavlink_controller import MavlinkController
from src.visual_servo import VisualServoController

from tests.conftest import FakeClock


def test_general_state_machine_path():
    clk = FakeClock()
    m = MissionStateMachine(MavlinkController(), MockCamera(),
                            VisualServoController(), clock=clk)
    for _ in range(50):
        s = m.step()
        clk.advance(0.5)  # 推进假时钟，让 timeout 判定生效
        if s.name in ("FINISH", "ABORT"):
            break
    assert "FINISH" in m.path

def test_demo_five_phases():
    sim = DemoSimulation(DemoConfig(), seed=42)
    for _ in range(300):
        st = sim.step(0.05)
        if st["phase"] == 4 and st["drone"][2] <= 0:
            break
    assert sim.phase_history == [1, 2, 3, 4]

def test_demo_wind_walk_bounded():
    """高斯随机游走风扰必须限制在 ring_walk_range 内。"""
    cfg = DemoConfig(ring_walk_range=160.0)
    sim = DemoSimulation(cfg, seed=1)
    for _ in range(200):
        sim.step(0.05)
        assert abs(sim.center_x) <= cfg.ring_walk_range
        assert abs(sim.center_y) <= cfg.ring_walk_range
