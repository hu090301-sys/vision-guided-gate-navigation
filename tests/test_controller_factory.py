"""test_controller_factory.py —— 控制器工厂 / MAVLink 控制器"""
import pytest
from src.controller_factory import create_controller
from src.mavlink_controller import MavlinkController
from src.mavlink_sitl import SitlController
from src.safety import SafetyConfig, SafetyError, guard_arm, guard_takeoff


# create_controller (6)
def test_factory_mock():
    assert isinstance(create_controller("mock"), MavlinkController)

def test_factory_sitl():
    assert isinstance(create_controller("sitl"), SitlController)

def test_factory_real_with_conn():
    c = create_controller("real", {"connection_string": "serial:/dev/ttyACM0"})
    assert isinstance(c, SitlController)

def test_factory_real_without_conn_raises():
    with pytest.raises(ValueError):
        create_controller("real", {})

def test_factory_unknown_raises():
    with pytest.raises(ValueError):
        create_controller("bogus")

def test_factory_passes_safety():
    s = SafetyConfig(simulation_mode=False)
    c = create_controller("sitl", {}, safety=s)
    assert c.safety is s

# MockController (4)
def test_mock_connect():
    c = MavlinkController()
    assert c.connect() and c.telemetry.connected

def test_mock_arm_takeoff():
    c = MavlinkController()
    c.connect()
    c.arm()
    c.takeoff(1.5)
    assert c.telemetry.armed and c.is_in_air()

def test_mock_velocity_history():
    c = MavlinkController()
    c.send_velocity_body(1, 2, 3, 4)
    assert c.velocity_history[-1] == (1, 2, 3, 4)

def test_mock_release():
    c = MavlinkController()
    c.connect()
    c.release()
    assert not c.telemetry.connected

# Safety guards (4)
def test_guard_arm_simulation_ok():
    guard_arm(SafetyConfig(simulation_mode=True))  # no raise

def test_guard_arm_real_blocked():
    with pytest.raises(SafetyError):
        guard_arm(SafetyConfig(simulation_mode=False, allow_real_arm=False))

def test_guard_takeoff_real_blocked():
    with pytest.raises(SafetyError):
        guard_takeoff(SafetyConfig(simulation_mode=False, allow_real_takeoff=False))

def test_guard_takeoff_real_allowed():
    guard_takeoff(SafetyConfig(simulation_mode=False, allow_real_takeoff=True))

# SitlController offline (0~) 补足参数化
@pytest.mark.parametrize("attr", [
    "connect", "set_mode", "arm", "takeoff", "land",
    "send_velocity_body", "is_in_air", "release",
])
def test_sitl_methods_exist(attr):
    assert callable(getattr(SitlController, attr))


def test_sitl_and_mock_share_mission_contract():
    """SitlMission 用到的控制器接口，mock 与 sitl 必须同构。

    set_mode 曾只在 mock 上有，Mock 整车单测因此漏掉，
    真跑 SITL 时才在 SET_GUIDED 撞 AttributeError。这条契约测试堵住该缺口。
    """
    mock, sitl = MavlinkController(), SitlController()
    methods = ["connect", "set_mode", "arm", "takeoff", "land",
               "send_velocity_body", "is_in_air", "release"]
    for name in methods:
        assert callable(getattr(mock, name)), f"mock missing {name}"
        assert callable(getattr(sitl, name)), f"sitl missing {name}"
    assert hasattr(mock, "telemetry") and hasattr(sitl, "telemetry")
