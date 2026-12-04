"""
mavlink_controller.py —— Mock MAVLink 控制器

纯软件实现，无飞控也能跑完整状态机。记录所有下发指令供测试断言。
"""

from __future__ import annotations

from dataclasses import dataclass

from .utils import setup_logger


@dataclass
class Telemetry:
    connected: bool = False
    armed: bool = False
    in_air: bool = False
    rel_alt_m: float = 0.0
    heading_deg: float = 0.0
    lat: float = 0.0
    lon: float = 0.0
    ground_speed_m_s: float = 0.0
    mode: str = "UNKNOWN"


class MavlinkController:
    """Mock 飞控：本地模拟连接/arm/takeoff/land/速度指令与遥测。"""

    def __init__(self, logger=None):
        self.log = logger or setup_logger("mavlink-mock")
        self.telemetry = Telemetry()
        self.commands: list[tuple] = []
        self.velocity_history: list[tuple[float, float, float, float]] = []

    def connect(self) -> bool:
        self.telemetry.connected = True
        self.telemetry.mode = "STABILIZE"
        self.log.info("mock connected")
        return True

    def set_mode(self, mode: str) -> bool:
        self.commands.append(("set_mode", mode))
        self.telemetry.mode = mode
        return True

    def arm(self) -> bool:
        self.commands.append(("arm",))
        self.telemetry.armed = True
        return True

    def takeoff(self, alt_m: float) -> bool:
        self.commands.append(("takeoff", alt_m))
        self.telemetry.in_air = True
        self.telemetry.rel_alt_m = alt_m
        return True

    def land(self) -> bool:
        """模拟飞控 NAV_LAND：落地后飞控自行判定 landed 并上锁。

        真实 ArduPilot 在 LAND 模式下完成 land_complete 后会自己 disarm，
        项目不需要（也不应该）再发 disarm。Mock 对齐这个行为。
        """
        self.commands.append(("land",))
        self.telemetry.in_air = False
        self.telemetry.rel_alt_m = 0.0
        self.telemetry.armed = False
        return True

    def disarm(self) -> bool:
        self.commands.append(("disarm",))
        self.telemetry.armed = False
        return True

    def send_velocity_body(self, vx: float, vy: float, vz: float,
                           vyaw: float) -> bool:
        cmd = (float(vx), float(vy), float(vz), float(vyaw))
        self.velocity_history.append(cmd)
        return True

    def is_in_air(self) -> bool:
        return self.telemetry.rel_alt_m > 0.1

    def release(self) -> None:
        self.telemetry.connected = False
