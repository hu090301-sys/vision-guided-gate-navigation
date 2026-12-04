"""
controller_factory.py —— 控制器工厂

按模式分发：mock / sitl / real。real 模式复用 SitlController，
由调用方把 connection_string 指向真实链路（serial:/dev/ttyACM0 等），
安全栅栏由 SafetyConfig 控制（real 模式默认禁止 arm/takeoff）。
"""

from __future__ import annotations

from .mavlink_controller import MavlinkController
from .mavlink_sitl import SitlConfig, SitlController
from .safety import SafetyConfig


def create_controller(mode: str, cfg: dict | None = None,
                      safety: SafetyConfig | None = None):
    """按模式创建飞控控制器。"""
    cfg = cfg or {}
    if mode == "mock":
        return MavlinkController()
    if mode in ("sitl", "real"):
        conn = cfg.get("connection_string", "udp:127.0.0.1:14550")
        if mode == "real" and not cfg.get("connection_string"):
            raise ValueError(
                "real mode requires mavlink.connection_string "
                "(e.g. serial:/dev/ttyACM0)")
        return SitlController(
            SitlConfig(connection_string=conn,
                       system_id=int(cfg.get("system_id", 255)),
                       component_id=int(cfg.get("component_id", 190)),
                       target_system=int(cfg.get("target_system", 1)),
                       target_component=int(cfg.get("target_component", 1)),
                       telemetry_log_path=cfg.get("telemetry_log_path"),
                       send_heartbeat_hz=float(cfg.get("send_heartbeat_hz", 0.0))),
            safety=safety,
        )
    raise ValueError(f"unknown controller mode: {mode}")
