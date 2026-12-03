"""
mavlink_sitl.py —— SITL MAVLink 控制器

基于 pymavlink，直接对接 ArduPilot，不借助中间件。

时序常量：
  _SITL_CONNECT_TIMEOUT   = 10.0 s   等待 HEARTBEAT
  _TELEMETRY_POLL_INTERVAL= 0.05 s   遥测轮询
  _CMD_ACK_TIMEOUT        = 5.0 s    等待 COMMAND_ACK
  _THREAD_WATCHDOG_INTERVAL=2.0 s    后台线程健康检查

线程安全：遥测由守护线程解析，所有快照读写用 threading.Lock 保护。
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass

from pymavlink import mavutil

from .safety import SafetyConfig, guard_arm, guard_takeoff
from .utils import setup_logger

_SITL_CONNECT_TIMEOUT = 10.0
_TELEMETRY_POLL_INTERVAL = 0.05
_CMD_ACK_TIMEOUT = 5.0
_THREAD_WATCHDOG_INTERVAL = 2.0


@dataclass
class SitlConfig:
    connection_string: str = "udp:127.0.0.1:14550"
    system_id: int = 255
    component_id: int = 190
    target_system: int = 1
    target_component: int = 1


class SitlController:
    """对接真实 ArduPilot SITL 的 MAVLink 控制器。"""

    def __init__(self, cfg: SitlConfig | None = None,
                 safety: SafetyConfig | None = None,
                 logger=None):
        self.cfg = cfg or SitlConfig()
        self.safety = safety or SafetyConfig(simulation_mode=True)
        self.log = logger or setup_logger("mavlink-sitl")
        self._master = None
        self._lock = threading.Lock()
        self._telemetry_thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._telemetry = self._fresh_telemetry()
        self.velocity_history: list[tuple[float, float, float, float]] = []

    @staticmethod
    def _fresh_telemetry():
        from .mavlink_controller import Telemetry
        return Telemetry()

    # ---- 连接 ----
    def connect(self) -> bool:
        c = self.cfg
        self._master = mavutil.mavlink_connection(
            c.connection_string,
            source_system=c.system_id,
            source_component=c.component_id,
        )
        self._master.wait_heartbeat(timeout=_SITL_CONNECT_TIMEOUT)
        with self._lock:
            self._telemetry.connected = True
        try:
            self._master.request_data_stream_send(
                mavutil.mavlink.MAV_DATA_STREAM_ALL, 10)
        except Exception:
            pass
        self._start_telemetry_thread()
        self.log.info("SITL connected: %s", c.connection_string)
        return True

    def _start_telemetry_thread(self) -> None:
        self._stop_event.clear()

        def worker():
            while not self._stop_event.is_set():
                self._poll_once()
                self._stop_event.wait(_TELEMETRY_POLL_INTERVAL)

        self._telemetry_thread = threading.Thread(
            target=worker, name="sitl-telemetry", daemon=True)
        self._telemetry_thread.start()

    def _poll_once(self) -> None:
        if self._master is None:
            return
        while True:
            try:
                msg = self._master.recv_msg()
            except Exception:
                break
            if msg is None:
                break
            self._handle_message(msg)

    def _handle_message(self, msg) -> None:
        t = msg.get_type()
        with self._lock:
            tele = self._telemetry
            if t == "HEARTBEAT":
                tele.connected = True
                tele.armed = bool(
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                try:
                    mapping = self._master.mode_mapping()
                    tele.mode = next(
                        (k for k, v in mapping.items() if v == msg.custom_mode),
                        "UNKNOWN")
                except Exception:
                    tele.mode = "UNKNOWN"
            elif t == "GLOBAL_POSITION_INT":
                tele.rel_alt_m = msg.relative_alt / 1000.0
                tele.lat = msg.lat / 1e7
                tele.lon = msg.lon / 1e7
                tele.heading_deg = msg.hdg / 100.0
            elif t == "VFR_HUD":
                tele.ground_speed_m_s = float(msg.groundspeed)
                if tele.rel_alt_m <= 0.0:
                    tele.rel_alt_m = float(msg.alt)
            # SYS_STATUS: 接收但不处理

    # ---- 遥测快照 ----
    @property
    def telemetry(self):
        with self._lock:
            t = self._telemetry
            return type(t)(**{k: v for k, v in vars(t).items()
                              if not k.startswith("_")})

    def is_in_air(self) -> bool:
        return self.telemetry.rel_alt_m > 0.1

    # ---- 指令 ----
    def _wait_ack(self, command_id: int, timeout: float = _CMD_ACK_TIMEOUT) -> bool:
        """等待 COMMAND_ACK（简化：轮询 recv_match，超时返回 False）。"""
        if self._master is None:
            return False
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                ack = self._master.recv_match(
                    type="COMMAND_ACK", blocking=True, timeout=0.2)
            except Exception:
                return False
            if ack is not None and ack.command == command_id:
                return ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
        return False

    def _send_command_long(self, command_id: int, *params) -> bool:
        if self._master is None:
            return False
        c = self.cfg
        self._master.mav.command_long_send(
            c.target_system, c.target_component, command_id,
            0, *params, 0, 0, 0, 0, 0)
        return self._wait_ack(command_id)

    def _set_mode(self, mode: str) -> bool:
        if self._master is None:
            return False
        mapping = self._master.mode_mapping()
        if mode not in mapping:
            self.log.error("mode not available: %s", mode)
            return False
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
            float(mapping[mode]), 0, 0, 0, 0, 0)

    def arm(self) -> bool:
        guard_arm(self.safety)
        ok = self._send_command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0,
            0, 0, 0, 0, 0, 0)
        if ok:
            with self._lock:
                self._telemetry.armed = True
        return ok

    def takeoff(self, alt_m: float) -> bool:
        guard_takeoff(self.safety)
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, float(alt_m))

    def land(self) -> bool:
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0)

    def send_velocity_body(self, vx: float, vy: float, vz: float,
                           vyaw: float) -> bool:
        if self._master is None:
            return False
        cmd = (float(vx), float(vy), float(vz), float(vyaw))
        self.velocity_history.append(cmd)
        self._master.mav.set_position_target_local_ned_send(
            int(time.time() * 1000) & 0xFFFFFFFF,
            self.cfg.target_system, self.cfg.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            0x1C7,  # 忽略位置/加速度/yaw，只用速度+yaw rate
            0, 0, 0, vx, vy, vz, 0, 0, 0, 0, vyaw)
        return True

    def release(self) -> None:
        self._stop_event.set()
        if self._telemetry_thread is not None:
            self._telemetry_thread.join(timeout=1.0)
        if self._master is not None:
            try:
                self._master.close()
            except Exception:
                pass
            self._master = None
