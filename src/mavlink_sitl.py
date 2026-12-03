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

import struct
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
    telemetry_log_path: str | None = None  # 有值时写 tlog 遥测日志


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
        # COMMAND_ACK 由遥测线程统一收取，_wait_ack 只读这里，
        # 避免两个线程争用同一条连接把 ACK 抢丢。
        self._acks: dict[int, tuple[int, float]] = {}
        self._tlog = None  # 自己写的 tlog 遥测日志文件
        self._tlog_lock = threading.Lock()  # 收包线程与 send_callback 都会写
        self._tlog_error_logged = False

    @staticmethod
    def _fresh_telemetry():
        from .mavlink_controller import Telemetry
        return Telemetry()

    # ---- 连接 ----
    def connect(self) -> bool:
        c = self.cfg
        if self._telemetry.connected:
            return True
        # 重试前先回收上次的连接，避免重复 bind 同一 UDP 端口
        self.release()
        self._master = mavutil.mavlink_connection(
            c.connection_string,
            source_system=c.system_id,
            source_component=c.component_id,
        )
        if c.telemetry_log_path:
            # pymavlink 的 mavudp.recv_msg 不写 logfile（只有基类写），
            # 所以这里自己按 tlog 格式落盘：8 字节大端 usec 时间戳 + 报文原始字节。
            self._tlog = open(c.telemetry_log_path, "wb")  # noqa: SIM115 — 由 release() 关闭
            self._hook_send_logging()
            self.log.info("telemetry log: %s", c.telemetry_log_path)
        # wait_heartbeat 超时返回 None，必须判空，否则没连上也报成功
        heartbeat = self._master.wait_heartbeat(timeout=_SITL_CONNECT_TIMEOUT)
        if heartbeat is None:
            self.log.error("no heartbeat within %.0fs: %s",
                           _SITL_CONNECT_TIMEOUT, c.connection_string)
            self.release()
            return False
        with self._lock:
            self._telemetry.connected = True
        # 注意：方法在 .mav 上，签名带 target_system/target_component。
        # 旧写法 self._master.request_data_stream_send(...) 会 AttributeError，
        # 被 except 吞掉后收不到 GLOBAL_POSITION_INT，高度永远是 0。
        try:
            self._master.mav.request_data_stream_send(
                c.target_system, c.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
        except Exception as exc:
            self.log.warning("request_data_stream_send failed: %s", exc)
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
            self._write_tlog(msg)
            self._handle_message(msg)

    def _write_tlog(self, msg) -> None:
        """按 tlog 格式记录一条报文（8 字节大端 usec + 原始字节）。"""
        if self._tlog is None or msg.get_type() == "BAD_DATA":
            return
        usec = int(time.time() * 1.0e6) & ~3
        record = struct.pack(">Q", usec) + msg.get_msgbuf()
        try:
            with self._tlog_lock:
                if self._tlog is None:  # release() 可能已关
                    return
                self._tlog.write(record)
                self._tlog.flush()
        except Exception as exc:
            # 写日志失败不能影响控制链路，但要有一次可见告警
            if not self._tlog_error_logged:
                self._tlog_error_logged = True
                self.log.warning("tlog write failed: %s", exc)

    def _hook_send_logging(self) -> None:
        """把本端发出的报文也写进 tlog，否则日志只有下行、看不出我们发了什么。

        pymavlink 只在 recv_msg 里写 logfile，发送路径不写。这里用官方的
        send_callback（在 send() 打包完成后回调，msgbuf 已就绪）。
        不能改写 mav.send：收到首字节后 auto_mavlink_version() 会换掉
        self.mav 对象，打在旧对象上的补丁随之丢失；send_callback 则会被保留。
        """
        self._master.mav.set_send_callback(self._write_tlog)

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
            elif t == "COMMAND_ACK":
                # 统一由本线程收包，_wait_ack 只读 _acks，不再 recv_match 抢包
                self._acks[msg.command] = (msg.result, time.monotonic())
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
        """等待 COMMAND_ACK（读遥测线程写入的 _acks，不直接抢包）。"""
        if self._master is None:
            return False
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                entry = self._acks.get(command_id)
            if entry is not None:
                result, _ts = entry
                return result == mavutil.mavlink.MAV_RESULT_ACCEPTED
            time.sleep(0.02)
        return False

    def _send_command_long(self, command_id: int, *params) -> bool:
        if self._master is None:
            return False
        c = self.cfg
        # command_long_send 只接受 param1..param7，调用方传多少都补齐/截断到 7
        padded = (tuple(float(p) for p in params) + (0.0,) * 7)[:7]
        with self._lock:
            self._acks.pop(command_id, None)  # 丢弃旧 ACK，避免误判本次结果
        self._master.mav.command_long_send(
            c.target_system, c.target_component, command_id, 0, *padded)
        return self._wait_ack(command_id)

    def set_mode(self, mode: str) -> bool:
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
            self._telemetry_thread = None
        if self._master is not None:
            try:
                self._master.close()
            except Exception:
                pass
            self._master = None
        if self._tlog is not None:
            try:
                with self._tlog_lock:
                    self._tlog.flush()
                    self._tlog.close()
            except Exception:
                pass
            self._tlog = None
        with self._lock:
            self._telemetry.connected = False
