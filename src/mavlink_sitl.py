"""
mavlink_sitl.py —— SITL MAVLink 控制器

基于 pymavlink，直接对接 ArduPilot，不借助中间件。

时序常量：
  _SITL_CONNECT_TIMEOUT   = 10.0 s   等待 HEARTBEAT
  _TELEMETRY_POLL_INTERVAL= 0.05 s   遥测轮询
  _HEARTBEAT_TIMEOUT      = 5.0 s    这么久没有 HEARTBEAT 视为链路丢失
  _CMD_ACK_TIMEOUT        = 5.0 s    等待 COMMAND_ACK
  _DISARM_RETRY_COUNT     = 6        上锁被拒后的最多重试次数（普通上锁，不强制）
  _DISARM_RETRY_INTERVAL  = 0.5 s    每次重试间隔，给飞控完成 land_complete 的时间
  _HEARTBEAT_HZ_DEFAULT   = 0        默认不发心跳（历史行为，见 ADR-13）

线程安全：遥测由守护线程解析，所有快照读写用 threading.Lock 保护。
失效保护：心跳超时或遥测线程退出都会把 `connected` 置假，任务机据此立即中止。
"""

from __future__ import annotations

import struct
import threading
import time
from dataclasses import dataclass
from pathlib import Path

from pymavlink import mavutil

from .safety import SafetyConfig, guard_arm, guard_takeoff
from .utils import setup_logger

_SITL_CONNECT_TIMEOUT = 10.0
_TELEMETRY_POLL_INTERVAL = 0.05
_HEARTBEAT_TIMEOUT = 5.0   # 超过这么久没收到 HEARTBEAT，视为链路丢失
_CMD_ACK_TIMEOUT = 5.0
# 触地瞬间飞控可能还没完成 land_complete 判定，普通上锁会被安全check拒绝（ACK=4）。
# 短时间重试给飞控收敛的时间；始终用普通上锁（param2=0），不跳过安全检查，
# 避免在真机上把仍在空中的飞行器强制停电机。
_DISARM_RETRY_COUNT = 6
_DISARM_RETRY_INTERVAL = 0.5


@dataclass
class SitlConfig:
    connection_string: str = "udp:127.0.0.1:14550"
    system_id: int = 255
    component_id: int = 190
    target_system: int = 1
    target_component: int = 1
    telemetry_log_path: str | None = None  # 有值时写 tlog 遥测日志
    # >0 时按此频率发 HEARTBEAT，让飞控的 FS_GCS_ENABLE 保护真正生效。
    # 默认 0 = 不发，保持历史行为；真机改这个之前必须先确认返航点与场地。
    send_heartbeat_hz: float = 0.0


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
        self._heartbeat_thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._telemetry = self._fresh_telemetry()
        self.velocity_history: list[tuple[float, float, float, float]] = []
        # COMMAND_ACK 由遥测线程统一收取，_wait_ack 只读这里，
        # 避免两个线程争用同一条连接把 ACK 抢丢。
        # _acks[command] = (result, 收到时刻)；_ack_since[command] = 本条指令发出时刻。
        # 只认"发出之后"到达的 ACK，否则上一条超时指令的迟到 ACK 会被当成本条的结果。
        self._acks: dict[int, tuple[int, float]] = {}
        self._ack_since: dict[int, float] = {}
        self._has_position = False  # 是否收到过 GLOBAL_POSITION_INT
        # 供 PoseCamera 渲染用的机体位姿，由遥测线程更新。
        # 位置用 NED 局部坐标（相对起飞点），姿态用四元数 (w,x,y,z) body→NED。
        # 拿不到遥测时给原点+单位四元数：渲染出的环在固定位置，
        # 与 MockCamera 不同——它不会自己向画面中心挪。
        self._pose_position = (0.0, 0.0, 0.0)
        self._pose_quaternion = (1.0, 0.0, 0.0, 0.0)
        self._last_heartbeat = 0.0  # 最近一次 HEARTBEAT 的单调时刻
        self._link_lost_logged = False  # 链路丢失只告警一次，恢复后重新武装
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
            # 日志只是旁路：打不开（目录不存在、只读介质）就降级为不记录，
            # 不能让整个连接失败——那是控制链路，不是日志链路。
            try:
                log_path = Path(c.telemetry_log_path)
                log_path.parent.mkdir(parents=True, exist_ok=True)
                self._tlog = open(log_path, "wb")  # noqa: SIM115 — 由 release() 关闭
            except OSError as exc:
                self._tlog = None
                self.log.warning("telemetry log disabled, cannot open %s: %s",
                                 c.telemetry_log_path, exc)
            else:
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
        self._start_heartbeat_thread()
        self.log.info("SITL connected: %s", c.connection_string)
        return True

    def _start_heartbeat_thread(self) -> None:
        """按配置周期发 GCS 心跳，让飞控的 FS_GCS_ENABLE 保护有条件触发。

        飞控只在见过 SYSID_MYGCS（默认 255）心跳后才检查 GCS 失效保护
        （源码 sysid_mygcs_seen() 只在 HEARTBEAT/RC_CHANNELS_OVERRIDE/
        MANUAL_CONTROL 里调用）。本控制器默认不发心跳，所以那层保护
        是"配了但不触发"——见 docs/results.md §8。

        默认 send_heartbeat_hz=0 时一条不发，保持历史行为。
        真机开启前必须确认返航点与场地：上位机卡死超过 FS_GCS_TIMEOUT
        （默认 5 s）飞控会按 FS_GCS_ENABLE 动作（=1 是 RTL）。
        """
        hz = float(self.cfg.send_heartbeat_hz)
        if hz <= 0 or self._master is None:
            return
        interval = 1.0 / hz

        def worker():
            while not self._stop_event.is_set():
                try:
                    self._master.mav.heartbeat_send(
                        mavutil.mavlink.MAV_TYPE_GCS,
                        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                        0, 0,
                        mavutil.mavlink.MAV_STATE_ACTIVE)
                except Exception as exc:
                    # 心跳失败不能影响主控制链路；告警一次即可
                    if not getattr(self, "_heartbeat_error_logged", False):
                        self._heartbeat_error_logged = True
                        self.log.warning("heartbeat send failed: %s", exc)
                self._stop_event.wait(interval)

        self._heartbeat_thread = threading.Thread(
            target=worker, name="sitl-heartbeat", daemon=True)
        self._heartbeat_thread.start()
        self.log.info("GCS heartbeat enabled at %.1f Hz (sysid %d)",
                      hz, self.cfg.system_id)

    def _start_telemetry_thread(self) -> None:
        self._stop_event.clear()
        self._link_lost_logged = False
        with self._lock:
            self._last_heartbeat = time.monotonic()

        def worker():
            consecutive_errors = 0
            try:
                while not self._stop_event.is_set():
                    try:
                        self._poll_once()
                        consecutive_errors = 0
                    except Exception as exc:
                        # 遥测线程是守护线程，死了没人知道：高度会停在最后一个值上，
                        # 任务机却还在往下飞。所以这里不让异常把线程带死。
                        consecutive_errors += 1
                        if consecutive_errors == 1:
                            self.log.warning("telemetry poll error: %s", exc)
                    self._check_link()
                    self._stop_event.wait(_TELEMETRY_POLL_INTERVAL)
            finally:
                # 看门狗：线程无论怎么退出（异常、被回收），链路状态都必须跟着掉下来，
                # 否则快照里会一直是一个"已连接"的假象。
                self._on_telemetry_thread_exit()

        self._telemetry_thread = threading.Thread(
            target=worker, name="sitl-telemetry", daemon=True)
        self._telemetry_thread.start()

    def _check_link(self) -> None:
        """心跳失效保护：`connected` 只在收到 HEARTBEAT 时置真是不够的，
        心跳停了也得置假，否则上层拿着一份冻住的遥测继续飞。"""
        with self._lock:
            if not self._telemetry.connected:
                return
            silent = time.monotonic() - self._last_heartbeat
            if silent > _HEARTBEAT_TIMEOUT:
                self._telemetry.connected = False
                log_it = not self._link_lost_logged
                self._link_lost_logged = True
            else:
                return
        if log_it:
            self.log.error("no heartbeat for %.1fs, link marked down", silent)

    def _on_telemetry_thread_exit(self) -> None:
        with self._lock:
            was_connected = self._telemetry.connected
            self._telemetry.connected = False
        if was_connected and not self._stop_event.is_set():
            self.log.error("telemetry thread exited, link marked down")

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
        """按 tlog 格式记录一条报文（8 字节大端 usec + 原始字节）。

        `_msgbuf` 只有在 pack() 之后才是带帧头与 CRC 的完整帧：收到的报文
        解码时自带，发出的报文由 send() 先 pack 再触发回调。没 pack 过的报文
        这里是空的，写进去只是一段无法解析的垃圾，所以直接跳过。
        """
        if self._tlog is None or msg.get_type() == "BAD_DATA":
            return
        raw = msg.get_msgbuf()
        if not raw:
            return
        usec = int(time.time() * 1.0e6) & ~3
        record = struct.pack(">Q", usec) + raw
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
                self._last_heartbeat = time.monotonic()
                if not tele.connected and self._link_lost_logged:
                    self._link_lost_logged = False
                    self.log.info("heartbeat resumed, link marked up")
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
                self._has_position = True
                tele.rel_alt_m = msg.relative_alt / 1000.0
                tele.lat = msg.lat / 1e7
                tele.lon = msg.lon / 1e7
                tele.heading_deg = msg.hdg / 100.0
            elif t == "LOCAL_POSITION_NED":
                self._pose_position = (float(msg.x), float(msg.y), float(msg.z))
            elif t == "ATTITUDE":
                q = getattr(msg, "q", None)
                if q is not None and len(q) >= 4:
                    # pymavlink 的 ATTITUDE.q 是 [w, x, y, z]（body→NED）
                    self._pose_quaternion = (float(q[0]), float(q[1]),
                                             float(q[2]), float(q[3]))
            elif t == "VFR_HUD":
                tele.ground_speed_m_s = float(msg.groundspeed)
                # 兜底只在还没收到过 GLOBAL_POSITION_INT 时生效。
                # 收到之后 rel_alt 以它为准：地面附近合法的负值读数
                # 不能被 VFR_HUD.alt 覆盖，否则高度判据会出现两个来源打架。
                if not self._has_position:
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

    @property
    def pose(self):
        """给 PoseCamera 的机体位姿快照：(xyz_ned, quaternion_wxyz)。

        锁内拷贝成 tuple，渲染线程读到的永远是一致的一帧，
        不会拿到"位置更新了、姿态还没更新"的中间态。
        """
        with self._lock:
            return (self._pose_position, self._pose_quaternion)

    def is_in_air(self) -> bool:
        return self.telemetry.rel_alt_m > 0.1

    # ---- 指令 ----
    def _wait_ack(self, command_id: int, timeout: float = _CMD_ACK_TIMEOUT) -> bool:
        """等待 COMMAND_ACK（读遥测线程写入的 _acks，不直接抢包）。

        只接受在本条指令发出之后到达的 ACK（按 `_ack_since` 过滤）。
        """
        if self._master is None:
            return False
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                entry = self._acks.get(command_id)
                since = self._ack_since.get(command_id, 0.0)
            if entry is not None and entry[1] >= since:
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
            self._ack_since[command_id] = time.monotonic()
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

    def disarm(self) -> bool:
        """上锁。朝安全方向的操作，不需要安全栅栏放行。

        触地瞬间飞控常未完成 land_complete 判定，此时普通上锁会被安全检查
        拒绝（COMMAND_ACK result=4）。短间隔重试给飞控收敛时间；始终用普通
        上锁（param2=0），不传强制上锁 magic 值，避免真机上误停电机。
        重试耗尽仍失败就返回 False，由任务层照旧留痕。
        """
        ok = False
        # 用实例属性而非模块常量，测试可把间隔改成 0 避免真的 sleep。
        count = getattr(self, "_disarm_retry_count", _DISARM_RETRY_COUNT)
        interval = getattr(self, "_disarm_retry_interval", _DISARM_RETRY_INTERVAL)
        for attempt in range(count + 1):
            ok = self._send_command_long(
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0,
                0, 0, 0, 0, 0, 0)
            if ok:
                break
            if attempt < count:
                time.sleep(interval)
        if ok:
            with self._lock:
                self._telemetry.armed = False
        return ok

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
        if self._heartbeat_thread is not None:
            self._heartbeat_thread.join(timeout=1.0)
            self._heartbeat_thread = None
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
