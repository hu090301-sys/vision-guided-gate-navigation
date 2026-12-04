"""test_sitl_controller.py —— SITL 控制器的链路层细节（不起网络、不连飞控）

覆盖的都是对着真 SITL 很难稳定复现、但真机上会出事的边界：
ACK 新旧不分、遥测日志打不开拖垮连接、高度兜底覆盖合法读数、tlog 写出格式。
"""

import time

import pytest
from pymavlink import mavutil
from src.mavlink_sitl import SitlConfig, SitlController


class _FakeMaster:
    """只实现 connect()/release() 会碰到的接口。"""

    def __init__(self, heartbeat=None):
        self.heartbeat = heartbeat
        self.closed = False
        self.mav = _FakeMav()

    def wait_heartbeat(self, timeout=None):
        return self.heartbeat

    def close(self):
        self.closed = True


class _FakeMav:
    def set_send_callback(self, cb):
        self.send_callback = cb

    def heartbeat_encode(self):
        # heartbeat_encode 是带必填位置参数的，不是无参函数
        link = mavutil.mavlink.MAVLink(None)
        msg = link.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        # 真实发送路径里 send() 会先 pack，_msgbuf 此时才是带帧头与 CRC 的完整帧
        msg.pack(link)
        return msg

    def unpacked_heartbeat(self):
        return mavutil.mavlink.MAVLink(None).heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)


ARM_DISARM = mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
ACCEPTED = mavutil.mavlink.MAV_RESULT_ACCEPTED


def make_controller(tmp_path, log_path=None):
    cfg = SitlConfig(telemetry_log_path=str(tmp_path / log_path) if log_path else None)
    ctl = SitlController(cfg)
    ctl._master = _FakeMaster()
    return ctl


# ---- ACK 新旧 ----

def test_stale_ack_is_not_taken_as_this_commands_result():
    """上一条超时指令的迟到 ACK 不能算到本条头上。"""
    ctl = make_controller(None)
    now = time.monotonic()
    ctl._acks[ARM_DISARM] = (ACCEPTED, now - 1.0)   # 1 s 前收到的旧 ACK
    ctl._ack_since[ARM_DISARM] = now               # 本条刚刚发出
    assert ctl._wait_ack(ARM_DISARM, timeout=0.1) is False


def test_fresh_ack_after_send_is_accepted():
    ctl = make_controller(None)
    ctl._ack_since[ARM_DISARM] = time.monotonic()
    ctl._acks[ARM_DISARM] = (ACCEPTED, time.monotonic())
    assert ctl._wait_ack(ARM_DISARM, timeout=0.1) is True


def test_rejected_ack_is_reported_as_failure():
    ctl = make_controller(None)
    ctl._ack_since[ARM_DISARM] = time.monotonic()
    ctl._acks[ARM_DISARM] = (mavutil.mavlink.MAV_RESULT_TEMPORARILY_REJECTED,
                             time.monotonic())
    assert ctl._wait_ack(ARM_DISARM, timeout=0.1) is False


def test_no_master_means_no_ack():
    ctl = make_controller(None)
    ctl._master = None
    assert ctl._wait_ack(ARM_DISARM, timeout=0.01) is False


# ---- 遥测日志只是旁路 ----

def test_unwritable_tlog_does_not_break_connect(tmp_path, monkeypatch):
    """日志路径打不开 → 降级为不记录并告警，连接流程照常往下走。"""
    blocker = tmp_path / "blocker"
    blocker.write_text("i am a file, not a directory")
    # 路径的父目录是个普通文件：mkdir 必然 OSError
    cfg = SitlConfig(telemetry_log_path=str(blocker / "sub" / "x.tlog"))
    ctl = SitlController(cfg)
    master = _FakeMaster(heartbeat=object())
    monkeypatch.setattr(mavutil, "mavlink_connection", lambda *a, **k: master)

    assert ctl.connect() is True
    assert ctl._tlog is None
    ctl.release()


def test_missing_heartbeat_reports_connect_failure(tmp_path, monkeypatch):
    cfg = SitlConfig(telemetry_log_path=str(tmp_path / "deep" / "dir" / "mav.tlog"))
    ctl = SitlController(cfg)
    master = _FakeMaster(heartbeat=None)
    monkeypatch.setattr(mavutil, "mavlink_connection", lambda *a, **k: master)

    assert ctl.connect() is False
    assert master.closed
    assert ctl.telemetry.connected is False


def test_tlog_parent_directory_is_created(tmp_path, monkeypatch):
    cfg = SitlConfig(telemetry_log_path=str(tmp_path / "a" / "b" / "mav.tlog"))
    ctl = SitlController(cfg)
    master = _FakeMaster(heartbeat=object())
    monkeypatch.setattr(mavutil, "mavlink_connection", lambda *a, **k: master)

    assert ctl.connect() is True
    assert ctl._tlog is not None
    ctl.release()
    assert (tmp_path / "a" / "b" / "mav.tlog").exists()


# ---- 高度兜底 ----

class _Msg:
    """只带类型名和字段的最小报文桩，_handle_message 只用这两样。"""

    def __init__(self, name, **fields):
        self._name = name
        self.__dict__.update(fields)

    def get_type(self):
        return self._name


def _msg(ctl, name, **fields):
    return _Msg(name, **fields)


def test_vfr_hud_alt_is_fallback_before_first_position():
    ctl = make_controller(None)
    ctl._handle_message(_msg(ctl, "VFR_HUD", groundspeed=1.5, alt=2.5))
    assert ctl.telemetry.rel_alt_m == 2.5


def test_vfr_hud_does_not_override_negative_position_altitude():
    """地面附近 GLOBAL_POSITION_INT 给出 -0.006 是合法读数，不能被 VFR_HUD.alt 盖掉。"""
    ctl = make_controller(None)
    ctl._handle_message(
        _msg(ctl, "GLOBAL_POSITION_INT", relative_alt=-6, lat=0, lon=0, hdg=0))
    assert ctl.telemetry.rel_alt_m == pytest.approx(-0.006)
    ctl._handle_message(_msg(ctl, "VFR_HUD", groundspeed=1.0, alt=1.2))
    assert ctl.telemetry.rel_alt_m == pytest.approx(-0.006)


# ---- tlog 写出格式 ----

def test_written_tlog_round_trips_through_pymavlink(tmp_path):
    """自己写的 tlog 必须能被 pymavlink 当标准 tlog 读回来。"""
    ctl = make_controller(tmp_path, "mav.tlog")
    frame_len = len(ctl._master.mav.heartbeat_encode().get_msgbuf())
    ctl._tlog = open(tmp_path / "mav.tlog", "wb")  # noqa: SIM115 — release() 负责关闭
    for _ in range(3):
        ctl._write_tlog(ctl._master.mav.heartbeat_encode())
    # 没经过 pack 的报文没有完整帧：必须跳过，不能写出解析不了的垃圾帧
    ctl._write_tlog(ctl._master.mav.unpacked_heartbeat())
    ctl.release()

    path = tmp_path / "mav.tlog"
    # 每条记录 = 8 字节时间戳 + 完整帧；第 4 条（未 pack）不占字节
    assert path.stat().st_size == 3 * (8 + frame_len)
    conn = mavutil.mavlogfile(str(path))
    read = []
    try:
        while True:
            msg = conn.recv_match(blocking=False)
            if msg is None:
                break
            read.append(msg.get_type())
    finally:
        conn.close()
    assert read == ["HEARTBEAT"] * 3


def test_write_tlog_failure_is_swallowed_and_logged_once(tmp_path):
    ctl = make_controller(tmp_path, "mav.tlog")

    class _Broken:
        def write(self, data):
            raise OSError("disk full")

        def flush(self):
            pass

        def close(self):
            pass

    ctl._tlog = _Broken()
    ctl._write_tlog(ctl._master.mav.heartbeat_encode())
    ctl._write_tlog(ctl._master.mav.heartbeat_encode())
    assert ctl._tlog_error_logged is True
    ctl._tlog = None


def test_disarm_sends_zero_param():
    """上锁走 COMPONENT_ARM_DISARM param1=0。

    command_long_send 的位置参数依次是
    target_system, target_component, command, confirmation, param1..7。
    飞控的 ACK 在指令发出之后到达，这里由假的下发函数模拟它。
    """
    sent = []
    ctl = make_controller(None)

    class _Recorder(_FakeMav):
        def command_long_send(self, *args):
            sent.append(args)
            # 指令已发出 → 飞控回一条"已接受"的 ACK
            ctl._acks[ARM_DISARM] = (ACCEPTED, time.monotonic())

    ctl._master.mav = _Recorder()
    assert ctl.disarm() is True
    target_sys, target_comp, command, confirmation, param1 = sent[0][:5]
    assert (target_sys, target_comp) == (ctl.cfg.target_system, ctl.cfg.target_component)
    assert command == ARM_DISARM
    assert confirmation == 0
    assert param1 == 0.0
    assert len(sent[0]) == 4 + 7, "confirmation + param1..7"
    assert ctl.telemetry.armed is False


def test_disarm_retries_on_rejected_ack_then_succeeds(monkeypatch):
    """触地瞬间飞控未完成 land_complete 会回 ACK=4；重试后应能上锁成功。"""
    sent = []
    ctl = make_controller(None)
    ctl._disarm_retry_interval = 0.0     # 测试里不真的 sleep
    sleep_calls = []
    monkeypatch.setattr("src.mavlink_sitl.time.sleep", lambda s: sleep_calls.append(s))

    class _Recorder(_FakeMav):
        def command_long_send(self, *args):
            sent.append(args)
            # 前两次拒绝（ACK=4），第三次接受
            result = mavutil.mavlink.MAV_RESULT_FAILED if len(sent) < 3 else ACCEPTED
            ctl._acks[ARM_DISARM] = (result, time.monotonic())

    ctl._master.mav = _Recorder()
    assert ctl.disarm() is True
    assert len(sent) == 3, "前两次被拒，第三次成功"
    assert len(sleep_calls) == 2, "两次重试各等一次"
    assert ctl.telemetry.armed is False


def test_disarm_retries_exhausted_returns_false(monkeypatch):
    """飞控一直拒绝时，重试耗尽返回 False，交给任务层留痕。"""
    sent = []
    ctl = make_controller(None)
    ctl._disarm_retry_count = 2
    ctl._disarm_retry_interval = 0.0
    monkeypatch.setattr("src.mavlink_sitl.time.sleep", lambda s: None)
    ctl._telemetry.armed = True

    class _Recorder(_FakeMav):
        def command_long_send(self, *args):
            sent.append(args)
            ctl._acks[ARM_DISARM] = (mavutil.mavlink.MAV_RESULT_FAILED, time.monotonic())

    ctl._master.mav = _Recorder()
    assert ctl.disarm() is False
    assert len(sent) == 3, "初始 1 次 + 2 次重试"
    assert ctl.telemetry.armed is True, "没上锁成功就不能把 armed 改成 False"


def test_disarm_retry_never_uses_force_magic(monkeypatch):
    """重试必须始终用普通上锁；param2 不能是强制上锁的 magic 值 21196。"""
    sent = []
    ctl = make_controller(None)
    ctl._disarm_retry_count = 2
    ctl._disarm_retry_interval = 0.0
    monkeypatch.setattr("src.mavlink_sitl.time.sleep", lambda s: None)

    class _Recorder(_FakeMav):
        def command_long_send(self, *args):
            sent.append(args)
            ctl._acks[ARM_DISARM] = (mavutil.mavlink.MAV_RESULT_FAILED, time.monotonic())

    ctl._master.mav = _Recorder()
    assert ctl.disarm() is False
    for args in sent:
        # 位置参数：sys, comp, cmd, confirmation, param1..7 → param2 是 args[5]
        assert args[5] == 0.0, "param2=0，不得传 21196 强制上锁 magic"


def test_arm_sends_one_param():
    sent = []
    ctl = make_controller(None)

    class _Recorder(_FakeMav):
        def command_long_send(self, *args):
            sent.append(args)
            ctl._acks[ARM_DISARM] = (ACCEPTED, time.monotonic())

    ctl._master.mav = _Recorder()
    assert ctl.arm() is True
    assert sent[0][4] == 1.0
    assert ctl.telemetry.armed is True


# ---- 心跳失效保护与遥测线程看门狗 ----

def _mark_connected(ctl):
    with ctl._lock:
        ctl._telemetry.connected = True
        ctl._last_heartbeat = time.monotonic()


def test_silent_heartbeats_mark_link_down():
    """心跳停了，connected 必须置假——不能让上层拿着冻住的遥测继续飞。"""
    ctl = make_controller(None)
    _mark_connected(ctl)
    ctl._last_heartbeat -= 10.0
    ctl._check_link()
    assert ctl.telemetry.connected is False


def test_fresh_heartbeat_keeps_link_up():
    ctl = make_controller(None)
    _mark_connected(ctl)
    ctl._check_link()
    assert ctl.telemetry.connected is True


def test_link_loss_is_logged_once_until_heartbeat_resumes(caplog):
    import logging

    ctl = make_controller(None)
    _mark_connected(ctl)
    ctl._last_heartbeat -= 10.0
    with caplog.at_level(logging.INFO, logger="mavlink-sitl"):
        ctl._check_link()                                      # 第 1 次丢失：告警
        ctl._check_link()                                      # 同一次丢失内不重复告警
        ctl._handle_message(_Msg("HEARTBEAT", base_mode=0, custom_mode=0))  # 恢复
        ctl._last_heartbeat -= 10.0
        ctl._check_link()                                      # 再次丢失：重新告警
    assert caplog.text.count("link marked down") == 2
    assert "link marked up" in caplog.text


def test_heartbeat_restores_link_after_loss():
    ctl = make_controller(None)
    _mark_connected(ctl)
    ctl._last_heartbeat -= 10.0
    ctl._check_link()
    assert ctl.telemetry.connected is False
    ctl._handle_message(_Msg("HEARTBEAT", base_mode=0, custom_mode=0))
    assert ctl.telemetry.connected is True


def test_telemetry_thread_exit_marks_link_down():
    """线程无论怎么退出，链路状态都要跟着掉下来。"""
    ctl = make_controller(None)
    _mark_connected(ctl)
    ctl._on_telemetry_thread_exit()
    assert ctl.telemetry.connected is False


def test_planned_release_does_not_cry_link_lost(caplog):
    import logging

    ctl = make_controller(None)
    _mark_connected(ctl)
    ctl._stop_event.set()          # release() 会先置停止事件，属于计划内退出
    with caplog.at_level(logging.ERROR, logger="mavlink-sitl"):
        ctl._on_telemetry_thread_exit()
    assert "telemetry thread exited" not in caplog.text


def test_telemetry_thread_survives_a_poll_error():
    """一次收包异常不能把遥测线程带死；之后的轮询要照常进行。"""
    import threading

    ctl = make_controller(None)
    ctl._master = _FakeMaster()
    succeeded = threading.Event()
    calls = {"n": 0}

    def flaky_poll():
        calls["n"] += 1
        if calls["n"] == 1:
            raise RuntimeError("transient receive error")
        if calls["n"] >= 3:
            succeeded.set()

    ctl._poll_once = flaky_poll
    ctl._start_telemetry_thread()
    try:
        assert succeeded.wait(timeout=2.0), "线程应在首次异常后继续轮询"
        assert ctl._telemetry_thread.is_alive()
    finally:
        ctl.release()
    assert ctl._telemetry_thread is None


# ---- GCS 心跳（队列 05）----

class _HeartbeatMav(_FakeMav):
    """记录 heartbeat_send 的调用参数。"""

    def __init__(self):
        super().__init__()
        self.sent = []

    def heartbeat_send(self, typ, autopilot, base_mode, custom_mode, status):
        self.sent.append((typ, autopilot, base_mode, custom_mode, status))


def test_heartbeat_disabled_by_default(tmp_path, monkeypatch):
    """默认 0 Hz：一条不发，保持历史行为。"""
    cfg = SitlConfig(telemetry_log_path=None)
    ctl = SitlController(cfg)
    master = _FakeMaster(heartbeat=object())
    master.mav = _HeartbeatMav()
    monkeypatch.setattr(mavutil, "mavlink_connection", lambda *a, **k: master)

    assert ctl.connect() is True
    ctl.release()
    assert master.mav.sent == []


def test_heartbeat_sent_periodically_when_enabled(tmp_path, monkeypatch):
    """开启后按间隔发 GCS 心跳；release 后线程回收、不再发。"""
    cfg = SitlConfig(telemetry_log_path=None, send_heartbeat_hz=20.0)
    ctl = SitlController(cfg)
    master = _FakeMaster(heartbeat=object())
    master.mav = _HeartbeatMav()
    monkeypatch.setattr(mavutil, "mavlink_connection", lambda *a, **k: master)

    assert ctl.connect() is True
    # 20 Hz → 50 ms 间隔；给 300 ms 应能攒到若干条
    deadline = time.monotonic() + 0.3
    while len(master.mav.sent) < 3 and time.monotonic() < deadline:
        time.sleep(0.02)
    assert len(master.mav.sent) >= 3, "应按配置周期发送"
    typ, autopilot, _, _, status = master.mav.sent[0]
    assert typ == mavutil.mavlink.MAV_TYPE_GCS
    assert autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID
    assert status == mavutil.mavlink.MAV_STATE_ACTIVE

    ctl.release()
    assert ctl._heartbeat_thread is None
    count_at_release = len(master.mav.sent)
    time.sleep(0.15)
    assert len(master.mav.sent) == count_at_release, "release 后不得继续发"


def test_heartbeat_thread_dies_with_send_error_without_breaking_link(tmp_path, monkeypatch):
    """发送异常只告警一次，不能把控制链路带死。"""
    cfg = SitlConfig(telemetry_log_path=None, send_heartbeat_hz=10.0)
    ctl = SitlController(cfg)
    master = _FakeMaster(heartbeat=object())

    class _Broken(_HeartbeatMav):
        def heartbeat_send(self, *args):
            raise OSError("send failed")

    master.mav = _Broken()
    monkeypatch.setattr(mavutil, "mavlink_connection", lambda *a, **k: master)
    assert ctl.connect() is True
    time.sleep(0.2)
    assert ctl.telemetry.connected is True, "心跳发送失败不应影响链路"
    assert ctl._heartbeat_error_logged is True
    ctl.release()
