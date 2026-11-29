"""
mavlink_bridge.py —— pymavlink 通讯封装

两种连接模式：
- sitl    : UDP 连接 ArduPilot SITL（默认 udp:127.0.0.1:14550）
- serial  : 串口连接真机（默认 /dev/ttyAMA0，即飞控 Telem2）

关键保护：
1. 连接后等待 HEARTBEAT，超时则判定链路失效；
2. 发速度指令前显式切 GUIDED 模式并确认；
3. 每个控制周期检查链路新鲜度，失联立即返回 False 让上层停速。

MAVLink 消息：
- 下发 SET_POSITION_TARGET_LOCAL_NED（速度指令，机体系）
- 接收 ATTITUDE / LOCAL_POSITION_NED / HEARTBEAT / SYS_STATUS
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from typing import Optional

from pymavlink import mavutil

from control.visual_servo import VelocityCommand

logger = logging.getLogger(__name__)


@dataclass
class Telemetry:
    """最近一次收到的飞控遥测。"""

    attitude_q: Optional[list] = None       # [w, x, y, z]
    position_ned: Optional[list] = None     # [x, y, z] m
    velocity_ned: Optional[list] = None     # [vx, vy, vz] m/s
    armed: bool = False
    mode: str = "UNKNOWN"
    battery_pct: int = -1
    last_heartbeat: float = 0.0


class MAVLinkBridge:
    """封装 pymavlink 连接、遥测接收与速度指令下发。"""

    def __init__(self, cfg: dict):
        self.mode = cfg["mode"]
        self.target_system = int(cfg.get("target_system", 1))
        self.target_component = int(cfg.get("target_component", 1))
        self.heartbeat_timeout = float(cfg.get("heartbeat_timeout_s", 3.0))

        if self.mode == "sitl":
            self.endpoint = cfg["sitl_endpoint"]
        elif self.mode == "serial":
            self.endpoint = cfg["serial_port"]
            self.baud = int(cfg.get("baud", 115200))
        else:
            raise ValueError(f"未知的 link.mode: {self.mode}")

        self.master: Optional[mavutil.mavlink_connection] = None
        self.telemetry = Telemetry()
        self._guided_confirmed = False

    # ------------------------------------------------------------------
    def connect(self, timeout_s: float = 15.0) -> bool:
        """建立连接并等待第一条 HEARTBEAT。"""
        try:
            if self.mode == "sitl":
                self.master = mavutil.mavlink_connection(self.endpoint)
            else:
                self.master = mavutil.mavlink_connection(
                    self.endpoint, baud=self.baud
                )
        except Exception as exc:              # noqa: BLE001
            logger.error("MAVLink 连接失败: %s", exc)
            return False

        logger.info("等待飞控 HEARTBEAT (%s) ...", self.endpoint)
        try:
            self.master.wait_heartbeat(
                timeout=timeout_s,
                target_system=self.target_system,
                target_component=self.target_component,
            )
        except Exception as exc:              # noqa: BLE001
            logger.error("等待 HEARTBEAT 超时: %s", exc)
            return False

        self.telemetry.last_heartbeat = time.monotonic()
        logger.info("已连接系统 %d 组件 %d",
                    self.master.target_system, self.master.target_component)
        return True

    # ------------------------------------------------------------------
    @property
    def link_healthy(self) -> bool:
        """链路是否新鲜（最近 heartbeat_timeout 内有心跳）。"""
        if self.master is None:
            return False
        return (time.monotonic() - self.telemetry.last_heartbeat
                < self.heartbeat_timeout)

    # ------------------------------------------------------------------
    def poll(self) -> None:
        """非阻塞读取所有待处理消息，更新遥测缓存。"""
        if self.master is None:
            return
        while True:
            try:
                msg = self.master.recv_msg()
            except Exception:                 # noqa: BLE001
                break
            if msg is None:
                break
            self._handle_message(msg)

    # ------------------------------------------------------------------
    def _handle_message(self, msg) -> None:
        """按消息类型更新遥测。"""
        t = self.telemetry
        now = time.monotonic()

        if msg.get_type() == "HEARTBEAT":
            t.last_heartbeat = now
            t.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            t.mode = self.master.mode_mapping() and \
                next((k for k, v in self.master.mode_mapping().items()
                      if v == msg.custom_mode), "UNKNOWN") or "UNKNOWN"

        elif msg.get_type() == "ATTITUDE":
            # ArduPilot 的 ATTITUDE.q 是 [w, x, y, z]
            t.attitude_q = [msg.q0, msg.q1, msg.q2, msg.q3]

        elif msg.get_type() == "LOCAL_POSITION_NED":
            t.position_ned = [msg.x, msg.y, msg.z]
            t.velocity_ned = [msg.vx, msg.vy, msg.vz]

        elif msg.get_type() == "SYS_STATUS":
            if msg.battery_remaining >= 0:
                t.battery_pct = int(msg.battery_remaining)

    # ------------------------------------------------------------------
    def set_guided(self, retry: int = 3) -> bool:
        """切换到 GUIDED 模式（速度指令只有在 GUIDED 下才生效）。"""
        if self.master is None:
            return False
        mode = self.master.mode_mapping()
        if mode is None or "GUIDED" not in mode:
            logger.error("飞控未提供 GUIDED 模式")
            return False

        for attempt in range(retry):
            self.master.set_mode(mode["GUIDED"])
            time.sleep(0.3)
            self.poll()
            # 重新读 heartbeat 确认
            if self.telemetry.mode == "GUIDED":
                self._guided_confirmed = True
                logger.info("已切换到 GUIDED 模式")
                return True
            logger.warning("GUIDED 切换未确认，重试 %d/%d", attempt + 1, retry)

        return False

    # ------------------------------------------------------------------
    def send_velocity(self, cmd: VelocityCommand) -> bool:
        """
        发送机体系速度指令。

        type_mask 位含义（MAVLink SET_POSITION_TARGET_LOCAL_NED）：
          忽略位置(0x0007)、忽略加速度(0x0038)、
          忽略偏航角(0x0400)、保留偏航角速度(0x0800 不置位)。
          最终 mask = 0b0000_0111_1100_0111 = 0x07C7
        """
        if not self.link_healthy:
            logger.warning("链路不健康，拒绝发送速度指令")
            return False
        if self.master is None:
            return False
        if not self._guided_confirmed:
            if not self.set_guided():
                return False

        # MAV_FRAME_LOCAL_NED = 1，但速度分量是机体系：
        # ArduPilot 对 GUIDED 的 SET_POSITION_TARGET_LOCAL_NED 速度解释为
        # 机体 FRD 系（vx 前, vy 右, vz 下），与我们的 VelocityCommand 一致。
        self.master.mav.set_position_target_local_ned_send(
            int(time.time() * 1000) & 0xFFFFFFFF,
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0x07C7,                  # type_mask：只使能速度 + 偏航角速度
            0.0, 0.0, 0.0,           # x, y, z（忽略）
            cmd.vx, cmd.vy, cmd.vz,  # vx, vy, vz 机体系 m/s
            0.0, 0.0, 0.0,           # ax, ay, az（忽略）
            0.0,                     # yaw（忽略）
            cmd.yaw_rate,            # yaw_rate rad/s
        )
        return True

    # ------------------------------------------------------------------
    def send_hover(self) -> bool:
        """急停：发送零速度指令。"""
        return self.send_velocity(VelocityCommand())

    # ------------------------------------------------------------------
    def close(self) -> None:
        """断开连接。"""
        if self.master is not None:
            try:
                self.master.close()
            except Exception:          # noqa: BLE001
                pass
            self.master = None
