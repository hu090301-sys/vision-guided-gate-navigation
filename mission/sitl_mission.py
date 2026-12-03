"""
sitl_mission.py —— SITL 完整自主飞行状态机（11 状态）

IDLE → CONNECT → SET_GUIDED → ARM → TAKEOFF → SEARCH_RING → ALIGN_RING
     → PASS_RING → LAND → FINISH   （任意异常 → ABORT）

穿环与搜索阶段不依赖视觉，但仍要保持前飞与高度：
- _do_pass() 以 phase='pass' 调用视觉伺服，下发放前馈的前飞速度；
- _do_search() 以 phase='search' 并传入 alt_error，下发放高度保持 vz；
- 模式切换走公开的 set_mode()。
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from enum import Enum, auto

from vision.ring_detector import RingDetection, RingDetector


class SitlMissionState(Enum):
    IDLE = auto()
    CONNECT = auto()
    SET_GUIDED = auto()
    ARM = auto()
    TAKEOFF = auto()
    SEARCH_RING = auto()
    ALIGN_RING = auto()
    PASS_RING = auto()
    LAND = auto()
    FINISH = auto()
    ABORT = auto()


@dataclass
class SitlMissionParams:
    takeoff_alt_m: float = 1.5
    takeoff_timeout_s: float = 25.0
    search_timeout_s: float = 30.0
    search_retry_max: int = 3
    align_timeout_s: float = 20.0
    align_tolerance_px: float = 25.0
    align_consecutive_frames: int = 5
    pass_duration_s: float = 10.0
    land_timeout_s: float = 30.0
    hover_before_land_s: float = 2.0
    loop_hz: float = 15.0
    hold_altitude_at_search: bool = True


class SitlMission:
    """SITL 自主飞行任务状态机。"""

    def __init__(self, controller, camera, servo, params: SitlMissionParams | None = None,
                 logger=None, clock=None):
        self.controller = controller
        self.camera = camera
        self.servo = servo
        self.params = params or SitlMissionParams()
        self.log = logger
        self.clock = clock or time.monotonic
        self.state = SitlMissionState.IDLE
        self._state_since = self.clock()
        self._search_retries = 0
        self._align_streak = 0
        self._takeoff_cmd_sent = False
        self._abort_reason = ""
        self.path: list[str] = []

    def _log(self, msg: str) -> None:
        if self.log:
            self.log.info("[%s] %s", self.state.name, msg)

    def _transition(self, new: SitlMissionState) -> None:
        if self.state != new:
            self.state = new
            self._state_since = self.clock()
            self.path.append(new.name)
            self._log(f"-> {new.name}")

    def _elapsed(self) -> float:
        return self.clock() - self._state_since

    def step(self) -> SitlMissionState:
        try:
            return self._step_inner()
        except Exception as exc:  # 任意异常 → ABORT
            self._abort_reason = str(exc)
            self._log(f"exception -> ABORT: {exc}")
            self._transition(SitlMissionState.ABORT)
            try:
                self.controller.land()
            except Exception:
                pass
            return self.state

    def _step_inner(self) -> SitlMissionState:
        p = self.params
        s = self.state

        if s == SitlMissionState.IDLE:
            self._transition(SitlMissionState.CONNECT)

        elif s == SitlMissionState.CONNECT:
            if self.controller.connect():
                self._transition(SitlMissionState.SET_GUIDED)

        elif s == SitlMissionState.SET_GUIDED:
            # 调用公开 set_mode 接口
            if self.controller.set_mode("GUIDED"):
                self._transition(SitlMissionState.ARM)

        elif s == SitlMissionState.ARM:
            if self.controller.arm():
                self._transition(SitlMissionState.TAKEOFF)

        elif s == SitlMissionState.TAKEOFF:
            if not self._takeoff_cmd_sent:
                self.controller.takeoff(p.takeoff_alt_m)
                self._takeoff_cmd_sent = True
            if self.controller.telemetry.rel_alt_m >= 0.9 * p.takeoff_alt_m:
                self._transition(SitlMissionState.SEARCH_RING)
            elif self._elapsed() > p.takeoff_timeout_s:
                # 高度遥测迟迟不到就别继续下发送速度指令了
                self._abort_reason = (
                    f"takeoff timeout: rel_alt_m="
                    f"{self.controller.telemetry.rel_alt_m:.2f}")
                self._log(self._abort_reason)
                self._transition(SitlMissionState.ABORT)

        elif s == SitlMissionState.SEARCH_RING:
            self._do_search()

        elif s == SitlMissionState.ALIGN_RING:
            self._do_align()

        elif s == SitlMissionState.PASS_RING:
            self._do_pass()

        elif s == SitlMissionState.LAND:
            self.controller.send_velocity_body(0, 0, 0.2, 0)
            if self.controller.telemetry.rel_alt_m < 0.1 or self._elapsed() > p.land_timeout_s:
                self._transition(SitlMissionState.FINISH)

        elif s in (SitlMissionState.FINISH, SitlMissionState.ABORT):
            pass

        return self.state

    def _do_search(self) -> None:
        p = self.params
        frame = self.camera.get_frame()
        det = self._detect(frame)
        if det and det.found:
            self._transition(SitlMissionState.ALIGN_RING)
            return
        # 搜索阶段保持高度（blind + alt_error + phase='search'）
        alt_error = p.takeoff_alt_m - self.controller.telemetry.rel_alt_m
        if p.hold_altitude_at_search:
            vx, vy, vz, vyaw = self.servo.compute_velocity(
                0, 0, 1.0 / p.loop_hz, alt_error=alt_error,
                ring_visible=False, phase="search")
            self.controller.send_velocity_body(vx, vy, vz, 0.3)
        else:
            self.controller.send_velocity_body(0, 0, 0, 0.3)

        timeout = p.search_timeout_s + self._search_retries * 5.0
        if self._elapsed() > timeout:
            self._search_retries += 1
            if self._search_retries > p.search_retry_max:
                self._transition(SitlMissionState.ALIGN_RING)

    def _do_align(self) -> None:
        p = self.params
        frame = self.camera.get_frame()
        det = self._detect(frame)
        if not det or not det.found:
            self.controller.send_velocity_body(0, 0, 0, 0)
            if self._elapsed() > p.align_timeout_s:
                self._transition(SitlMissionState.PASS_RING)
            return
        cx, cy = det.center_xy
        ex = cx - frame.shape[1] / 2
        ey = cy - frame.shape[0] / 2
        self.controller.send_velocity_body(
            *self.servo.compute_velocity(ex, ey, 1.0 / p.loop_hz,
                                         phase="align"))
        if abs(ex) <= p.align_tolerance_px and abs(ey) <= p.align_tolerance_px:
            self._align_streak += 1
        else:
            self._align_streak = 0
        if self._align_streak >= p.align_consecutive_frames or self._elapsed() > p.align_timeout_s:
            self._transition(SitlMissionState.PASS_RING)

    def _do_pass(self) -> None:
        p = self.params
        if self._elapsed() > p.pass_duration_s:
            self._transition(SitlMissionState.LAND)
            return
        # phase='pass' 触发前馈前飞（不依赖视觉）
        vx, vy, vz, vyaw = self.servo.compute_velocity(
            0, 0, 1.0 / p.loop_hz, ring_visible=False, phase="pass")
        self.controller.send_velocity_body(vx, vy, vz, vyaw)

    def _detect(self, frame) -> RingDetection | None:
        if not hasattr(self, "_detector"):
            self._detector = RingDetector()
        return self._detector.detect(frame)

    def release(self) -> None:
        self.controller.release()
        self.camera.release()
