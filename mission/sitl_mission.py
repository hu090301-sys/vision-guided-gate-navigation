"""
sitl_mission.py —— SITL 完整自主飞行状态机（11 状态）

IDLE → CONNECT → SET_GUIDED → ARM → TAKEOFF → SEARCH_RING → ALIGN_RING
     → PASS_RING → LAND → FINISH   （任意异常 → ABORT）

穿环与搜索阶段不依赖视觉，但仍要保持前飞与高度：
- _do_pass() 以 phase='pass' 调用视觉伺服，下发放前馈的前飞速度；
- _do_search() 以 phase='search' 并传入 alt_error，下发放高度保持 vz；
- 模式切换走公开的 set_mode()。

中止条件（都转 ABORT）：任意异常、链路丢失、CONNECT / SET_GUIDED / ARM /
TAKEOFF 阶段超时、降落超时仍在空中；真机模式下丢目标（blind_pass_on_lost_target=False）。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, replace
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
    # CONNECT / SET_GUIDED / ARM / TAKEOFF 各自有超时，超时即 ABORT。
    # arm 默认给得宽：冷启动后陀螺/EKF 稳定期内解锁会被连续拒绝十几秒，
    # 这是正常现象，不能当失败；但也不能无限等——预检不通过时它永远不会成功。
    connect_timeout_s: float = 30.0
    set_guided_timeout_s: float = 15.0
    arm_timeout_s: float = 60.0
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
    # 目标丢失后是否仍按前馈盲飞穿环。仿真里是"感知失效时的降级路径"，
    # 可以观察；真机上没看到环就往前飞 10 m 是撞墙，必须 ABORT。
    # main.py 用 SafetyConfig.simulation_mode 填这个值。
    blind_pass_on_lost_target: bool = True


class SitlMission:
    """SITL 自主飞行任务状态机。"""

    def __init__(self, controller, camera, servo, params: SitlMissionParams | None = None,
                 logger=None, clock=None, blind_pass_on_lost_target: bool | None = None):
        self.controller = controller
        self.camera = camera
        self.servo = servo
        self.params = params or SitlMissionParams()
        if blind_pass_on_lost_target is not None:
            # 用 replace 生成新实例，不就地改调用方传入的参数对象
            self.params = replace(
                self.params, blind_pass_on_lost_target=blind_pass_on_lost_target)
        self.log = logger
        self.clock = clock or time.monotonic
        self.state = SitlMissionState.IDLE
        self._state_since = self.clock()
        self._search_retries = 0
        self._align_streak = 0
        self._takeoff_cmd_sent = False
        self._land_cmd_sent = False
        self._abort_reason = ""
        self.path: list[str] = []

    @property
    def abort_reason(self) -> str:
        """转 ABORT 的原因；正常结束为空串。"""
        return self._abort_reason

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

    def _abort(self, reason: str) -> None:
        """记录原因并转 ABORT。上锁状态下的超时/丢目标统一走这里。"""
        self._abort_reason = reason
        self._log(f"{reason} -> ABORT")
        self._transition(SitlMissionState.ABORT)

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

        # 链路掉了要立刻发现，不能等下一阶段的超时：那可能是几十秒之后，
        # 而这期间下发的每一条指令都没有人执行，也读不到真实高度。
        # （CONNECT 阶段本来就在建链，终态不需要链路，这两个阶段不检查。）
        if (s not in (SitlMissionState.IDLE, SitlMissionState.CONNECT,
                      SitlMissionState.FINISH, SitlMissionState.ABORT)
                and not self.controller.telemetry.connected):
            self._abort("link lost")
            try:
                self.controller.land()
            except Exception:
                pass
            return self.state

        if s == SitlMissionState.IDLE:
            self._transition(SitlMissionState.CONNECT)

        elif s == SitlMissionState.CONNECT:
            if self.controller.connect():
                self._transition(SitlMissionState.SET_GUIDED)
            elif self._elapsed() > p.connect_timeout_s:
                self._abort(f"connect timeout: {p.connect_timeout_s:.0f}s")

        elif s == SitlMissionState.SET_GUIDED:
            # 调用公开 set_mode 接口
            if self.controller.set_mode("GUIDED"):
                self._transition(SitlMissionState.ARM)
            elif self._elapsed() > p.set_guided_timeout_s:
                self._abort("set_mode GUIDED timeout")

        elif s == SitlMissionState.ARM:
            if self.controller.arm():
                self._transition(SitlMissionState.TAKEOFF)
            elif self._elapsed() > p.arm_timeout_s:
                # 被拒通常是预检不过（未校准、EKF 未就绪），等下去不会自己好
                self._abort(f"arm timeout: {p.arm_timeout_s:.0f}s")

        elif s == SitlMissionState.TAKEOFF:
            if not self._takeoff_cmd_sent:
                self.controller.takeoff(p.takeoff_alt_m)
                self._takeoff_cmd_sent = True
            if self.controller.telemetry.rel_alt_m >= 0.9 * p.takeoff_alt_m:
                self._transition(SitlMissionState.SEARCH_RING)
            elif self._elapsed() > p.takeoff_timeout_s:
                # 高度遥测迟迟不到就别继续下发送速度指令了
                self._abort(
                    f"takeoff timeout: rel_alt_m="
                    f"{self.controller.telemetry.rel_alt_m:.2f}")

        elif s == SitlMissionState.SEARCH_RING:
            self._do_search()

        elif s == SitlMissionState.ALIGN_RING:
            self._do_align()

        elif s == SitlMissionState.PASS_RING:
            self._do_pass()

        elif s == SitlMissionState.LAND:
            self._do_land()

        elif s in (SitlMissionState.FINISH, SitlMissionState.ABORT):
            pass

        return self.state

    def _do_land(self) -> None:
        """交给飞控的 NAV_LAND 降落，飞控判定 landed 后自行上锁，再算 FINISH。

        两条不能省的收尾：
        - 触地必须上锁。否则任务结束时飞机留在地面、电机已解锁、还在 GUIDED，
          链路一断就是个没人管的已解锁飞行器。
        - 降落超时仍在空中，不能报 FINISH。那等于宣布任务成功、关闭链路，
          把一架悬停中的飞机留在空中。这种情况转 ABORT 并再下发一次自主降落。

        为什么不再用 send_velocity_body 手动下降：手动速度设定点会覆盖飞控自己的
        LAND 控制器，飞控收不到"已落地"的输入，就不会进入 land_complete，
        我们发的 disarm 会被安全检查拒绝（ACK=4），飞机落地后仍解锁。
        实测（SITL）把下降交给 MAV_CMD_NAV_LAND 后，飞控自行上锁，armed=False。
        """
        p = self.params
        tele = self.controller.telemetry

        # 进入 LAND 的第一帧下发一次 NAV_LAND，之后不再干预下降。
        if not self._land_cmd_sent:
            try:
                self.controller.land()
            except Exception as exc:
                self._log(f"land command exception: {exc}")
            self._land_cmd_sent = True

        if not tele.armed:
            # 飞控已完成 land_complete 并自行上锁
            self.controller.send_velocity_body(0, 0, 0, 0)
            self._transition(SitlMissionState.FINISH)
            return

        if self._elapsed() > p.land_timeout_s:
            # 超时仍解锁：不能报 FINISH 关链路，转 ABORT 并再下一道降落指令。
            self._abort(f"land timeout: rel_alt_m={tele.rel_alt_m:.2f}")
            try:
                self.controller.land()
            except Exception:
                pass
            return

        # 让出下降控制权：不再下发任何速度设定点。

    def _disarm(self) -> None:
        disarm = getattr(self.controller, "disarm", None)
        if not callable(disarm):
            return
        try:
            ok = bool(disarm())
        except Exception as exc:
            ok = False
            self._log(f"disarm exception: {exc}")
        if not ok:
            # 上锁失败不影响任务判定，但必须留痕，让看日志的人知道电机可能仍在转
            self._log("WARNING: disarm not acknowledged, motors may stay armed")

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
                if p.blind_pass_on_lost_target:
                    self._transition(SitlMissionState.ALIGN_RING)
                else:
                    self._abort("ring lost (search retries exhausted), "
                                "blind pass disabled")

    def _enter_without_target(self, why: str) -> None:
        """没找到环却要离开搜索/对准阶段时的去向。

        仿真：转 PASS_RING，观察感知失效后的降级路径（靠前馈盲飞再降落）。
        真机（blind_pass_on_lost_target=False）：ABORT。没看到环就往前飞
        `pass_duration_s × 1 m/s`，没有比这更直接的撞墙方式。
        """
        if self.params.blind_pass_on_lost_target:
            self._transition(SitlMissionState.PASS_RING)
        else:
            self._abort(f"ring lost ({why}), blind pass disabled")

    def _do_align(self) -> None:
        p = self.params
        frame = self.camera.get_frame()
        det = self._detect(frame)
        if not det or not det.found:
            self.controller.send_velocity_body(0, 0, 0, 0)
            if self._elapsed() > p.align_timeout_s:
                self._enter_without_target("align timeout without detection")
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
        # 穿环前段环仍在视场内（3 m 外、半径 0.5 m），这一段是唯一还能
        # 修正对准残差的机会：对准判据的 30 px 残差，前飞 3 m 会被航向
        # 偏差放大成几十厘米。环贴近/出框后检测自然失效，退化为盲飞前馈，
        # 不需要额外的模式切换分支。
        frame = self.camera.get_frame()
        det = self._detect(frame)
        visible = bool(det and det.found)
        ex = ey = 0.0
        if visible:
            cx, cy = det.center_xy
            ex = cx - frame.shape[1] / 2
            ey = cy - frame.shape[0] / 2
        vx, vy, vz, vyaw = self.servo.compute_velocity(
            ex, ey, 1.0 / p.loop_hz, ring_visible=visible, phase="pass")
        self.controller.send_velocity_body(vx, vy, vz, vyaw)

    def _detect(self, frame) -> RingDetection | None:
        if not hasattr(self, "_detector"):
            self._detector = RingDetector()
        return self._detector.detect(frame)

    def release(self) -> None:
        self.controller.release()
        self.camera.release()
