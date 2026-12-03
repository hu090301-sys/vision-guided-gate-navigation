"""
state_machine.py —— 通用状态机 + DemoSimulation

通用状态机 10 状态（少 SET_GUIDED）：
IDLE → CONNECT → ARM → TAKEOFF → SEARCH_RING → ALIGN_RING → PASS_RING → LAND → FINISH（异常→ABORT）

DemoSimulation：自封闭模拟器，圆环做高斯随机游走模拟风扰/抖动，
每帧用真实 HSV 检测器验证能否看到圆环（视觉算法在合成帧上真实执行）。
"""

from __future__ import annotations

import random
import time
from dataclasses import dataclass
from enum import Enum, auto

import numpy as np
from vision.ring_detector import RingDetector


class MissionState(Enum):
    IDLE = auto()
    CONNECT = auto()
    ARM = auto()
    TAKEOFF = auto()
    SEARCH_RING = auto()
    ALIGN_RING = auto()
    PASS_RING = auto()
    LAND = auto()
    FINISH = auto()
    ABORT = auto()


@dataclass
class MissionParams:
    takeoff_alt_m: float = 1.5
    search_timeout_s: float = 15.0
    align_tolerance_px: float = 30.0
    pass_duration_s: float = 2.0
    land_timeout_s: float = 20.0


class MissionStateMachine:
    """普通模式（demo/mock 飞控）的 10 状态机。"""

    def __init__(self, controller, camera, servo, params: MissionParams | None = None,
                 clock=None):
        self.controller = controller
        self.camera = camera
        self.servo = servo
        self.params = params or MissionParams()
        self.clock = clock or time.monotonic
        self.state = MissionState.IDLE
        self._since = self.clock()
        self.path: list[str] = []
        self.frame_count = 0

    def _transition(self, new: MissionState) -> None:
        if self.state != new:
            self.state = new
            self._since = self.clock()
            self.path.append(new.name)

    def step(self) -> MissionState:
        p = self.params
        if self.state == MissionState.IDLE:
            self._transition(MissionState.CONNECT)
        elif self.state == MissionState.CONNECT:
            if self.controller.connect():
                self._transition(MissionState.ARM)
        elif self.state == MissionState.ARM:
            if self.controller.arm():
                self._transition(MissionState.TAKEOFF)
        elif self.state == MissionState.TAKEOFF:
            self.controller.takeoff(p.takeoff_alt_m)
            self._transition(MissionState.SEARCH_RING)
        elif self.state == MissionState.SEARCH_RING:
            frame = self.camera.get_frame()
            self.frame_count += 1
            det = RingDetector().detect(frame)
            if det.found or self.clock() - self._since > p.search_timeout_s:
                self._transition(MissionState.ALIGN_RING)
        elif self.state == MissionState.ALIGN_RING:
            frame = self.camera.get_frame()
            self.frame_count += 1
            det = RingDetector().detect(frame)
            if det.found:
                cx, cy = det.center_xy
                ex = cx - frame.shape[1] / 2
                ey = cy - frame.shape[0] / 2
                self.controller.send_velocity_body(
                    *self.servo.compute_velocity(ex, ey, 1.0 / 15.0, phase="align"))
                if (abs(ex) <= p.align_tolerance_px and
                        abs(ey) <= p.align_tolerance_px):
                    self._transition(MissionState.PASS_RING)
            if self.clock() - self._since > 10.0:
                self._transition(MissionState.PASS_RING)
        elif self.state == MissionState.PASS_RING:
            self.controller.send_velocity_body(
                *self.servo.compute_velocity(0, 0, 1.0 / 15.0,
                                             ring_visible=False, phase="pass"))
            if self.clock() - self._since > p.pass_duration_s:
                self._transition(MissionState.LAND)
        elif self.state == MissionState.LAND:
            self.controller.land()
            self._transition(MissionState.FINISH)
        return self.state


@dataclass
class DemoConfig:
    takeoff_alt_m: float = 1.5
    takeoff_speed: float = 0.8
    land_speed: float = 0.6
    drone_xy_speed: float = 40.0
    ring_walk_speed: float = 8.0     # 高斯随机游走步长（风扰模拟）
    ring_walk_range: float = 160.0
    align_tolerance_px: float = 22.0
    search_retry_max: int = 3
    search_timeout_s: float = 4.0
    align_timeout_s: float = 10.0
    pass_duration_s: float = 1.8
    ring_radius: int = 90
    ring_thickness: int = 18
    ring_appear_delay: float = 2.0


class DemoSimulation:
    """自封闭 Demo 模拟器：五阶段完整任务剖面 + 高斯随机游走风扰。"""

    def __init__(self, cfg: DemoConfig | None = None, seed: int | None = None):
        self.cfg = cfg or DemoConfig()
        self.rng = random.Random(seed)
        self.detector = RingDetector()
        self.reset()

    def reset(self) -> None:
        c = self.cfg
        self.phase = 0
        self.t = 0.0
        self.drone_x = 0.0
        self.drone_y = 0.0
        self.drone_z = 0.0
        self.center_x = c.ring_walk_range * 0.4
        self.center_y = -c.ring_walk_range * 0.3
        self.visible = False
        self.search_retries = 0
        self.align_streak = 0
        self.phase_history: list[int] = []

    def _walk_ring(self, dt: float) -> None:
        """圆环高斯随机游走，模拟风扰/抖动，并限制在范围内。"""
        c = self.cfg
        sigma = c.ring_walk_speed * dt
        self.center_x += self.rng.gauss(0, sigma) * 10
        self.center_y += self.rng.gauss(0, sigma) * 10
        self.center_x = max(-c.ring_walk_range, min(c.ring_walk_range, self.center_x))
        self.center_y = max(-c.ring_walk_range, min(c.ring_walk_range, self.center_y))

    def _render_frame(self) -> np.ndarray:
        c = self.cfg
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        if self.visible:
            cx = int(320 + self.center_x - self.drone_x)
            cy = int(240 + self.center_y - self.drone_y)
            cv2 = __import__("cv2")
            cv2.circle(frame, (cx, cy), c.ring_radius, (0, 0, 255),
                       c.ring_thickness, cv2.LINE_AA)
        return frame

    def step(self, dt: float = 0.05) -> dict:
        c = self.cfg
        self.t += dt
        prev_phase = self.phase
        self._walk_ring(dt)

        if self.phase == 0:  # 起飞
            self.drone_z += c.takeoff_speed * dt
            if self.drone_z >= c.takeoff_alt_m:
                self.phase = 1
        elif self.phase == 1:  # 搜索
            if self.t > c.ring_appear_delay:
                self.visible = True
                frame = self._render_frame()
                det = self.detector.detect(frame)
                if det.found:
                    self.phase = 2
                    self.t = 0.0
            if self.phase == 1 and self.t > c.search_timeout_s:
                self.search_retries += 1
                self.t = 0.0
                if self.search_retries > c.search_retry_max:
                    self.phase = 2
        elif self.phase == 2:  # 对准
            frame = self._render_frame()
            det = self.detector.detect(frame)
            if det.found:
                dx = det.center_xy[0] - 320
                dy = det.center_xy[1] - 240
                step = c.drone_xy_speed * dt
                self.drone_x += max(-step, min(step, dx))
                self.drone_y += max(-step, min(step, dy))
                if abs(dx) <= c.align_tolerance_px and abs(dy) <= c.align_tolerance_px:
                    self.align_streak += 1
                else:
                    self.align_streak = 0
                if self.align_streak >= 5:
                    self.phase = 3
                    self.visible = False
                    self.t = 0.0
            if self.phase == 2 and self.t > c.align_timeout_s:
                self.phase = 3
                self.visible = False
                self.t = 0.0
        elif self.phase == 3:  # 穿环
            if self.t > c.pass_duration_s:
                self.phase = 4
                self.t = 0.0
        elif self.phase == 4:  # 降落
            self.drone_z -= c.land_speed * dt
            if self.drone_z <= 0.0:
                self.drone_z = 0.0

        if prev_phase != self.phase:
            self.phase_history.append(self.phase)
        return {
            "phase": self.phase,
            "t": self.t,
            "drone": (self.drone_x, self.drone_y, self.drone_z),
            "ring": (self.center_x, self.center_y),
            "visible": self.visible,
        }
