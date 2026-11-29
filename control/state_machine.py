"""
state_machine.py —— 多环导航有限状态机

    +--------+  检测到环   +-----------+  距离<align   +-------+
    | SEARCH | ----------> | APPROACH  | ------------> | ALIGN |
    +--------+             +-----------+               +---+---+
         ^                       ^                         |
         | 超时/丢失             | 目标丢失                | 距离<traverse
         |                       |                         v
         |                  +----+----+              +-----------+
         +------------------|  HOLD   |<-------------| TRAVERSE  |
                            +---------+  穿越完成    +-----------+

设计要点：
- 目标丢失有宽限期 (lost_target_grace_s)，防止一帧误检就切换状态；
- TRAVERSE 用持续时间判定穿越完成，而不是"检测消失"（穿越瞬间环会先变大再消失）；
- 整体任务有超时，避免无限搜索。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Optional

from perception.pose_estimator import GatePose
from .visual_servo import VelocityCommand, VisualServo


class FlightState(Enum):
    SEARCH = auto()
    APPROACH = auto()
    ALIGN = auto()
    TRAVERSE = auto()
    HOLD = auto()
    COMPLETE = auto()


@dataclass
class StateContext:
    """状态机运行上下文（供主循环读取/显示）。"""

    state: FlightState = FlightState.SEARCH
    state_since: float = field(default_factory=time.monotonic)
    gates_passed: int = 0
    last_pose: Optional[GatePose] = None
    lost_since: Optional[float] = None
    traverse_since: Optional[float] = None
    search_since: Optional[float] = None
    task_started: float = field(default_factory=time.monotonic)
    reason: str = ""


class NavigationStateMachine:
    """根据环位姿驱动状态切换，并输出速度指令。"""

    def __init__(self, cfg: dict, servo: VisualServo):
        s = cfg
        self.search_yaw_rate = float(s["search_yaw_rate"])
        self.search_timeout = float(s["search_timeout_s"])
        self.lost_grace = float(s["lost_target_grace_s"])
        self.approach_dist = float(s["approach_dist_m"])
        self.align_dist = float(s["align_dist_m"])
        self.traverse_dist = float(s["traverse_dist_m"])
        self.traverse_duration = float(s["traverse_duration_s"])
        self.total_timeout = float(s["total_timeout_s"])
        self.servo = servo
        self.ctx = StateContext()

    # ------------------------------------------------------------------
    def _transition(self, new_state: FlightState, reason: str) -> None:
        if self.ctx.state == new_state:
            return
        self.ctx.state = new_state
        self.ctx.state_since = time.monotonic()
        self.ctx.reason = reason

    # ------------------------------------------------------------------
    def update(self, pose: Optional[GatePose]) -> VelocityCommand:
        """
        每个控制周期调用一次。

        Parameters
        ----------
        pose : GatePose or None
            本帧环位姿估计；None 表示未检测到环。

        Returns
        -------
        VelocityCommand —— 本周期应下发给飞控的机体系速度指令。
        """
        now = time.monotonic()
        ctx = self.ctx

        # ---- 全局超时 ----
        if now - ctx.task_started > self.total_timeout:
            self._transition(FlightState.HOLD, "任务总超时")
            return self.servo.hover()

        # ---- 目标丢失处理 ----
        if pose is None or not pose.valid:
            if ctx.lost_since is None:
                ctx.lost_since = now
            lost_for = now - ctx.lost_since
            if ctx.state == FlightState.TRAVERSE:
                # 穿越中环从视野消失是正常现象，不按丢失处理
                pass
            elif lost_for > self.lost_grace:
                ctx.last_pose = None
                if ctx.state != FlightState.SEARCH:
                    self._transition(FlightState.SEARCH, "目标丢失")
        else:
            ctx.lost_since = None
            ctx.last_pose = pose

        state = ctx.state

        # ---- 状态动作与迁移 ----
        if state == FlightState.SEARCH:
            elapsed = now - (ctx.search_since or ctx.state_since)
            if elapsed > self.search_timeout:
                self._transition(FlightState.HOLD, "搜索超时")
                return self.servo.hover()
            if pose is not None and pose.valid:
                self._transition(FlightState.APPROACH, "发现目标环")
                ctx.search_since = None
                return self.servo.approach(pose)
            return self.servo.search(elapsed)

        if state == FlightState.APPROACH:
            if pose is None or not pose.valid:
                return self.servo.hover()
            if pose.distance < self.align_dist:
                self._transition(FlightState.ALIGN, "进入对准距离")
                return self.servo.align(pose)
            return self.servo.approach(pose)

        if state == FlightState.ALIGN:
            if pose is None or not pose.valid:
                return self.servo.hover()
            if pose.distance < self.traverse_dist:
                self._transition(FlightState.TRAVERSE, "进入穿越")
                ctx.traverse_since = now
                return self.servo.traverse()
            if pose.distance > self.approach_dist:
                self._transition(FlightState.APPROACH, "距离拉开")
                return self.servo.approach(pose)
            return self.servo.align(pose)

        if state == FlightState.TRAVERSE:
            if ctx.traverse_since is None:
                ctx.traverse_since = now
            elapsed = now - ctx.traverse_since
            # 持续直飞一段时间视为穿越完成
            if elapsed > self.traverse_duration:
                ctx.gates_passed += 1
                ctx.traverse_since = None
                self._transition(FlightState.SEARCH, "完成一次穿越")
                ctx.search_since = now
            return self.servo.traverse()

        if state == FlightState.HOLD:
            return self.servo.hover()

        return self.servo.hover()

    # ------------------------------------------------------------------
    def reset(self) -> None:
        """重置状态机（新一次任务）。"""
        self.ctx = StateContext()
