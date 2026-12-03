"""
safety.py —— 把"不允许意外起飞"做成架构级硬约束

SafetyConfig 是 frozen 不可变数据类；三个守门函数在真实 arm/takeoff
前强制检查，违规抛 SafetyError（继承 RuntimeError）。
"""

from __future__ import annotations

from dataclasses import dataclass


class SafetyError(RuntimeError):
    """安全栅栏违规。"""


@dataclass(frozen=True)
class SafetyConfig:
    simulation_mode: bool = True
    allow_real_arm: bool = False
    allow_real_takeoff: bool = False


def require_simulation(safety: SafetyConfig) -> None:
    if safety.simulation_mode is not True:
        raise SafetyError("require_simulation: not in simulation mode")


def guard_arm(safety: SafetyConfig) -> None:
    if safety.simulation_mode:
        return
    if not safety.allow_real_arm:
        raise SafetyError("guard_arm: real arming not allowed")


def guard_takeoff(safety: SafetyConfig) -> None:
    if safety.simulation_mode:
        return
    if not safety.allow_real_takeoff:
        raise SafetyError("guard_takeoff: real takeoff not allowed")
