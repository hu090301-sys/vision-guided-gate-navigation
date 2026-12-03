"""
utils.py —— 日志、YAML 加载、时钟与固定频率限流器

无任何第三方框架依赖：日志用标准库 logging，配置用 PyYAML。
"""

from __future__ import annotations

import logging
import time
from pathlib import Path
from typing import Any

import yaml


def setup_logger(name: str = "drone", level: str = "INFO") -> logging.Logger:
    """配置并返回一个带控制台输出的 logger（重复调用不会叠加 handler）。"""
    logger = logging.getLogger(name)
    logger.setLevel(getattr(logging, str(level).upper(), logging.INFO))
    if not logger.handlers:
        handler = logging.StreamHandler()
        handler.setFormatter(logging.Formatter(
            "%(asctime)s [%(levelname)s] %(name)s: %(message)s"
        ))
        logger.addHandler(handler)
    return logger


def load_yaml(path: str | Path) -> dict[str, Any]:
    """读取 YAML 配置；文件为空时返回空字典。"""
    with open(path, encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    return data or {}


def dataclass_params(cls, data: dict[str, Any]):
    """用配置字典构造 dataclass，忽略 cls 不认识的键。

    同一节配置会被多个 dataclass 共用（如 mission: 既喂 MissionParams
    也喂 SitlMissionParams），字段不完全重合；直接 **data 会在缺省不一致时
    抛 TypeError，这里只取交集，多余键留给认得它的那个类。
    """
    from dataclasses import fields
    known = {f.name for f in fields(cls)}
    return cls(**{k: v for k, v in data.items() if k in known})


class Clock:
    """可注入的单调时钟，便于测试中确定性地推进时间。"""

    def __init__(self, fn=None):
        self._fn = fn or time.monotonic

    def now(self) -> float:
        return float(self._fn())


class FPSLimiter:
    """固定频率限流：调用 sleep() 使循环逼近目标 Hz。"""

    def __init__(self, hz: float, clock: Clock | None = None):
        if hz <= 0:
            raise ValueError("hz must be positive")
        self.period = 1.0 / hz
        self.clock = clock or Clock()
        self._last = self.clock.now()

    def sleep(self) -> float:
        """睡眠到下一个周期边界，返回实际睡眠秒数。"""
        now = self.clock.now()
        remaining = self.period - (now - self._last)
        if remaining > 0:
            time.sleep(remaining)
        self._last = self.clock.now()
        return max(0.0, remaining)
