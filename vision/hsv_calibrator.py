"""
hsv_calibrator.py —— 交互式 HSV 校准器 + 预设管理

解决"不同光照下阈值失效"的实际工程问题：
- HSVProfile / HSVProfileManager：预设的 JSON 持久化（save/load/list/delete）
- 6 个内置预设覆盖室内/室外/弱光场景
- create_trackbars()：10 个滑动条实时调参
- apply_debug_overlay()：调试叠加层

不依赖 GUI 的部分（预设管理、叠加层）可在无显示器环境测试。
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2
import numpy as np

from .ring_detector import RedRingHSVConfig, RingDetection


@dataclass(frozen=True)
class HSVProfile:
    """一组 HSV 检测参数（字段与 RedRingHSVConfig 对齐）。"""
    name: str = "custom"
    h1_low: int = 0
    h1_high: int = 10
    h2_low: int = 160
    h2_high: int = 179
    s_low: int = 80
    v_low: int = 80
    min_radius_px: float = 10.0
    max_radius_px: float = 400.0
    min_circularity: float = 0.65
    morph_kernel: int = 5

    def to_config(self) -> RedRingHSVConfig:
        return RedRingHSVConfig(
            h1_low=self.h1_low, h1_high=self.h1_high,
            h2_low=self.h2_low, h2_high=self.h2_high,
            s_low=self.s_low, v_low=self.v_low,
            min_radius_px=self.min_radius_px,
            max_radius_px=self.max_radius_px,
            min_circularity=self.min_circularity,
            morph_kernel=self.morph_kernel,
        )


BUILTIN_PROFILES: dict[str, HSVProfile] = {
    "indoor_default": HSVProfile(name="indoor_default"),
    "indoor_bright": HSVProfile(name="indoor_bright", s_low=60, v_low=60),
    "outdoor_overcast": HSVProfile(name="outdoor_overcast", s_low=70, v_low=50),
    "outdoor_sunny": HSVProfile(name="outdoor_sunny", s_low=100, v_low=100),
    "night_lowlight": HSVProfile(name="night_lowlight", s_low=40, v_low=40, morph_kernel=7),
    "wide_range": HSVProfile(name="wide_range", h1_low=0, h1_high=15,
                             h2_low=155, h2_high=179, s_low=30, v_low=30,
                             min_circularity=0.4, morph_kernel=7),
}


class HSVProfileManager:
    """预设管理器：JSON 文件存于指定目录，支持 save/load/list/delete。"""

    def __init__(self, directory: str | Path):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)

    def _path(self, name: str) -> Path:
        return self.directory / f"{name}.json"

    def save(self, profile: HSVProfile) -> Path:
        path = self._path(profile.name)
        path.write_text(json.dumps(asdict(profile), ensure_ascii=False, indent=2),
                        encoding="utf-8")
        return path

    def load(self, name: str) -> HSVProfile:
        if name in BUILTIN_PROFILES and not self._path(name).exists():
            return BUILTIN_PROFILES[name]
        path = self._path(name)
        if not path.exists():
            raise FileNotFoundError(f"profile not found: {name}")
        return HSVProfile(**json.loads(path.read_text(encoding="utf-8")))

    def list_profiles(self) -> list[str]:
        names = {p.stem for p in self.directory.glob("*.json")}
        names.update(BUILTIN_PROFILES)
        return sorted(names)

    def delete(self, name: str) -> bool:
        path = self._path(name)
        if path.exists():
            path.unlink()
            return True
        return False


def apply_debug_overlay(frame: np.ndarray, det: RingDetection) -> np.ndarray:
    """调试叠加层：绿色圆环 + 中心点 + R/C 文本。"""
    out = frame.copy()
    if not det.found or det.center_xy is None:
        return out
    cx, cy = det.center_xy
    cv2.circle(out, (int(cx), int(cy)), int(det.radius_px), (0, 255, 0), 2)
    cv2.circle(out, (int(cx), int(cy)), 3, (0, 0, 255), -1)
    cv2.putText(out, f"R={det.radius_px:.0f} C={det.circularity:.2f}",
                (int(cx) + 8, int(cy) - 8), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (0, 255, 0), 1, cv2.LINE_AA)
    return out


# 10 个 trackbar 的名称与范围（create_trackbars 与测试共用）
TRACKBAR_SPECS: tuple[tuple[str, int, int], ...] = (
    ("H1 Low", 0, 179), ("H1 High", 0, 179),
    ("H2 Low", 0, 179), ("H2 High", 0, 179),
    ("S Low", 0, 255), ("V Low", 0, 255),
    ("Min R", 0, 200), ("Max R", 50, 500),
    ("Circ x100", 0, 100), ("Morph K", 1, 31),
)


def create_trackbars(window_name: str, profile: HSVProfile | None = None) -> None:
    """创建 10 个 trackbar（需 GUI 环境；无头环境调用会由 OpenCV 报错）。"""
    p = profile or BUILTIN_PROFILES["indoor_default"]
    initial = {
        "H1 Low": p.h1_low, "H1 High": p.h1_high,
        "H2 Low": p.h2_low, "H2 High": p.h2_high,
        "S Low": p.s_low, "V Low": p.v_low,
        "Min R": int(p.min_radius_px), "Max R": int(p.max_radius_px),
        "Circ x100": int(p.min_circularity * 100), "Morph K": p.morph_kernel,
    }
    cv2.namedWindow(window_name)
    for name, _lo, hi in TRACKBAR_SPECS:
        cv2.createTrackbar(name, window_name, initial[name], hi, lambda _: None)
