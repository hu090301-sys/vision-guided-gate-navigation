#!/usr/bin/env python3
"""
probe_gcs_heartbeat.py —— 心跳中断对照实验（仓库外取证，不写日志、不改配置）

证明两件事：
  1. 项目控制器发心跳（1 Hz）时，飞控认可 GCS 在线：能切 GUIDED、解锁、起飞；
  2. 停发心跳后，飞控按 FS_GCS_ENABLE=1 自动切 RTL——保护真正生效。

用法（需要一个已运行的 SITL，FS_GCS_ENABLE=1，见 gate_sitl.parm）：
    python scripts/probe_gcs_heartbeat.py

输出为 stdout 文本；实测数字记录于 docs/results.md §8。
注意：这是取证脚本，直接用项目的 SitlController 发心跳，不经过任务机。
"""

from __future__ import annotations

import sys
import time

from pymavlink import mavutil
from src.controller_factory import create_controller
from src.safety import SafetyConfig


def main(argv: list[str] | None = None) -> int:
    label = (argv[0] if argv else "heartbeat-probe")
    obs = mavutil.mavlink_connection("udp:0.0.0.0:14550",
                                     source_system=254, source_component=190)
    if obs.wait_heartbeat(timeout=30) is None:
        print("NO HEARTBEAT from flight controller")
        return 2
    print(f"[{label}] observer connected")

    ctl = create_controller("sitl", {
        "connection_string": "udp:127.0.0.1:14550",
        "system_id": 255,
        "component_id": 190,
        "target_system": 1,
        "target_component": 1,
        "send_heartbeat_hz": 1.0,
    }, SafetyConfig(simulation_mode=True))
    if not ctl.connect():
        print("controller connect failed")
        return 2
    print(f"[{label}] controller connected, "
          f"heartbeat thread alive={ctl._heartbeat_thread.is_alive()}")
    print(f"[{label}] GUIDED accepted: {ctl.set_mode('GUIDED')}")

    t_arm = time.monotonic()
    armed = False
    while time.monotonic() - t_arm < 60.0:
        if ctl.arm():
            armed = True
            break
        time.sleep(0.5)
    print(f"[{label}] armed={armed}")
    if not armed:
        ctl.release()
        obs.close()
        return 1
    print(f"[{label}] takeoff accepted: {ctl.takeoff(1.5)}")
    time.sleep(5.0)
    print(f"[{label}] rel_alt before stop={ctl.telemetry.rel_alt_m:.2f} m")

    ctl.release()  # 停发心跳（同时关连接）
    print(f"[{label}] heartbeat stopped; observing 25 s ...")
    t0 = time.monotonic()
    rtl_seen = False
    failsafe_texts: list[str] = []
    last_modes: list[str] = []
    while time.monotonic() - t0 < 25.0:
        msg = obs.recv_match(blocking=True, timeout=0.5)
        if msg is None:
            continue
        typ = msg.get_type()
        if typ == "STATUSTEXT":
            text = msg.text
            if isinstance(text, bytes):
                text = text.decode("utf-8", "replace")
            text = text.strip()
            if "failsafe" in text.lower() or "GCS" in text:
                failsafe_texts.append(text)
                print(f"[{label}] STATUSTEXT: {text}")
        elif typ == "HEARTBEAT":
            try:
                mode = mavutil.mode_string_v10(msg)
            except Exception:
                mode = f"custom_mode={msg.custom_mode}"
            last_modes.append(mode)
            if "RTL" in mode and not rtl_seen:
                rtl_seen = True
                print(f"[{label}] MODE -> RTL")
                break
    print(f"[{label}] RESULT failsafe_texts={failsafe_texts}")
    print(f"[{label}] RESULT last_modes={last_modes[-3:]}")
    print(f"[{label}] RESULT rtl_seen={rtl_seen}")
    obs.close()
    return 0 if rtl_seen else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
