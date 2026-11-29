"""
run_navigation.py —— 主程序

把 感知 -> 决策 -> 控制 -> 通讯 串成一个主循环。

运行方式
--------
1) 纯算法自检（不需要摄像头/飞控）：
   python scripts/run_navigation.py --source synthetic --no-link

2) 回放视频测试检测与状态机：
   python scripts/run_navigation.py --source video --video data/test_gate.mp4 --no-link

3) SITL 仿真（需要先启动 sim/sitl_launch.sh）：
   python scripts/run_navigation.py --source video --video data/test_gate.mp4 --link sitl

4) 真机（树莓派上，接 USB 摄像头 + Telem2 串口）：
   python scripts/run_navigation.py --source camera --link serial --camera-index 0

安全提示
--------
- 真机运行前必须：螺旋桨拆下做地面测试 -> 确认电机转向 -> 再装桨；
- 遥控器始终处于可接管状态，飞控 failsafe 已配置；
- 本脚本默认不自动解锁（ARM），解锁由地面站/遥控器手动执行。
"""

from __future__ import annotations

import argparse
import logging
import os
import sys
import time

import cv2
import numpy as np
import yaml

# 允许从仓库根目录直接运行
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from communication.mavlink_bridge import MAVLinkBridge  # noqa: E402
from control.state_machine import FlightState, NavigationStateMachine  # noqa: E402
from control.visual_servo import VisualServo  # noqa: E402
from perception.gate_detector import GateDetector  # noqa: E402
from perception.pose_estimator import PoseEstimator  # noqa: E402
from scripts.generate_test_gate import make_gate_image  # noqa: E402

logger = logging.getLogger("navigation")


def load_config(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def open_source(args, cfg: dict):
    """返回 (read_fn, release_fn)。read_fn 返回 BGR 图像或 None。"""
    if args.source == "synthetic":
        def read_fn():
            t = time.monotonic()
            radius = 120 + 40 * np.sin(t * 1.5)
            cx = cfg["camera"]["width"] / 2 + 30 * np.sin(t * 0.8)
            cy = cfg["camera"]["height"] / 2
            return make_gate_image(cfg["camera"]["width"],
                                   cfg["camera"]["height"],
                                   radius, (cx, cy))
        return read_fn, lambda: None

    if args.source == "video":
        cap = cv2.VideoCapture(args.video)
        if not cap.isOpened():
            raise RuntimeError(f"无法打开视频: {args.video}")

        def read_fn():
            ok, frame = cap.read()
            if not ok:
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)   # 循环播放
                ok, frame = cap.read()
            return frame if ok else None
        return read_fn, cap.release

    if args.source == "camera":
        cap = cv2.VideoCapture(args.camera_index)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg["camera"]["width"])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg["camera"]["height"])
        cap.set(cv2.CAP_PROP_FPS, cfg["camera"]["fps"])
        if not cap.isOpened():
            raise RuntimeError(f"无法打开摄像头 index={args.camera_index}")

        def read_fn():
            ok, frame = cap.read()
            return frame if ok else None
        return read_fn, cap.release

    raise ValueError(f"未知 source: {args.source}")


def main() -> int:
    parser = argparse.ArgumentParser(description="无人机自主过环主程序")
    parser.add_argument("--config", default="config/gate_config.yaml")
    parser.add_argument("--source", choices=["synthetic", "video", "camera"],
                        default=None, help="覆盖配置中的 runtime.source")
    parser.add_argument("--video", default=None)
    parser.add_argument("--camera-index", type=int, default=0)
    parser.add_argument("--link", choices=["sitl", "serial", "none"],
                        default=None, help="覆盖配置中的 link.mode；none=不连飞控")
    parser.add_argument("--no-link", action="store_true", help="等价于 --link none")
    parser.add_argument("--no-display", action="store_true")
    parser.add_argument("--duration", type=float, default=20.0,
                        help="运行时长（秒），0 表示无限")
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    cfg = load_config(args.config)
    source = args.source or cfg["runtime"]["source"]
    if args.video:
        cfg["runtime"]["video_path"] = args.video
    video_path = cfg["runtime"]["video_path"]

    # ---- 构建模块 ----
    detector = GateDetector(cfg["detection"])
    estimator = PoseEstimator(cfg["camera"], cfg["gate"])
    servo = VisualServo(cfg["control"])
    fsm = NavigationStateMachine(cfg["state_machine"], servo)

    # ---- 通讯 ----
    bridge = None
    if not args.no_link and args.link != "none":
        link_cfg = dict(cfg["link"])
        link_cfg["mode"] = args.link or link_cfg["mode"]
        bridge = MAVLinkBridge(link_cfg)
        if not bridge.connect():
            logger.error("飞控连接失败，切换为无链路模式（仅算法验证）")
            bridge = None
        elif not bridge.set_guided():
            logger.error("GUIDED 模式切换失败，禁止发送速度指令")
            bridge = None

    # ---- 数据源 ----
    read_frame, release = open_source(
        type("Args", (), {
            "source": source,
            "video": video_path,
            "camera_index": args.camera_index,
        })(),
        cfg,
    )

    show = not args.no_display and cfg["runtime"].get("show_display", True)
    rate = cfg["control"]["rate_hz"]
    period = 1.0 / rate
    start = time.monotonic()
    last_log = start

    logger.info("开始导航循环：source=%s, link=%s, rate=%dHz",
                source, "none" if bridge is None else bridge.mode, rate)

    try:
        while True:
            loop_start = time.monotonic()
            if args.duration > 0 and loop_start - start > args.duration:
                break

            frame = read_frame()
            if frame is None:
                break

            # 1) 感知
            det = detector.detect(frame)
            pose = None
            if det is not None:
                quat = bridge.telemetry.attitude_q if bridge else None
                pose = estimator.estimate(det, attitude_quaternion=quat)

            # 2) 决策 + 3) 控制
            cmd = fsm.update(pose)

            # 4) 通讯
            sent = False
            if bridge is not None:
                bridge.poll()
                sent = bridge.send_velocity(cmd)
            if bridge is None and time.monotonic() - last_log > 1.0:
                logger.info("[DRY-RUN] cmd=%s state=%s gates=%d",
                            cmd.as_list(), fsm.ctx.state.name, fsm.ctx.gates_passed)
                last_log = time.monotonic()

            # 5) 可视化
            if show:
                vis = detector.annotate(frame, det)
                cv2.putText(
                    vis,
                    f"state={fsm.ctx.state.name} gates={fsm.ctx.gates_passed} "
                    f"cmd=({cmd.vx:.2f},{cmd.vy:.2f},{cmd.vz:.2f})",
                    (20, vis.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (255, 255, 255), 1,
                )
                cv2.imshow("Gate Navigation", vis)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break

            # 固定频率
            sleep_s = period - (time.monotonic() - loop_start)
            if sleep_s > 0:
                time.sleep(sleep_s)

    except KeyboardInterrupt:
        logger.info("用户中断")
    finally:
        if bridge is not None:
            bridge.send_hover()          # 急停
            logger.info("已发送悬停指令")
            bridge.close()
        release()
        cv2.destroyAllWindows()
        logger.info("导航结束：通过 %d 个环，最终状态 %s",
                    fsm.ctx.gates_passed, fsm.ctx.state.name)

    return 0


if __name__ == "__main__":
    sys.exit(main())
