"""
main.py —— 命令行入口，三模式分发

    python3 main.py --demo                  Demo 可视化（MockCamera + MockController）
    python3 main.py --config config.yaml    普通模式（命令行状态流转）
    python3 main.py --sitl                  SITL 完整自主飞行（11 状态机）

安全栅栏由 SafetyConfig 控制：demo/sitl → simulation_mode=True；
real 模式默认禁止 arm/takeoff，需显式 allow_real_* 开关。
"""

from __future__ import annotations

import argparse
import sys
import time

from mission.sitl_mission import SitlMission, SitlMissionParams
from mission.state_machine import MissionParams, MissionStateMachine
from src.camera_factory import create_camera
from src.controller_factory import create_controller
from src.safety import SafetyConfig
from src.utils import dataclass_params, load_yaml, setup_logger
from src.visual_servo import VisualServoConfig, VisualServoController


def apply_servo_config(servo_cfg: VisualServoConfig, data: dict) -> VisualServoConfig:
    """只覆盖 dataclass 认识的字段，其余忽略。

    同一份配置可能同时喂给多个对象；直接 setattr 未经验证的键会把
    typo 静默变成新属性，看起来配了、实际没生效（队列 02 的教训）。
    """
    for key, value in (data or {}).items():
        if hasattr(servo_cfg, key):
            setattr(servo_cfg, key, value)
    return servo_cfg


def _build_safety(cfg: dict, cli_mode: str | None) -> SafetyConfig:
    """simulation_mode 推断优先级。"""
    app = cfg.get("app", {})
    safety_cfg = cfg.get("safety", {})
    mode = cli_mode or app.get("mode", "demo")

    if "simulation_mode" in safety_cfg and safety_cfg["simulation_mode"] is not None:
        sim = bool(safety_cfg["simulation_mode"])
    elif "simulation_mode" in app:
        sim = bool(app["simulation_mode"])  # 兼容旧字段
    else:
        sim = mode in ("demo", "sitl")

    return SafetyConfig(
        simulation_mode=sim,
        allow_real_arm=bool(safety_cfg.get("allow_real_arm", False)),
        allow_real_takeoff=bool(safety_cfg.get("allow_real_takeoff", False)),
    )


def run_demo(cfg: dict, logger) -> int:
    from mission.state_machine import DemoConfig, DemoSimulation
    demo_cfg = DemoConfig(**cfg.get("demo", {}))
    sim = DemoSimulation(demo_cfg)
    logger.info("Demo 模式：五阶段剖面（含高斯随机游走风扰模拟）")
    for _ in range(400):
        state = sim.step(0.05)
        if state["phase"] == 4 and state["drone"][2] <= 0:
            break
    logger.info("Demo 完成，阶段路径: %s", sim.phase_history)
    return 0


def run_normal(cfg: dict, safety: SafetyConfig, logger) -> int:
    cam_cfg = cfg.get("vision", {}).get("camera", {})
    camera = create_camera(cam_cfg.get("mode", "mock"), cam_cfg)
    controller = create_controller("mock", cfg.get("mavlink", {}), safety)
    servo = VisualServoController(VisualServoConfig())
    mission = MissionStateMachine(
        controller, camera, servo,
        dataclass_params(MissionParams, cfg.get("mission", {})),
        clock=time.monotonic)
    logger.info("普通模式：状态流转")
    for _ in range(200):
        state = mission.step()
        if state.name in ("FINISH", "ABORT"):
            break
        time.sleep(0.01)
    logger.info("路径: %s", mission.path)
    mission.controller.release()
    camera.release()
    return 0


def run_sitl(cfg: dict, safety: SafetyConfig, logger) -> int:
    # 相机不再写死 mock：配 vision.camera.mode 就能用真实感知跑 SITL 闭环，
    # 这是"全 Mock 单测"与"真机"之间缺的那一格验证。
    cam_cfg = cfg.get("vision", {}).get("camera", {})
    # world 相机要从飞控读实时位姿，所以控制器必须先于相机创建；
    # 其他相机模式不受这个顺序影响。
    controller = create_controller("sitl", cfg.get("mavlink", {}), safety)
    # 传只读快照的可调用形式：position/attitude 每帧都从遥测线程更新，
    # 不能在建相机时把 tuple 定死（那是冻结位姿，闭环就不成立了）。
    pose_provider = (lambda: controller.pose) if cam_cfg.get("mode") == "world" else None
    camera = create_camera(cam_cfg.get("mode", "mock"), cam_cfg,
                           pose_provider=pose_provider)
    # world 相机用 align_forward_vel=0 先悬停对准、再前飞穿环；
    # 默认配置（MockCamera）不变。
    servo_cfg = apply_servo_config(
        VisualServoConfig(), cfg.get("servo", {}))
    servo = VisualServoController(servo_cfg)
    # 丢目标后盲飞穿环只允许在仿真里发生；由安全栅栏的 simulation_mode 决定，
    # 而不是让任务机自己去猜当前是不是真机。
    mission = SitlMission(
        controller, camera, servo,
        dataclass_params(SitlMissionParams, cfg.get("mission", {})),
        logger=logger, blind_pass_on_lost_target=safety.simulation_mode)
    logger.info("SITL 模式：11 状态完整自主飞行")
    max_steps = 10000
    for i in range(max_steps):  # noqa: B007 — i 在循环结束后用于统计步数
        state = mission.step()
        if state.name in ("FINISH", "ABORT"):
            break
        time.sleep(1.0 / 15.0)
    logger.info("SITL 结束: state=%s steps=%d", mission.state.name, i)
    if mission.state.name == "ABORT":
        logger.error("SITL 任务中止: %s", mission.abort_reason)
    mission.release()
    # ABORT 必须以非零码退出：重复试验脚本和 CI 都靠退出码区分"跑完了"和"没跑成"
    return 0 if mission.state.name == "FINISH" else 2


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="无人机自主穿环")
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--demo", action="store_true")
    parser.add_argument("--sitl", action="store_true")
    args = parser.parse_args(argv)

    cfg = load_yaml(args.config)
    logger = setup_logger("drone", cfg.get("app", {}).get("log_level", "INFO"))
    cli_mode = "sitl" if args.sitl else ("demo" if args.demo else None)
    safety = _build_safety(cfg, cli_mode)

    if args.demo:
        return run_demo(cfg, logger)
    if args.sitl:
        return run_sitl(cfg, safety, logger)
    return run_normal(cfg, safety, logger)


if __name__ == "__main__":
    sys.exit(main())
