#!/usr/bin/env python3
"""
run_sitl_trials.py —— 端到端任务的重复试验，产出成功率

单跑一次"走完了 11 个状态"证明不了可靠性。这个脚本冷启动 SITL、
跑 N 次完整任务，把每次的结果收进 JSON，得出可写进文档的成功率。

    python scripts/run_sitl_trials.py --trials 5 \
        --sitl-bin ~/ardupilot/build/sitl/bin/arducopter \
        --defaults ~/ardupilot/Tools/autotest/default_params/copter.parm,simulation/gazebo_world/gate_sitl.parm \
        --out docs/sitl/trials.json

每次试验都是**冷启动**：新 SITL 进程 + 清 eeprom，因此包含
"陀螺稳定期解锁被拒 → 重试通过" 这一段真实行为，不是热启动的假高成功率。

无 GPS 条件只是在 `--defaults` 末尾再挂一个参数文件（覆盖前面的同名参数）：

    python scripts/run_sitl_trials.py --trials 5 \
        --sitl-bin ~/ardupilot/build/sitl/bin/arducopter \
        --defaults ~/ardupilot/Tools/autotest/default_params/copter.parm,simulation/gazebo_world/gate_sitl.parm,simulation/gazebo_world/gate_sitl_nogps.parm \
        --out /tmp/trials_nogps.json

实测该条件下解锁会被预检拒绝、任务在 `ARM` 阶段中止（见 `docs/results.md` §7），
所以它不是"另一种成功率"，而是用来测行为边界的。
"""

from __future__ import annotations

import argparse
import json
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

_STATE_END = re.compile(r"SITL 结束: state=(\w+) steps=(\d+)")


def start_sitl(args) -> subprocess.Popen:
    cmd = [args.sitl_bin, "--model", "quad", "-I0", "--wipe",
           f"--defaults={args.defaults}", "--serial0=tcp:0",
           f"--serial1=udpclient:127.0.0.1:{args.port}"]
    log = open(args.workdir / "sitl_console.log", "w")  # noqa: SIM115 — 交给子进程，stop_sitl 负责关闭
    proc = subprocess.Popen(cmd, cwd=args.sitl_cwd, stdout=log,
                            stderr=subprocess.STDOUT)
    proc._log_handle = log  # noqa: SLF001 — 只是把句柄带到 stop_sitl 去关
    return proc


def stop_sitl(proc: subprocess.Popen | None) -> None:
    if proc is None:
        return
    try:
        proc.send_signal(signal.SIGTERM)
        proc.wait(timeout=10)
    except Exception:
        proc.kill()
    finally:
        handle = getattr(proc, "_log_handle", None)
        if handle is not None and not handle.closed:
            handle.close()


def wait_ready(port: int, timeout: float, settle: float) -> bool:
    """等到收到飞控心跳，再留出陀螺/ EKF 稳定时间。"""
    from pymavlink import mavutil

    conn = mavutil.mavlink_connection(f"udp:127.0.0.1:{port}",
                                      source_system=251, source_component=194)
    try:
        if conn.wait_heartbeat(timeout=timeout) is None:
            return False
        t0 = time.time()
        while time.time() - t0 < settle:
            conn.recv_match(blocking=True, timeout=0.5)
        return True
    finally:
        conn.close()


def run_mission(args) -> dict:
    """跑一次 main.py --sitl，返回结果摘要。"""
    t0 = time.time()
    proc = subprocess.run(
        [args.python, "main.py", "--sitl", "--config", args.config],
        cwd=ROOT, capture_output=True, text=True, timeout=args.timeout)
    log = proc.stdout + proc.stderr
    (args.workdir / "last_mission.log").write_text(log, encoding="utf-8")

    m = _STATE_END.search(log)
    final = m.group(1) if m else "UNKNOWN"
    steps = int(m.group(2)) if m else None
    path = re.findall(r"\[(\w+)\] -> (\w+)", log)
    return {
        "exit_code": proc.returncode,
        "final_state": final,
        "steps": steps,
        "duration_s": round(time.time() - t0, 2),
        "state_path": [b for _, b in path],
        "success": proc.returncode == 0 and final == "FINISH",
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="SITL 端到端重复试验")
    ap.add_argument("--trials", type=int, default=5)
    ap.add_argument("--sitl-bin", type=Path, required=True)
    ap.add_argument("--sitl-cwd", type=Path, default=Path.home() / "ardupilot/ArduCopter")
    ap.add_argument("--defaults", type=str, required=True,
                    help="逗号分隔的 ArduPilot defaults 参数文件")
    ap.add_argument("--port", type=int, default=14550)
    ap.add_argument("--python", type=str, default=sys.executable)
    ap.add_argument("--config", type=str, default="config.yaml")
    ap.add_argument("--settle", type=float, default=14.0,
                    help="收到心跳后额外等待秒数（陀螺/EKF 稳定）")
    ap.add_argument("--timeout", type=float, default=300.0)
    ap.add_argument("--out", type=Path, default=Path("docs/sitl/trials.json"))
    ap.add_argument("--workdir", type=Path, default=Path("/tmp/sitl_trials"))
    args = ap.parse_args(argv)

    args.workdir.mkdir(parents=True, exist_ok=True)
    results = []
    for i in range(1, args.trials + 1):
        print(f"--- trial {i}/{args.trials} ---", flush=True)
        proc = None
        try:
            proc = start_sitl(args)
            if not wait_ready(args.port, timeout=45, settle=args.settle):
                results.append({"trial": i, "success": False,
                                "failure": "sitl_not_ready"})
                print("  SITL not ready")
                continue
            res = run_mission(args)
            res["trial"] = i
            results.append(res)
            print(f"  -> {res['final_state']}  steps={res['steps']}  "
                  f"{res['duration_s']}s  success={res['success']}")
        except subprocess.TimeoutExpired:
            results.append({"trial": i, "success": False,
                            "failure": "mission_timeout"})
            print("  -> TIMEOUT")
        except Exception as exc:
            results.append({"trial": i, "success": False,
                            "failure": f"{type(exc).__name__}: {exc}"})
            print(f"  -> ERROR {exc}")
        finally:
            stop_sitl(proc)

    ok = sum(1 for r in results if r.get("success"))
    summary = {
        "trials": args.trials,
        "successes": ok,
        "success_rate": round(ok / args.trials, 3) if args.trials else 0.0,
        "results": results,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(summary, indent=2, ensure_ascii=False),
                        encoding="utf-8")

    print(f"\n成功率 {ok}/{args.trials} = {summary['success_rate']:.0%}")
    print(f"json -> {args.out}")
    return 0 if ok == args.trials else 1


if __name__ == "__main__":
    raise SystemExit(main())
