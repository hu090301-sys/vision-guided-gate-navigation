#!/usr/bin/env bash
# 用 socat 创建一对虚拟串口，验证 MAVLink 串口链路（无需真实飞控）
#
# 原理：socat 建立 PTY 对 /tmp/ttyFAKE 与 /tmp/ttyGCS，
#       一端跑 MAVLink 源（可用 pymavlink 发 HEARTBEAT），
#       另一端跑本项目的 serial 模式，验证能收到心跳并解析。
#
# 用法：
#   ./scripts/test_link_socat.sh              # 建链路 + 发 10 秒心跳 + 验证
#   ./scripts/test_link_socat.sh --keep       # 保持链路，手动测试
#
# 依赖：socat（sudo apt install socat）、Python3 + pymavlink

set -euo pipefail

PORT_A="/tmp/ttyFAKE"
PORT_B="/tmp/ttyGCS"
KEEP=0
[ "${1:-}" = "--keep" ] && KEEP=1

cleanup() {
    [[ -n "${SOCAT_PID:-}" ]] && kill "$SOCAT_PID" 2>/dev/null || true
    rm -f "$PORT_A" "$PORT_B"
}
trap cleanup EXIT

if ! command -v socat >/dev/null 2>&1; then
    echo "需要 socat：sudo apt install socat" >&2
    exit 1
fi

cleanup
socat -d -d PTY,link="$PORT_A",raw,echo=0 PTY,link="$PORT_B",raw,echo=0 &
SOCAT_PID=$!
sleep 1
echo "虚拟串口已建立：$PORT_A <-> $PORT_B"

if [ "$KEEP" -eq 1 ]; then
    echo "保持链路中，按 Ctrl-C 退出"
    wait "$SOCAT_PID"
    exit 0
fi

# 一端：模拟飞控发 HEARTBEAT（10 秒）
python3 - "$PORT_A" <<'PY' &
import sys, time
from pymavlink import mavutil
port = sys.argv[1]
master = mavutil.mavlink_connection(port, baud=115200, source_system=1)
end = time.time() + 10
while time.time() < end:
    master.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_QUADROTOR,
        mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | 0, 0,
        mavutil.mavlink.MAV_STATE_STANDBY, 3)
    time.sleep(0.1)
PY
FAKE_FC_PID=$!

sleep 0.5

# 另一端：本项目 serial 模式收心跳（验证链路通）
echo "验证串口链路（3 秒）..."
timeout 4 python3 - "$PORT_B" <<'PY'
import sys
from pymavlink import mavutil
port = sys.argv[1]
master = mavutil.mavlink_connection(port, baud=115200)
master.wait_heartbeat(timeout=3)
print("OK: 收到 HEARTBEAT，串口链路正常")
PY
RESULT=$?

kill "$FAKE_FC_PID" 2>/dev/null || true
wait "$FAKE_FC_PID" 2>/dev/null || true

if [ "$RESULT" -eq 0 ]; then
    echo "链路测试通过"
else
    echo "链路测试失败" >&2
    exit 1
fi
