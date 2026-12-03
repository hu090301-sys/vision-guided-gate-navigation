#!/usr/bin/env bash
# 启动 ArduPilot SITL（Software-in-the-Loop）仿真
# 需要本机安装 ArduPilot 开发环境：https://ardupilot.org/dev/docs/building-setup-linux.html
#
# 用法：
#   ./sitl_launch.sh              # 默认启动 Copter SITL，UDP 14550
#   ./sitl_launch.sh --model quad  # 指定机型

set -euo pipefail

ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"

if [ ! -d "$ARDUPILOT_DIR" ]; then
    echo "未找到 ArduPilot 目录: $ARDUPILOT_DIR"
    echo "请设置环境变量 ARDUPILOT_DIR 指向 ardupilot 仓库根目录"
    exit 1
fi

echo "启动 ArduPilot Copter SITL ..."
echo "飞控 MAVLink 输出: udp:127.0.0.1:14550"
echo "启动后另开终端运行:"
echo "  python scripts/run_navigation.py --source video --video data/test_gate.mp4 --link sitl"

cd "$ARDUPILOT_DIR/Tools/autotest"
python sim_vehicle.py -v ArduCopter \
    --model "${1:-quad}" \
    --add-param-file="$(dirname "$0")/gazebo_world/gate_sitl.parm" \
    --out=udp:127.0.0.1:14550 \
    --console --map
