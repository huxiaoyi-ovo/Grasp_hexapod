#!/usr/bin/env bash
# 实机运动诊断一键入口：自动起控制链、多方向行走、空载/负载各录一个 rosbag、出报告。
# 用法：./motion_diag.sh            （全程交互引导）
#       ./motion_diag.sh --help     （全部选项）
# 详细说明见 src/grasp_hexapod_bt_control/scripts/motion_diag.py 开头。
set -eo pipefail
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1   # 同 launch_real_cpp.sh：否则舵机 30 Hz 循环被拖慢
export PYTHONIOENCODING=utf-8
source /opt/ros/noetic/setup.bash
if [ ! -f "$WS_DIR/devel/setup.bash" ]; then
  echo "工作空间还没编译：先运行 ./build_release.sh" >&2; exit 1
fi
source "$WS_DIR/devel/setup.bash"
exec /usr/bin/python3 "$WS_DIR/src/grasp_hexapod_bt_control/scripts/motion_diag.py" "$@"
