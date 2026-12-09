#!/usr/bin/env bash
# 构建舵机在环仿真（链接 devel 里已编译的 grasp_hexapod_control_core；先 ./build_release.sh）。
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(cd "$HERE/../.." && pwd)"
WS="$(cd "$PKG/../.." && pwd)"
OUT="${1:-$HERE/sim_walk}"
g++ -O2 -std=c++17 -I"$PKG/include" -I"$PKG/vendor" -I/usr/include/eigen3 \
  "-DSERVO_LOOP_CONFIG_DIR=\"$PKG/config\"" \
  "$HERE/sim_walk.cpp" -L"$WS/devel/lib" -lgrasp_hexapod_control_core \
  -Wl,-rpath,"$WS/devel/lib" -o "$OUT"
echo "built: $OUT"
