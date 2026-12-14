#!/usr/bin/env bash
# 编译 BVH 加速雷达插件，输出 $SIMENV/devel/lib/libdg_livox.so
# 前提：SimEnv 已经 catkin_make 过（需要 build/Mid360_imu_sim 里的 flags.make）。
# 用法：SIMENV=~/SimEnv bash build.sh
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIMENV="${SIMENV:-$HOME/SimEnv}"
cd "$SIMENV"
D=build/Mid360_imu_sim/CMakeFiles/livox_laser_simulation.dir
test -f "$D/flags.make" || { echo "找不到 $D/flags.make，请先在 $SIMENV 里 catkin_make"; exit 1; }
g++ -std=c++17 -O3 -DNDEBUG -fPIC -shared $(sed -n 's/^CXX_INCLUDES = //p' "$D/flags.make") \
  "$HERE/fast_livox_plugin.cpp" -o devel/lib/libdg_livox.so \
  -L/usr/lib/x86_64-linux-gnu/gazebo-11/plugins -lRayPlugin -lgazebo_ode -lgazebo_physics -lprotobuf \
  -L/opt/ros/noetic/lib -lroscpp -ltf
echo "已生成 $SIMENV/devel/lib/libdg_livox.so"
