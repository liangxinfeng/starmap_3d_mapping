#!/bin/bash
# Rebuild in a new disposable colcon working directory. Never write into a registered unit.
set -e
src="$(cd -P "$(dirname "$0")" && pwd)"
unit="$(dirname "$src")"
test ! -e build && test ! -e install && test -d "$unit/deps" || exit 1
source /opt/ros/jazzy/setup.bash
export CMAKE_PREFIX_PATH="$unit/deps:$CMAKE_PREFIX_PATH"
export LD_LIBRARY_PATH="$unit/deps/lib/x86_64-linux-gnu:$unit/deps/lib:$LD_LIBRARY_PATH"
export MAKEFLAGS=-j3
mkdir -p src
cp -a "$src" src/cloud_atlas
cp -a "$src/backends" src/LIO-SLAM-ROS2
cp -a "$src/libs" libs
rm -f src/LIO-SLAM-ROS2/COLCON_IGNORE
nice -n 10 colcon build --base-paths src --packages-select rpgo super_lio_slam cloud_atlas --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DRPGO_WITH_KISS_MATCHER=ON -DRPGO_BUILD_TESTING=ON -DCMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG" -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=OFF

