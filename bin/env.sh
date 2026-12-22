#!/bin/bash
set -e
umask 077
unset PYTHONPATH QT_PLUGIN_PATH QT_QPA_PLATFORM_PLUGIN_PATH ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
source /opt/ros/jazzy/setup.bash
D=$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export ATLAS_PACKAGE="$D"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$ATLAS_CONFIG/cyclone.xml"
export LD_LIBRARY_PATH="$D/overlay/rpgo/lib:$D/overlay/super_lio_slam/lib:$D/deps/lib/x86_64-linux-gnu:$D/deps/lib:$LD_LIBRARY_PATH"
export AMENT_PREFIX_PATH="$D/install:$D/overlay/rpgo:$D/overlay/super_lio_slam:$AMENT_PREFIX_PATH"
export PYTHONPATH="$D/install/lib/cloud_atlas:$D/python:$D/overlay/rpgo/lib/python3.12/site-packages:$D/overlay/super_lio_slam/lib/python3.12/site-packages:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
export ROS_LOG_DIR="$ATLAS_LOGS/ros"
ulimit -c 0

