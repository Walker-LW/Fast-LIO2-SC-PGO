#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
export ROS_PACKAGE_PATH=/diag:$ROS_PACKAGE_PATH
exec "$@"
