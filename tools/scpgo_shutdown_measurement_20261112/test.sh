#!/usr/bin/env bash
set -euo pipefail
docker run --rm --user "$(id -u):$(id -g)" --network none --read-only --tmpfs /tmp:rw,size=512m \
 --mount type=bind,source=/home/lw/slam-research/fast_lio_ws,target=/ws,readonly \
 --mount type=bind,source=/home/lw/slam-research/indoor_candidates/shutdown-20261112-001,target=/candidate \
 --mount type=bind,source=/home/lw/slam-research/results/scpgo/scpgo-corridor02-indoor-b-20261111-001,target=/original,readonly \
 --mount type=bind,source=/mnt/d/projects/fast-lio2-learning/tools/scpgo_shutdown_measurement_20261112,target=/tool,readonly \
 --env ROS_HOME=/tmp/ros --entrypoint /bin/bash \
 sha256:f306a0ec73450db1aa499376f84c0aa56d1046069ceb435087bd46b54e7e6db5 -c '
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1
python3 /tool/test_shutdown.py
'
