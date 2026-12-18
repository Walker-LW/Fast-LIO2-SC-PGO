#!/usr/bin/env bash
set -euo pipefail
c=/home/lw/slam-research/indoor_candidates/shutdown-20261112-001
docker run --rm --user "$(id -u):$(id -g)" --network none --read-only --tmpfs /tmp:rw,size=512m \
 --mount type=bind,source=/home/lw/slam-research/fast_lio_ws,target=/ws,readonly \
 --mount "type=bind,source=$c,target=/candidate" \
 --entrypoint /bin/bash sha256:f306a0ec73450db1aa499376f84c0aa56d1046069ceb435087bd46b54e7e6db5 -c '
set -e
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
cmake -S /candidate -B /candidate/build_backend -DPART=backend > /candidate/checks/cmake-backend.log 2>&1
cmake --build /candidate/build_backend -j2 > /candidate/checks/build-backend.log 2>&1
'
echo SHUTDOWN_CANDIDATE_BUILD_PASS
