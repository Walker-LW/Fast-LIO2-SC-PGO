#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
mkdir -p "$here/results"
docker run --rm --user "$(id -u):$(id -g)" --network none --read-only --tmpfs /tmp:rw,size=512m \
 --mount "type=bind,source=$here,target=/tool,readonly" \
 --mount "type=bind,source=$here/results,target=/out" \
 --mount type=bind,source=/home/lw/slam-research/indoor_candidates/shutdown-20261112-001,target=/candidate,readonly \
 --mount type=bind,source=/home/lw/slam-research/results/scpgo/scpgo-corridor02-indoor-b-20261111-001,target=/original,readonly \
 --entrypoint /bin/bash sha256:f306a0ec73450db1aa499376f84c0aa56d1046069ceb435087bd46b54e7e6db5 -c '
set -e
python3 /tool/prepare_measurement.py
g++ -std=c++17 -O2 /tool/measurement.cpp -I/candidate/common -I/usr/include/pcl-1.10 -I/usr/include/eigen3 -lpcl_registration -lpcl_io -lpcl_common -lpcl_search -lpcl_kdtree -lpcl_filters -lpcl_sample_consensus -lpcl_features -lflann_cpp -llz4 -lpthread -lgtsam -o /out/measurement_probe > /out/build.log 2>&1
/out/measurement_probe > /out/console.log 2>&1
'
