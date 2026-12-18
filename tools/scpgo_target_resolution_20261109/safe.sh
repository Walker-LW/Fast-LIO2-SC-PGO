#!/usr/bin/env bash
set -euo pipefail
base=/home/lw/slam-research
here=$(cd -- "$(dirname -- "$0")" && pwd)
docker run --rm --network none --entrypoint /bin/bash \
 -v "$base/results/scpgo/scpgo-corridor01-20261106-002:/run:ro" \
 -v /mnt/d/projects/fast-lio2-learning/tools/scpgo_shortwindow_20261108:/prior:ro \
 -v /mnt/d/projects/fast-lio2-learning/tools/scpgo_terminal_diagnosis_20261106:/previous:ro \
 -v "$here:/out" \
 sha256:f306a0ec73450db1aa499376f84c0aa56d1046069ceb435087bd46b54e7e6db5 \
 -lc 'source /opt/ros/noetic/setup.bash; set -e; python3 /out/sparse_prepare.py; g++ -std=c++14 -O1 -g0 -I/usr/include/pcl-1.10 -I/usr/include/eigen3 /out/safe/probe.cpp -o /out/safe/probe -lpcl_registration -lpcl_io -lpcl_common -lpcl_search -lpcl_kdtree -lpcl_filters -lpcl_sample_consensus -lpcl_features -lflann_cpp -llz4 -lpthread > /out/safe/build.log 2>&1; /out/safe/probe > /out/safe/icp-console.log 2>&1; python3 /out/safe/analyze.py' > "$here/safe-console.log" 2>&1
