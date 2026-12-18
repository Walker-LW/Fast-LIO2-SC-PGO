#!/usr/bin/env bash
set -euo pipefail
base=/home/lw/slam-research
here=$(cd -- "$(dirname -- "$0")" && pwd)
docker run --rm --network none --entrypoint /bin/bash \
 -v "$base/results/scpgo/scpgo-corridor01-20261106-002:/run:ro" \
 -v "$base/fast_lio_ws:/ws:ro" \
 -v /mnt/d/projects/fast-lio2-learning/tools/scpgo_terminal_diagnosis_20261106:/previous:ro \
 -v /mnt/d/projects/fast-lio2-learning/tools/scpgo_distance_ablation_20261107:/distance:ro \
 -v "$here:/out" \
 sha256:f306a0ec73450db1aa499376f84c0aa56d1046069ceb435087bd46b54e7e6db5 \
 -lc 'source /opt/ros/noetic/setup.bash; python3 /out/analyze.py' \
 2>&1 | tee "$here/analysis-console.log"
