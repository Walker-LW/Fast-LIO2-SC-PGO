#!/usr/bin/env bash
set -euo pipefail
base=/home/lw/slam-research
here=$(cd -- "$(dirname -- "$0")" && pwd)
docker run --rm --network none --entrypoint /bin/bash \
 -v "$base/results/diagnosis/corridor01-observation-range50-target-20261108-001:/run-experiment:ro" \
 -v "$base/results/diagnosis/corridor01-frontend-diagnosis-20261108-001:/reference:ro" \
 -v "$here:/out" slam-research-fastlio-scpgo:noetic-gtsam403-v1 \
 -lc 'source /opt/ros/noetic/setup.bash; python3 /out/review.py' \
 2>&1 | tee "$here/console.log"
