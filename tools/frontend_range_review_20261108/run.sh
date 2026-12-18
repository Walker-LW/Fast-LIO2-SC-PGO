#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
docker run --rm --network none --entrypoint /bin/bash \
 -v /home/lw/slam-research/results/diagnosis/corridor01-frontend-diagnosis-20261108-001:/run-experiment:ro \
 -v /mnt/d/projects/fast-lio2-learning/tools/frontend_diagnosis_20261108:/tools:ro \
 -v "$here:/out" slam-research-fastlio-scpgo:noetic-gtsam403-v1 \
 -lc 'source /opt/ros/noetic/setup.bash; python3 /out/review.py' \
 2>&1 | tee "$here/console.log"
