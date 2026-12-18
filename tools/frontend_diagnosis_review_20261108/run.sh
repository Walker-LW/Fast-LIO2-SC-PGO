#!/usr/bin/env bash
set -euo pipefail
base=/home/lw/slam-research
here=$(cd -- "$(dirname -- "$0")" && pwd)
docker run --rm --network none --entrypoint /bin/bash \
 -v "$base/results/diagnosis/corridor01-frontend-diagnosis-20261108-001:/run-experiment:ro" \
 -v "$base/results/baseline/corridor01-full-b1-20261103-001:/baseline:ro" \
 -v "$base/datasets:/datasets:ro" \
 -v /mnt/d/projects/fast-lio2-learning/tools/frontend_diagnosis_20261108:/tools:ro \
 -v "$here:/out" slam-research-fastlio-scpgo:noetic-gtsam403-v1 \
 -lc 'source /opt/ros/noetic/setup.bash; python3 /out/review.py && python3 /out/supplement.py && python3 /out/inspect_support.py' \
 2>&1 | tee "$here/review-console.log"
