#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
docker run --rm --network none --entrypoint python3 \
 -v /home/lw/slam-research/results/diagnosis/corridor01-frontend-diagnosis-20261108-001:/run-experiment:ro \
 -v "$here:/out" slam-research-fastlio-scpgo:noetic-gtsam403-v1 /out/review.py \
 2>&1 | tee "$here/console.log"
