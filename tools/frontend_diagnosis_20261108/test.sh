#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
docker run --rm --network none --entrypoint /bin/bash -v "$here:/tools:ro" \
 slam-research-fastlio-scpgo:noetic-gtsam403-v1 \
 -lc 'source /opt/ros/noetic/setup.bash; g++ -std=c++14 -O2 -I/usr/include/eigen3 /tools/test_logger.cpp -o /test-logger && python3 /tools/test_analysis.py'
