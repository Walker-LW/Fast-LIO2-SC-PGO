#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
set -u
python3 /out/prepare.py
g++ -std=c++14 -O1 -g0 -I/usr/include/pcl-1.10 -I/usr/include/eigen3 /out/probe.cpp -o /out/probe \
 -lpcl_registration -lpcl_io -lpcl_common -lpcl_search -lpcl_kdtree -lpcl_filters -lpcl_sample_consensus -lpcl_features -lflann_cpp -llz4 -lpthread > /out/build.log 2>&1
g++ -std=c++14 -O1 -shared -fPIC -I/usr/include/pcl-1.10 -I/usr/include/eigen3 /out/nearest.cpp -o /out/libnearest.so \
 -lpcl_kdtree -lpcl_common -lflann_cpp -llz4 > /out/nearest-build.log 2>&1
python3 /out/nearest.py
/out/probe > /out/console.log 2>&1
python3 /out/analyze.py
