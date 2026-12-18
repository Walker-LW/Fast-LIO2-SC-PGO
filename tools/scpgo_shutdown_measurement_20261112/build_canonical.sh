#!/usr/bin/env bash
set -euo pipefail
c=/home/lw/slam-research/indoor_candidates/shutdown-20261112-001
mkdir -p "$c/canonical_build_source"
cat > "$c/canonical_build_source/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.10)
project(canonical_shutdown)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
find_package(catkin REQUIRED COMPONENTS roscpp std_srvs sensor_msgs nav_msgs geometry_msgs pcl_ros tf)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(GTSAM REQUIRED QUIET)
find_package(OpenMP REQUIRED)
set(P /ws/src/M3DGR/baseline_systems/Fast_LIO2_M3DGR/src/SC-PGO)
include_directories(${P}/include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS} ${CERES_INCLUDE_DIRS} ${GTSAM_INCLUDE_DIR})
add_executable(alaserPGO ${P}/src/laserPosegraphOptimization.cpp ${P}/include/scancontext/Scancontext.cpp)
target_link_libraries(alaserPGO ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${CERES_LIBRARIES} OpenMP::OpenMP_CXX gtsam)
CMAKE
docker run --rm --user 1000:1000 --network none --read-only --tmpfs /tmp:rw,size=512m \
 --mount type=bind,source=/home/lw/slam-research/fast_lio_ws,target=/ws,readonly \
 --mount "type=bind,source=$c,target=/candidate" \
 --entrypoint /bin/bash sha256:f306a0ec73450db1aa499376f84c0aa56d1046069ceb435087bd46b54e7e6db5 -c '
set -e
source /opt/ros/noetic/setup.bash
cmake -S /candidate/canonical_build_source -B /candidate/build_canonical > /candidate/checks/cmake-canonical.log 2>&1
cmake --build /candidate/build_canonical -j2 > /candidate/checks/build-canonical.log 2>&1
'
echo CANONICAL_BACKEND_BUILD_PASS
