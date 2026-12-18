#!/usr/bin/env bash
set -euo pipefail
run=$(cd -- "$(dirname -- "$0")" && pwd)
id=$(basename "$run")
[[ "$id" == corridor01-frontend-diagnosis-20261108-001 ]] || { echo 'Use prepared run.sh';exit 1; }
name=$id-container
base=/home/lw/slam-research
action=${1:?start|master|init|record-odom|record-cloud|algorithm|rviz|ready|play|status|end-status|convert|analyze|export-pcd|stop}
printf '%s %s\n' "$(date -Is)" "$action" >> "$run/checks/actions.log"
ros(){ docker exec "$name" bash /run-experiment/ros.sh "$@"; }
interactive(){ docker exec -it "$name" bash /run-experiment/ros.sh "$@"; }
once(){ mkdir "$run/checks/$action-once"; }
case "$action" in
 start)
  sha256sum -c "$run/config/frozen.sha256"
  [[ -z "$(docker ps -q --filter volume="$base/fast_lio_ws")" ]] || { echo 'A workspace container is running; inspect it first';exit 1; }
  once
  docker run -d --name "$name" --init --network none --entrypoint /bin/bash \
   --device /dev/dxg:/dev/dxg \
   -v "$base/fast_lio_ws:/ws:ro" -v "$base/datasets:/datasets:ro" \
   -v "$base/results/baseline/corridor01-full-b1-20261103-001:/baseline:ro" \
   -v "$base/frontend_diagnostics/20261108-001/source:/diag:ro" \
   -v "$run:/run-experiment" -v "$run/Log:/diag/Log" -v "$run/PCD:/diag/PCD" \
   -v /mnt/wslg/.X11-unix:/tmp/.X11-unix:ro -v /usr/lib/wsl:/usr/lib/wsl:ro \
   -e "DISPLAY=${DISPLAY:?Use WSL terminal}" -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1 \
   -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
   -e ROS_MASTER_URI=http://127.0.0.1:11311 -e ROS_IP=127.0.0.1 -e ROS_LOG_DIR=/run-experiment/ros_logs \
   "$(cat "$run/config/image.txt")" -c 'exec sleep infinity'
  docker inspect "$name" > "$run/checks/container.json"
  ;;
 master) once;interactive roscore 2>&1 | tee "$run/checks/master.log" ;;
 init) ros rosparam set /use_sim_time true;ros rosparam get /use_sim_time ;;
 record-odom) once;interactive /opt/ros/noetic/lib/rosbag/record --buffsize 64 -O /run-experiment/raw/odometry.bag /Odometry /tf /path /clock __name:=record_pose 2>&1 | tee "$run/checks/record-odom.log" ;;
 record-cloud) once;interactive /opt/ros/noetic/lib/rosbag/record --buffsize 256 --split --size 1024 -O /run-experiment/raw/cloud.bag /cloud_registered /cloud_registered_body __name:=record_cloud 2>&1 | tee "$run/checks/record-cloud.log" ;;
 algorithm) once;interactive roslaunch /run-experiment/config/full.launch 2>&1 | tee "$run/checks/algorithm.log" ;;
 rviz) once;interactive rviz -d /run-experiment/config/view.rviz __name:=corridor_rviz 2>&1 | tee "$run/checks/rviz.log" ;;
 ready) ros python3 /run-experiment/runtime.py ready ;;
 play)
  [[ -f "$run/checks/ready.ok" ]] || { echo 'Run ready first';exit 1; };once
  interactive /opt/ros/noetic/lib/rosbag/play --clock --hz 100 --pause --keep-alive -r 1 /datasets/Corridor01.bag --topics /livox/avia/lidar /livox/avia/imu __name:=corridor_input 2>&1 | tee "$run/checks/player.log" ;;
 end-status) ros python3 /run-experiment/runtime.py end ;;
 status) docker stats --no-stream "$name";ros rosnode list ;;
 convert) ros python3 /run-experiment/convert.py /run-experiment/raw/odometry.bag /run-experiment/derived/trajectory.tum /run-experiment/checks/trajectory.json ;;
 analyze) ros python3 /run-experiment/analyze.py /run-experiment ;;
 export-pcd) ros python3 /run-experiment/export_pcd.py /run-experiment ;;
 stop) docker stop "$name" ;;
 *) echo 'Unknown action';exit 1 ;;
esac
