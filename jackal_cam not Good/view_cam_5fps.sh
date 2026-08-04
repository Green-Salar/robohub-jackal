#!/usr/bin/env bash
# View Jackal camera at ~5 FPS (laptop only — nothing installed on the robot).
set -eo pipefail
# Note: do not use `set -u` — ROS setup.bash references unset vars (AMENT_TRACE_SETUP_FILES).
conda deactivate 2>/dev/null || true
export PATH="/usr/bin:/bin:/usr/sbin:/sbin:/opt/ros/humble/bin:${PATH:-}"
unset PYTHONPATH
# Avoid conda python breaking rclpy
export AMENT_TRACE_SETUP_FILES="${AMENT_TRACE_SETUP_FILES:-}"
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
export ROS_DISCOVERY_SERVER=129.97.71.36:11811
export ROS_SUPER_CLIENT=True
export ROS_LOCALHOST_ONLY=0
export ROS_DISABLE_DAEMON=1
export DISPLAY="${DISPLAY:-:0}"

ros2 daemon stop >/dev/null 2>&1 || true

echo "Discovering Jackal..."
for i in $(seq 1 15); do
  n=$(ros2 topic list 2>/dev/null | wc -l)
  echo "  attempt $i: $n topics"
  if [ "$n" -gt 10 ]; then break; fi
  sleep 1
done
ros2 topic list | grep -q 'camera_0/color/compressed' || {
  echo "Camera topic not found."
  exit 1
}

/usr/bin/python3 /home/sol/jackal_cam/throttle_5fps.py &
THROTTLE_PID=$!
trap 'kill $THROTTLE_PID 2>/dev/null || true' EXIT

sleep 1
echo "Open rqt and select: /jackal_cam/compressed_5fps"
ros2 run rqt_image_view rqt_image_view
