#!/usr/bin/env bash
# Run in YOUR terminal (not conda base). Talks to Jackal via Clearpath Fast DDS discovery server.
set -e
conda deactivate 2>/dev/null || true
export PATH="/usr/bin:/bin:/usr/sbin:/sbin:/opt/ros/humble/bin:$PATH"
unset PYTHONPATH
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
export ROS_DISCOVERY_SERVER=129.97.71.36:11811
export ROS_SUPER_CLIENT=True
export ROS_LOCALHOST_ONLY=0
export ROS_DISABLE_DAEMON=1
export DISPLAY="${DISPLAY:-:0}"

ros2 daemon stop >/dev/null 2>&1 || true
echo "Discovering Jackal topics (may take a few seconds)..."
for i in $(seq 1 15); do
  n=$(ros2 topic list 2>/dev/null | wc -l)
  echo "  attempt $i: $n topics"
  if [ "$n" -gt 10 ]; then break; fi
  sleep 1
done
ros2 topic list | grep camera || { echo "Camera topic not found — check WiFi/UDP to robot."; exit 1; }

# Decompress on laptop, then RViz
ros2 run image_transport republish compressed raw --ros-args \
  -r in/compressed:=/jackal1/sensors/camera_0/color/compressed \
  -r out:=/jackal_cam/image &
REPUB=$!
sleep 2
rviz2 -d /home/sol/jackal_cam/jackal_camera.rviz
kill $REPUB 2>/dev/null || true
