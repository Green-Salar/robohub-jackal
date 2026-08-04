# Source this before any ros2 command to talk to Jackal1 (Clearpath discovery server)
# Laptop only — does not change the robot.
unset PYTHONPATH
export PATH="/usr/bin:/bin:/usr/sbin:/sbin:/opt/ros/humble/bin:${PATH}"
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
export ROS_DISCOVERY_SERVER="129.97.71.36:11811;"
export ROS_SUPER_CLIENT=True
export ROS_LOCALHOST_ONLY=0
# Daemon often caches the wrong graph without discovery server — disable it
export ROS_DISABLE_DAEMON=1
