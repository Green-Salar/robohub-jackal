Jackal1 camera from this laptop
================================

Clearpath uses Fast DDS Discovery Server on the robot:
  ROS_DISCOVERY_SERVER -> 129.97.71.36:11811 (UDP)

In a normal terminal (conda deactivated):

  bash ~/jackal_cam/view_cam.sh

Or manually:

  conda deactivate
  source /opt/ros/humble/setup.bash
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export ROS_DOMAIN_ID=0
  export ROS_DISCOVERY_SERVER=129.97.71.36:11811
  export ROS_SUPER_CLIENT=True
  export ROS_DISABLE_DAEMON=1
  ros2 daemon stop
  ros2 topic list | grep camera

Then:

  ros2 run rqt_image_view rqt_image_view
  # pick /jackal1/sensors/camera_0/color/compressed

Nothing needs to be installed on the Jackal for this.

5 FPS viewer (lighter bandwidth):
  bash ~/jackal_cam/view_cam_5fps.sh
  # in rqt_image_view pick: /jackal_cam/compressed_5fps
