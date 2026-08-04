# Jackal1 — what works

Robot: `administrator@129.97.71.36` (hostname: `jackal1`)

## SSH

```bash
ssh administrator@129.97.71.36
```

## Check ROS is alive

```bash
ros2 topic list
ros2 topic echo /jackal1/platform/odom --once
```

Correct echo form: `ros2 topic echo ...` (not `ros2 echo`).

## One camera frame

On robot (saves `/tmp/camera.jpg`):

```bash
python3 << 'EOF'
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

class OneShot(Node):
    def __init__(self):
        super().__init__('cam_oneshot')
        self.create_subscription(
            CompressedImage,
            '/jackal1/sensors/camera_0/color/compressed',
            self.cb, 10)

    def cb(self, msg):
        with open('/tmp/camera.jpg', 'wb') as f:
            f.write(bytes(msg.data))
        print('saved /tmp/camera.jpg')
        raise SystemExit

rclpy.init()
node = OneShot()
try:
    rclpy.spin(node)
except SystemExit:
    pass
node.destroy_node()
rclpy.shutdown()
EOF
```

On laptop:

```bash
scp administrator@129.97.71.36:/tmp/camera.jpg .
xdg-open ~/camera.jpg
```

## 5 FPS stream on laptop

Use **compressed** camera topic. Laptop has ROS 2 Humble.

**Robot** (leave running):

```bash
echo $ROS_DOMAIN_ID   # usually 0 if empty

ros2 run topic_tools throttle messages \
  /jackal1/sensors/camera_0/color/compressed 5.0 \
  /jackal1/camera_5hz
```

**Laptop**:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0          # must match robot
export ROS_LOCALHOST_ONLY=0

ros2 topic hz /jackal1/camera_5hz
ros2 run rqt_image_view rqt_image_view
```

Pick `/jackal1/camera_5hz` in the dropdown.

### Useful topics

| Topic | What |
|-------|------|
| `/jackal1/platform/odom` | odometry |
| `/jackal1/sensors/camera_0/color/compressed` | camera (good for WiFi) |
| `/jackal1/sensors/imu_0/data` | IMU |
| `/jackal1/sensors/lidar3d_0/points` | 3D lidar |
| `/jackal1/cmd_vel` | drive commands |
