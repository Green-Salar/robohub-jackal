# Jackal1 — TODO

- [ ] If laptop `ros2 topic list` is empty: fix DDS discovery, or use MJPEG browser stream (see below)
- [ ] Confirm `ROS_DOMAIN_ID` on robot and write it here: `____`
- [ ] Record a short rosbag (camera + odom)
- [ ] View lidar on laptop (`/jackal1/sensors/lidar3d_0/points`)
- [ ] Teleop Jackal from laptop (`/jackal1/cmd_vel`)

## Fallback: 5 FPS in browser (no DDS)

Only if ROS topics do not show on the laptop.

**On robot:**

```bash
python3 << 'EOF'
import rclpy, threading, time
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from http.server import BaseHTTPRequestHandler, HTTPServer

latest = {'jpg': None, 'lock': threading.Lock()}

class Cam(Node):
    def __init__(self):
        super().__init__('mjpeg')
        self.last = 0.0
        self.create_subscription(
            CompressedImage,
            '/jackal1/sensors/camera_0/color/compressed',
            self.cb, 10)
    def cb(self, msg):
        now = time.time()
        if now - self.last < 0.2:   # 5 FPS
            return
        self.last = now
        with latest['lock']:
            latest['jpg'] = bytes(msg.data)

class H(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header('Content-Type',
            'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        try:
            while True:
                with latest['lock']:
                    jpg = latest['jpg']
                if jpg:
                    self.wfile.write(
                        b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n')
                time.sleep(0.2)
        except BrokenPipeError:
            pass
    def log_message(self, *a): pass

rclpy.init()
node = Cam()
threading.Thread(target=lambda: rclpy.spin(node), daemon=True).start()
print('open http://129.97.71.36:8080')
HTTPServer(('0.0.0.0', 8080), H).serve_forever()
EOF
```

**Laptop:** open http://129.97.71.36:8080
