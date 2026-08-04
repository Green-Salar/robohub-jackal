#!/usr/bin/env python3
"""
Laptop viewer: stream Jackal camera over SSH at ~5 FPS.
Does NOT use ROS DDS on the laptop (avoids Clearpath discovery-server issues).
Runs a small subscriber on the robot via SSH using software already there.
"""

from __future__ import annotations

import os
import struct
import sys
import time

import cv2
import numpy as np
import paramiko

HOST = os.environ.get("JACKAL_HOST", "129.97.71.36")
USER = os.environ.get("JACKAL_USER", "administrator")
PASSWORD = os.environ.get("JACKAL_PASS", "clearpath")
FPS = float(os.environ.get("JACKAL_FPS", "5"))
TOPIC = "/jackal1/sensors/camera_0/color/compressed"

REMOTE_PY = r'''
import struct, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage

TOPIC = "%(topic)s"
PERIOD = 1.0 / %(fps)s

class Stream(Node):
    def __init__(self):
        super().__init__("ssh_cam_stream")
        # Match RealSense publisher: RELIABLE + TRANSIENT_LOCAL
        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._next = 0.0
        self.create_subscription(CompressedImage, TOPIC, self.cb, qos)

    def cb(self, msg: CompressedImage):
        now = time.monotonic()
        if now < self._next:
            return
        self._next = now + PERIOD
        data = bytes(msg.data)
        sys.stdout.buffer.write(struct.pack(">I", len(data)))
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()

rclpy.init()
node = Stream()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
node.destroy_node()
rclpy.shutdown()
''' % {"topic": TOPIC, "fps": FPS}


def main() -> int:
    print(f"SSH {USER}@{HOST}  topic={TOPIC}  ~{FPS} fps")
    print("Press q in the video window to quit.")

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        HOST,
        username=USER,
        password=PASSWORD,
        timeout=15,
        allow_agent=False,
        look_for_keys=False,
    )

    # Use Clearpath ROS env on robot (already installed)
    cmd = (
        "bash -lc 'source /etc/clearpath/setup.bash; "
        "python3 -u -'"
    )
    transport = client.get_transport()
    channel = transport.open_session()
    channel.get_pty()
    channel.exec_command(cmd)
    channel.sendall(REMOTE_PY.encode() + b"\n")
    # Close stdin so python starts reading EOF for script... actually - reads script from stdin.
    # With `python3 -u -`, script is stdin — we must send EOF after script.
    channel.shutdown_write()

    buf = b""
    win = "Jackal camera (~5 fps via SSH)"
    last_show = 0.0
    try:
        while True:
            if channel.recv_ready():
                chunk = channel.recv(65536)
                if not chunk:
                    break
                buf += chunk
            elif channel.exit_status_ready() and not channel.recv_ready():
                err = b""
                while channel.recv_stderr_ready():
                    err += channel.recv_stderr(4096)
                print("Remote exited.", err.decode(errors="replace")[-800:], file=sys.stderr)
                break
            else:
                time.sleep(0.01)
                # keep UI responsive
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
                continue

            while len(buf) >= 4:
                (n,) = struct.unpack(">I", buf[:4])
                if n <= 0 or n > 10_000_000:
                    print("Bad frame size", n, file=sys.stderr)
                    return 1
                if len(buf) < 4 + n:
                    break
                jpeg = buf[4 : 4 + n]
                buf = buf[4 + n :]
                img = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    continue
                cv2.imshow(win, img)
                last_show = time.time()
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    return 0
    finally:
        try:
            channel.close()
        except Exception:
            pass
        client.close()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
