#!/usr/bin/env python3
"""Jackal → habitat dashboard live bridge.

Streams the Jackal's camera + SLAM pose over SSH (ephemeral robot node,
JKL_LIVEBR tag, dies on disconnect) and writes the files the habitat
recon dashboard polls:

    <recon>/live_rgb.jpg      latest camera frame (~3 fps)
    <recon>/head_pose.json    camera pose (habitat/OpenGL convention),
                              real hfov_deg from camera_info, robotـposition

With this running, recon_dashboard.py's YOLO / Gemini / object windows
work on the real robot with zero changes:

    python3 ~/habitat-sim-main/examples/recon_dashboard.py

Note: live_depth.npz is NOT written — the robot's RealSense currently
publishes no depth topic, so YOLO 3D positions are unavailable until the
depth stream is enabled on the robot.

Usage:
  python3 jackal_live_bridge.py
  python3 jackal_live_bridge.py --recon-dir ~/habitat-sim-main/output/recon --fps 3
"""

from __future__ import annotations

import argparse
import base64
import json
import math
import os
import sys
import time

import paramiko

from jackal_teleop_gui import HOST, USER, PASSWORD, remote_python_cmd

TAG = "JKL_LIVEBR"
CAM_TOPIC = "/jackal1/sensors/camera_0/color/compressed"
INFO_TOPIC = "/jackal1/sensors/camera_0/color/camera_info"
DEPTH_TOPIC = "/jackal1/sensors/camera_0/aligned_depth_to_color/image"
OPTICAL_FRAME = "camera_0_color_optical_frame"

REMOTE_BR = r'''
import base64, json, math, sys, time, zlib
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, CameraInfo, Image

rclpy.init(args=["--ros-args", "-r", "/tf:=/jackal1/tf",
                 "-r", "/tf_static:=/jackal1/tf_static"])
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

PERIOD = 1.0 / %(fps)s

def say(s):
    sys.stdout.write(s + "\n")
    sys.stdout.flush()

def quat_to_R(x, y, z, w):
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ])

class Bridge(Node):
    def __init__(self):
        super().__init__("live_bridge")
        self.info = None
        self.world = None
        self._next = 0.0
        self._buf = Buffer()
        self._tf = TransformListener(self._buf, self)
        self._dnext = 0.0
        self.create_subscription(CameraInfo, "%(info_topic)s", self._on_info, 10)
        self.create_subscription(CompressedImage, "%(cam_topic)s", self._on_img, 5)
        self.create_subscription(Image, "%(depth_topic)s", self._on_depth, 5)

    def _on_depth(self, m):
        now = time.monotonic()
        if now < self._dnext or m.encoding != "16UC1":
            return
        self._dnext = now + PERIOD
        say("D %%d %%d " %% (m.width, m.height) +
            base64.b64encode(zlib.compress(bytes(m.data), 3)).decode())

    def _on_info(self, m):
        if self.info is None:
            self.info = m
            hfov = 2.0 * math.atan(m.width / (2.0 * m.k[0])) * 180.0 / math.pi
            say("I intrinsics %%dx%%d hfov=%%.1f deg" %% (m.width, m.height, hfov))

    def _pose(self):
        for world in ([self.world] if self.world else ["map", "odom"]):
            try:
                t = self._buf.lookup_transform(world, "%(optical_frame)s", Time())
            except Exception:
                continue
            if self.world is None:
                self.world = world
                say("I world frame: " + world)
            q = t.transform.rotation
            p = t.transform.translation
            T = np.eye(4)
            T[:3, :3] = quat_to_R(q.x, q.y, q.z, q.w)
            T[:3, 3] = [p.x, p.y, p.z]
            try:
                b = self._buf.lookup_transform(world, "base_link", Time())
                bp = [b.transform.translation.x, b.transform.translation.y,
                      b.transform.translation.z]
            except Exception:
                bp = [p.x, p.y, p.z]
            return T, bp
        return None, None

    def _on_img(self, m):
        now = time.monotonic()
        if now < self._next or self.info is None:
            return
        T, bp = self._pose()
        if T is None:
            return
        self._next = now + PERIOD
        c2w = T.copy()
        c2w[:3, 1] *= -1.0   # ROS optical -> OpenGL/habitat
        c2w[:3, 2] *= -1.0
        i = self.info
        hfov = 2.0 * math.atan(i.width / (2.0 * i.k[0])) * 180.0 / math.pi
        meta = {"transform_matrix": c2w.tolist(), "hfov_deg": hfov,
                "robot_position": bp}
        say("P " + json.dumps(meta))
        say("F " + base64.b64encode(bytes(m.data)).decode())

node = Bridge()
say("I live bridge up")
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
'''


def main() -> int:
    ap = argparse.ArgumentParser(description="Jackal → dashboard live bridge")
    ap.add_argument("--recon-dir",
                    default="/home/sol/habitat-sim-main/output/recon")
    ap.add_argument("--fps", type=float, default=3.0)
    args = ap.parse_args()

    import zlib
    import numpy as np

    os.makedirs(args.recon_dir, exist_ok=True)
    rgb_path = os.path.join(args.recon_dir, "live_rgb.jpg")
    pose_path = os.path.join(args.recon_dir, "head_pose.json")
    depth_path = os.path.join(args.recon_dir, "live_depth.npz")

    script = REMOTE_BR % {"fps": args.fps, "cam_topic": CAM_TOPIC,
                          "info_topic": INFO_TOPIC,
                          "depth_topic": DEPTH_TOPIC,
                          "optical_frame": OPTICAL_FRAME}

    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PASSWORD, timeout=15,
              allow_agent=False, look_for_keys=False)
    _, out, _ = c.exec_command("pkill -f 'JKL_[L]IVEBR'; true", timeout=10)
    out.channel.recv_exit_status()
    transport = c.get_transport()
    ch = transport.open_session()
    ch.get_pty()
    ch.exec_command(remote_python_cmd(script, TAG))
    print(f"live bridge → {args.recon_dir}  (Ctrl+C to stop)")

    frames = 0
    buf = b""
    try:
        while True:
            if ch.recv_ready():
                buf += ch.recv(1 << 20)
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    line = line.strip(b"\r")
                    if line.startswith(b"F "):
                        try:
                            jpg = base64.b64decode(line[2:], validate=False)
                        except Exception:
                            continue
                        if jpg.startswith(b"\xff\xd8"):
                            tmp = rgb_path + ".tmp"
                            with open(tmp, "wb") as f:
                                f.write(jpg)
                            os.replace(tmp, rgb_path)
                            frames += 1
                            print(f"\rframes: {frames}   ", end="", flush=True)
                    elif line.startswith(b"P "):
                        tmp = pose_path + ".tmp"
                        with open(tmp, "wb") as f:
                            f.write(line[2:])
                        os.replace(tmp, pose_path)
                    elif line.startswith(b"D "):
                        try:
                            _, w, h, b64 = line.split(b" ", 3)
                            raw = zlib.decompress(base64.b64decode(b64))
                            depth = np.frombuffer(raw, np.uint16).reshape(
                                int(h), int(w)).astype(np.float32) / 1000.0
                        except Exception:
                            continue
                        tmp = depth_path + ".tmp"
                        with open(tmp, "wb") as f:
                            np.savez_compressed(f, depth=depth)
                        os.replace(tmp, depth_path)
                    elif line.startswith(b"I "):
                        print("\n" + line[2:].decode(errors="replace"))
            elif ch.exit_status_ready():
                print("\nremote bridge exited:")
                print(buf.decode(errors="replace")[-1500:])
                return 1
            else:
                time.sleep(0.02)
    except KeyboardInterrupt:
        print(f"\nstopped after {frames} frames.")
    finally:
        try:
            ch.close()
        except Exception:
            pass
        c.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
