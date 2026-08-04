#!/usr/bin/env python3
"""Jackal → 3DGS keyframe recorder.

Runs an ephemeral rclpy node on the robot (SSH, nothing installed, dies on
disconnect) that auto-captures keyframes from the RealSense color camera:

  - a keyframe is saved when the camera has moved > --min-dist metres or
    rotated > --min-deg degrees since the last one (blurry frames skipped)
  - pose = TF map->camera_0_color_optical_frame (needs SLAM running;
    falls back to odom-> if there is no map frame)
  - intrinsics come from the real camera_info (not a guessed FOV)
  - poses are converted ROS optical (Y down, Z fwd) -> Nerfstudio/OpenGL
    (Y up, Z back), so the dataset drops straight into nerfstudio

On Ctrl+C the dataset is downloaded to  <out>/<name>/keyframes/
(images/*.jpg + transforms.json) — ready for:

  python3 ~/habitat-sim-main/examples/train_splat_on_demand.py \
      --recon-dir <out>/<name> --start

Robot-side files live in ~/salar/recon/<name>/ (delete freely).

Usage:
  python3 jackal_keyframe_recorder.py                  # timestamped session
  python3 jackal_keyframe_recorder.py --name lab_loop --min-dist 0.2
"""

from __future__ import annotations

import argparse
import datetime
import io
import sys
import tarfile
import time

import paramiko

from jackal_teleop_gui import HOST, USER, PASSWORD, remote_python_cmd

TAG = "JKL_KFREC"
CAM_TOPIC = "/jackal1/sensors/camera_0/color/compressed"
INFO_TOPIC = "/jackal1/sensors/camera_0/color/camera_info"
OPTICAL_FRAME = "camera_0_color_optical_frame"

REMOTE_REC = r'''
import json, math, os, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage, CameraInfo

rclpy.init(args=["--ros-args", "-r", "/tf:=/jackal1/tf",
                 "-r", "/tf_static:=/jackal1/tf_static"])
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

try:
    import cv2
except Exception:
    cv2 = None

OUT = "%(out_dir)s"
MIN_DIST = %(min_dist)s
MIN_RAD = %(min_rad)s
BLUR_MIN = %(blur_min)s
OPTICAL = "%(optical_frame)s"

os.makedirs(OUT + "/keyframes/images", exist_ok=True)

def say(s):
    sys.stdout.write(s + "\n")
    sys.stdout.flush()

def quat_to_R(x, y, z, w):
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ])

class Rec(Node):
    def __init__(self):
        super().__init__("kf_recorder")
        self.info = None
        self.img = None
        self.frames = []
        self.last_pose = None
        self.world = None
        self.skipped_blur = 0
        self._buf = Buffer()
        self._tf = TransformListener(self._buf, self)
        self.create_subscription(CameraInfo, "%(info_topic)s", self._on_info, 10)
        self.create_subscription(CompressedImage, "%(cam_topic)s", self._on_img, 5)
        self.create_timer(0.25, self._tick)

    def _on_info(self, m):
        if self.info is None:
            self.info = m
            say("I intrinsics %%dx%%d fx=%%.1f fy=%%.1f" %% (
                m.width, m.height, m.k[0], m.k[4]))
            self._write_json()

    def _on_img(self, m):
        self.img = m

    def _cam_pose(self, stamp):
        for world in ([self.world] if self.world else ["map", "odom"]):
            try:
                t = self._buf.lookup_transform(world, OPTICAL, stamp)
            except Exception:
                try:
                    t = self._buf.lookup_transform(world, OPTICAL, Time())
                except Exception:
                    continue
            if self.world is None:
                self.world = world
                say("I world frame: " + world +
                    ("" if world == "map" else " (no SLAM map frame!)"))
            q = t.transform.rotation
            p = t.transform.translation
            T = np.eye(4)
            T[:3, :3] = quat_to_R(q.x, q.y, q.z, q.w)
            T[:3, 3] = [p.x, p.y, p.z]
            return T
        return None

    def _tick(self):
        if self.img is None or self.info is None:
            return
        img = self.img
        T = self._cam_pose(img.header.stamp)
        if T is None:
            return
        if self.last_pose is not None:
            d = np.linalg.norm(T[:3, 3] - self.last_pose[:3, 3])
            dR = self.last_pose[:3, :3].T @ T[:3, :3]
            ang = math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1.0) / 2.0)))
            if d < MIN_DIST and ang < MIN_RAD:
                return
        jpg = bytes(img.data)
        if cv2 is not None and BLUR_MIN > 0:
            arr = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
            if arr is not None and cv2.Laplacian(arr, cv2.CV_64F).var() < BLUR_MIN:
                self.skipped_blur += 1
                say("B %%d" %% self.skipped_blur)
                return
        idx = len(self.frames)
        name = "images/frame_%%05d.jpg" %% idx
        with open(OUT + "/keyframes/" + name, "wb") as f:
            f.write(jpg)
        # ROS optical (X right, Y down, Z fwd) -> OpenGL/nerfstudio
        # (X right, Y up, Z back): flip the Y and Z basis columns.
        c2w = T.copy()
        c2w[:3, 1] *= -1.0
        c2w[:3, 2] *= -1.0
        self.frames.append({"file_path": name,
                            "transform_matrix": c2w.tolist()})
        self.last_pose = T
        self._write_json()
        say("K %%d" %% len(self.frames))

    def _write_json(self):
        if self.info is None:
            return
        i = self.info
        d = list(i.d) + [0.0] * 5
        meta = {
            "camera_model": "OPENCV",
            "orientation_override": "none",
            "w": int(i.width), "h": int(i.height),
            "fl_x": float(i.k[0]), "fl_y": float(i.k[4]),
            "cx": float(i.k[2]), "cy": float(i.k[5]),
            "k1": float(d[0]), "k2": float(d[1]),
            "p1": float(d[2]), "p2": float(d[3]), "k3": float(d[4]),
            "frames": self.frames,
        }
        tmp = OUT + "/keyframes/transforms.json.tmp"
        with open(tmp, "w") as f:
            json.dump(meta, f, indent=1)
        os.replace(tmp, OUT + "/keyframes/transforms.json")

node = Rec()
say("I recorder up — waiting for camera + pose")
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
'''


def main() -> int:
    ap = argparse.ArgumentParser(description="Record Jackal keyframes for 3DGS")
    ap.add_argument("--name", default=None,
                    help="session name (default: kf_<timestamp>)")
    ap.add_argument("--out", default="/home/sol/habitat-sim-main/output",
                    help="local base dir for the downloaded dataset")
    ap.add_argument("--min-dist", type=float, default=0.15,
                    help="metres of camera motion per keyframe")
    ap.add_argument("--min-deg", type=float, default=12.0,
                    help="degrees of rotation per keyframe")
    ap.add_argument("--blur-min", type=float, default=60.0,
                    help="min Laplacian variance (0 disables blur filter)")
    ap.add_argument("--no-download", action="store_true",
                    help="leave the dataset on the robot only")
    args = ap.parse_args()

    name = args.name or datetime.datetime.now().strftime("kf_%Y%m%d_%H%M%S")
    remote_dir = f"/home/administrator/salar/recon/{name}"

    script = REMOTE_REC % {
        "out_dir": remote_dir,
        "min_dist": args.min_dist,
        "min_rad": args.min_deg * 3.14159265 / 180.0,
        "blur_min": args.blur_min,
        "optical_frame": OPTICAL_FRAME,
        "cam_topic": CAM_TOPIC,
        "info_topic": INFO_TOPIC,
    }

    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PASSWORD, timeout=15,
              allow_agent=False, look_for_keys=False)
    _, out, _ = c.exec_command("pkill -f 'JKL_[K]FREC'; true", timeout=10)
    out.channel.recv_exit_status()

    transport = c.get_transport()
    ch = transport.open_session()
    ch.get_pty()  # remote dies with us
    ch.exec_command(remote_python_cmd(script, TAG))
    print(f"recording session '{name}' → robot:{remote_dir}")
    print("drive the robot slowly; keyframes save automatically. Ctrl+C to finish.")

    kf = 0
    buf = b""
    try:
        while True:
            if ch.recv_ready():
                buf += ch.recv(65536)
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    line = line.strip(b"\r").decode(errors="replace")
                    if line.startswith("K "):
                        kf = int(line[2:])
                        print(f"\rkeyframes: {kf}   ", end="", flush=True)
                    elif line.startswith("B "):
                        print(f"\r(blurry frame skipped — {line[2:]} total)   ",
                              end="", flush=True)
                    elif line.startswith("I "):
                        print("\n" + line[2:])
            elif ch.exit_status_ready():
                print("\nremote recorder exited unexpectedly:")
                print(buf.decode(errors="replace")[-2000:])
                return 1
            else:
                time.sleep(0.05)
    except KeyboardInterrupt:
        print(f"\nstopping — {kf} keyframes captured.")
    finally:
        try:
            ch.close()
        except Exception:
            pass

    if args.no_download or kf == 0:
        if kf == 0:
            print("no keyframes captured — nothing to download.")
        c.close()
        return 0

    print("downloading dataset…")
    import os
    local_dir = os.path.join(args.out, name)
    os.makedirs(local_dir, exist_ok=True)
    _, out, _ = c.exec_command(
        f"tar czf - -C {remote_dir} keyframes", timeout=600)
    data = out.read()
    c.close()
    with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as t:
        t.extractall(local_dir)
    n_img = len(os.listdir(os.path.join(local_dir, "keyframes", "images")))
    print(f"done: {local_dir}/keyframes  ({n_img} images + transforms.json)")
    print("train with:")
    print(f"  python3 ~/habitat-sim-main/examples/train_splat_on_demand.py "
          f"--recon-dir {local_dir} --start")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
