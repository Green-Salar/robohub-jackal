#!/usr/bin/env python3
"""Semi-live SLAM map viewer for the Jackal.

Runs an ephemeral rclpy node on the robot over SSH (same transport as
jackal_teleop_gui.py — nothing installed, dies when this window closes).
The node streams the occupancy grid (zlib+base64) and the robot's pose in
the map frame; this side renders it in a Tk window with the driven trail.

Usage:
  python3 jackal_map_view.py             # live window
  python3 jackal_map_view.py --snapshot out.png   # one frame, no GUI (test)

Keys:  +/- zoom, t clear trail.
"""

from __future__ import annotations

import argparse
import base64
import math
import sys
import threading
import time
import zlib

import paramiko

from jackal_teleop_gui import HOST, USER, PASSWORD, remote_python_cmd

MAP_TOPIC = "/jackal1/map"
TAG = "JKL_MAPVIEW"  # deliberately does NOT contain JACKAL_GUI — the teleop
# GUI pkills that pattern at startup and must not kill a running map viewer.

REMOTE_MAP = r'''
import base64, math, sys, time, zlib
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid

# Route tf2 to the namespaced topics before any node exists
rclpy.init(args=["--ros-args", "-r", "/tf:=/jackal1/tf",
                 "-r", "/tf_static:=/jackal1/tf_static"])

from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class MapStream(Node):
    def __init__(self):
        super().__init__("map_stream")
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._map = None
        self._sent_stamp = None
        self._buf = Buffer()
        self._tf = TransformListener(self._buf, self)
        self.create_subscription(OccupancyGrid, "%(map_topic)s", self._on_map, qos)
        self.create_timer(1.0, self._tick)

    def _on_map(self, msg):
        self._map = msg

    def _tick(self):
        m = self._map
        if m is not None:
            stamp = (m.header.stamp.sec, m.header.stamp.nanosec)
            if stamp != self._sent_stamp:
                self._sent_stamp = stamp
                arr = np.frombuffer(bytes(m.data), dtype=np.int8)
                gray = np.full(arr.shape, 128, dtype=np.uint8)
                gray[(arr >= 0) & (arr < 50)] = 254
                gray[arr >= 50] = 0
                img = np.flipud(gray.reshape(m.info.height, m.info.width))
                b64 = base64.b64encode(zlib.compress(img.tobytes(), 6)).decode()
                o = m.info.origin.position
                sys.stdout.write("M %%d %%d %%.3f %%.3f %%.4f %%s\n" %% (
                    m.info.width, m.info.height, o.x, o.y, m.info.resolution, b64))
        try:
            t = self._buf.lookup_transform("map", "base_link", Time())
            q = t.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            p = t.transform.translation
            sys.stdout.write("P %%.3f %%.3f %%.3f\n" %% (p.x, p.y, yaw))
        except Exception:
            pass
        sys.stdout.flush()

node = MapStream()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
'''


class MapClient:
    """SSH connection + line protocol → latest map/pose."""

    def __init__(self):
        self.status = "connecting…"
        self.map = None  # (w, h, ox, oy, res, gray_bytes)
        self.pose = None  # (x, y, yaw)
        self.map_time = 0.0
        self._lock = threading.Lock()
        self._alive = False
        self._client = None
        self._channel = None

    def start(self):
        self._alive = True
        threading.Thread(target=self._loop, daemon=True).start()

    def stop(self):
        self._alive = False
        for obj in (self._channel, self._client):
            try:
                if obj:
                    obj.close()
            except Exception:
                pass

    def _loop(self):
        try:
            c = paramiko.SSHClient()
            c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            c.connect(HOST, username=USER, password=PASSWORD, timeout=15,
                      allow_agent=False, look_for_keys=False)
            self._client = c
            # kill strays from a previous viewer session (bracket trick:
            # pattern must not match its own shell)
            _, out, _ = c.exec_command("pkill -f 'JKL_[M]APVIEW'; true", timeout=10)
            out.channel.recv_exit_status()

            script = REMOTE_MAP % {"map_topic": MAP_TOPIC}
            transport = c.get_transport()
            channel = transport.open_session()
            channel.get_pty()  # remote dies with this connection
            channel.exec_command(remote_python_cmd(script, TAG))
            self._channel = channel
            self.status = "connected — waiting for map…"
            buf = b""
            while self._alive:
                if channel.recv_ready():
                    chunk = channel.recv(1 << 20)
                    if not chunk:
                        break
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        self._handle(line.strip(b"\r"))
                elif channel.exit_status_ready():
                    self.status = "remote exited"
                    return
                else:
                    time.sleep(0.02)
        except Exception as e:
            self.status = f"{type(e).__name__}: {e}"

    def _handle(self, line: bytes):
        try:
            if line.startswith(b"M "):
                _, w, h, ox, oy, res, b64 = line.split(b" ", 6)
                gray = zlib.decompress(base64.b64decode(b64))
                with self._lock:
                    self.map = (int(w), int(h), float(ox), float(oy),
                                float(res), gray)
                    self.map_time = time.time()
                self.status = f"map {int(w)}×{int(h)} @ {float(res):.2f} m/cell"
            elif line.startswith(b"P "):
                _, x, y, yaw = line.split(b" ", 3)
                with self._lock:
                    self.pose = (float(x), float(y), float(yaw))
        except Exception:
            pass

    def snapshot(self):
        with self._lock:
            return self.map, self.pose


def pgm_bytes(w: int, h: int, gray: bytes) -> bytes:
    return b"P5\n%d %d\n255\n" % (w, h) + gray


def run_snapshot(out_path: str, timeout: float = 30.0) -> int:
    cli = MapClient()
    cli.start()
    deadline = time.time() + timeout
    while time.time() < deadline:
        m, p = cli.snapshot()
        if m and p is None and time.time() < deadline - timeout / 2:
            time.sleep(0.5)  # map is latched; give TF a moment for the pose
            continue
        if m:
            w, h, ox, oy, res, gray = m
            data = pgm_bytes(w, h, gray)
            if out_path.endswith(".pgm"):
                open(out_path, "wb").write(data)
            else:
                from PIL import Image
                import io
                Image.open(io.BytesIO(data)).save(out_path)
            print(f"saved {out_path}: {w}x{h} res={res} origin=({ox},{oy}) pose={p}")
            cli.stop()
            return 0
        time.sleep(0.5)
    print(f"timed out: {cli.status}")
    cli.stop()
    return 1


class MapWindow:
    def __init__(self, cli: MapClient):
        import tkinter as tk

        self.tk = tk
        self.cli = cli
        self.zoom = 1  # >0 magnify, <0 subsample
        self.trail: list[tuple[float, float]] = []
        self.root = tk.Tk()
        self.root.title("Jackal SLAM map (semi-live)")
        self.status_var = tk.StringVar(value="starting…")
        tk.Label(self.root, textvariable=self.status_var, anchor="w").pack(fill=tk.X)
        self.canvas = tk.Canvas(self.root, width=800, height=800, bg="#808080")
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.photo = None
        self._last_map_time = 0.0
        self.root.bind("+", lambda e: self._set_zoom(1))
        self.root.bind("=", lambda e: self._set_zoom(1))
        self.root.bind("-", lambda e: self._set_zoom(-1))
        self.root.bind("t", lambda e: self.trail.clear())
        self.root.protocol("WM_DELETE_WINDOW", self._close)
        self.root.after(200, self._tick)

    def _set_zoom(self, d: int):
        self.zoom = max(-4, min(4, self.zoom + d))
        if self.zoom == 0:
            self.zoom = 1 if d > 0 else -2
        self._last_map_time = 0.0  # force redraw

    def _scale(self) -> float:
        return float(self.zoom) if self.zoom > 0 else 1.0 / -self.zoom

    def _tick(self):
        m, pose = self.cli.snapshot()
        if m:
            w, h, ox, oy, res, gray = m
            if self.cli.map_time != self._last_map_time:
                self._last_map_time = self.cli.map_time
                img = self.tk.PhotoImage(data=pgm_bytes(w, h, gray))
                if self.zoom > 1:
                    img = img.zoom(self.zoom)
                elif self.zoom < 0:
                    img = img.subsample(-self.zoom)
                self.photo = img
                self.canvas.delete("map")
                self.canvas.create_image(0, 0, image=self.photo,
                                         anchor="nw", tags="map")
                self.canvas.tag_lower("map")
                self.canvas.config(
                    scrollregion=(0, 0, img.width(), img.height()))
            s = self._scale()
            if pose:
                x, y, yaw = pose
                if not self.trail or \
                        (self.trail[-1][0] - x) ** 2 + (self.trail[-1][1] - y) ** 2 > 0.01:
                    self.trail.append((x, y))
                px = (x - ox) / res * s
                py = (h - 1 - (y - oy) / res) * s
                r = max(4.0, 0.3 / res * s)  # ~jackal-sized dot
                hx = px + r * 1.6 * math.cos(-yaw)
                hy = py + r * 1.6 * math.sin(-yaw)
                self.canvas.delete("robot")
                if len(self.trail) > 1:
                    pts = []
                    for tx, ty in self.trail:
                        pts += [(tx - ox) / res * s,
                                (h - 1 - (ty - oy) / res) * s]
                    self.canvas.create_line(*pts, fill="#3070ff",
                                            width=2, tags="robot")
                self.canvas.create_oval(px - r, py - r, px + r, py + r,
                                        fill="#d03030", outline="", tags="robot")
                self.canvas.create_line(px, py, hx, hy, fill="#ffffff",
                                        width=2, tags="robot")
        age = time.time() - self.cli.map_time if self.cli.map_time else 0
        pose_s = ""
        if pose:
            pose_s = f" | robot ({pose[0]:.1f}, {pose[1]:.1f})"
        self.status_var.set(
            f"{self.cli.status} | updated {age:.0f}s ago{pose_s} | +/- zoom, t clears trail")
        self.root.after(300, self._tick)

    def _close(self):
        self.cli.stop()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main() -> int:
    ap = argparse.ArgumentParser(description="Semi-live Jackal SLAM map viewer")
    ap.add_argument("--snapshot", metavar="OUT",
                    help="save one frame to OUT (.png/.pgm) and exit — no GUI")
    args = ap.parse_args()
    if args.snapshot:
        return run_snapshot(args.snapshot)
    cli = MapClient()
    cli.start()
    MapWindow(cli).run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
