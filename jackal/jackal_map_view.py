#!/usr/bin/env python3
"""Semi-live SLAM map viewer + Nav2 click-and-go for the Jackal.

Runs an ephemeral rclpy node on the robot over SSH (same transport as
jackal_teleop_gui.py — nothing installed, dies when this window closes).
The node streams the occupancy grid (zlib+base64) and the robot's pose in
the map frame; this side renders it in a Tk window with the driven trail.

With Nav2 running on the robot (see JACKAL_COMMANDS.md), LEFT-CLICK on the
map sends the robot there; RIGHT-CLICK (or Esc) cancels the goal.

Usage:
  python3 jackal_map_view.py             # live window
  python3 jackal_map_view.py --snapshot out.png   # one frame, no GUI (test)

Keys:  +/- zoom, t clear trail, Esc cancel goal.
"""

from __future__ import annotations

import argparse
import base64
import json
import math
import os
import sys
import threading
import time
import zlib

import paramiko

from jackal_teleop_gui import HOST, USER, PASSWORD, remote_python_cmd

MAP_TOPIC = "/jackal1/map"
NAV_ACTION = "/jackal1/navigate_to_pose"
# Objects saved from the habitat dashboard's YOLO window ("Save to memory…")
OBJECTS_JSON = "/home/sol/habitat-sim-main/output/recon/object_memory.json"
GOAL_STANDOFF = 0.8  # stop this many metres in front of a clicked object
TAG = "JKL_MAPVIEW"  # deliberately does NOT contain JACKAL_GUI — the teleop
# GUI pkills that pattern at startup and must not kill a running map viewer.

REMOTE_MAP = r'''
import base64, math, sys, threading, time, zlib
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
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist
from action_msgs.srv import CancelGoal
from nav2_msgs.msg import SpeedLimit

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
        self._ac = ActionClient(self, NavigateToPose, "%(nav_action)s")
        self._goal_handle = None
        self._estop = False
        cmd_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._cmd_pub = self.create_publisher(Twist, "/jackal1/cmd_vel", cmd_qos)
        # cancel-ALL-goals service of the nav action server — works even for
        # goals this node never sent (e.g. after a viewer restart)
        self._cancel_cli = self.create_client(
            CancelGoal, "%(nav_action)s/_action/cancel_goal")
        self._speed_pub = self.create_publisher(
            SpeedLimit, "/jackal1/speed_limit", 10)
        self.create_subscription(OccupancyGrid, "%(map_topic)s", self._on_map, qos)
        self.create_timer(1.0, self._tick)
        self.create_timer(0.02, self._estop_tick)  # 50 Hz zeros while latched

    def _estop_tick(self):
        if self._estop:
            self._cmd_pub.publish(Twist())

    def set_speed_pct(self, pct):
        m = SpeedLimit()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.percentage = True
        m.speed_limit = float(max(10.0, min(100.0, pct)))
        self._speed_pub.publish(m)

    def set_estop(self, engaged):
        self._estop = engaged
        if engaged:
            self.cancel()
            self._cmd_pub.publish(Twist())
            self._say("N ESTOP")
        else:
            self._say("N estop_released")

    def _on_map(self, msg):
        self._map = msg

    def _say(self, line):
        sys.stdout.write(line + "\n")
        sys.stdout.flush()

    def send_goal(self, x, y, yaw):
        if self._estop:
            self._say("N ESTOP")
            return
        if not self._ac.wait_for_server(timeout_sec=2.0):
            self._say("N no_nav2")
            return
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = "map"
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x = x
        g.pose.pose.position.y = y
        g.pose.pose.orientation.z = math.sin(yaw / 2.0)
        g.pose.pose.orientation.w = math.cos(yaw / 2.0)
        fut = self._ac.send_goal_async(g)
        fut.add_done_callback(self._on_goal_resp)
        self._say("N sent")

    def _on_goal_resp(self, fut):
        try:
            gh = fut.result()
        except Exception as e:
            self._say("N error")
            return
        if not gh.accepted:
            self._say("N rejected")
            return
        self._goal_handle = gh
        self._say("N accepted")
        gh.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, fut):
        names = {4: "succeeded", 5: "canceled", 6: "aborted"}
        try:
            st = fut.result().status
        except Exception:
            st = -1
        self._say("N " + names.get(st, "done_%%d" %% st))
        self._goal_handle = None

    def cancel(self):
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        # belt & braces: cancel every active goal on the server
        # (empty request = cancel all)
        if self._cancel_cli.service_is_ready():
            self._cancel_cli.call_async(CancelGoal.Request())
        self._say("N canceling")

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
                self._say("M %%d %%d %%.3f %%.3f %%.4f %%s" %% (
                    m.info.width, m.info.height, o.x, o.y, m.info.resolution, b64))
        try:
            t = self._buf.lookup_transform("map", "base_link", Time())
            q = t.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            p = t.transform.translation
            self._say("P %%.3f %%.3f %%.3f" %% (p.x, p.y, yaw))
        except Exception:
            pass

node = MapStream()

def reader():
    while True:
        line = sys.stdin.readline()
        if not line:
            break
        line = line.strip()
        if line == "C":
            node.cancel()
        elif line.startswith("S "):
            node.set_estop(line.split()[1] == "1")
        elif line.startswith("L "):
            try:
                node.set_speed_pct(float(line.split()[1]))
            except ValueError:
                pass
        elif line.startswith("G "):
            p = line.split()
            if len(p) >= 4:
                try:
                    node.send_goal(float(p[1]), float(p[2]), float(p[3]))
                except ValueError:
                    pass

threading.Thread(target=reader, daemon=True).start()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
'''


class MapClient:
    """SSH connection + line protocol → latest map/pose, goal sending."""

    def __init__(self):
        self.status = "connecting…"
        self.nav_status = ""
        self.estop = False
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

    def send_goal(self, x: float, y: float, yaw: float):
        self._send(f"G {x:.3f} {y:.3f} {yaw:.3f}")

    def cancel_goal(self):
        self._send("C")

    def set_estop(self, engaged: bool):
        self.estop = engaged
        self._send("S 1" if engaged else "S 0")

    def set_speed_pct(self, pct: float):
        self._send(f"L {pct:.0f}")

    def _send(self, line: str):
        ch = self._channel
        if ch is None:
            return
        try:
            ch.sendall((line + "\n").encode())
        except Exception as e:
            self.nav_status = f"send failed: {e}"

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

            script = REMOTE_MAP % {"map_topic": MAP_TOPIC,
                                   "nav_action": NAV_ACTION}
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
            elif line.startswith(b"N "):
                s = line[2:].decode(errors="replace")
                if s == "no_nav2":
                    s = "Nav2 not running on robot? (no action server)"
                self.nav_status = s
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
        self.goal: tuple[float, float] | None = None
        self.objects: list[dict] = []
        self._obj_mtime = 0.0
        self.root = tk.Tk()
        self.root.title("Jackal SLAM map — left-click: GO, Esc/red button: E-STOP")
        top = tk.Frame(self.root)
        top.pack(fill=tk.X)
        self.estop_btn = tk.Button(
            top, text="E-STOP", font=("Helvetica", 16, "bold"),
            fg="white", bg="#cc0000", activebackground="#990000",
            activeforeground="white", command=self._toggle_estop)
        self.estop_btn.pack(side=tk.RIGHT, fill=tk.Y, padx=4, pady=4, ipadx=16)
        self.speed_var = tk.IntVar(value=50)
        self._sent_speed = None
        self._last_speed_send = 0.0
        speed_box = tk.Frame(top)
        speed_box.pack(side=tk.RIGHT, padx=8)
        tk.Label(speed_box, text="speed %").pack()
        tk.Scale(speed_box, from_=10, to=100, orient=tk.HORIZONTAL,
                 variable=self.speed_var, length=140,
                 showvalue=True).pack()
        self.status_var = tk.StringVar(value="starting…")
        tk.Label(top, textvariable=self.status_var, anchor="w",
                 justify="left").pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.canvas = tk.Canvas(self.root, width=800, height=800, bg="#808080")
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.photo = None
        self._last_map_time = 0.0
        self.canvas.bind("<Button-1>", self._on_click)
        self.canvas.bind("<Button-3>", lambda e: self._cancel())
        self.root.bind("<Escape>", lambda e: self._engage_estop())
        self.root.bind("+", lambda e: self._set_zoom(1))
        self.root.bind("=", lambda e: self._set_zoom(1))
        self.root.bind("-", lambda e: self._set_zoom(-1))
        self.root.bind("t", lambda e: self.trail.clear())
        self.root.protocol("WM_DELETE_WINDOW", self._close)
        self.root.after(200, self._tick)

    # pixel ↔ map-frame conversion (map image is v-flipped)
    def _to_map(self, cx: float, cy: float):
        m, _ = self.cli.snapshot()
        if not m:
            return None
        w, h, ox, oy, res, _g = m
        s = self._scale()
        x = ox + (cx / s) * res
        y = oy + (h - 1 - cy / s) * res
        return (x, y)

    def _toggle_estop(self):
        if self.cli.estop:
            self.cli.set_estop(False)
            self.estop_btn.config(text="E-STOP", bg="#cc0000",
                                  activebackground="#990000")
        else:
            self._engage_estop()

    def _engage_estop(self):
        self.goal = None
        self.cli.set_estop(True)
        self.estop_btn.config(text="RELEASE\nE-STOP", bg="#555555",
                              activebackground="#444444")

    def _refresh_objects(self):
        try:
            st = os.stat(OBJECTS_JSON)
            if st.st_mtime == self._obj_mtime:
                return
            self._obj_mtime = st.st_mtime
            with open(OBJECTS_JSON) as f:
                data = json.load(f)
            self.objects = [r for r in data.get("rows", [])
                            if r.get("status") == "active" and len(r.get("xyz", [])) >= 2]
        except Exception:
            self.objects = []

    def _object_near(self, x: float, y: float, radius_m: float = 0.45):
        best, best_d = None, radius_m
        for o in self.objects:
            d = math.hypot(o["xyz"][0] - x, o["xyz"][1] - y)
            if d < best_d:
                best, best_d = o, d
        return best

    def _on_click(self, event):
        if self.cli.estop:
            return
        pt = self._to_map(self.canvas.canvasx(event.x), self.canvas.canvasy(event.y))
        if pt is None:
            return
        x, y = pt
        _, pose = self.cli.snapshot()
        from tkinter import messagebox

        obj = self._object_near(x, y)
        if obj is not None and pose is not None:
            # goal = standoff point between robot and object, facing it
            ox_, oy_ = obj["xyz"][0], obj["xyz"][1]
            dx, dy = ox_ - pose[0], oy_ - pose[1]
            d = math.hypot(dx, dy)
            back = min(GOAL_STANDOFF, d * 0.5)
            gx = ox_ - dx / max(d, 1e-6) * back
            gy = oy_ - dy / max(d, 1e-6) * back
            yaw = math.atan2(oy_ - gy, ox_ - gx)
            self.goal = (gx, gy)
            self.cli.nav_status = "confirm goal?"
            if messagebox.askyesno(
                    "Go to object?",
                    f"Drive to '{obj['label']}' at ({ox_:.2f}, {oy_:.2f})\n"
                    f"(stops {back:.1f} m in front)?", parent=self.root):
                self.cli.nav_status = f"→ {obj['label']}"
                self.cli.send_goal(gx, gy, yaw)
            else:
                self.goal = None
                self.cli.nav_status = ""
            return

        yaw = math.atan2(y - pose[1], x - pose[0]) if pose else 0.0
        # show the marker first, then ask before sending anything
        self.goal = (x, y)
        self.cli.nav_status = "confirm goal?"
        dist = math.hypot(x - pose[0], y - pose[1]) if pose else None
        dist_s = f" ({dist:.1f} m away)" if dist is not None else ""
        if messagebox.askyesno(
                "Send robot?",
                f"Drive to ({x:.2f}, {y:.2f}){dist_s}?", parent=self.root):
            self.cli.nav_status = "sending…"
            self.cli.send_goal(x, y, yaw)
        else:
            self.goal = None
            self.cli.nav_status = ""

    def _cancel(self):
        self.cli.cancel_goal()

    def _set_zoom(self, d: int):
        self.zoom = max(-4, min(4, self.zoom + d))
        if self.zoom == 0:
            self.zoom = 1 if d > 0 else -2
        self._last_map_time = 0.0  # force redraw

    def _scale(self) -> float:
        return float(self.zoom) if self.zoom > 0 else 1.0 / -self.zoom

    def _tick(self):
        # push speed limit on change, and re-send every 5 s so it survives
        # a Nav2 restart (which resets the limit to 100%)
        now = time.time()
        pct = self.speed_var.get()
        if pct != self._sent_speed or now - self._last_speed_send > 5.0:
            self._sent_speed = pct
            self._last_speed_send = now
            self.cli.set_speed_pct(pct)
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

            def to_px(mx: float, my: float):
                return ((mx - ox) / res * s, (h - 1 - (my - oy) / res) * s)

            self.canvas.delete("overlay")
            self._refresh_objects()
            for o in self.objects:
                px, py = to_px(o["xyz"][0], o["xyz"][1])
                r = 6
                self.canvas.create_rectangle(px - r, py - r, px + r, py + r,
                                             outline="#ff8800", width=2,
                                             tags="overlay")
                self.canvas.create_text(px + r + 3, py - r - 3,
                                        text=o["label"], fill="#ff8800",
                                        anchor="w", tags="overlay",
                                        font=("Helvetica", 9, "bold"))
            if self.goal:
                gx, gy = to_px(*self.goal)
                r = 6
                self.canvas.create_oval(gx - r, gy - r, gx + r, gy + r,
                                        outline="#00a000", width=3, tags="overlay")
                self.canvas.create_line(gx - r, gy, gx + r, gy,
                                        fill="#00a000", tags="overlay")
                self.canvas.create_line(gx, gy - r, gx, gy + r,
                                        fill="#00a000", tags="overlay")
            if pose:
                x, y, yaw = pose
                if not self.trail or \
                        (self.trail[-1][0] - x) ** 2 + (self.trail[-1][1] - y) ** 2 > 0.01:
                    self.trail.append((x, y))
                if len(self.trail) > 1:
                    pts = []
                    for tx, ty in self.trail:
                        pts += to_px(tx, ty)
                    self.canvas.create_line(*pts, fill="#3070ff",
                                            width=2, tags="overlay")
                px, py = to_px(x, y)
                r = max(4.0, 0.3 / res * s)  # ~jackal-sized dot
                hx = px + r * 1.6 * math.cos(-yaw)
                hy = py + r * 1.6 * math.sin(-yaw)
                self.canvas.create_oval(px - r, py - r, px + r, py + r,
                                        fill="#d03030", outline="", tags="overlay")
                self.canvas.create_line(px, py, hx, hy, fill="#ffffff",
                                        width=2, tags="overlay")
        age = time.time() - self.cli.map_time if self.cli.map_time else 0
        pose_s = f" | robot ({pose[0]:.1f}, {pose[1]:.1f})" if pose else ""
        nav_s = f" | nav: {self.cli.nav_status}" if self.cli.nav_status else ""
        self.status_var.set(
            f"{self.cli.status} | {age:.0f}s ago{pose_s}{nav_s}")
        self.root.after(300, self._tick)

    def _close(self):
        self.cli.stop()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Semi-live Jackal SLAM map viewer + Nav2 click-and-go")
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
