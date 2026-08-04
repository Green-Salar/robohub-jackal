#!/usr/bin/env python3
"""
Jackal teleop GUI — drive the robot from the laptop + separate E-STOP window.

Per Clearpath Jackal docs:
  - Drive by publishing geometry_msgs/Twist to cmd_vel (namespaced: /jackal1/cmd_vel)
  - Real Motion Stop is the physical button on the rear HMI panel
  - /jackal1/platform/emergency_stop (std_msgs/Bool) reports hardware stop state

This GUI adds a software (soft) E-STOP in a separate always-on-top window:
  - Immediately publishes zero velocity and latches (blocks further drive cmds)
  - Does NOT replace the physical Motion Stop button

Uses SSH + a ROS 2 node on the robot (avoids laptop Fast DDS discovery issues).

Usage:
  python3 jackal_teleop_gui.py
  python3 jackal_teleop_gui.py --no-cam
  python3 jackal_teleop_gui.py --http-cam   # only if browser tab on :8080 is closed

Camera preview defaults to SSH (works while browser is open).
The :8080 MJPEG server is single-client — browser + --http-cam fight for it.
Drive commands still go over SSH → /jackal1/cmd_vel.

Refs:
  https://docs.clearpathrobotics.com/docs_robots/outdoor_robots/jackal/user_manual_jackal/
  https://docs.clearpathrobotics.com/docs/ros/tutorials/driving/
"""

from __future__ import annotations

import argparse
import base64
import os
import threading
import time
import tkinter as tk
from tkinter import ttk

import paramiko


def remote_python_cmd(script: str, tag: str) -> str:
    """Build the SSH command that runs `script` on the robot.

    The script is passed as an argv (base64) instead of stdin, so stdin
    stays free for the live command protocol — `python3 -u -` would block
    reading stdin until EOF and the node would never start.
    `tag` lands in argv so `pkill -f <tag>` can kill strays.
    """
    b64 = base64.b64encode(script.encode()).decode()
    return (
        "bash -lc 'stty -echo 2>/dev/null; source /etc/clearpath/setup.bash; "
        'exec python3 -u -c "import base64,sys;exec(base64.b64decode(sys.argv[1]).decode())" '
        + b64 + " " + tag + "'"
    )


def kill_stale_remote(client: paramiko.SSHClient) -> None:
    """Kill leftover GUI processes from previous sessions on the robot.

    Bracket trick: the pattern JACKAL_[G]UI matches processes whose argv
    contains JACKAL_GUI but not this pkill's own shell.
    """
    try:
        _, out, _ = client.exec_command(
            "pkill -f 'JACKAL_[G]UI'; true", timeout=10
        )
        out.channel.recv_exit_status()
    except Exception:
        pass

HOST = os.environ.get("JACKAL_HOST", "129.97.71.36")
USER = os.environ.get("JACKAL_USER", "administrator")
PASSWORD = os.environ.get("JACKAL_PASS", "clearpath")
CMD_TOPIC = os.environ.get("JACKAL_CMD_VEL", "/jackal1/cmd_vel")
CAM_TOPIC = os.environ.get(
    "JACKAL_CAM_TOPIC", "/jackal1/sensors/camera_0/color/compressed"
)
ESTOP_TOPIC = os.environ.get(
    "JACKAL_ESTOP_TOPIC", "/jackal1/platform/emergency_stop"
)
# Browser MJPEG is optional; often single-client so GUI uses SSH cam by default.
CAM_URL = os.environ.get("JACKAL_CAM_URL", "http://129.97.71.36:8080/")

FPS = float(os.environ.get("JACKAL_FPS", "5"))

LIN_DEFAULT = 0.35
ANG_DEFAULT = 0.6

# Text-safe camera stream over SSH (base64 lines) — works even if browser holds :8080.
REMOTE_CAM = r'''
import base64, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage

TOPIC = "%(cam_topic)s"
PERIOD = 1.0 / %(fps)s

class Cam(Node):
    def __init__(self):
        super().__init__("ssh_cam_b64")
        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._next = 0.0
        self.create_subscription(CompressedImage, TOPIC, self.cb, qos)
    def cb(self, msg):
        now = time.monotonic()
        if now < self._next:
            return
        self._next = now + PERIOD
        b64 = base64.b64encode(bytes(msg.data)).decode("ascii")
        sys.stdout.write("J" + b64 + "\n")
        sys.stdout.flush()

rclpy.init()
node = Cam()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
node.destroy_node()
rclpy.shutdown()
'''

REMOTE_NODE = r'''
import sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

CMD_TOPIC = "%(cmd_topic)s"
ESTOP_TOPIC = "%(estop_topic)s"

class Teleop(Node):
    def __init__(self):
        super().__init__("ssh_teleop_gui")
        # twist_mux on Jackal subscribes to cmd_vel with BEST_EFFORT
        # (verified via ros2 topic info --verbose); a BEST_EFFORT publisher
        # matches it, and won't accidentally match any RELIABLE-only sub.
        cmd_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.pub = self.create_publisher(Twist, CMD_TOPIC, cmd_qos)
        self._lx = 0.0
        self._az = 0.0
        self._soft_estop = False
        self._active_until = 0.0  # publish only while driving (+ short tail)
        self._lock = threading.Lock()
        self.create_timer(0.05, self._tick)  # 20 Hz cmd_vel
        self.create_timer(1.0, self._report_match)
        self.create_subscription(Bool, ESTOP_TOPIC, self._hw_estop, 10)

    def set_cmd(self, lx, az):
        with self._lock:
            if self._soft_estop:
                self._lx = 0.0
                self._az = 0.0
            else:
                self._lx = float(lx)
                self._az = float(az)

    def set_soft_estop(self, engaged: bool):
        with self._lock:
            self._soft_estop = bool(engaged)
            if self._soft_estop:
                self._lx = 0.0
                self._az = 0.0

    def _tick(self):
        with self._lock:
            lx, az = self._lx, self._az
            soft = self._soft_estop
        now = time.monotonic()
        if soft or lx != 0.0 or az != 0.0:
            self._active_until = now + 0.5
        # Idle → publish NOTHING, so Nav2 (same topic) isn't chopped up by
        # a 20 Hz zero stream. The 0.5 s tail of zeros after key release
        # still stops the robot; soft e-stop streams zeros continuously.
        if now > self._active_until:
            return
        msg = Twist()
        msg.linear.x = 0.0 if soft else lx
        msg.angular.z = 0.0 if soft else az
        self.pub.publish(msg)

    def _report_match(self):
        n = self.pub.get_subscription_count()
        sys.stdout.buffer.write(b"M" + str(n).encode() + b"\n")
        sys.stdout.buffer.flush()

    def _hw_estop(self, msg):
        sys.stdout.buffer.write(b"E" + (b"1" if msg.data else b"0") + b"\n")
        sys.stdout.buffer.flush()

rclpy.init()
node = Teleop()

def reader():
    while True:
        line = sys.stdin.readline()
        if not line:
            break
        line = line.strip()
        if not line:
            continue
        if line == "Q":
            break
        if line.startswith("S "):
            parts = line.split()
            if len(parts) >= 2:
                node.set_soft_estop(parts[1] in ("1", "true", "True", "on"))
        elif line.startswith("V "):
            parts = line.split()
            if len(parts) >= 3:
                try:
                    node.set_cmd(float(parts[1]), float(parts[2]))
                except ValueError:
                    pass

t = threading.Thread(target=reader, daemon=True)
t.start()
try:
    while t.is_alive():
        rclpy.spin_once(node, timeout_sec=0.05)
except KeyboardInterrupt:
    pass
node.set_cmd(0.0, 0.0)
time.sleep(0.1)
node.destroy_node()
rclpy.shutdown()
'''


class SshCamViewer:
    """Camera via SSH base64 lines — independent of the browser :8080 stream."""

    def __init__(self, host: str, user: str, password: str):
        self.host = host
        self.user = user
        self.password = password
        self.url = f"ssh://{user}@{host}{CAM_TOPIC}"
        self._latest: bytes | None = None
        self._lock = threading.Lock()
        self._alive = False
        self.status = "cam: idle"
        self.client: paramiko.SSHClient | None = None
        self.channel = None

    def start(self) -> None:
        self._alive = True
        self.status = "cam: connecting SSH…"
        threading.Thread(target=self._loop, daemon=True).start()

    def stop(self) -> None:
        self._alive = False
        try:
            if self.channel:
                self.channel.close()
        except Exception:
            pass
        try:
            if self.client:
                self.client.close()
        except Exception:
            pass

    def get_jpeg(self) -> bytes | None:
        with self._lock:
            return self._latest

    def _loop(self) -> None:
        import base64

        try:
            client = paramiko.SSHClient()
            client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            client.connect(
                self.host,
                username=self.user,
                password=self.password,
                timeout=15,
                allow_agent=False,
                look_for_keys=False,
            )
            self.client = client
            script = REMOTE_CAM % {"cam_topic": CAM_TOPIC, "fps": FPS}
            cmd = remote_python_cmd(script, "JACKAL_GUI_CAM")
            transport = client.get_transport()
            assert transport is not None
            channel = transport.open_session()
            # PTY → remote python gets SIGHUP when this SSH channel dies,
            # so no orphaned nodes are left on the robot.
            channel.get_pty()
            channel.exec_command(cmd)
            self.channel = channel
            self.status = "cam: SSH streaming"
            buf = b""
            while self._alive:
                if channel.recv_ready():
                    chunk = channel.recv(65536)
                    if not chunk:
                        break
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        if not line.startswith(b"J"):
                            continue
                        try:
                            jpeg = base64.b64decode(line[1:], validate=False)
                        except Exception:
                            continue
                        if jpeg.startswith(b"\xff\xd8"):
                            with self._lock:
                                self._latest = jpeg
                elif channel.recv_stderr_ready():
                    err = channel.recv_stderr(2048).decode(errors="replace").strip()
                    if err:
                        self.status = f"cam: {err[-100:]}"
                elif channel.exit_status_ready():
                    self.status = "cam: remote exited"
                    break
                else:
                    time.sleep(0.01)
        except Exception as e:
            self.status = f"cam: {type(e).__name__}: {e}"


class MjpegViewer:
    """Optional: pull from browser MJPEG. Often blocked if browser already connected."""

    def __init__(self, url: str):
        self.url = url
        self._latest: bytes | None = None
        self._lock = threading.Lock()
        self._alive = False
        self.status = "cam: idle"
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._alive = True
        self.status = f"cam: connecting {self.url}"
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._alive = False

    def get_jpeg(self) -> bytes | None:
        with self._lock:
            return self._latest

    def _loop(self) -> None:
        import urllib.request

        while self._alive:
            try:
                req = urllib.request.Request(self.url, headers={"User-Agent": "jackal-teleop"})
                with urllib.request.urlopen(req, timeout=10) as resp:
                    ctype = (resp.headers.get("Content-Type") or "").lower()
                    self.status = f"cam: streaming ({ctype.split(';')[0] or 'ok'})"
                    if "multipart" in ctype:
                        self._read_multipart(resp)
                    else:
                        # single JPEG response — poll periodically
                        data = resp.read()
                        if data.startswith(b"\xff\xd8"):
                            with self._lock:
                                self._latest = data
                        time.sleep(0.2)
            except Exception as e:
                self.status = f"cam: {type(e).__name__}: {e}"
                time.sleep(1.0)

    def _read_multipart(self, resp) -> None:
        buf = b""
        while self._alive:
            chunk = resp.read(4096)
            if not chunk:
                break
            buf += chunk
            while True:
                # Find JPEG SOI/EOI markers inside MJPEG parts
                start = buf.find(b"\xff\xd8")
                if start < 0:
                    if len(buf) > 1_000_000:
                        buf = buf[-64:]
                    break
                end = buf.find(b"\xff\xd9", start + 2)
                if end < 0:
                    if start > 0:
                        buf = buf[start:]
                    break
                jpeg = buf[start : end + 2]
                buf = buf[end + 2 :]
                with self._lock:
                    self._latest = jpeg


class JackalBridge:
    """SSH session: velocity + soft e-stop + HW e-stop status (no camera bytes)."""

    def __init__(self, host: str, user: str, password: str):
        self.host = host
        self.user = user
        self.password = password
        self.client: paramiko.SSHClient | None = None
        self.channel = None
        self._buf = b""
        self._hw_estop: bool | None = None
        self._soft_estop = False
        self._cmd_matches: int | None = None
        self._lock = threading.Lock()
        self._alive = False
        self.status = "disconnected"

    def connect(self) -> None:
        self.status = f"connecting {self.user}@{self.host}…"
        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        client.connect(
            self.host,
            username=self.user,
            password=self.password,
            timeout=15,
            allow_agent=False,
            look_for_keys=False,
        )
        self.client = client
        script = REMOTE_NODE % {
            "cmd_topic": CMD_TOPIC,
            "estop_topic": ESTOP_TOPIC,
        }
        cmd = remote_python_cmd(script, "JACKAL_GUI_TELEOP")
        transport = client.get_transport()
        assert transport is not None
        channel = transport.open_session()
        channel.get_pty()
        channel.exec_command(cmd)
        self.channel = channel
        self._alive = True
        self.status = "connected"
        threading.Thread(target=self._read_loop, daemon=True).start()

    def _read_loop(self) -> None:
        ch = self.channel
        assert ch is not None
        while self._alive:
            if ch.recv_ready():
                chunk = ch.recv(65536)
                if not chunk:
                    break
                self._buf += chunk
                self._consume()
            elif ch.recv_stderr_ready():
                err = ch.recv_stderr(4096).decode(errors="replace")
                if err.strip():
                    self.status = err.strip()[-120:]
            elif ch.exit_status_ready():
                self.status = "remote exited"
                break
            else:
                time.sleep(0.01)
        self._alive = False

    def _consume(self) -> None:
        while True:
            if not self._buf:
                return
            if self._buf[0:1] in (b"E", b"M"):
                nl = self._buf.find(b"\n")
                if nl < 0:
                    return
                line = self._buf[:nl]
                self._buf = self._buf[nl + 1 :]
                kind = line[0:1]
                payload = line[1:]
                if kind == b"E" and payload:
                    with self._lock:
                        self._hw_estop = payload[:1] == b"1"
                elif kind == b"M":
                    try:
                        n = int(payload.decode())
                    except ValueError:
                        n = -1
                    with self._lock:
                        self._cmd_matches = n
                    if n > 0:
                        self.status = f"connected (cmd_vel matched ×{n})"
                    else:
                        self.status = "connected but cmd_vel NOT matched (QoS?)"
                continue
            # Drop noise until known marker
            nxt = -1
            for marker in (b"E", b"M"):
                i = self._buf.find(marker)
                if i >= 0 and (nxt < 0 or i < nxt):
                    nxt = i
            if nxt < 0:
                self._buf = b""
                return
            self._buf = self._buf[nxt:]

    def _send(self, line: str) -> None:
        if not self.channel or not self._alive:
            return
        try:
            self.channel.sendall((line + "\n").encode())
        except Exception as e:
            self.status = f"send error: {e}"

    def send_cmd(self, lin: float, ang: float) -> None:
        if self._soft_estop:
            return
        self._send(f"V {lin:.4f} {ang:.4f}")

    def stop(self) -> None:
        self._send("V 0.0 0.0")

    def engage_soft_estop(self) -> None:
        self._soft_estop = True
        self._send("S 1")
        self._send("V 0.0 0.0")

    def release_soft_estop(self) -> None:
        self._soft_estop = False
        self._send("S 0")
        self._send("V 0.0 0.0")

    @property
    def soft_estop(self) -> bool:
        return self._soft_estop

    def get_hw_estop(self) -> bool | None:
        with self._lock:
            return self._hw_estop

    def close(self) -> None:
        self._alive = False
        try:
            if self.channel:
                try:
                    self._send("S 0")
                    self._send("V 0.0 0.0")
                    self._send("Q")
                except Exception:
                    pass
                self.channel.close()
        except Exception:
            pass
        try:
            if self.client:
                self.client.close()
        except Exception:
            pass
        self.status = "disconnected"


class EStopWindow:
    """Separate always-on-top emergency stop window."""

    def __init__(self, parent: tk.Tk, on_engage, on_release, get_state):
        self.on_engage = on_engage
        self.on_release = on_release
        self.get_state = get_state

        self.win = tk.Toplevel(parent)
        self.win.title("Jackal E-STOP")
        self.win.attributes("-topmost", True)
        self.win.resizable(False, False)
        self.win.protocol("WM_DELETE_WINDOW", self._hide)
        self.win.geometry("+40+40")

        frame = tk.Frame(self.win, bg="#1a1a1a", padx=16, pady=16)
        frame.pack(fill=tk.BOTH, expand=True)

        self.status = tk.Label(
            frame,
            text="SOFT E-STOP: READY",
            font=("Helvetica", 14, "bold"),
            fg="#33cc66",
            bg="#1a1a1a",
        )
        self.status.pack(pady=(0, 10))

        self.hw_lbl = tk.Label(
            frame,
            text="HW Motion Stop: unknown",
            font=("Helvetica", 10),
            fg="#cccccc",
            bg="#1a1a1a",
        )
        self.hw_lbl.pack(pady=(0, 12))

        self.btn = tk.Button(
            frame,
            text="E-STOP",
            font=("Helvetica", 28, "bold"),
            fg="white",
            bg="#cc0000",
            activebackground="#990000",
            activeforeground="white",
            width=10,
            height=3,
            command=self._toggle,
            relief=tk.RAISED,
            bd=4,
        )
        self.btn.pack(pady=8)

        note = tk.Label(
            frame,
            text="Soft stop: zeros /cmd_vel and latches.\n"
            "Physical Motion Stop is on the rear HMI.\n"
            "Esc also engages soft E-STOP.",
            font=("Helvetica", 9),
            fg="#aaaaaa",
            bg="#1a1a1a",
            justify=tk.CENTER,
        )
        note.pack(pady=(12, 0))

        self._refresh()

    def _toggle(self) -> None:
        soft, _hw = self.get_state()
        if soft:
            self.on_release()
        else:
            self.on_engage()
        self._refresh()

    def _hide(self) -> None:
        # Keep window available — just iconify; e-stop must stay reachable
        self.win.iconify()

    def show(self) -> None:
        self.win.deiconify()
        self.win.lift()
        self.win.attributes("-topmost", True)

    def _refresh(self) -> None:
        soft, hw = self.get_state()
        if soft:
            self.status.config(text="SOFT E-STOP: ENGAGED", fg="#ff3333")
            self.btn.config(text="RELEASE\nSOFT E-STOP", bg="#666666", activebackground="#555555")
        else:
            self.status.config(text="SOFT E-STOP: READY", fg="#33cc66")
            self.btn.config(text="E-STOP", bg="#cc0000", activebackground="#990000")

        if hw is True:
            self.hw_lbl.config(text="HW Motion Stop: ENGAGED (motors disabled)", fg="#ff6666")
        elif hw is False:
            self.hw_lbl.config(text="HW Motion Stop: clear (motors enabled)", fg="#66cc88")
        else:
            self.hw_lbl.config(text="HW Motion Stop: unknown (no topic yet)", fg="#cccccc")

        self.win.after(200, self._refresh)


class TeleopApp:
    def __init__(self, bridge: JackalBridge, cam: MjpegViewer | None):
        self.bridge = bridge
        self.cam = cam
        self.show_cam = cam is not None
        self.lin_held = 0.0
        self.ang_held = 0.0
        self.keys_down: set[str] = set()

        self.root = tk.Tk()
        self.root.title("Jackal teleop")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        top = ttk.Frame(self.root, padding=8)
        top.pack(fill=tk.X)
        self.status_var = tk.StringVar(value="starting…")
        ttk.Label(top, textvariable=self.status_var).pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Button(top, text="Show E-STOP window", command=self._show_estop).pack(side=tk.RIGHT)

        speeds = ttk.Frame(self.root, padding=8)
        speeds.pack(fill=tk.X)
        ttk.Label(speeds, text="Linear (m/s)").grid(row=0, column=0, sticky=tk.W)
        self.lin_var = tk.DoubleVar(value=LIN_DEFAULT)
        ttk.Scale(
            speeds, from_=0.05, to=1.0, variable=self.lin_var, orient=tk.HORIZONTAL, length=220
        ).grid(row=0, column=1, padx=6)
        self.lin_lbl = ttk.Label(speeds, text=f"{LIN_DEFAULT:.2f}")
        self.lin_lbl.grid(row=0, column=2)
        self.lin_var.trace_add(
            "write", lambda *_: self.lin_lbl.config(text=f"{self.lin_var.get():.2f}")
        )

        ttk.Label(speeds, text="Angular (rad/s)").grid(row=1, column=0, sticky=tk.W)
        self.ang_var = tk.DoubleVar(value=ANG_DEFAULT)
        ttk.Scale(
            speeds, from_=0.1, to=2.0, variable=self.ang_var, orient=tk.HORIZONTAL, length=220
        ).grid(row=1, column=1, padx=6)
        self.ang_lbl = ttk.Label(speeds, text=f"{ANG_DEFAULT:.2f}")
        self.ang_lbl.grid(row=1, column=2)
        self.ang_var.trace_add(
            "write", lambda *_: self.ang_lbl.config(text=f"{self.ang_var.get():.2f}")
        )

        pad = ttk.Frame(self.root, padding=8)
        pad.pack()
        self._btn(pad, "↑\nW", 0, 1, "fwd")
        self._btn(pad, "←\nA", 1, 0, "left")
        self._btn(pad, "STOP\nSpace", 1, 1, "stop")
        self._btn(pad, "→\nD", 1, 2, "right")
        self._btn(pad, "↓\nS", 2, 1, "back")

        hint = ttk.Label(
            self.root,
            text=(
                f"Drive via SSH → {CMD_TOPIC}\n"
                "Camera preview uses your browser MJPEG stream.\n"
                "Esc / red button = soft E-STOP (HW Motion Stop is on rear HMI)."
            ),
            justify=tk.CENTER,
        )
        hint.pack(pady=(0, 8))

        self._pil_image = None
        self._pil_imagetk = None
        self._photo = None
        self.cam_label = None
        if self.show_cam:
            try:
                from PIL import Image, ImageTk

                self._pil_image = Image
                self._pil_imagetk = ImageTk
                cam_frame = ttk.LabelFrame(
                    self.root, text=f"camera preview  ({cam.url})", padding=4
                )
                cam_frame.pack(fill=tk.BOTH, expand=True, padx=8, pady=4)
                self.cam_label = ttk.Label(cam_frame, text="waiting for frames…")
                self.cam_label.pack()
                cam.start()
            except ImportError:
                ttk.Label(
                    self.root,
                    text="Pillow missing for preview — browser stream still fine.\n"
                    "pip install pillow",
                    justify=tk.CENTER,
                ).pack(pady=4)
                self.show_cam = False

        self.root.bind("<KeyPress>", self._on_key_press)
        self.root.bind("<KeyRelease>", self._on_key_release)
        self.root.focus_set()

        self.estop_win = EStopWindow(
            self.root,
            on_engage=self._engage_estop,
            on_release=self._release_estop,
            get_state=lambda: (self.bridge.soft_estop, self.bridge.get_hw_estop()),
        )

        threading.Thread(target=self._connect_bg, daemon=True).start()
        self.root.after(50, self._tick)

    def _show_estop(self) -> None:
        self.estop_win.show()

    def _btn(self, parent, text, r, c, which: str) -> None:
        b = ttk.Button(parent, text=text, width=8)
        b.grid(row=r, column=c, padx=4, pady=4, ipady=8)
        if which == "stop":
            b.configure(command=self._soft_stop)
            return
        b.bind("<ButtonPress-1>", lambda e, w=which: self._hold(w, True))
        b.bind("<ButtonRelease-1>", lambda e, w=which: self._hold(w, False))

    def _connect_bg(self) -> None:
        try:
            self.bridge.connect()
        except Exception as e:
            self.bridge.status = f"connect failed: {e}"

    def _hold(self, which: str, down: bool) -> None:
        if self.bridge.soft_estop:
            return
        if which == "fwd":
            self.lin_held = self.lin_var.get() if down else 0.0
        elif which == "back":
            self.lin_held = -self.lin_var.get() if down else 0.0
        elif which == "left":
            self.ang_held = self.ang_var.get() if down else 0.0
        elif which == "right":
            self.ang_held = -self.ang_var.get() if down else 0.0
        self._push_cmd()

    def _soft_stop(self) -> None:
        """Zero velocity without latching (Space / STOP)."""
        self.lin_held = 0.0
        self.ang_held = 0.0
        self.keys_down.clear()
        self.bridge.stop()

    def _engage_estop(self) -> None:
        self.lin_held = 0.0
        self.ang_held = 0.0
        self.keys_down.clear()
        self.bridge.engage_soft_estop()

    def _release_estop(self) -> None:
        self.lin_held = 0.0
        self.ang_held = 0.0
        self.keys_down.clear()
        self.bridge.release_soft_estop()

    def _on_key_press(self, event) -> None:
        k = event.keysym.lower()
        if k == "escape":
            self._engage_estop()
            return
        if k == "space":
            self._soft_stop()
            return
        if self.bridge.soft_estop:
            return
        mapping = {
            "w": "fwd",
            "up": "fwd",
            "s": "back",
            "down": "back",
            "a": "left",
            "left": "left",
            "d": "right",
            "right": "right",
        }
        which = mapping.get(k)
        if which and k not in self.keys_down:
            self.keys_down.add(k)
            self._hold(which, True)

    def _on_key_release(self, event) -> None:
        k = event.keysym.lower()
        mapping = {
            "w": "fwd",
            "up": "fwd",
            "s": "back",
            "down": "back",
            "a": "left",
            "left": "left",
            "d": "right",
            "right": "right",
        }
        which = mapping.get(k)
        if which and k in self.keys_down:
            self.keys_down.discard(k)
            self.lin_held = 0.0
            self.ang_held = 0.0
            for kk in self.keys_down:
                w = mapping.get(kk)
                if w == "fwd":
                    self.lin_held = self.lin_var.get()
                elif w == "back":
                    self.lin_held = -self.lin_var.get()
                elif w == "left":
                    self.ang_held = self.ang_var.get()
                elif w == "right":
                    self.ang_held = -self.ang_var.get()
            self._push_cmd()

    def _push_cmd(self) -> None:
        self.bridge.send_cmd(self.lin_held, self.ang_held)

    def _tick(self) -> None:
        soft = " | SOFT E-STOP" if self.bridge.soft_estop else ""
        cam_st = f" | {self.cam.status}" if self.cam is not None else ""
        self.status_var.set(self.bridge.status + soft + cam_st)
        if not self.bridge.soft_estop and (self.lin_held != 0.0 or self.ang_held != 0.0):
            self._push_cmd()
        if self.show_cam and self.cam_label is not None and self.cam is not None:
            jpeg = self.cam.get_jpeg()
            if jpeg and self._pil_image is not None:
                try:
                    import io

                    img = self._pil_image.open(io.BytesIO(jpeg))
                    img.thumbnail((640, 480))
                    self._photo = self._pil_imagetk.PhotoImage(img)
                    self.cam_label.configure(image=self._photo, text="")
                except Exception:
                    pass
        self.root.after(50, self._tick)

    def _on_close(self) -> None:
        self._soft_stop()
        if self.cam is not None:
            self.cam.stop()
        self.bridge.close()
        self.root.destroy()

    def run(self) -> None:
        self.root.mainloop()


def main() -> int:
    ap = argparse.ArgumentParser(description="Jackal teleop GUI + E-STOP window")
    ap.add_argument("--host", default=HOST)
    ap.add_argument("--user", default=USER)
    ap.add_argument("--password", default=PASSWORD)
    ap.add_argument(
        "--cam-url",
        default=CAM_URL,
        help="Only used with --http-cam (browser MJPEG URL)",
    )
    ap.add_argument(
        "--http-cam",
        action="store_true",
        help="Use browser MJPEG on :8080 (close browser first — single client)",
    )
    ap.add_argument(
        "--no-cam",
        action="store_true",
        help="Disable camera preview (teleop only)",
    )
    args = ap.parse_args()

    # One-time cleanup of stray GUI processes from previous sessions.
    # Must happen BEFORE cam/teleop threads start, so it can't race with
    # (and kill) the fresh nodes they spawn.
    try:
        c = paramiko.SSHClient()
        c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        c.connect(
            args.host,
            username=args.user,
            password=args.password,
            timeout=15,
            allow_agent=False,
            look_for_keys=False,
        )
        kill_stale_remote(c)
        c.close()
    except Exception as e:
        print(f"warning: could not clean up stale remote processes: {e}")

    bridge = JackalBridge(args.host, args.user, args.password)
    cam = None
    if not args.no_cam:
        if args.http_cam:
            cam = MjpegViewer(args.cam_url)
        else:
            cam = SshCamViewer(args.host, args.user, args.password)
    app = TeleopApp(bridge, cam)
    app.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
