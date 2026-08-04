# Jackal camera viewing — attempts log

Goal: see `/jackal1/sensors/camera_0/color/compressed` on the laptop.  
Constraint: **do not install anything on the Jackal**.

---

## Failed

| # | Attempt | Why it failed |
|---|---------|----------------|
| 1 | RViz2 on laptop (before ROS install) | No `/opt/ros`, no `rviz2` |
| 2 | SSH `-Y` run Jackal’s `rviz2` here | OpenGL/GLX context error over X11 |
| 3 | `rqt_image_view` under conda base | Conda Python 3.13 ≠ Humble’s rclpy (3.10) |
| 4 | `image_transport republish compressed→raw` (early) | Missing `compressed_image_transport` on laptop |
| 5 | Plain `ros2 topic list` / RViz without Clearpath DDS | Discovery mismatch → **0 publishers** or ghost topics |
| 6 | `ROS_DISCOVERY_SERVER=129.97.71.36:11811` (often) | Laptop often sees only `/parameter_events` + `/rosout` (2 topics) |
| 7 | ROS daemon left running without discovery env | Cached empty/wrong graph |
| 8 | Custom Fast DDS SUPER_CLIENT XML | `ros2` segfault |
| 9 | TCP probe port `11811` | Discovery is **UDP**, not TCP (`Connection refused`) |
| 10 | `view_cam_5fps.sh` with `set -u` | Aborts on `AMENT_TRACE_SETUP_FILES` in `setup.bash` |
| 11 | Fixed `view_cam_5fps.sh` (DDS path) | Discovery still fails: “Camera topic not found” (2 topics) |

---

## Worked

| # | What | Notes |
|---|------|--------|
| A | Install **ROS 2 Humble desktop** on laptop | Matches Jackal Humble; includes `rviz2` |
| B | `sudo apt install ros-humble-compressed-image-transport ros-humble-image-transport-plugins` | Laptop only |
| C | On robot: camera topics present; discovery server UDP `:11811` active | Clearpath `ROS_DISCOVERY_SERVER=127.0.0.1:11811` |
| D | **One-shot** SSH: subscribe once → `/tmp/camera.jpg` → `scp` | Works; **single frame only** |
| E | Live view when DDS briefly worked | `rqt_image_view` on compressed topic (intermittent from laptop) |
| F | Intended reliable path: **SSH stream ~5 FPS** (no laptop DDS) | Script: `~/jackal_cam/view_cam_ssh_5fps.py` — bypasses discovery |

---

## Root cause (short)

Jackal uses **Fast DDS Discovery Server**. Laptop multicast/default ROS often **cannot join** it reliably over Wi‑Fi, so `ros2 topic list` shows ~2 topics and RViz/rqt get nothing. SSH (one-shot or stream) talks to ROS **on the robot**, so it sidesteps that.

---

## Cheat sheet

```bash
# Still (one frame)
# (python oneshot on robot) && scp administrator@129.97.71.36:/tmp/camera.jpg .

# Live ~5 FPS without DDS (recommended if topic list is empty)
python3 ~/jackal_cam/view_cam_ssh_5fps.py

# Live via ROS on laptop (only if discovery works)
conda deactivate
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0
export ROS_DISCOVERY_SERVER=129.97.71.36:11811 ROS_SUPER_CLIENT=True
export ROS_DISABLE_DAEMON=1
ros2 daemon stop
ros2 topic list | grep camera
ros2 run rqt_image_view rqt_image_view   # pick .../compressed
```
