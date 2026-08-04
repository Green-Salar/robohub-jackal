# Jackal1 — command reference

## ⚡ Full session quick start (in order)

**0. Robot on** — release the physical Motion-Stop on the rear HMI.

**1. Robot SSH #1** — `ssh administrator@129.97.71.36`. If the robot was
rebooted, depth reverted to off; re-enable it:

```bash
sed -i -e "s/enable_depth: False/enable_depth: True/" -e "s/align_depth.enable: False/align_depth.enable: True/" -e "s/enable_sync: False/enable_sync: True/" /etc/clearpath/sensors/config/camera_0.yaml && sudo systemctl restart clearpath-sensors.service
```

Sanity: `ros2 topic list | grep -c jackal1` (should be ~60; if the CLI
crashes with `!rclpy.ok()`: `ros2 daemon stop && ros2 daemon start`).

**2. Same terminal — SLAM** (leave running; robot's spot = map origin):

```bash
source /etc/clearpath/setup.bash && ros2 run slam_toolbox async_slam_toolbox_node --ros-args -r __ns:=/jackal1 -r /tf:=tf -r /tf_static:=tf_static -r /map:=map -r /map_metadata:=map_metadata --params-file ~/salar/slam_jackal1.yaml
```

(To continue a previous map instead: park at the original start and append
`-p map_file_name:=/home/administrator/salar/maps/robohub_graph -p map_start_at_dock:=true`)

**3. Robot SSH #2 — Nav2** (leave running):

```bash
source /etc/clearpath/setup.bash && ros2 launch ~/salar/nav2_cfg/nav2.launch.py
```

**4. Laptop — map viewer** (click-to-go, objects, E-STOP, speed slider):

```bash
python3 "/home/sol/Robohub Jackal/jackal/jackal_map_view.py"
```

**5. Laptop — live bridge** (feeds the habitat dashboard):

```bash
python3 "/home/sol/Robohub Jackal/jackal/jackal_live_bridge.py" --fps 2
```

**6. Laptop — habitat dashboard** (YOLO / Gemini / object memory):

```bash
conda activate habitat && python3 ~/habitat-sim-main/examples/recon_dashboard.py
```

**7. Laptop — teleop GUI** (optional; safe next to Nav2):

```bash
python3 "/home/sol/Robohub Jackal/jackal/jackal_teleop_gui.py"
```

Drive a small loop so the map fills in, then: click map → Yes → go.
YOLO detect → "Save to memory…" → orange marker on map → click it → go.

**8. Optional — 3DGS capture & train** (laptop; drive ~100+ keyframes):

```bash
python3 "/home/sol/Robohub Jackal/jackal/jackal_keyframe_recorder.py" --name scanN   # Ctrl+C downloads
conda activate habitat && python3 ~/habitat-sim-main/examples/train_splat_on_demand.py --recon-dir ~/habitat-sim-main/output/scanN --start
python3 ~/habitat-sim-main/examples/train_splat_on_demand.py --recon-dir ~/habitat-sim-main/output/scanN --export
cd ~/habitat-sim-main/"html veiwer" && python3 -m http.server 8765   # drag splat.ply into view_ply.html
```

**9. End of session** — robot SSH:

```bash
source /etc/clearpath/setup.bash && ros2 run nav2_map_server map_saver_cli -f ~/salar/maps/robohub --ros-args -p map_subscribe_transient_local:=true -r map:=/jackal1/map
ros2 service call /jackal1/slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: /home/administrator/salar/maps/robohub_graph}"
```

Ctrl+C SLAM + Nav2, close laptop windows. Backup (laptop):

```bash
ssh administrator@129.97.71.36 'tar czf - -C /home/administrator salar' > "/home/sol/Robohub Jackal/jackal/salar_robot_backup_$(date +%Y%m%d).tar.gz"
```

**Troubleshooting quickies:** robot dot wrong → restart SLAM (+Nav2, viewer).
Jittery nav → check single Nav2: `ros2 node list | grep -c controller_server`
(if 2: `pkill -f "controller_server|planner_server|bt_navigator|behavior_server|smoother_server|velocity_smoother|waypoint_follower|lifecycle_manager"` and relaunch).
No sensors → `sudo systemctl restart clearpath-sensors.service`.
Panic → Esc in map viewer, or physical Motion-Stop.

---

Robot: Clearpath Jackal J100 · `administrator@129.97.71.36` (hostname `jackal1`) · ROS 2 Humble, everything namespaced `/jackal1/...`

Ground rules that everything below follows:

- **Nothing is ever installed on the robot.** All robot-side code is ephemeral (foreground terminal or SSH-spawned) and dies with Ctrl+C / window close.
- The laptop's direct DDS discovery to the robot is unreliable over Wi-Fi — the GUIs below tunnel everything over SSH instead, which always works.

---

## SSH in

```bash
ssh administrator@129.97.71.36
```

(password: see `PASSWORD` in `jackal_teleop_gui.py`)

## Health checks (on robot)

```bash
ros2 topic list                                   # should show ~50 /jackal1/* topics
ros2 topic echo /jackal1/platform/odom --once      # odometry alive
ros2 topic echo /jackal1/sensors/lidar3d_0/points --once --qos-reliability best_effort | head -5   # Velodyne alive
```

If `ros2 topic list` crashes with `xmlrpc.client.Fault ... !rclpy.ok()`,
only the CLI daemon is broken (robot nodes are fine):

```bash
ros2 daemon stop && ros2 daemon start
```

If topics are missing, restart the stack (motors stop briefly):

```bash
sudo systemctl restart clearpath-robot.service      # everything
sudo systemctl restart clearpath-platform.service   # motors/base only
sudo systemctl restart clearpath-sensors.service    # camera/lidar/IMU only
```

## Drive — keyboard (on robot, quickest)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/jackal1/cmd_vel
```

`i`/`j`/`l`/`,` to drive, `k` stop, `q`/`z` speed up/down, Ctrl+C to quit.
Physical Motion-Stop button on the rear HMI must be released or the robot ignores everything.

## Drive — GUI with E-STOP + camera (on laptop)

```bash
python3 "/home/sol/Robohub Jackal/jackal/jackal_teleop_gui.py"
```

W/A/S/D or arrow buttons; Esc / red button = soft E-STOP; closing the window
stops the robot and kills its node on the robot. Cleans up stale sessions at
startup. `--no-cam` disables the camera preview.

## SLAM / mapping

One-time per robot (creates `~/salar/slam_jackal1.yaml`, the J100 config with the
scan topic fixed from `lidar2d_0` to the Velodyne's `lidar3d_0`):

```bash
mkdir -p ~/salar && sed -e 's|^slam_toolbox:|/**:|' -e 's|lidar2d_0|lidar3d_0|' /opt/ros/humble/share/clearpath_nav2_demos/config/j100/slam.yaml > ~/salar/slam_jackal1.yaml
```

Start SLAM (on robot, leave running while driving; Ctrl+C to stop):

```bash
source /etc/clearpath/setup.bash && ros2 run slam_toolbox async_slam_toolbox_node --ros-args -r __ns:=/jackal1 -r /tf:=tf -r /tf_static:=tf_static -r /map:=map -r /map_metadata:=map_metadata --params-file ~/salar/slam_jackal1.yaml
```

Notes: `Message Filter dropping message` every few seconds is normal.
Drive at walking pace, gentle turns, end where you started (loop closure).
Glass walls are invisible to lidar — touch up the saved map afterwards
(draw glass as black pixels in the `.pgm`).

Live map view while driving (on laptop; red dot = robot, blue = trail;
`+`/`-` zoom, `t` clears trail):

```bash
python3 "/home/sol/Robohub Jackal/jackal/jackal_map_view.py"
```

Save the map (second robot terminal, while SLAM still runs):

```bash
source /etc/clearpath/setup.bash && mkdir -p ~/salar/maps && ros2 run nav2_map_server map_saver_cli -f ~/salar/maps/robohub --ros-args -p map_subscribe_transient_local:=true -r map:=/jackal1/map
```

Fetch + view it on the laptop:

```bash
scp administrator@129.97.71.36:salar/maps/robohub.pgm /tmp/ && xdg-open /tmp/robohub.pgm
```

### Continue a previous map (don't start from scratch)

While SLAM runs, save the pose-graph (not just the image):

```bash
ros2 service call /jackal1/slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/administrator/salar/maps/robohub_graph'}"
```

Next session, park the robot near where mapping originally started, then add
these to the SLAM start command (after `--params-file ~/salar/slam_jackal1.yaml`):

```bash
-p map_file_name:=/home/administrator/salar/maps/robohub_graph -p map_start_at_dock:=true
```

## Nav2 — click-and-go

Prereqs: SLAM running (it is the localizer — keep its terminal open) and the
one-time setup below. **Close the teleop GUI while Nav2 drives** — it streams
zero-velocity on the same `cmd_vel` input and the two will fight.

One-time setup (on robot; copies Clearpath's j100 Nav2 config+launch into
`~/salar/nav2_cfg` with the scan topic fixed to the Velodyne):

```bash
mkdir -p ~/salar/nav2_cfg/config/j100
sed 's|topic: sensors/lidar2d_0/scan|topic: /jackal1/sensors/lidar3d_0/scan|g' /opt/ros/humble/share/clearpath_nav2_demos/config/j100/nav2.yaml > ~/salar/nav2_cfg/config/j100/nav2.yaml
sed "s|pkg_clearpath_nav2_demos = get_package_share_directory('clearpath_nav2_demos')|pkg_clearpath_nav2_demos = '/home/administrator/salar/nav2_cfg'|" /opt/ros/humble/share/clearpath_nav2_demos/launch/nav2.launch.py > ~/salar/nav2_cfg/nav2.launch.py
```

Start Nav2 (on robot, second terminal next to SLAM; Ctrl+C stops it and the
robot):

```bash
source /etc/clearpath/setup.bash && ros2 launch ~/salar/nav2_cfg/nav2.launch.py
```

Wait for `Managed nodes are active` / `Creating bond timer` spam to settle,
then on the laptop:

```bash
python3 "/home/sol/Robohub Jackal/jackal/jackal_map_view.py"
```

**Left-click** a free (white) spot on the map → robot drives there
(status bar shows `nav: accepted → succeeded/aborted`).
**Right-click or Esc** cancels the goal. Physical Motion-Stop always wins.

## Camera

- Browser stream (robot-side MJPEG server on `:8080`, single client): script in `jackal_todo.md`.
- One-shot frame + 5 FPS SSH viewers: see `jackal_notes.md` and `../jackal_cam not Good/`.
- Topic: `/jackal1/sensors/camera_0/color/compressed` (JPEG), intrinsics on `.../color/camera_info`.

## Robot footprint, backup, restore (lab robot!)

**Everything we put on the robot lives in `/home/administrator/salar/`** —
no packages installed, no system/Clearpath files modified, no services
changed. Contents: `slam_jackal1.yaml`, `maps/`, `nav2_cfg/`.

One-time migration if files were created at the old paths (on robot):

```bash
mkdir -p ~/salar/maps && mv ~/slam_jackal1.yaml ~/salar/ 2>/dev/null; mv ~/maps/* ~/salar/maps/ 2>/dev/null; rmdir ~/maps 2>/dev/null; rm -rf ~/nav2_cfg; ls -R ~/salar
```

(after migrating, redo the Nav2 one-time setup above — its launch file
contains the folder path.)

Backup the whole robot-side folder to the laptop (run on laptop):

```bash
ssh administrator@129.97.71.36 'tar czf - -C /home/administrator salar' > "/home/sol/Robohub Jackal/jackal/salar_robot_backup_$(date +%Y%m%d).tar.gz"
```

Restore onto a freshly reset robot (run on laptop):

```bash
cat "/home/sol/Robohub Jackal/jackal/salar_robot_backup_"*.tar.gz | ssh administrator@129.97.71.36 'tar xzf - -C /home/administrator'
```

Return the robot to stock (run on robot — removes everything we ever added):

```bash
rm -rf ~/salar
```

## Habitat dashboard live bridge (YOLO / Gemini on real robot)

```bash
python3 "/home/sol/Robohub Jackal/jackal/jackal_live_bridge.py"    # laptop
conda activate habitat && python3 ~/habitat-sim-main/examples/recon_dashboard.py
```

Writes `live_rgb.jpg` + `head_pose.json` + `live_depth.npz` into
`~/habitat-sim-main/output/recon/` at ~3 fps.

**Depth note:** the RealSense ships with depth disabled. We enabled it in
`/etc/clearpath/sensors/config/camera_0.yaml` (enable_depth, align_depth,
enable_sync → True) — the ONLY thing we changed outside `~/salar`.
Original backed up at `~/salar/backups/camera_0.yaml.orig`; the file is
regenerated from robot.yaml at boot, so a reboot auto-reverts it. Manual
revert:

```bash
cp ~/salar/backups/camera_0.yaml.orig /etc/clearpath/sensors/config/camera_0.yaml && sudo systemctl restart clearpath-sensors.service
```

Re-enable after a reboot:

```bash
sed -i -e "s/enable_depth: False/enable_depth: True/" -e "s/align_depth.enable: False/align_depth.enable: True/" -e "s/enable_sync: False/enable_sync: True/" /etc/clearpath/sensors/config/camera_0.yaml && sudo systemctl restart clearpath-sensors.service
```

## 3DGS keyframe capture

```bash
python3 "/home/sol/Robohub Jackal/jackal/jackal_keyframe_recorder.py" --name <session>   # laptop; Ctrl+C downloads
conda activate habitat
python3 ~/habitat-sim-main/examples/train_splat_on_demand.py --recon-dir ~/habitat-sim-main/output/<session> --start
python3 ~/habitat-sim-main/examples/train_splat_on_demand.py --recon-dir ~/habitat-sim-main/output/<session> --export
```

View: `cd ~/habitat-sim-main/"html veiwer" && python3 -m http.server 8765`
→ http://localhost:8765/view_ply.html → drag in the exported `splat.ply`.

## Cleanup / panic

```bash
# on robot — kill anything the laptop GUIs ever started:
pkill -f JACKAL_GUI; pkill -f JKL_MAPVIEW
```

Soft stop is Esc in the teleop GUI; hard stop is the physical Motion-Stop button.

## Installed but not yet used

`clearpath_nav2_demos` (localization.launch.py, nav2.launch.py), full Nav2
stack, `slam_toolbox` — all preinstalled on the robot. Next steps: clean the
saved map, then `localization` + `nav2` for click-a-goal driving; then the
Jackal→3DGS keyframe recorder feeding `~/habitat-sim-main`'s
`train_splat_on_demand.py` (needs real `camera_info` intrinsics and
ROS→OpenGL pose conversion — see project notes).
