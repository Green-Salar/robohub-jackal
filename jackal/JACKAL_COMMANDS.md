# Jackal1 — command reference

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

If topics are missing, restart the stack (motors stop briefly):

```bash
sudo systemctl restart clearpath-robot.service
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

One-time per robot (creates `~/slam_jackal1.yaml`, the J100 config with the
scan topic fixed from `lidar2d_0` to the Velodyne's `lidar3d_0`):

```bash
sed -e 's|^slam_toolbox:|/**:|' -e 's|lidar2d_0|lidar3d_0|' /opt/ros/humble/share/clearpath_nav2_demos/config/j100/slam.yaml > ~/slam_jackal1.yaml
```

Start SLAM (on robot, leave running while driving; Ctrl+C to stop):

```bash
source /etc/clearpath/setup.bash && ros2 run slam_toolbox async_slam_toolbox_node --ros-args -r __ns:=/jackal1 -r /tf:=tf -r /tf_static:=tf_static -r /map:=map -r /map_metadata:=map_metadata --params-file ~/slam_jackal1.yaml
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
source /etc/clearpath/setup.bash && mkdir -p ~/maps && ros2 run nav2_map_server map_saver_cli -f ~/maps/robohub --ros-args -p map_subscribe_transient_local:=true -r map:=/jackal1/map
```

Fetch + view it on the laptop:

```bash
scp administrator@129.97.71.36:maps/robohub.pgm /tmp/ && xdg-open /tmp/robohub.pgm
```

## Camera

- Browser stream (robot-side MJPEG server on `:8080`, single client): script in `jackal_todo.md`.
- One-shot frame + 5 FPS SSH viewers: see `jackal_notes.md` and `../jackal_cam not Good/`.
- Topic: `/jackal1/sensors/camera_0/color/compressed` (JPEG), intrinsics on `.../color/camera_info`.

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
