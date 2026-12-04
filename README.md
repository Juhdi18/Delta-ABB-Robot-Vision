# Delta IRB 390 Simulation (Gazebo Kinematic Replay + Vacuum Gripper + Vision)

ROS 2 Humble simulation package (`delta_juhdi`) for the ABB IRB 390 delta robot featuring kinematic replay in Gazebo, a simulated vacuum gripper, eye-in-hand & scene cameras, and 1-shot color-based vision pick & place.

---

## Prerequisites
**ROS 2 Humble + Gazebo Fortress**
```bash
sudo apt install ros-humble-ros-gz ros-humble-ign-ros2-control ros-humble-ros2-controllers \
                 python3-tk ros-humble-tf2-ros ros-humble-rqt-image-view ros-humble-cv-bridge
```

---

## Build & Run

```bash
cd ~/ros2_ws
colcon build --packages-select delta_juhdi
source install/setup.bash
```

### 1. RViz Only (No Gazebo)
```bash
ros2 launch delta_juhdi display.launch.py
```

### 2. Gazebo — Circle Demo (`mode:=circle`, default)
```bash
ros2 launch delta_juhdi gazebo.launch.py
ros2 launch delta_juhdi gazebo.launch.py rviz:=true   # + RViz (Fixed Frame = world) + 2 camera panels
```

### 3. Gazebo — Topic Control (`mode:=topic`)
Launch Gazebo in topic mode so the robot follows `/delta_target_offset`:
```bash
ros2 launch delta_juhdi gazebo.launch.py mode:=topic
```

Then run either:
- **Manual slider GUI** (in another terminal):
  ```bash
  ros2 run delta_juhdi delta_slider_gz.py
  ```
- **Vision-based color-sorting pick & place** (using `vision.launch.py` in another terminal):
  ```bash
  ros2 launch delta_juhdi vision.launch.py
  # Example with custom capture height and delay:
  ros2 launch delta_juhdi vision.launch.py capture_offset:="[0.0, 0.0, 0.3]" start_delay:=3.0
  # Show all available launch arguments:
  ros2 launch delta_juhdi vision.launch.py --show-args
  ```

---

## Vision-Based Pick & Place (`getpos_vision.py` + `delta_vision.py`)

1. **`getpos_vision.py`** subscribes to `/hand_camera/image_raw` with `continuous:=False` by default (minimal CPU usage). When `/getpos_vision/capture` (`std_srvs/srv/Trigger`) is called, it runs HSV color segmentation (`Merah`, `Hijau`, `Biru`) and 2D homography pixel-to-world conversion **once**, publishing `/all_detected_objects` (`geometry_msgs/PoseArray`) and `/all_detected_labels` (`std_msgs/String` JSON).
   - To enable live tuning sliders: `ros2 run delta_juhdi getpos_vision.py --ros-args -p show_sliders:=True -p continuous:=True`
2. **`delta_vision.py`** uses Gazebo `/clock` (`use_sim_time:=True`), moves to `capture_offset` (default `[0.0, 0.0, 0.0]`), waits `start_delay`, calls `/getpos_vision/capture` once, assigns color-sorted `place_slots` (3-column grid per color zone), validates IK (`_plan()`), and executes the pick & place sequence.
   - To trigger capture manually instead of on startup: run with `-p auto_capture:=False` and call:
     ```bash
     ros2 service call /delta_vision/record_and_plan std_srvs/srv/Trigger {}
     ```

### Demo (Image & Video)
<!-- Replace the paths below with your image/video files (e.g. in media/) or drag & drop directly on GitHub -->
![Vision Detection Preview](media/vision_detection.png)

<!-- Drag & drop an .mp4 file here in GitHub's web editor, or link a GIF: -->
![Vision Pick and Place Demo](media/vision_demo.gif)

---

## Vacuum Gripper
- **URDF**: suction cup (`vacuum_cup`, tip frame `vacuum_cup_tip`) mounted below `tool0`.
- **Simulation**: Gazebo uses the **DetachableJoint** plugin (one fixed joint per object between `tool_flange` and the cube, controlled via `/vacuum/<object>/attach` and `/vacuum/<object>/detach`) managed by `vacuum_gripper.py`.
- When `/vacuum_gripper/enable` is `true` and the top surface of a cube is within `attach_max_xy` / `attach_max_z`, the cube attaches; when `false`, it detaches and falls.
- Manual control (in `mode:=topic`):
  ```bash
  ros2 topic pub --once /vacuum_gripper/enable std_msgs/msg/Bool "{data: true}"    # ON
  ros2 topic pub --once /vacuum_gripper/enable std_msgs/msg/Bool "{data: false}"   # OFF
  ros2 topic echo /vacuum_gripper/holding                                          # currently held object
  ```

---

## Cameras
| Camera | Type | Topics | Notes |
|---|---|---|---|
| `hand_camera` | Eye-in-hand | `/hand_camera/image_raw`, `/hand_camera/camera_info` | Mounted on `platform` (does not rotate with `tool0`) |
| `scene_camera` | Fixed (eye-to-hand) | `/scene_camera/image_raw`, `/scene_camera/camera_info` | Views the table from `(1.1, -1.1, 0.9)` |

View camera feeds using `rviz:=true` or `ros2 run rqt_image_view rqt_image_view`. Camera resolution, FOV, rate, and pose can be configured in `config/pick_place.yaml`.

---

## Modifying the Scene
Edit `config/pick_place.yaml` (object positions/sizes/colors, table height, vacuum tolerances, camera settings), then regenerate the URDF and Gazebo world and rebuild:
```bash
cd ~/ros2_ws/src/delta_juhdi
python3 tools/make_gazebo_urdf.py && python3 tools/make_world.py && python3 tools/selfcheck.py
cd ~/ros2_ws && colcon build --packages-select delta_juhdi && source install/setup.bash
```
If any trajectory point is outside the reachable workspace, `delta_vision.py` rejects the plan and logs the unreachable points without moving the robot.

---

## Troubleshooting
- **Cube not attaching / `"tidak ada konfirmasi state dari Gazebo"`**: Re-run `python3 tools/make_gazebo_urdf.py && python3 tools/make_world.py` and `colcon build --packages-select delta_juhdi` so every object in `config/pick_place.yaml` has a matching `DetachableJoint` plugin in `urdf/irb390_gazebo.urdf.in`.
- **Cubes pulled at startup**: Check `vacuum_gripper` logs until `vacuum_gripper SIAP` appears. Gazebo's `DetachableJoint` attaches at startup; `vacuum_gripper.py` detaches all objects during the first ~3 seconds.
- **Vision misses cube in XY**: Recalibrate the 4 `CALIBRATION_POINTS` in `scripts/getpos_vision.py` at the exact `capture_offset` used by `delta_vision.py`.
- **No camera image**: Ensure the Gazebo world loads the `Sensors` system (included in the default world). `headless:=true` requires GPU/EGL support.

---

## Scripts Overview

| Script | Role |
|---|---|
| `scripts/delta_kinematics.py` | Inverse kinematics solver (`DeltaIRB390`) computing all 25 active/passive/virtual joints from platform target & tool angle. |
| `scripts/delta_gz_utils.py` | Pure-Python helper (`CommandBuilder`) mapping home-relative offsets to controller joint arrays. |
| `scripts/pick_place_logic.py` | Pure-Python scene loader, trajectory builder (`build_steps`), IK validator (`validate_steps`), and `Sequencer` state machine. |
| `scripts/delta_gz_commander.py` | Gazebo controller node (`circle` and `topic` modes) publishing 25 joint commands to `/delta_position_controller/commands`. |
| `scripts/vacuum_gripper.py` | Simulated vacuum pump monitoring `vacuum_cup_tip` TF and Gazebo object poses to trigger `DetachableJoint` attach/detach. |
| `scripts/getpos_vision.py` | 1-shot OpenCV HSV color detector (`Merah`, `Hijau`, `Biru`) with 2D homography pixel-to-world conversion via `/getpos_vision/capture`. |
| `scripts/delta_vision.py` | Vision pick & place node: moves to `capture_offset`, triggers 1-shot capture, assigns color-sorted `place_slots`, plans, and executes. |
| `scripts/delta_slider_gz.py` | Tkinter X/Y/Z offset slider GUI for manual Gazebo control in `mode:=topic`. |
| `scripts/delta_demo.py` / `delta_slider.py` | RViz-only circle demo and slider GUI publishing directly to `/joint_states`. |
| `tools/selfcheck.py` | Offline static & logic verification script (no ROS/Gazebo required). |

---

## How It Works & Limitations
- **Kinematic replay**: `tools/make_gazebo_urdf.py` generates `urdf/irb390_gazebo.urdf.in` (inertials, primitive collisions, `ros2_control`, `DetachableJoint` plugins) and `config/delta_controllers.yaml`. `delta_gz_commander.py` computes IK (`DeltaIRB390`) and sends all 25 joint positions to `delta_position_controller` (`ForwardCommandController`), while `joint_state_broadcaster` publishes `/joint_states`.
- Robot link gravity is disabled; platform motion is driven via virtual `delta_x/y/z` joints rather than closed-loop dynamic constraints.
- Collisions are enabled only on the platform, `tool_flange`, table, and cubes (arms/rods/cup/camera have no collisions).
- The vacuum gripper is modeled as a rigid `fixed` joint without suction force or payload mass limits.
- Safe workspace envelope without joint clamping: approx. `±0.29 m` per axis individually; extreme `±0.3 m` corners exceed the workspace and are held/clamped by the commander.
- Run `python3 tools/selfcheck.py` (no ROS/Gazebo required) after modifying URDF, meshes, or `config/pick_place.yaml`.
