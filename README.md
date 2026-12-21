# Jackal J100 + Kinova Gen3 lite simulation (ROS 2 Jazzy, Gazebo Harmonic)

Clearpath Jackal J100 with a Kinova Gen3 lite 6-DOF arm and Kinova 2F lite gripper,
simulated in Gazebo Harmonic and visualised in RViz. The robot is driven by the
Clearpath stack generated from `config/robot.yaml`. Namespace: `j100_0001`.

This workspace modifies the **stock Clearpath J100 model and bringup** in the
following ways:

- the built-in IMU and GPS are removed from the robot description,
- the EKF/localisation stack is disabled,
- simulation ground truth replaces EKF for `odom -> base_link`,
- the base, arm and gripper are driven by a keyboard node or camera-space hand gestures,
- the arm is jogged with MoveIt Servo (no `move_group` needed),
- sensor bridges, IMU filter and sensor diagnostics are removed.

Everything below refers to files in this repository.

---

## What changed from version 1

This repository is a staged rebuild of version 1. It keeps the same robot and
Clearpath stack, but adds the following modifications.

### Robot and localisation

| | Version 1 | This version |
|---|---|---|
| IMU / GPS | stock J100 description | removed from `config/urdf/j100_no_imu_gps.urdf.xacro` |
| EKF | enabled | disabled (`enable_ekf: false`) |
| `odom -> base_link` | wheel odometry / EKF | Gazebo ground truth (`ground_truth_odom.py`) |
| Generated config | edited in place | regenerated from `config/robot.yaml` and `config/overrides/` by `scripts/generate_config.sh` |
| Simulation launch | version 1 scripts | `show_model.launch.py` with launch arguments |

### Week 2 additions

- `substation_spec.py` is the single source for the 12 × 8 × 4 m substation
  room. It generates both `worlds/substation.sdf` for Gazebo and the
  `/substation` markers for RViz.
- Intel RealSense D455 eye-in-hand camera on `arm_0_end_effector_link`.
- `target_marker.py`: interactive 6-DOF camera target pose.
- `depth_view.py`: colourised depth stream for RViz.
- `whole_body_cartesian.py`: whole-body controller that moves the base and arm
  together, using a quintic reference, PD feedback, direct base placement and
  arm Jacobian compensation.
- Week 2 RViz layout in `rviz/substation.rviz`.
- Week 1 and Week 2 demo videos under `docs/`.

### Week 4 additions

- MediaPipe hand-landmark teleoperation with a live preview HUD.
- A joystick mapping with calibration and a pattern mapping with no calibration.
- Operator PDF guides under `docs/`.
- Week 4 demo videos and screenshots under `docs/`.
- A 19-slide teaching deck under `docs/`.

### Week 5 additions

- `scene_scan.py`: stationary RGB-D scan node that rotates the base in place
  and moves the arm-mounted D455 through a grid of overlapping views.
- `scan_core.py`: scan grid, optical-frame transform, IK, depth unprojection
  and overlap helpers.
- `validate_scan.py`, `register_scan.py`, `fuse_scan.py`: scan validation,
  pairwise ICP analysis and TSDF fusion/export tools.
- Week 5 scan outputs, contact sheet, coverage map, demo video under
  `docs/week5/`.

### Week 6 additions

- `local_map.py`: online rolling 3D local map in `odom` with occupancy,
  KDTree clearance queries, 2D occupancy grid extraction and `MapSnapshot`.
- `local_map_node.py` / `local_map.launch.py`: live map node publishing
  occupancy grid, 3D voxel markers, occupied cloud and status; save service.
- Live map clearance integrated into both hand pattern safety
  (`hand_teleop_patterns.py`) and the whole-body controller
  (`whole_body_cartesian.py`).
- `scripts/validate_local_map.py`: map-vs-static-geometry validation and
  plotting; outputs under `docs/week6/`.

---

## 1. Model modifications

### 1.1 IMU and GPS removed from the J100 description

Source file:

```text
config/urdf/j100_no_imu_gps.urdf.xacro
```

This is a copy of the installed Clearpath J100 macro:

```text
/opt/ros/jazzy/share/clearpath_platform_description/urdf/j100/j100.urdf.xacro
```

with exactly these blocks removed:

- `imu_0_link`
- `imu_joint`
- the Gazebo `<sensor type="imu" name="imu_0">` block
- `gps_0_link`
- `navsat_joint`
- the Gazebo `<sensor name="gps_0" type="navsat">` block

The chassis, four wheels, drivetrain, `default_mount`, `front_0_mount` and
`rear_0_mount` are unchanged. As a result, the robot has no `imu_0_link`, no
`gps_0_link`, no IMU/NavSat sensors, and no sensor topics.

### 1.2 Custom robot description

Source file:

```text
config/urdf/robot.urdf.xacro
```

It builds the robot from:

- `clearpath_platform_description` common macros,
- `config/urdf/j100_no_imu_gps.urdf.xacro` (the patched J100 macro),
- front and rear fenders,
- `kinova_gen3_lite` as `arm_0` on `default_mount`,
- `kinova_2f_lite` as `arm_0_gripper` on `arm_0_end_effector_link`.

The include is deliberately relative:

```xml
<xacro:include filename="urdf/j100_no_imu_gps.urdf.xacro"/>
```

`scripts/generate_config.sh` copies this file from `config/urdf/robot.urdf.xacro`
to `config/robot.urdf.xacro`, so the relative path resolves from `config/`.

### 1.3 EKF disabled

`config/robot.yaml`:

```yaml
platform:
  controller: ps4
  enable_ekf: false
  mcu:
    protocol: proton
```

The generated `config/platform/launch/platform-service.launch.py` is replaced by:

```text
config/overrides/platform-service.launch.py
```

which passes:

```python
('enable_ekf', 'false'),
('use_manipulation_controllers', 'true'),
```

and starts only the base, model and manipulator controllers. It does **not** start
the IMU bridge, the GPS/NavSat bridge, or `imu_filter_madgwick`.

### 1.4 Sensor diagnostics removed

Two tracked overrides replace the generated diagnostics:

```text
config/overrides/diagnostic_updater.yaml
config/overrides/diagnostic_aggregator.yaml
```

- `diagnostic_updater.yaml` removes `topics.sensors/imu_0/*` and
  `topics.sensors/gps_0/*`.
- `diagnostic_aggregator.yaml` removes the `odometry` analyzer (EKF) and the
  entire `sensors` analyzer group (IMU/GPS).

### 1.5 Leftover sensor files deleted

The generator still writes IMU/GPS files because the J100 model has built-in
sensors. `scripts/generate_config.sh` deletes the unused ones:

```text
config/sensors/config/imu_0.yaml
config/sensors/config/gps_0.yaml
config/platform/config/imu_filter.yaml
```

The empty `config/sensors/launch/sensors-service.launch.py` is kept, because
`robot_spawn.launch.py` includes it unconditionally.

### 1.6 Ground truth replaces EKF

With EKF disabled, nothing publishes `odom -> base_link`. This is supplied by:

```text
src/jackal_gen3lite_teleop/jackal_gen3lite_teleop/ground_truth_odom.py
```

It reads Gazebo Transport directly from:

```text
/world/<world>/dynamic_pose/info
```

computes:

```text
T_world_link = T_world_model * T_model_link
```

and publishes:

| Topic | Type | Meaning |
|---|---|---|
| `/j100_0001/tf` | `tf2_msgs/TFMessage` | `odom -> base_link` |
| `/j100_0001/ground_truth/odom` | `nav_msgs/Odometry` | true robot odometry |
| `/j100_0001/ground_truth/link_poses` | `visualization_msgs/MarkerArray` | debug link poses |
| `/j100_0001/ground_truth/link_poses_json` | `std_msgs/String` | debug JSON |

This is simulation-only. It publishes the same interface a real localiser would,
so a camera-only localiser can replace it in Week 3 without changing TF consumers.

---

## 2. Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic (`gz sim` 8.x)
- Clearpath packages:
  - `clearpath_gz`
  - `clearpath_config`
  - `clearpath_viz`
  - `clearpath_manipulators`
  - `clearpath_manipulators_description`
  - `clearpath_platform_description`
  - `clearpath_generator_common`
  - `clearpath_generator_gz`
- `moveit_servo`
- `ros_gz_bridge`, `ros_gz_sim`
- `rviz2`
- `kortex_description`
- `xacro`, `python3-yaml`, `python3-numpy`, `python3-scipy`

Check:

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix clearpath_gz
ros2 pkg executables moveit_servo
gz sim --version
```

---

## 3. Workspace layout

```text
config/
  robot.yaml                         source of truth (platform, EKF, arm, gripper)
  urdf/
    j100_no_imu_gps.urdf.xacro       J100 macro without IMU/GPS
    robot.urdf.xacro                 custom description (fenders + arm + gripper)
  overrides/
    platform-service.launch.py       EKF off, no IMU/GPS bridges/filter
    diagnostic_updater.yaml          no IMU/GPS topics
    diagnostic_aggregator.yaml       no EKF/IMU/GPS analyzers
  <generated>/                       platform, sensors, manipulators, URDF, SRDF

scripts/
  generate_config.sh                 generate + inject + patch + clean

src/jackal_gen3lite_teleop/
  package.xml
  setup.py
  setup.cfg
  resource/jackal_gen3lite_teleop
  jackal_gen3lite_teleop/
    __init__.py
    ground_truth_odom.py             sim ground truth odom and link poses
    keyboard_teleop.py               base + arm (Servo) + gripper teleop
  config/
    servo.yaml                       MoveIt Servo parameters
  launch/
    show_model.launch.py             Gazebo + spawn + ground truth + optional RViz
    servo.launch.py                  MoveIt Servo node
```

Generated files (`config/platform/`, `config/sensors/`, `config/manipulators/`,
`config/robot.urdf.xacro`, `config/robot.srdf*`) are build outputs and are ignored
by `.gitignore`.

---

## 4. Generate the configuration

Run this whenever `config/robot.yaml`, `config/urdf/` or `config/overrides/` change:

```bash
cd ~/jackal_gen3lite_sim_v3
./scripts/generate_config.sh
```

`scripts/generate_config.sh` does, in order:

1. deletes old generated config,
2. runs `clearpath_generator_common generate_description`,
3. copies `config/urdf/robot.urdf.xacro` over `config/robot.urdf.xacro`,
4. runs `generate_semantic_description` (SRDF from the custom description),
5. runs `clearpath_generator_gz generate_launch` and `generate_param`,
6. copies the custom description again,
7. copies the three overrides,
8. deletes the unused IMU/GPS config files.

Verify:

```bash
grep -riE "imu_0|gps_0|navsat" config/robot.urdf.xacro config/robot.srdf
grep -n "enable_ekf" config/platform/launch/platform-service.launch.py
grep -inE "imu|gps|madgwick" config/platform/launch/platform-service.launch.py
ls config/sensors/config/
```

Expected:

- no IMU/GPS/NavSat matches,
- `enable_ekf` is `false`,
- no IMU/GPS/madgwick nodes,
- `config/sensors/config/` is empty.

---

## 5. Build and launch

### 5.1 Build once

```bash
cd ~/jackal_gen3lite_sim_v3
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Check the executables:

```bash
ros2 pkg executables jackal_gen3lite_teleop
```

Expected:

```text
jackal_gen3lite_teleop ground_truth_odom
jackal_gen3lite_teleop keyboard_teleop
```

### 5.2 Start the simulation

```bash
ros2 launch jackal_gen3lite_teleop show_model.launch.py rviz:=true
```

`show_model.launch.py` starts:

1. `gz_sim.launch.py` (Gazebo),
2. `robot_spawn.launch.py` with `generate:=false` (uses our generated config),
3. `ground_truth_odom`,
4. `rviz2` when `rviz:=true`.

RViz is started by our launch, not by Clearpath: `robot_spawn.launch.py` only
starts RViz inside its `generate:=true` branch, and we always use
`generate:=false`.

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `setup_path` | `~/jackal_gen3lite_sim_v3/config/` | generated config directory |
| `world` | `empty` | Gazebo world |
| `headless` | `false` | Gazebo GUI off when `true` |
| `rviz` | `false` | start RViz when `true` |
| `use_sim_time` | `true` | use Gazebo clock |
| `namespace` | `j100_0001` | robot namespace |
| `use_ground_truth` | `true` | start ground truth node |
| `publish_links` | `true` | publish debug link markers/JSON |
| `x`, `y`, `z`, `yaw` | `0, 0, 0.3, 0` | spawn pose |

Examples:

```bash
ros2 launch jackal_gen3lite_teleop show_model.launch.py rviz:=false
ros2 launch jackal_gen3lite_teleop show_model.launch.py headless:=true rviz:=false
ros2 launch jackal_gen3lite_teleop show_model.launch.py use_ground_truth:=false rviz:=false
```

With `use_ground_truth:=false` and EKF disabled, there is no `odom -> base_link`.
RViz must then use `base_link` as its fixed frame.

---

## 6. Keyboard teleop

Run three terminals.

### Terminal 1: simulation

```bash
cd ~/jackal_gen3lite_sim_v3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch jackal_gen3lite_teleop show_model.launch.py rviz:=true
```

Wait until the controllers are active.

### Terminal 2: MoveIt Servo

```bash
source /opt/ros/jazzy/setup.bash
source ~/jackal_gen3lite_sim_v3/install/setup.bash
ros2 launch jackal_gen3lite_teleop servo.launch.py
```

Wait for:

```text
Servo initialized successfully
```

### Terminal 3: keyboard

Run this in a real terminal, not in an IDE output pane:

```bash
source /opt/ros/jazzy/setup.bash
source ~/jackal_gen3lite_sim_v3/install/setup.bash
ros2 run jackal_gen3lite_teleop keyboard_teleop
```

The node prints:

```text
Moving arm to ready pose...
```

then the help text.

### 6.1 Keys

| Key | Action |
|---|---|
| Up / Down | base forward / backward, `0.5 m/s` |
| Left / Right | base rotate left / right, `1.0 rad/s` |
| Space | stop base and arm |
| W / X | end effector up / down (`+z / -z`) |
| A / D | end effector left / right (`+y / -y`) |
| Q / E | end effector forward / backward (`+x / -x`) |
| O / C | gripper open (`0.0 rad`) / close (`0.8 rad`) |
| R | arm back to ready pose |
| H | help |
| Ctrl-C / ESC | quit |

Keys act while held. The terminal does not report key release, so the node keeps
publishing while key events arrive and stops ~0.4 s after the last one.

### 6.2 Speeds and frames

- Base twist: frame `base_link`, `0.5 m/s`, `1.0 rad/s`.
- Arm twist: frame `arm_0_base_link`, `0.08 m/s` (8 cm/s).
- Servo loop: `0.02 s` (50 Hz), so 0.08 m/s is 1.6 mm per cycle.
- Ready pose: `[0.0, 0.6, 1.8, 0.0, 0.9, 0.0]`, sent as a 3 s joint trajectory.

The arm spawns straight up, which is a singularity for Servo, so the keyboard node
moves it to the bent ready pose at startup.

### 6.3 Ready pose and Servo pause

MoveIt Servo publishes to the arm controller topic at 50 Hz even when idle. The
controller also accepts the `FollowJointTrajectory` action, so Servo would override
a ready-pose goal. The keyboard node therefore:

1. calls `/j100_0001/servo_node/pause_servo` (`std_srvs/SetBool`) with `true`,
2. sends the ready-pose action,
3. waits for success,
4. calls `pause_servo` with `false`.

This happens at startup and on `R`, in `keyboard_teleop.py`
(`set_servo_paused`, `go_to_ready_pose`).

---

## 7. Controllers

Defined in `config/platform/config/control.yaml` and loaded by `ros2_control`.

| Controller | Type | Role |
|---|---|---|
| `joint_state_broadcaster` | `joint_state_broadcaster/JointStateBroadcaster` | publishes all joint states |
| `platform_velocity_controller` | `diff_drive_controller/DiffDriveController` | base body twist to wheel velocities |
| `arm_0_joint_trajectory_controller` | `joint_trajectory_controller/JointTrajectoryController` | 6 arm joints, position trajectories |
| `arm_0_gripper_controller` | `position_controllers/GripperActionController` | gripper finger position |

Check:

```bash
ros2 control list_controllers -c /j100_0001/controller_manager
```

The base is velocity-controlled and the arm is position-trajectory controlled.
This is the correct interface for the real Jackal J100 and Kinova arm; torque
control is not required for this project.

---

## 8. MoveIt Servo

### 8.1 Launch

`src/jackal_gen3lite_teleop/launch/servo.launch.py`:

1. reads `config/robot.yaml` for the namespace,
2. processes `config/robot.urdf.xacro` and `config/robot.srdf`,
3. extracts `robot_description_kinematics` and `robot_description_planning`
   from `config/manipulators/config/moveit.yaml`,
4. loads `src/jackal_gen3lite_teleop/config/servo.yaml`,
5. starts `moveit_servo/servo_node` in namespace `j100_0001`.

Remaps:

```text
/tf           -> tf                  (/j100_0001/tf)
/tf_static    -> tf_static           (/j100_0001/tf_static)
joint_states  -> platform/joint_states
```

No `move_group` is needed because `is_primary_planning_scene_monitor: true`.

### 8.2 Configuration highlights

`src/jackal_gen3lite_teleop/config/servo.yaml`:

| Setting | Value |
|---|---|
| `publish_period` | `0.02` s (50 Hz) |
| `move_group_name` | `arm_0` |
| `command_in_type` | `speed_units` (m/s, rad/s) |
| `incoming_command_timeout` | `0.3` s |
| `command_out_type` | `trajectory_msgs/JointTrajectory` |
| `command_out_topic` | `/j100_0001/arm_0_joint_trajectory_controller/joint_trajectory` |
| `joint_topic` | `/j100_0001/platform/joint_states` |
| `publish_joint_positions` | `true` |
| `publish_joint_velocities` | `false` |
| smoothing | Butterworth, first-order IIR position filter |
| `lower_singularity_threshold` | `100.0` Jacobian condition number |
| `hard_stop_singularity_threshold` | `200.0` |
| `joint_limit_margins` | `[0.1]` rad |
| `halt_all_joints_in_cartesian_mode` | `true` |

The singularity metric is the Jacobian condition number
`kappa = sigma_max / sigma_min`, not Yoshikawa manipulability.

### 8.3 Servo topics and services

| Name | Type | Direction |
|---|---|---|
| `/j100_0001/servo_node/delta_twist_cmds` | `geometry_msgs/TwistStamped` | input |
| `/j100_0001/servo_node/delta_joint_cmds` | `control_msgs/JointJog` | input |
| `/j100_0001/servo_node/pose_target_cmds` | `geometry_msgs/PoseStamped` | input |
| `/j100_0001/servo_node/status` | `moveit_msgs/ServoStatus` | output |
| `/j100_0001/servo_node/switch_command_type` | `moveit_msgs/ServoCommandType` | service |
| `/j100_0001/servo_node/pause_servo` | `std_srvs/SetBool` | service |
| `/j100_0001/arm_0_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | output |

---

## 9. Gripper

Gripper control uses the `arm_0_gripper_controller` action:

```text
/j100_0001/arm_0_gripper_controller/gripper_cmd
```

Message fields:

```text
command.position   = 0.0 (open) or 0.8 (close), radians
command.max_effort = 10.0 N·m
```

The finger joint is revolute with `effort="10"`, `lower="-0.1"`,
`upper="0.96"`, `velocity="0.6"`. The generated SRDF `close` state uses `0.85`;
the keyboard uses a slightly gentler `0.8`.

Only `arm_0_gripper_right_finger_bottom_joint` is commanded; the other finger
joints mimic it in the URDF.

---

## 10. Important topics

| Topic | Meaning |
|---|---|
| `/j100_0001/cmd_vel` | keyboard base command (`TwistStamped`) |
| `/j100_0001/platform/cmd_vel` | `twist_mux` output to diff drive |
| `/j100_0001/platform/joint_states` | all joint feedback |
| `/j100_0001/platform_velocity_controller/cmd_vel_out` | diff-drive limited wheel command |
| `/j100_0001/ground_truth/odom` | ground truth odometry |
| `/j100_0001/tf`, `/j100_0001/tf_static` | frames |
| `/j100_0001/arm_0_joint_trajectory_controller/joint_trajectory` | arm commands |
| `/j100_0001/servo_node/*` | Servo inputs, status and services |

TF tree:

```text
odom
└── base_link
    ├── wheels
    └── arm_0_base_link -> ... -> arm_0_end_effector_link -> gripper
```

`ground_truth_odom.py` publishes `odom -> base_link`;
`robot_state_publisher` publishes `base_link -> links` from `platform/joint_states`.

---

## 11. Quick tests

```bash
source /opt/ros/jazzy/setup.bash
source ~/jackal_gen3lite_sim_v3/install/setup.bash

# controllers
ros2 control list_controllers -c /j100_0001/controller_manager

# ground truth
ros2 topic hz /j100_0001/ground_truth/odom
ros2 run tf2_ros tf2_echo odom base_link \
  --ros-args -r /tf:=/j100_0001/tf -r /tf_static:=/j100_0001/tf_static

# drive base (TwistStamped)
ros2 topic pub -r 10 /j100_0001/cmd_vel geometry_msgs/msg/TwistStamped \
  "{twist: {linear: {x: 0.3}}}"

# arm action
ros2 action send_goal /j100_0001/arm_0_joint_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [arm_0_joint_1,arm_0_joint_2,arm_0_joint_3,arm_0_joint_4,arm_0_joint_5,arm_0_joint_6], points: [{positions: [0.5,0.3,0.5,0,0.5,0], time_from_start: {sec: 3}}]}}"

# gripper action
ros2 action send_goal /j100_0001/arm_0_gripper_controller/gripper_cmd \
  control_msgs/action/GripperCommand \
  "{command: {position: 0.5, max_effort: 10.0}}"
```

---

## 12. Week 1 task mapping

| Task | Implementation |
|---|---|
| Ubuntu 24.04 + ROS 2 Jazzy | environment |
| Integrated robot in Gazebo + RViz | `config/robot.yaml`, `config/urdf/`, `show_model.launch.py` |
| Keyboard base control | `keyboard_teleop.py`, arrows + Space, `cmd_vel` -> `twist_mux` -> diff drive |
| Keyboard arm EE via MoveIt Servo | `servo.launch.py`, `servo.yaml`, W/X/A/D/Q/E -> Servo -> arm controller |
| Keyboard gripper | O/C -> `GripperCommand` action |
| Documentation and demo | this README + demo video (to be recorded) |

---

## 13. Files added or modified

| File | Purpose |
|---|---|
| `config/robot.yaml` | J100 + Gen3 lite + 2F lite, EKF disabled |
| `config/urdf/j100_no_imu_gps.urdf.xacro` | J100 macro with IMU/GPS removed |
| `config/urdf/robot.urdf.xacro` | custom description with fenders, arm, gripper |
| `config/overrides/platform-service.launch.py` | EKF off, no IMU/GPS bridges/filter |
| `config/overrides/diagnostic_updater.yaml` | no IMU/GPS topic monitoring |
| `config/overrides/diagnostic_aggregator.yaml` | no EKF/IMU/GPS analyzers |
| `scripts/generate_config.sh` | generate, inject, patch and clean config |
| `src/jackal_gen3lite_teleop/package.xml` | ROS package dependencies |
| `src/jackal_gen3lite_teleop/setup.py` | installs launch/config and entry points |
| `src/jackal_gen3lite_teleop/setup.cfg` | console-script install paths |
| `src/jackal_gen3lite_teleop/jackal_gen3lite_teleop/ground_truth_odom.py` | simulation ground truth |
| `src/jackal_gen3lite_teleop/jackal_gen3lite_teleop/keyboard_teleop.py` | base, arm and gripper teleop |
| `src/jackal_gen3lite_teleop/config/servo.yaml` | MoveIt Servo parameters |
| `src/jackal_gen3lite_teleop/launch/show_model.launch.py` | Gazebo + spawn + ground truth + RViz |
| `src/jackal_gen3lite_teleop/launch/servo.launch.py` | MoveIt Servo launch |

---

## 14. Demo videos

Week 1 demo, recorded through the real keyboard teleop path. The operator controls
the view in both videos; the demo script does not move the camera.

**Gazebo** (86 s): base forward/backward/rotate, arm up/down/left/right/forward/
backward, ready pose, and gripper open/close.

[![Gazebo demo](docs/gazebo_week1_demo_preview.gif)](docs/gazebo_week1_demo.mp4)

**RViz** (91 s): the same sequence with fixed frame `odom`, RobotModel and TF.

[![RViz demo](docs/rviz_week1_demo_preview.gif)](docs/rviz_week1_demo.mp4)

The key sequence is scripted in `scripts/demo_week1.py`. It runs the keyboard node
in a pseudo-terminal and injects real key events, so the demo exercises the same
teleop code path as manual keystrokes. It cleans stale keyboard nodes before
starting and kills its own process group at the end.

---

## 15. Week 2 — substation room, D455, marker and whole-body motion

Week 2 adds:

- a 12 × 8 × 4 m substation room in both Gazebo and RViz,
- an Intel RealSense D455 eye-in-hand camera,
- an RViz interactive marker for the camera target,
- a whole-body controller that moves the base and arm together,
- live RGB and depth images in RViz.

### 15.1 Substation room

The room has one source of truth:

```text
substation_spec.py
   ├── make_substation_world.py  → worlds/substation.sdf  → Gazebo
   └── substation_markers.py     → /substation MarkerArray → RViz
```

Files:

| File | Purpose |
|---|---|
| `substation_spec.py` | room definition: floor, walls, door, 8 switchgear units, RMU, transformer, LV boards, battery racks, cable tray, lights |
| `make_substation_world.py` | generates `worlds/substation.sdf` from the spec |
| `worlds/substation.sdf` | Gazebo world |
| `substation_markers.py` | publishes the same room as `/substation` markers in `odom` |
| `rviz/substation.rviz` | RViz layout: room, robot, TF, camera images, interactive marker |

Regenerate the Gazebo world after editing the spec:

```bash
cd ~/jackal_gen3lite_sim_v3/src/jackal_gen3lite_teleop
ros2 run jackal_gen3lite_teleop make_substation_world
```

The launch `substation_sim.launch.py` starts:

```text
Gazebo substation world
+ robot from our pre-generated config (generate:=false)
+ ground truth odom
+ /substation room markers
+ target_marker
+ depth_view
+ RViz
```

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `setup_path` | `~/jackal_gen3lite_sim_v3/config/` | generated config |
| `headless` | `false` | Gazebo server only |
| `rviz` | `true` | start RViz |
| `use_sim_time` | `true` | Gazebo clock |
| `namespace` | `j100_0001` | robot namespace |
| `use_ground_truth` | `true` | ground truth odom |
| `publish_links` | `true` | debug link markers/JSON |
| `use_target_marker` | `true` | start the interactive target |
| `use_depth_view` | `true` | start depth colour conversion |

### 15.2 Intel RealSense D455 eye-in-hand

The camera is added in two places.

`config/robot.yaml`:

```yaml
sensors:
  camera:
    - model: intel_realsense
      ros_parameters:
        intel_realsense:
          device_type: d455
      name: camera_0
      parent: arm_0_end_effector_link
      xyz: [-0.0605, -0.0475, 0.034]
      rpy: [0.0, -1.5708, 0.0]
      urdf_enabled: true
      launch_enabled: true
```

`config/urdf/robot.urdf.xacro`:

```xml
<xacro:include filename="$(find clearpath_sensors_description)/urdf/intel_realsense.urdf.xacro"/>
<xacro:intel_realsense name="camera_0" parent_link="arm_0_end_effector_link"
                       update_rate="30" image_height="480" image_width="640" model="d455">
  <origin xyz="-0.0605 -0.0475 0.034" rpy="0.0 -1.5708 0.0"/>
</xacro:intel_realsense>
```

After changing these, regenerate and build:

```bash
cd ~/jackal_gen3lite_sim_v3
./scripts/generate_config.sh
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Camera topics:

```text
/j100_0001/sensors/camera_0/color/image
/j100_0001/sensors/camera_0/color/camera_info
/j100_0001/sensors/camera_0/depth/image
/j100_0001/sensors/camera_0/depth/camera_info
/j100_0001/sensors/camera_0/points
```

The depth stream is `32FC1` in metres, near 0.3 m, far 100 m.

`depth_view.py` subscribes to `depth/image` and publishes a colourised image:

```text
/j100_0001/sensors/camera_0/depth/image_color
```

It uses a logarithmic colour map from **0.3 m to 8.0 m**, marks invalid depth grey, and adds a scale bar. It only publishes when something is subscribed.

RViz displays:

```text
Camera RGB   → /j100_0001/sensors/camera_0/color/image
Camera depth → /j100_0001/sensors/camera_0/depth/image_color
```

### 15.3 Interactive camera target

`target_marker.py` publishes:

```text
/camera_target_pose            PoseStamped, frame odom, 10 Hz
```

and serves an interactive marker in namespace:

```text
/camera_target
```

Default target: `(1.0, 0.0, 0.6)` in `odom`.

To use it in RViz:

1. Select the **Interact** tool (hand/arrow icon).
2. Drag the **Camera target** marker:
   - axis arrows move it,
   - rings rotate it,
   - the orange arrow body is the free move/rotate control.

The arrow direction is the desired camera look direction.

### 15.4 Whole-body controller

Node: `whole_body_cartesian.py`.
Launch: `whole_body.launch.py`.

The controller treats the **camera as the end effector**. It uses:

```text
quintic Cartesian reference
+ PD task-space feedback
+ direct base placement
+ arm Jacobian compensation
```

Control pipeline:

```text
1. target pose → quintic reference pose and feedforward twist
2. camera pose from ground truth base + joint states
3. desired camera twist:
      ξ = ξ_ff + Kp·e + Kd·(ξ_ff − ξ_actual)
4. base placement:
      bearing, distance, comfort_range(target height)
      v_base = base_distance_gain·(distance−desired)·cos(bearing)
      ω_base = base_bearing_gain·bearing
5. arm compensation:
      ξ_arm = ξ − J_base·[v_base, ω_base]
      q̇ = J_armᵀ(J_arm J_armᵀ + λ²I)⁻¹ ξ_arm
6. joint-limit avoidance
7. publish base TwistStamped and arm JointJog
```

Key parameters:

| Parameter | Value |
|---|---|
| `kp_position` | 1.5 |
| `kp_rotation` | 1.0 |
| `kd_position` | 0.4 |
| `kd_rotation` | 0.3 |
| `max_camera_linear` | 0.6 m/s |
| `max_camera_angular` | 1.5 rad/s |
| `max_base_linear` | 0.5 m/s |
| `max_base_angular` | 1.0 rad/s |
| `max_joint` | 1.0 rad/s |
| `base_distance_gain` | 2.0 |
| `base_bearing_gain` | 3.0 |
| `max_base_accel` | 1.5 |
| `max_base_angular_accel` | 3.0 |
| `max_joint_accel` | 3.0 |
| `trajectory_min_duration` | 1.5 s |
| `trajectory_max_duration` | 8.0 s |

The base placement controller keeps the target inside the arm comfort range:

```text
far target     → base drives forward
low/close target → base backs away
side target    → base turns toward it
```

The arm compensates for the base motion so the camera still tracks the target.

Servo is used only as the arm executor:

```text
Servo command type: JOINT_JOG
base: /j100_0001/cmd_vel
arm:  /j100_0001/servo_node/delta_joint_cmds
```

`servo.yaml` changes for whole-body mode:

```yaml
check_collisions: false
halt_all_joints_in_joint_mode: false
```

Joint-limit avoidance in the controller keeps each joint inside the URDF limits
with a safety margin and backs away from a limit instead of pushing into it.

The node starts **disabled**:

```text
/whole_body/enable   std_srvs/SetBool
/whole_body/status   std_msgs/String
```

### 15.5 Run Week 2

Build once:

```bash
cd ~/jackal_gen3lite_sim_v3
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

#### Terminal 1 — sim + RViz

```bash
ros2 launch jackal_gen3lite_teleop substation_sim.launch.py rviz:=true
```

#### Terminal 2 — Servo

```bash
source /opt/ros/jazzy/setup.bash
source ~/jackal_gen3lite_sim_v3/install/setup.bash
ros2 launch jackal_gen3lite_teleop servo.launch.py
```

Wait for `Servo initialized successfully`.

#### Terminal 3 — whole body

```bash
source /opt/ros/jazzy/setup.bash
source ~/jackal_gen3lite_sim_v3/install/setup.bash
ros2 launch jackal_gen3lite_teleop whole_body.launch.py
```

#### Terminal 4 — enable

```bash
ros2 service call /whole_body/enable std_srvs/srv/SetBool "{data: true}"
```

Use the **Interact** tool in RViz and drag the Camera target marker.

#### Disable

```bash
ros2 service call /whole_body/enable std_srvs/srv/SetBool "{data: false}"
```

### 15.6 Important Week 2 topics

| Topic / service | Meaning |
|---|---|
| `/camera_target_pose` | desired camera pose from the marker |
| `/camera_target` | interactive marker namespace |
| `/substation` | room markers for RViz |
| `/j100_0001/sensors/camera_0/color/image` | RGB image |
| `/j100_0001/sensors/camera_0/depth/image` | depth in metres |
| `/j100_0001/sensors/camera_0/depth/image_color` | colourised depth |
| `/j100_0001/sensors/camera_0/points` | point cloud |
| `/j100_0001/ground_truth/odom` | base pose used by the controller |
| `/j100_0001/cmd_vel` | base command |
| `/j100_0001/servo_node/delta_joint_cmds` | arm joint velocity command |
| `/whole_body/enable` | enable/disable motion |
| `/whole_body/status` | controller state and errors |

### 15.7 Important Week 2 lessons

- Do **not** run `keyboard_teleop` while the whole-body controller is enabled.
  Both publish `/j100_0001/cmd_vel`, and stale nodes will override each other.
- Stale `twist_server_node` instances use a higher `twist_mux` priority. If the
  base ignores commands, check:

  ```bash
  ros2 node list | grep -E "whole_body|servo_node|twist_server_node|keyboard_teleop"
  ```

  There should be exactly one `servo_node`, one `twist_server_node`, and no
  `keyboard_teleop`.
- If Servo reports `code: 6` (`Close to a joint bound`), the arm is at a joint
  limit. The controller now retreats from limits, and
  `halt_all_joints_in_joint_mode: false` lets the other joints move.
- The whole-body controller currently uses **no collision checking**. The task
  acceptance still requires collision-free motion, so this is the next step.
- Localisation is still simulation ground truth.

### 15.8 Week 2 files

```text
config/robot.yaml                         camera sensor block
config/urdf/robot.urdf.xacro              D455 eye-in-hand mount
config/overrides/*                        existing EKF/sensor overrides

src/jackal_gen3lite_teleop/
  config/servo.yaml                       JOINT_JOG, no collisions, joint halt off
  launch/substation_sim.launch.py         room + ground truth + marker + RViz
  launch/whole_body.launch.py             whole-body node
  rviz/substation.rviz                    room, camera images, marker
  worlds/substation.sdf                   generated room world
  jackal_gen3lite_teleop/
    substation_spec.py                    room source of truth
    make_substation_world.py              Gazebo world generation
    substation_markers.py                 RViz room markers
    target_marker.py                      interactive camera target
    depth_view.py                         colourised depth
    whole_body_core.py                    kinematics/comfort helpers
    whole_body_cartesian.py               whole-body controller

scripts/launch_substation_markers.sh      room marker wrapper
```

## 16. Week 2 demo videos

Week 2 adds the substation room, the D455 eye-in-hand camera, the RViz
interactive target marker, whole-body base + arm motion, and the live RGB/depth
views. The operator controls the view.

**Week 2 demo** (59 s):

[![Week 2 demo](docs/week2_preview.gif)](docs/week2.mp4)

**Week 2 full demo** (76 s):

[![Week 2 full demo](docs/week2_demo_preview.gif)](docs/week2_demo.mp4)

The recordings were captured from the live Gazebo/RViz stack while moving the
Camera target marker and driving the whole-body controller.

## 17. Week 4 — hand-gesture teleoperation

Week 4 adds camera-space hand control. MediaPipe detects 21 landmarks per hand
and two nodes turn finger poses into base, arm and gripper commands:

- **Joystick mode** (`hand_teleop.py`) — the right palm is a 2D joystick, a
  pinch drives the gripper, and the left hand selects an arm axis. Press `C` to
  calibrate the neutral pose.
- **Pattern mode** (`hand_teleop_patterns.py`) — static finger patterns with no
  calibration. This is the mode used in the Week 4 recordings.

### 17.1 Right hand — base, gripper and pitch

| Right-hand pattern | Action | Published field |
|---|---|---|
| index | base forward | `linear.x +` |
| index + middle | base backward | `linear.x -` |
| index + middle + ring | turn right | `angular.z -` |
| index + middle + ring + pinky | turn left | `angular.z +` |
| all five | gripper open | position `0.0` |
| fist | gripper close | position `0.8` |
| thumb | pitch + | `angular.y +` |

No matching right pattern means the base command is zero. A fist is a gripper
close, not a stop.

### 17.2 Left hand — arm axes

| Left-hand pattern | Action | Published field |
|---|---|---|
| index | +X | `linear.x +` |
| index + thumb | -X | `linear.x -` |
| index + middle | +Y | `linear.y +` |
| index + middle + thumb | -Y | `linear.y -` |
| index + middle + ring | +Z | `linear.z +` |
| index + middle + ring + thumb | -Z | `linear.z -` |
| index + middle + ring + pinky | +YAW | `angular.z +` |
| all five | -YAW | `angular.z -` |
| pinky | +ROLL | `angular.x +` |
| pinky + thumb | -ROLL | `angular.x -` |
| thumb | pitch - | `angular.y -` |

The thumb flips the sign of each linear axis: index is +X, index + thumb is -X,
and the same rule gives -Y from +Y and -Z from +Z. Pitch is shared: the right
thumb raises pitch and the left thumb lowers it; showing both gives zero.

### 17.3 Perception and safety

- MediaPipe HandLandmarker, Tasks API, 2 hands, VIDEO mode.
- About 18 ms per frame on this laptop; the webcam is the bottleneck.
- Patterns need two agreeing frames; commands are published at 25 Hz.
- Both hands lost for 0.25 s, or no fresh gesture for 0.25 s, publishes zeros.
- `R` resets the pattern history; `Q` quits and publishes zeros.
- The model is `data/models/hand_landmarker.task` and is not tracked in git.

### 17.4 Run Week 4

Terminal 1:

```bash
cd ~/jackal_gen3lite_sim_v3
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch jackal_gen3lite_teleop substation_sim.launch.py rviz:=true
```

Terminal 2:

```bash
cd ~/jackal_gen3lite_sim_v3
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch jackal_gen3lite_teleop servo.launch.py
```

Terminal 3 (pattern mode, no calibration):

```bash
cd ~/jackal_gen3lite_sim_v3
QT_QPA_PLATFORM=xcb ./scripts/hand_teleop_patterns.sh
```

Joystick mode instead:

```bash
cd ~/jackal_gen3lite_sim_v3
./scripts/hand_teleop.sh
```

Preview only:

```bash
cd ~/jackal_gen3lite_sim_v3
.venv-hand/bin/python scripts/hand_preview_patterns.py
```

### 17.5 Week 4 files

```text
src/jackal_gen3lite_teleop/jackal_gen3lite_teleop/
  hand_backend.py             MediaPipe HandLandmarker wrapper
  hand_gestures.py            joystick classifier
  hand_patterns.py            pattern classifier
  hand_overlay.py             shared HUD drawing
  hand_pattern_overlay.py     pattern HUD
  hand_teleop.py              joystick node
  hand_teleop_patterns.py     pattern node

src/jackal_gen3lite_teleop/launch/
  hand_teleop.launch.py
  hand_teleop_patterns.launch.py

scripts/
  hand_preview.py             joystick preview
  hand_preview_patterns.py    pattern preview
  hand_teleop.sh              venv wrapper, joystick
  hand_teleop_patterns.sh     venv wrapper, pattern
  make_hand_guide.py          joystick guide generator
  make_pattern_guide.py       pattern guide generator
```

### 17.6 Operator guides

- [Joystick mode guide](docs/hand_teleop_guide.pdf)
- [Pattern mode guide](docs/hand_teleop_patterns_guide.pdf)

### 17.7 Teaching deck

[Week 4 — Hand-Gesture Teleoperation](docs/Week4_Hand_Teleoperation.pdf) is a
19-slide landscape deck covering the vision, software and ROS work, with gesture
cards, video storyboards, all screenshots and the guide covers.

## 18. Week 4 demo videos

Both recordings are from the live Gazebo/RViz stack with the pattern node. The
right hand drives the base and gripper, then the left hand moves the arm.

**Week 4 — base and gripper** (49.5 s):

[![Week 4 base and gripper](docs/week4_base_gripper_preview.gif)](docs/week4_base_gripper.mp4)

**Week 4 — arm movement** (49.0 s):

[![Week 4 arm movement](docs/week4_arm_preview.gif)](docs/week4_arm.mp4)

The original WebM captures are `docs/week4_base and gripper movement.webm` and
`docs/week4_arm movement.webm`. The MP4s were re-timed from the real frame counts
(520 frames / 49.51 s and 604 frames / 48.95 s) because the WebM timestamps
report 1000 fps.

## 19. Week 4 screenshots

Selected frames from the live run. The full set is in [`docs/pics`](docs/pics).

| | |
|---|---|
| ![Substation overview](docs/pics/Screenshot%20from%202026-12-12%2019-35-06.png) | ![Overhead view](docs/pics/Screenshot%20from%202026-12-12%2019-34-59.png) |
| ![RViz with D455 view](docs/pics/Screenshot%20from%202026-12-12%2019-35-48.png) | ![Arm motion](docs/pics/Screenshot%20from%202026-12-12%2019-36-15.png) |
| ![Robot front view](docs/pics/Screenshot%20from%202026-12-12%2019-36-41.png) | ![Hand node output](docs/pics/Screenshot%20from%202026-12-12%2019-37-39.png) |
| ![Arm and camera view](docs/pics/Screenshot%20from%202026-12-12%2019-40-58.png) | ![Gripper and camera view](docs/pics/Screenshot%20from%202026-12-12%2019-41-05.png) |
| ![Hand landmarks and HUD](docs/pics/Screenshot%20from%202026-12-12%2019-42-07.png) | |

The live hand preview and terminal output are visible in the screenshots
alongside Gazebo and RViz.

---

## 20. Week 5 — stationary RGB-D scene scanning

The rover stays at one location while the base rotates in place and the
arm-mounted D455 moves through overlapping camera poses. The scan uses:

- **16 base yaw stops** every 22.5° over 360°,
- **3 arm elevations per stop**: low (0.55 m, 25° down), mid (0.80 m, 5° down),
  high (1.05 m, 15° up),
- camera target 0.35 m ahead of the base,
- **48 RGB-D views** in total.

The base is only commanded in yaw (`linear.x = 0`); the arm moves with the
`arm_0_joint_trajectory_controller` action. Before moving, the node checks the
rotation footprint and arm clearances against the substation model, and it
aborts if the base drifts more than 0.05 m from the scan origin.

### 20.1 Files

| File | Purpose |
|---|---|
| `src/jackal_gen3lite_teleop/jackal_gen3lite_teleop/scan_core.py` | scan grid, D455 optical frame, IK, unprojection, voxel/overlap helpers |
| `src/jackal_gen3lite_teleop/jackal_gen3lite_teleop/scene_scan.py` | ROS 2 scan node: base rotation, arm poses, RGB-D capture, markers |
| `src/jackal_gen3lite_teleop/jackal_gen3lite_teleop/scan_registration.py` | point-to-plane ICP, normals, perturbation and error helpers |
| `src/jackal_gen3lite_teleop/jackal_gen3lite_teleop/scan_fusion.py` | raw cloud builder, coloured PLY writer, TSDF fusion |
| `src/jackal_gen3lite_teleop/launch/scene_scan.launch.py` | scan launch file |
| `scripts/validate_scan.py` | contact sheet, coverage map, overlap and depth validation |
| `scripts/register_scan.py` | pairwise ICP analysis against ground-truth poses |
| `scripts/fuse_scan.py` | raw + TSDF reconstruction export and comparison |

Node interface:

```text
/scene_scan/start      std_srvs/srv/Trigger      start scan
/scene_scan/stop       std_srvs/srv/Trigger      abort scan
/scene_scan/status     std_msgs/String           progress/result
/scene_scan/markers    visualization_msgs/MarkerArray   cloud + view arrows
```

### 20.2 Run the scan

Terminal 1:

```bash
cd ~/jackal_gen3lite_sim_v3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch jackal_gen3lite_teleop substation_sim.launch.py rviz:=true
```

Terminal 2:

```bash
cd ~/jackal_gen3lite_sim_v3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch jackal_gen3lite_teleop scene_scan.launch.py
```

Terminal 3:

```bash
cd ~/jackal_gen3lite_sim_v3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 service call /scene_scan/start std_srvs/srv/Trigger "{}"
```

Stop early:

```bash
ros2 service call /scene_scan/stop std_srvs/srv/Trigger "{}"
```

Main parameters:

| Parameter | Default |
|---|---|
| `yaw_count` | `16` |
| `camera_x` | `0.35` |
| `base_speed` | `0.3 rad/s` |
| `base_yaw_tolerance` | `0.015 rad` |
| `arm_duration` | `2.5 s` |
| `capture_timeout` | `10.0 s` |
| `pair_tolerance` | `0.5 s` |
| `base_drift_limit` | `0.05 m` |
| `voxel_size` | `0.05 m` |
| `overlap_radius` | `0.12 m` |

### 20.3 Output layout

Each scan creates `data/scan/scan_<timestamp>/`:

```text
rgb/frame_000_rgb.png ...           48 RGB images
depth/frame_000_depth.npy ...       48 float32 depth maps (metres)
poses.json                          per-view base, joints, camera pose, intrinsics
manifest.json                       scan grid, overlap summary, base drift
report.json                         node overlap pairs
cloud.npz                           accumulated coloured point cloud
validation.json                     independent validation summary
contact.png                         contact sheet of all views
coverage.png                        top-view coverage map coloured by height
registration.json                   pairwise ICP analysis
cloud_raw.npz / cloud_raw.ply       raw coloured reconstruction
cloud_tsdf.npz / cloud_tsdf.ply     TSDF surface reconstruction
fusion.json                         TSDF settings and raw/fused comparison
```

### 20.4 Validation and reconstruction tools

```bash
cd ~/jackal_gen3lite_sim_v3
python3 scripts/validate_scan.py
python3 scripts/register_scan.py
python3 scripts/fuse_scan.py
```

Pass a session path to process a specific scan instead of the latest one:

```bash
python3 scripts/validate_scan.py data/scan/scan_20261221_020704
```

### 20.5 Results — 48-view scan (`scan_20261221_020704`)

| Metric | Result |
|---|---|
| Views | 48 (16 yaw × 3 elevations) |
| Max base drift | 2.8 mm |
| 3D overlap, yaw | mean 67.0%, min 55.1% |
| 3D overlap, vertical | mean 70.6%, min 46.6% |
| Valid depth pixels | mean 93.6%, min 71.0% |
| Coverage | 32,346 voxels @ 0.10 m, bounds 11.9 × 7.9 × 4.0 m |
| TSDF | 53,572 observed voxels → 15,094 surface points |
| Fused → raw cloud | mean 1.34 cm, median 1.29 cm, p95 2.26 cm |
| SIFT visual overlap | few matches (mean ~9 yaw, ~7 vertical) due to texture-poor walls |
| ICP (0.02 m / 1° start) | RMSE 7.88→6.30 cm yaw, 7.84→6.24 cm vertical; rotation error 1°→0.26°/0.40° |

The planar walls/floor make in-plane ICP translation weakly constrained, so
ground-truth camera poses are used for reconstruction; ICP is kept as a
relative alignment/residual check.

## 21. Week 5 demo videos and images

**Week 5 — scan demo** (90 s clip):

[![Week 5 scan preview](docs/week5/scan_preview.gif)](docs/week5/scan_demo.mp4)

The full recording is [docs/week5/scan.mp4](docs/week5/scan.mp4) (10:09,
1216×720). The original GNOME capture is `docs/week5/scan.webm` (10666 frames
over 609.53 s); the MP4s were re-timed at 17.5 fps because the WebM timestamps
report 1000 fps.

Contact sheet and coverage map of the 48-view scan:

| | |
|---|---|
| [![Contact sheet](docs/week5/contact.png)](docs/week5/contact.png) | [![Coverage map](docs/week5/coverage.png)](docs/week5/coverage.png) |

---

## 22. Week 6 — 3D scene stitching and mapping for obstacle detection and collision avoidance

The final task adds an **online local 3D map** built from the live D455 depth
stream. It registers the depth points in `odom` using the robot pose and arm
kinematics, fuses them into a rolling voxel map, and provides fast clearance
queries used by both teleoperation controllers instead of relying only on the
hard-coded substation geometry.

### 22.1 Map design

- Rolling grid centred on the robot: **12 × 8 m** horizontal, `z = 0.05..2.5 m`,
  resolution **0.07 m** (171 × 114 × 35 voxels).
- Online integration at **5 Hz** (pixel stride 2) with RGB colour accumulation.
- Floor points below `0.05 m` are ignored so the ground does not block the base;
  the robot base box and current arm spheres are filtered out to remove self
  points.
- Occupied voxels are stored with per-voxel hit counts and colours.
- `MapSnapshot` builds a 3D KDTree (and 2D xy KDTree) of occupied voxels for
  fast clearance queries:
  - `sphere_clearance(centers, radii)` — arm/gripper clearance,
  - `base_clearance(base)` — base footprint outline clearance against the map.
- `occupancy_grid2d()` returns origin, resolution, size and a 0/100 occupancy
  array. A full EDT `update_clearance()` is also available offline.

### 22.2 Files

| File | Purpose |
|---|---|
| `src/jackal_gen3lite_teleop/jackal_gen3lite_teleop/local_map.py` | `LocalMap` online grid, `MapSnapshot`, PLY-agnostic cloud parsing, clearance API |
| `src/jackal_gen3lite_teleop/jackal_gen3lite_teleop/local_map_node.py` | live map ROS node, occupancy grid, markers, cloud, save service |
| `src/jackal_gen3lite_teleop/launch/local_map.launch.py` | launch file |
| `scripts/validate_local_map.py` | validate map against `substation_spec` boxes, clearance errors, latency, plots |
| `hand_teleop_patterns.py` | consumes `/local_map/cloud` for pattern-mode safety |
| `whole_body_cartesian.py` | live map prediction/clearance guard for whole-body control |

Node interface:

```text
/local_map/occupancy    nav_msgs/OccupancyGrid     2D grid (odom)
/local_map/markers      visualization_msgs/MarkerArray  3D voxels by height
/local_map/cloud        sensor_msgs/PointCloud2    occupied voxel centres (odom)
/local_map/status       std_msgs/String            voxels, frames, integrate time
/local_map/save         std_srvs/srv/Trigger       save NPZ map
```

Default save path: `~/jackal_gen3lite_sim_v3/data/local_map.npz`.

### 22.3 Run

Terminal 1 — simulation:

```bash
cd ~/jackal_gen3lite_sim_v3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch jackal_gen3lite_teleop substation_sim.launch.py rviz:=true
```

Terminal 2 — live local map:

```bash
cd ~/jackal_gen3lite_sim_v3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch jackal_gen3lite_teleop local_map.launch.py
```

Save the current map:

```bash
ros2 service call /local_map/save std_srvs/srv/Trigger "{}"
```

Hand pattern teleop with live map safety (`use_local_map` default `true`):

```bash
cd ~/jackal_gen3lite_sim_v3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch jackal_gen3lite_teleop servo.launch.py
QT_QPA_PLATFORM=xcb ./scripts/hand_teleop_patterns.sh
```

Whole-body control with live map safety:

```bash
ros2 launch jackal_gen3lite_teleop servo.launch.py
ros2 launch jackal_gen3lite_teleop whole_body.launch.py
```

Both controllers subscribe to `/local_map/cloud`. If the map is missing or
stale, they fall back to the static `core.World` (`substation_spec.py`) so the
robot still has collision protection.

### 22.4 Collision avoidance behavior

- **Hand pattern teleop** (`hand_safety.py`): base linear/angular and arm twist
  commands are evaluated over a 0.20 s horizon against the live map; any axis
  that would reduce clearance below margin is zeroed and the HUD shows
  `BLOCKED: ...`. Margins: base obstacle `0.10 m`, arm obstacle `0.08 m`,
  floor `0.05 m`, arm-body `0.05 m`.
- **Whole-body controller** (`whole_body_cartesian.py`): predicts the next
  0.20 s of base + joint motion and checks map clearances before publishing;
  if clearance would drop below `0.10 m` (obstacle), `0.03 m` (floor) or
  `0.02 m` (arm-body), the command is zeroed and status reports
  `blocked: ...`. Moving away from an existing close obstacle is still allowed.

Parameters added:

| Node | Parameter | Default |
|---|---|---|
| both | `use_local_map` | `true` |
| both | `map_cloud_topic` | `/local_map/cloud` |
| both | `map_resolution` | `0.07` |
| hand / whole-body | `map_timeout` | `2.5 s` / `3.0 s` |
| whole-body | `obstacle_margin` | `0.10 m` |
| whole-body | `lookahead` | `0.20 s` |
| local_map | `resolution`, `size_x`, `size_y` | `0.07`, `12.0`, `8.0` |
| local_map | `map_rate`, `publish_rate` | `5.0 Hz`, `1.0 Hz` |
| local_map | `pixel_stride` | `2` |

### 22.5 Validation

Validate a saved map:

```bash
python3 scripts/validate_local_map.py data/local_map.npz
```

Or build and validate a map directly from a scan session:

```bash
python3 scripts/validate_local_map.py \
  --session data/scan/scan_20261221_020704 \
  --save-map data/local_map_full.npz
```

Results for the full 48-view-map (0.07 m resolution):

| Metric | Result |
|---|---|
| Occupied voxels | 30,708 |
| 2D occupancy cells | 1,250 |
| Integration time | mean **0.130 s/frame**, max 0.248 s |
| Query latency | base **0.98 ms**, arm 5-sphere **1.68 ms** |
| Map precision vs static geometry | **100%** within 0.20 m, abs error mean **3.2 cm** |
| Static surface coverage (tol 0.20 m) | **64.2%** (median surface error **5.1 cm**; hidden/unseen faces account for the rest) |
| Base clearance error vs static | mean **6.9 cm**, p95 **11.0 cm** (154 samples) |
| Arm clearance error vs static | mean **6.4 cm**, p95 **10.5 cm** (12 samples) |

`local_map_grid.png` shows the map's 2D occupied cells (orange) aligning with the
static substation box footprints (blue); `local_map_3d.png` shows the fused 3D
voxels.

| | |
|---|---|
| [![Local map 2D grid](docs/week6/local_map_grid.png)](docs/week6/local_map_grid.png) | [![Local map 3D voxels](docs/week6/local_map_3d.png)](docs/week6/local_map_3d.png) |
