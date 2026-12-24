# Star Arm 102 with ROS 2 Humble

[← Home](https://github.com/servodevelop/Star-Arm-102/blob/main/README.md)　|　<sub>**English** / [简体中文](README.zh.md)</sub>

Plan motion with MoveIt 2, test in Gazebo, or record and replay a hand-guided trajectory. Install the workspace once, then choose the workflow you need.

| Your goal | Start here | Physical arm required? |
| --- | --- | --- |
| Try motion planning without hardware | [MoveIt 2: virtual arm](#virtual-arm) | No |
| Plan and execute motion on a 102-FL | [MoveIt 2: real arm](#real-arm) | Yes |
| Test motion in a physics simulation | [Gazebo simulation](#gazebo) | No |
| Guide the arm by hand and repeat the motion | [Teaching and replay](#teaching) | Yes |

**Validation:** this draft is checked against the repository source. Ubuntu/ROS build, simulation, and physical-arm acceptance remain pending. The real-gripper launch now aligns the action interface; physical execution still needs validation as described below. See the [validation record](https://github.com/servodevelop/Star-Arm-102/blob/main/docs/validation.md).

**Contents:**

- [📋 Before you start](#before-you-start)
- [🛠️ Install and build](#install)
- [🎮 MoveIt 2: virtual arm](#virtual-arm)
- [🔌 MoveIt 2: real arm](#real-arm)
- [🌐 Gazebo simulation](#gazebo)
- [✋ Teaching and trajectory replay](#teaching)
- [💻 Programming and interfaces](#interfaces)
- [🛠️ Troubleshooting](#troubleshooting)
- [📂 Packages and configuration](#workspace)

<a id="before-you-start"></a>

## Before you start

Use **Ubuntu 22.04 + ROS 2 Humble**. Physical-arm instructions target **102-FL**; this guide does not establish ROS support for LD/HD. Virtual planning and Gazebo do not require a powered arm. Python teleoperation and the [LeRobot workflow](https://github.com/servodevelop/Star-Arm-102/blob/main/lerobot/README.md) do not require ROS.

For physical use, complete [power, USB wiring and communication checks](https://github.com/servodevelop/Star-Arm-102/blob/main/docs/getting-started.md#connect). DIY builds or replaced servos need [hardware zero calibration and PID configuration](https://github.com/servodevelop/Star-Arm-102/blob/main/docs/diy-assembly/README.md) first. This page assumes that setup is complete.

| Component | Role |
| --- | --- |
| MoveIt 2 | Inverse kinematics, collision-aware planning and trajectory execution |
| RViz | Model display, planning-scene visualization and interactive targets |
| Gazebo Classic | Physics simulation using the robot model and controllers |

The virtual MoveIt demo uses mock hardware, not Gazebo physics. Collision checking depends on the configured geometry, limits and planning scene: it does not automatically detect nearby real-world objects. A URDF or a moving RViz model alone does not guarantee collision protection.

Run only one mode at a time. Stop virtual planning or Gazebo before starting the real driver; close Python, LeRobot and serial tools that use the same port.

<a id="install"></a>
<a id="page-section-1"></a>

## Install and build

Follow the [official ROS 2 Humble Ubuntu installation guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). Use a system terminal outside your LeRobot/Conda environment. Install the planning and build dependencies:

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install ros-humble-moveit ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-xacro python3-colcon-common-extensions python3-rosdep python3-pip python3-serial
python3 -m pip install --user fashionstar-uart-sdk==1.3.12
cd /path/to/colcon_ws
```

Place this repository at `src/StarArm` in the workspace. Run `sudo rosdep init` once only if rosdep has not been initialized, then build:

```bash
rosdep update
rosdep install --from-paths src/StarArm --ignore-src -r -y
colcon build --base-paths src/StarArm
source install/setup.bash
ros2 pkg prefix stararm_moveit_config
ros2 pkg executables stararm_driver
ros2 pkg executables stararm_bag_recorder
```

**Success:** the build finishes without failed packages, the configuration package resolves to this workspace, and the executable lists contain `stararm_driver driver` and `stararm_bag_recorder bag_recorder`.

For **every new terminal**, enter the same workspace and load both environments. Replace the example path with your actual checkout path:

```bash
cd /path/to/colcon_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

Gazebo-specific dependencies are listed in the [Gazebo section](#gazebo).

The packages use the `stararm_` prefix. Renaming `robo_interfaces` (or
`stararm_interfaces`) to `stararm_msgs` changes ROS message type names; old
recordings and external nodes using either previous name are not directly compatible.
The controller executable is now in `stararm_driver`; use
`ros2 run stararm_driver stararm102_controller` when starting it separately.
The former pose-reader and writer executables and launch files have been replaced
by `stararm_tools_node` and `stararm_ros tools.launch.py`. Motion commands are
disabled by default; use `enable_motion:=true` to enable them.
The pose topics now use `geometry_msgs/msg/Pose` instead of the former
`stararm_msgs/msg/PositionOrientation`; external publishers and subscribers must
update their message type and field names.

<a id="virtual-arm"></a>
<a id="page-section-2"></a>

## MoveIt 2: virtual arm

**Goal:** learn target selection, planning and execution without connecting hardware. Stop the real driver and Gazebo first.

**Every new terminal:** enter the workspace and load the current workspace environment.

```bash
source install/setup.bash
```

```bash
ros2 launch stararm_moveit_config demo.launch.py
```

1. Wait for the model and MotionPlanning panel in RViz. Check that the fixed frame is `world`.
2. Select the `arm` planning group. Use the current state as the start state.
3. Move the interactive goal marker a small distance to a reachable pose.
4. Click **Plan** and inspect the preview. If planning fails, reduce the move or change the target orientation.
5. Click **Execute** after a successful plan. The mock arm follows the trajectory. The `hand` group provides the virtual gripper's `open` / `close` named states.

The demo should look like this in RViz:

<p align="center">
  <img src="virtual-arm-demo.png" alt="MoveIt virtual arm demo in RViz" width="720"><br>
  <em>Virtual arm demo in RViz</em>
</p>

**Success:** the model displays correctly, planning succeeds, and the virtual arm reaches the target. This verifies the virtual path only; it does not establish real-arm accuracy or Gazebo dynamics.

**Exit:** press `Ctrl+C` in the launch terminal and wait for its nodes to stop before choosing another mode.

<a id="real-arm"></a>
<a id="page-section-3"></a>

## MoveIt 2: real arm

**Goal:** plan a small arm movement and execute it on a 102-FL. Complete the virtual-arm exercise first.

Before startup, check the [joint and servo ID mapping](https://github.com/servodevelop/Star-Arm-102/blob/main/docs/specifications.md#joint-ids-and-names): `joint1`–`joint6` map to IDs 0–5, and `joint7_left` maps to gripper ID 6. The number in a joint name is not its bus ID.

### Configure the port and start the driver

In [stararm_driver.py](../stararm_driver/stararm_driver/stararm_driver.py), set `SERVO_PORT_NAME` to the actual FL port; the current default is `/dev/ttyUSB0` at `1000000` baud. The port is a source constant, not a supported launch argument. Rebuild and source the workspace after editing.

**Startup moves the arm:** the driver resets multi-turn counts and, with the default `lock=enable`, sends initial joint targets. Secure the base and confirm the hardware reference pose before connecting. Support the arm during torque release and keep servo power control accessible. `Ctrl+C` does not guarantee a hardware stop or torque release.

**Every new terminal:** enter the workspace and load the current workspace environment.

```bash
source install/setup.bash
```

Terminal 1 — driver and trajectory bridge:

```bash
ros2 launch stararm_ros driver.launch.py
```

Terminal 2 — load the environment, then check feedback and open MoveIt:

```bash
ros2 topic echo /joint_states --once
ros2 action list -t
ros2 launch stararm_ros actual_robot_demo.launch.py
```

### Plan and check the result

Confirm that `joint1`–`joint6` and `joint7_left` have feedback and that RViz matches the physical pose. Select `arm`, plan a small reachable movement, review the path, then execute. Check direction and actual motion before attempting a larger move.

**Real-gripper interface:** the shared [MoveIt configuration](../stararm_moveit_config/config/moveit_controllers.yaml) uses `FollowJointTrajectory` for simulation. The [real-arm launch](../stararm_moveit_config/launch/move_group_rviz.launch.py) overrides the hand controller to `GripperCommand`, `action_ns=gripper_cmd`, and `command_joint=joint7_left`, matching the [real bridge](../stararm_driver/stararm_driver/stararm_controller.py) at `/hand_controller/gripper_cmd`. This resolves the configuration mismatch in source; gripper direction, range, and execution still require a bench test. A successful virtual test does not establish physical acceptance.

**Success:** feedback matches the real pose and the arm executes the reviewed small trajectory in the intended direction. Real gripper acceptance is a separate pending check.

**Exit or switch modes:** finish the movement, stop target publishers and MoveIt, then stop the driver. Support the arm before removing servo power. Do not immediately switch to an unlocked mode while the arm is unsupported.

<a id="gazebo"></a>
<a id="page-section-5"></a>

## Gazebo: physics simulation

**Goal:** execute a planned movement in a physics simulation. This repository uses **Gazebo Classic** (`gazebo_ros` / `gazebo_ros2_control`), not the newer `ros_gz` integration. Use the Humble environment above and stop real hardware and the standalone MoveIt demo.

Install the additional dependencies and rebuild if necessary:

```bash
sudo apt install gazebo ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control
colcon build
```

**Every new terminal:** enter the workspace and load the current workspace environment.

```bash
source install/setup.bash
```

```bash
ros2 launch stararm_moveit_config gazebo_demo.launch.py
```

This single launch already includes Gazebo, robot spawning, controllers, MoveIt and RViz. **Do not also launch `stararm102_gazebo.launch.py` in another terminal.** The standalone Gazebo launch is an alternative for inspecting simulation alone.

1. Wait for the model to spawn and the controllers to load. If the simulation is paused, start it in Gazebo.
2. In another sourced terminal, inspect controllers and simulation time:

   ```bash
   ros2 control list_controllers
   ros2 topic echo /clock --once
   ```

   Expected output — all three controllers report `active`, and the simulation clock advances:

   ```text
   joint_state_broadcaster/JointStateBroadcaster          active
   arm_controller          joint_trajectory_controller/JointTrajectoryController  active
   hand_controller         joint_trajectory_controller/JointTrajectoryController  active
   clock:
     sec: 106
     nanosec: 200000000
   ```

   The broadcaster publishes joint feedback; the two trajectory controllers execute planned arm and gripper motion. If any controller is `inactive`, or `/clock` stays at zero, the simulation is paused or the controllers have not finished loading.

3. Select `arm` in RViz, choose a small target, plan and execute.

The running demo should look like these screenshots:

<p align="center">
  <img src="virtual-arm-demo-1.png" alt="MoveIt virtual arm demo in RViz" width="720"><br>
  <em>Virtual arm demo in RViz</em>
</p>

<p align="center">
  <img src="gazebo-demo-2.png" alt="Gazebo demo view 2" width="720"><br>
  <em>Gazebo demo view 2</em>
</p>

<p align="center">
  <img src="gazebo-demo-3.png" alt="Gazebo demo view 3" width="720"><br>
  <em>Gazebo demo view 3</em>
</p>

**Success:** Gazebo and RViz show corresponding movement, controllers are active, and simulation time advances. Dynamics and contact results depend on the model's inertias, collision geometry and physics settings; they are not a physical validation of the arm.

**Exit:** stop the combined launch with `Ctrl+C`, then confirm its Gazebo and controller processes have exited before restarting. Closing the Gazebo window alone may leave the server running.

<a id="teaching"></a>

## Teaching and trajectory replay

**Goal:** guide a 102-FL by hand, save the motion and replay it. This is torque-unlocked teaching, not gravity compensation. Support the arm throughout; do not force the joints.

The recorder converts `/joint_states` into `stararm_msgs/msg/SetAngle` commands and stores them in a ROS bag on `set_angle_topic`. It does not record a LeRobot image/action dataset or train a policy. Replay repeats commands and does not adapt to moved objects or re-plan around obstacles.

### Unlock and record

Stop normal control, Gazebo, virtual joint-state publishers and any programs sending targets. Configure the FL port as in [real-arm setup](#real-arm). Support the arm before starting terminal 1.

**Every new terminal:** enter the workspace and load the current workspace environment.

```bash
source install/setup.bash
```

```bash
ros2 run stararm_driver driver --ros-args -p lock:=disable
```

`lock=disable` skips the initial position command and releases torque, but startup still resets multi-turn counts. It does not block incoming motion commands: keep other publishers stopped.

Terminal 2 — confirm live feedback and start a new recording path, relative to this workspace:

```bash
ros2 topic echo /joint_states --once
ros2 run stararm_bag_recorder bag_recorder --ros-args -p dataset:=bag/fl-teaching-001
```

Press **Enter** to start. Slowly guide a short, unobstructed motion and include the gripper only if its mapping has been checked. Press **Enter** again to stop and wait for the saved-message count. Note the start pose, object placement, hardware setup and repository version with the recording.

### Inspect before replay

Stop the teaching driver while supporting the arm, then inspect the saved bag:

```bash
ros2 bag info ./bag/fl-teaching-001
```

**Recording success:** the bag contains `set_angle_topic` with type `stararm_msgs/msg/SetAngle`, a nonzero message count and a duration consistent with your demonstration. This confirms saved commands, not their physical correctness. Keep the entire bag directory and use a new name for the next recording.

### Replay on the arm

Restore the matching reference pose before reconnecting, then prepare the recorded start pose and clear the path. The normal driver issues initial targets on startup; plan this transition before enabling it. Stop MoveIt target execution and all other command publishers.

Terminal 1 — normal driver:

```bash
ros2 run stararm_driver driver
```

Terminal 2 — replay once after the startup motion has finished:

```bash
ros2 bag play ./bag/fl-teaching-001
```

**Replay success:** the intended joint directions and motion sequence repeat without jumps. This bridge adds command timing adjustments, so do not assume exact time or path reproduction; measure the result on hardware. Start with a short recording, not continuous looping.

**Exit:** stop bag playback, then stop the driver. A command already sent can continue after playback stops; `Ctrl+C` is not a hardware emergency stop. Support the arm before cutting servo power.

<a id="interfaces"></a>
<a id="page-section-4"></a>

## Programming and interfaces

<a id="teleoperation-preview"></a>
### Leader–follower simulation preview

Launch the virtual leader controls and the Star Arm FL follower preview in
separate terminals:

```bash
ros2 launch stararm_ros leader_sim.launch.py
ros2 launch stararm_ros follower_sim.launch.py use_rviz:=true
```

The leader launch opens a separate RViz window; set `use_rviz:=false` to disable
it. The sliders use the FL URDF as a stand-in, not a validated LD model,
and publish `/stararm_sim/leader/joint_states`. The FL follower uses the same
model and copies joints and gripper to `/stararm_sim/follower/joint_states`,
clamped to its URDF limits.

For a B601-RS follower preview, install the reBotArm stack and instead run:

```bash
ros2 launch rebotarm_bringup follower_sim.launch.py
```

The RS preview publishes `/rebotarm_sim/follower/joint_states`. Its uncalibrated
mapping reverses joint 2 across its range, negates joint 3, and scales the
leader gripper to both RS fingers. Both followers can run at the same time.
These are visualizations, not validated mappings or physics simulations. They
do not check self-collisions or send hardware commands.

To display a physical 102-LD leader in the virtual twin and drive either
preview, install the serial SDK described above, then launch in separate
terminals (substitute the actual serial device):

```bash
ros2 launch stararm_ros leader.launch.py enable_hardware:=true port:=/dev/ttyUSB0
ros2 launch stararm_ros leader_sim.launch.py use_hardware_teleop:=true
ros2 launch rebotarm_bringup follower_sim.launch.py
```

Use the Star Arm follower launch instead of the last command for an FL preview.
The leader reader publishes `/stararm/leader/joint_states` and only reads the
bus; it does not unlock, reset or command the leader. Its raw joint values,
units and reference pose are **not hardware validated**. The twin relays this
feedback to the simulation topic and disables the sliders and simulated joint
publisher. Do not start another source on that topic. Without the twin, either
follower preview can subscribe directly using
`leader_topic:=/stararm/leader/joint_states`.

The physical `leader.launch.py` reads its defaults from
`stararm_ros/config/leader_follower.yaml`; the current file enables read-only
feedback on `/dev/ttyUSB0`. Check the port or set `enable_hardware:=false`
before launching if needed. The
`follower.launch.py` files in `stararm_ros` and `rebotarm_bringup` are
fail-closed placeholders: enabling them reports an error and does not connect.

Actual ROS teleoperation for LD → B601-RS or Star Arm FL is not implemented.
It requires validated leader feedback, calibrated mappings and gripper units,
continuous follower control, and tested timeout/stop behavior. The separate
direct-Python or LeRobot workflows are unaffected.

Start with the virtual MoveIt environment. The same examples can command hardware if the real driver is running; review the target poses before switching to real execution.

### Read state and pose

Joint feedback from the active driver is available without running the pose examples:

```bash
ros2 topic echo /joint_states --once
```

With MoveIt running, start the pose reader in another terminal:

```bash
ros2 launch stararm_ros tools.launch.py enable_motion:=false
```

In a further sourced terminal, inspect its pose output:

```bash
ros2 topic echo /real_position_orientation --once
```

For periodic console output, launch with `log_pose:=true`. Gripper status on
`/real_gripper_command` uses the existing open/close heuristic, which has not
been validated against the physical gripper.

The launch defaults to `enable_motion:=false`. Set any of `enable_pose_monitoring`,
`enable_gripper_monitoring`, `enable_pose_commands`, or `enable_gripper_commands`
to `false` to disable that function. `enable_motion:=false` disables both command
functions regardless of their individual settings. These are startup options.
They do not control the separate direct-Python leader–follower teleoperation,
other control paths, or driver startup motion.

### Publish a reviewed target sequence

Inspect [topic_publisher.cpp](../stararm_tools/src/topic_publisher.cpp). It cycles through hard-coded pose and gripper targets every six seconds; it is not a one-shot example. Adjust targets to the task and rebuild. Stop the monitoring-only tools node, then enable motion and start the publisher in a separate terminal:

```bash
ros2 launch stararm_ros tools.launch.py enable_motion:=true
```

```bash
ros2 run stararm_tools topic_publisher
```

Run only one tools node at a time. With motion enabled, incoming pose targets are executed
and gripper commands reach the driver directly, bypassing MoveIt collision
planning. Check the [real-gripper interface and pending validation](#real-arm)
before using gripper commands on hardware.

**Success:** the reader reports a pose matching the model, targets are received, and each intended plan completes. A published message alone is not proof of execution. Stop the target publisher first, then the example nodes and the selected MoveIt mode.

### Interface reference

These names describe the current code under its default namespace. Inspect the running graph before integrating another application.

| Interface | Type | Meaning |
| --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | Joint feedback; revolute positions in radians |
| `/set_angle_topic` | `stararm_msgs/msg/SetAngle` | Low-level servo targets; degrees and time in milliseconds |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Real arm trajectory bridge |
| `/hand_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | Real bridge endpoint; selected by the real-arm launch override |
| `/real_position_orientation` | `geometry_msgs/msg/Pose` | Pose-reader output; position and quaternion |
| `/position_orientation_topic` | `geometry_msgs/msg/Pose` | Target for the pose-write example |
| `/gripper_command_topic` | `stararm_msgs/msg/GripperCommand` | `open` / `close` target for the pose-write example |

`set_angle_topic` directly reaches the driver; it does not pass through MoveIt collision planning. Do not infer gravity compensation, an emergency-stop service, or multi-arm support from another robot's API.

<a id="troubleshooting"></a>

## Troubleshooting

| Symptom | Check first |
| --- | --- |
| Package or command not found | Build result, working directory and both environment setup files |
| Serial port missing, denied or busy | Actual device path, [permissions](https://github.com/servodevelop/Star-Arm-102/blob/main/docs/getting-started.md#identify-serial-ports), other serial programs |
| RViz model missing or pose incorrect | `robot_description`, TF, fixed frame and the source of `/joint_states` |
| Plan fails | Reachable target, orientation, current state, joint limits and planning-scene collisions |
| Plan succeeds but the real arm does not move | Driver logs, feedback, action names and controller connection; for the gripper, check the real-arm launch override above |
| Gazebo starts twice or controllers fail | Use only the combined launch, check old processes and Classic dependencies |
| Simulation is static or state becomes stale | Simulation pause state, `/clock`, active controllers and `use_sim_time` |
| Bag is empty | Live `/joint_states`, recognized joint names, Enter to start, saved-message count |
| Replay differs from the demonstration | Initial pose, zero reference, joint mapping, driver timing and competing target publishers |
| RViz flickers or scales incorrectly | Try the environment setting below before reopening RViz |

```bash
export QT_AUTO_SCREEN_SCALE_FACTOR=0
```

Report your OS, ROS distribution, repository commit, launch commands and complete error using the [troubleshooting guide](https://github.com/servodevelop/Star-Arm-102/blob/main/docs/troubleshooting.md). For a build failure, include the first failed package and its error; for motion problems, include the active mode and hardware revision.

<a id="workspace"></a>
<a id="page-section-6"></a>

## Packages and configuration

| Resource | Purpose |
| --- | --- |
| [stararm_driver](../stararm_driver/stararm_driver/stararm_driver.py) / [stararm_msgs](../stararm_msgs/) | Serial communication, joint mapping and custom messages |
| [stararm_description](../stararm_description/) | URDF and geometry |
| [controller](../stararm_driver/stararm_driver/stararm_controller.py) | Bridge from actions to servo commands |
| [stararm_moveit_config](../stararm_moveit_config/) | MoveIt launches and configuration |
| [stararm_gazebo](../stararm_gazebo/) | Gazebo Classic models and launches |
| [stararm_bag_recorder](../stararm_bag_recorder/) | Convert feedback to recorded command trajectories |
| [stararm_tools](../stararm_tools/) | Pose reading and motion examples |
| [SRDF](../stararm_moveit_config/config/stararm102_description.srdf) | Planning groups, named states and collision exclusions |
| [joint_limits.yaml](../stararm_moveit_config/config/joint_limits.yaml) / [kinematics.yaml](../stararm_moveit_config/config/kinematics.yaml) | Planning limits and inverse-kinematics solver |
| [moveit_controllers.yaml](../stararm_moveit_config/config/moveit_controllers.yaml) | MoveIt action endpoint configuration |
| [ros2_controllers.yaml](../stararm_moveit_config/config/ros2_controllers.yaml) | ros2_control controllers for the mock setup |

Rebuild after changing source or installed configuration, then load the workspace again. Record the configuration used with each hardware test.
