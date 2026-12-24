# Star Arm 102 ROS 2

ROS 2 packages for Star Arm 102 visualization, motion planning, simulation, and control.

All StarArm packages build on ROS 2 Jazzy with `rebotarm_bringup` available.
Hardware and Gazebo operation on Jazzy remain unvalidated.

Launch robot bringup from `stararm_ros`; MoveIt configuration remains in
`stararm_moveit_config`. 

| Package | Description |
|---------|-------------|
| `stararm_ros` | Robot bringup and control |
| `stararm_moveit_config` | MoveIt configuration for Star Arm 102 |
| `stararm_tools` | Monitoring and utility tools |
| `stararm_lerobot` | Observation-only LeRobot dataset recording |
| `stararm_bag_recorder` | Raw ROS bag recording and legacy joint recording |
| `stararm_calibration` | Read-only interactive leader/follower mapping capture |

## Leader Mode with ROS2

The physical leader reader is disabled by default. To enable read-only feedback,
provide the actual serial port:

```bash
ros2 launch stararm_ros leader.launch.py enable_hardware:=true port:=YOUR_LEADER_PORT
```

The reader does not unlock or command the arm; physical feedback is unvalidated.
For a simulated leader with sliders and RViz:

```bash
ros2 launch stararm_ros leader_sim.launch.py
```

Leader launch arguments:

| Launch | Argument | Default | Description |
|--------|----------|---------|-------------|
| Both | `config` | `config/leader_follower.yaml` | YAML defaults for leader and simulation launches |
| `leader.launch.py` | `enable_hardware` | `false` | Enable the read-only serial reader |
| `leader.launch.py` | `port` | empty | Leader serial device; required when enabled |
| `leader_sim.launch.py` | `use_gui` | `true` | Use sliders; `false` uses a non-GUI joint publisher |
| `leader_sim.launch.py` | `use_rviz` | `true` | Open the leader RViz window |
| `leader_sim.launch.py` | `use_hardware_teleop` | `false` | Relay physical feedback instead of using sliders |

For a physical-leader preview, start `leader.launch.py` as above, then
`leader_sim.launch.py use_hardware_teleop:=true` and a simulated follower.

## Follower Mode with ROS2

> Note: This follower section is intended for a Star Arm 102 FL model.

The physical follower launch is a disabled placeholder, not a follower controller:

```bash
ros2 launch stararm_ros follower.launch.py
```

`enable_hardware:=true` currently reports an error. For a simulation-only follower:

```bash
ros2 launch stararm_ros follower_sim.launch.py
```

| Launch | Argument | Default | Description |
|--------|----------|---------|-------------|
| Both | `config` | `config/leader_follower.yaml` | YAML defaults for follower launches |
| `follower.launch.py` | `enable_hardware` | `false` | Hardware follower is not implemented |
| `follower_sim.launch.py` | `visualize` | `true` | Publish the FL model and transforms |
| `follower_sim.launch.py` | `use_rviz` | `true` | Open the follower RViz window |
| `follower_sim.launch.py` | `leader_topic` | `/stararm_sim/leader/joint_states` | Input joint states |

For direct physical leader input, set `leader_topic:=/stararm/leader/joint_states`.
The preview uses an uncalibrated mapping and does not check collisions.
Leader and follower launch defaults are in
[leader_follower.yaml](stararm_ros/config/leader_follower.yaml). Pass
`config:=/path/to/leader_follower.yaml` to select another file. Explicit launch
arguments override the corresponding YAML values. The launch files read their
named `ros__parameters` sections as launch defaults; they are not live node
parameters. Enabling physical follower control still fails closed.

For a read-only rqt joint comparison or interactive mapping measurements, see
the [calibration guide](stararm_calibration/README.md). Captured mappings are
not validated for hardware control and are not used by the follower launches.

## Data recording

For observation-only LeRobot episodes, configure
[lerobot.yaml](stararm_lerobot/config/lerobot.yaml) and follow the
[recorder guide](stararm_lerobot/README.md). Camera labels distinguish the two
views. The dataset contains no actions and is not ready for action-policy training.

For raw, asynchronous ROS messages, configure
[rosbag.yaml](stararm_bag_recorder/config/rosbag.yaml) with a new output path
and actual topic names, then run:

```bash
ros2 launch stararm_bag_recorder record.launch.py config:=/path/to/rosbag.yaml
```

This records leader and follower joint states, the reBot raw gripper state,
and two image topics from startup until Ctrl-C. It does not start hardware.
Verify available streams and `ros2 bag info`: the bag recorder can record
without every configured publisher being present. Camera labels and topic
names are saved in bag custom metadata when supported (Jazzy); older rosbag
versions such as Humble use an adjacent `<output>.sources.yaml` sidecar.
Keep that sidecar with the bag. The legacy `bag_recorder` executable is
separate and writes converted StarArm joint commands instead of these raw topics.
The `rosbag2_recorder.ros__parameters` section is read by the launch file and
converted into recorder CLI options; these are not live rosbag node parameters.

## Tools start

Start the tools system by launching the tools node:

```bash
ros2 launch stararm_ros tools.launch.py
```

The tools launch is monitoring-only by default. Set `enable_motion:=true` to accept motion commands.
It is not needed for leader–follower previews.

| Argument | Default | Description |
|----------|---------|-------------|
| `enable_motion` | `false` | Enable the selected pose and gripper command functions |
| `enable_pose_monitoring` | `true` | Publish the current pose |
| `enable_gripper_monitoring` | `true` | Publish gripper status |
| `enable_pose_commands` | `true` | Accept pose commands when motion is enabled |
| `enable_gripper_commands` | `true` | Accept gripper commands when motion is enabled |
| `log_pose` | `false` | Log the current pose |

For a simulation-only leader/follower preview, see the [teleoperation preview guide](docs/README.md#teleoperation-preview).

## Documentation

- [English guide](docs/README.md)
- [中文指南](docs/README.zh.md)
- [Installation and build](docs/README.md#install)
- [Virtual arm in RViz](docs/README.md#virtual-arm)
- [Real arm](docs/README.md#real-arm)
- [Gazebo simulation](docs/README.md#gazebo)

The virtual demo uses mock hardware. Physical-arm operation and simulation still require validation; read the guide and safety notes before connecting hardware.