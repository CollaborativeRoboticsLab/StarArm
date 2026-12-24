# StarArm leader and follower launches

The [quick start](../README.md) covers the 102-LD and B601-RS hardware
sequence. These launch files read the named `ros__parameters` sections of
[leader_follower.yaml](../stararm_ros/config/leader_follower.yaml) as launch
defaults, not live node parameters. Use `config:=/path/to/leader_follower.yaml`
to select another ROS parameter file; explicit launch arguments take
precedence.

## Physical leader

```bash
ros2 launch stararm_ros leader.launch.py enable_hardware:=true port:=/dev/ttyUSB0
```

The reader only publishes feedback; it does not unlock, reset or command the
leader. Its current configured defaults are `enable_hardware: true` and
`port: /dev/ttyUSB0`. Check your configuration and device before starting it;
use `enable_hardware:=false` to disable the reader.

## Simulation and follower

```bash
ros2 launch stararm_ros leader_sim.launch.py
ros2 launch stararm_ros follower_sim.launch.py
```

| Launch | Argument | Default | Description |
|---|---|---|---|
| `leader_sim.launch.py` | `use_gui` | `true` | Use sliders for the virtual leader |
| `leader_sim.launch.py` | `use_rviz` | `true` | Open the leader RViz window |
| `leader_sim.launch.py` | `use_hardware_teleop` | `false` | Relay physical leader feedback instead of using sliders |
| `follower_sim.launch.py` | `visualize` | `true` | Publish the FL model and transforms |
| `follower_sim.launch.py` | `use_rviz` | `true` | Open the follower RViz window |
| `follower_sim.launch.py` | `leader_topic` | `/stararm_sim/leader/joint_states` | Leader feedback input |

Use `leader_topic:=/stararm/leader/joint_states` for direct physical-leader
input, or start `leader_sim.launch.py use_hardware_teleop:=true` to relay it
through the virtual leader. The previews use uncalibrated mappings, do not
check collisions and do not control hardware. See the [simulation guide](README.md#teleoperation-preview)
for the B601-RS preview.

`follower.launch.py` is a disabled StarArm FL placeholder.
`enable_hardware:=true` reports an error; physical follower control is not
implemented.

## Tools

```bash
ros2 launch stararm_ros tools.launch.py
```

The `tools` section of the same configuration file provides these defaults:

| Argument | Default | Description |
|---|---|---|
| `enable_motion` | `false` | Enable selected pose and gripper commands |
| `enable_pose_monitoring` | `true` | Publish the current pose |
| `enable_gripper_monitoring` | `true` | Publish gripper status |
| `enable_pose_commands` | `true` | Accept pose commands when motion is enabled |
| `enable_gripper_commands` | `true` | Accept gripper commands when motion is enabled |
| `log_pose` | `false` | Log the current pose |

The tools are not needed for calibration or leader–follower previews. With
motion enabled, commands can reach hardware; see the [tools guide](README.md#read-state-and-pose).
