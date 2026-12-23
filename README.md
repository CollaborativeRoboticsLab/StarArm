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

The tools launch is monitoring-only by default. Set `enable_motion:=true` to accept motion commands.

For a simulation-only leader/follower preview, see the [teleoperation preview guide](docs/README.md#teleoperation-preview).

## Documentation

- [English guide](docs/README.md)
- [中文指南](docs/README.zh.md)
- [Installation and build](docs/README.md#install)
- [Virtual arm in RViz](docs/README.md#virtual-arm)
- [Real arm](docs/README.md#real-arm)
- [Gazebo simulation](docs/README.md#gazebo)

The virtual demo uses mock hardware. Physical-arm operation and simulation still require validation; read the guide and safety notes before connecting hardware.