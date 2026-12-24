# Star Arm 102 ROS 2

ROS 2 packages for Star Arm visualization, calibration, simulation and
recording. This quick start uses a 102-LD leader and a reBot B601-RS follower.

**Physical ROS leader–follower control is not implemented.** The calibration
mapping and simulation previews are unvalidated and do not command the
physical follower.

## 1. Prepare

Use the reBotArm Jazzy devcontainer with both ROS stacks available. Build the
workspace and source it in each terminal:

```bash
cd ~/colcon_ws
colcon build
source install/setup.bash
```

Confirm the arms' existing hardware-zero calibration and safe-home procedure
before enabling the follower. Secure and support the arms, clear the workspace
and have an accessible stop. The calibration GUI does not set hardware zeros.

The StarArm checkout may be in the container's writable layer. Save or push
its changes and calibration files before rebuilding the container.

## 2. Start the leader

Confirm the serial device and review [leader_follower.yaml](stararm_ros/config/leader_follower.yaml).
The reader only publishes feedback; it does not command or zero the leader.

```bash
ros2 launch stararm_ros leader.launch.py enable_hardware:=true port:=/dev/ttyUSB0
```

Replace the port with your device. See [leader and follower launch options](docs/leader_follower.md).

## 3. Start the B601-RS follower

The RS adapter uses SocketCAN. Check `can0` and bring it up at 1 Mbps if it is
down. The container shares the host network, so this also changes the host.

```bash
ip -details link show can0
sudo ip link set can0 up type can bitrate 1000000
```

**This next command moves real hardware:** startup enables the arm, closes the
gripper and moves to safe home. Shutdown also homes and disables it by default.
Start it only when these motions are safe:

```bash
ros2 launch rebotarm_bringup bringup.launch.py model:=rs channel:=can0
```

See the [reBotArm hardware guide](https://github.com/CollaborativeRoboticsLab/reBotArm/blob/main/docs/README.md#quick-start).
The StarArm `follower.launch.py` is an FL placeholder, not the RS driver.

## 4. Check connectivity

In another sourced terminal, confirm each stream publishes:

```bash
ros2 topic echo --once /stararm/leader/joint_states
ros2 topic echo --once /rebotarm/joint_states
ros2 topic echo --once /rebotarm/gripper/state
ros2 run rqt_graph rqt_graph
```

Use rqt graph's node-and-topic view to inspect publishers and subscribers;
the calibration subscriptions appear after starting the GUI. A topic or graph
connection alone does not validate readings or calibration.

The devcontainer definition includes `rqt_graph`. Existing containers created
before that addition need the ROS `rqt-graph` package or a rebuild.

## 5. Calibrate the pairing

In [capture.yaml](stararm_calibration/config/capture.yaml), set distinct
device IDs, the actual topics and a new output filename. Then launch the
read-only alignment window from the workspace root:

```bash
cd ~/colcon_ws
rqt --force-discover --standalone stararm_calibration.rqt_calibration.CalibrationPlugin \
  --args --config src/StarArm/stararm_calibration/config/capture.yaml \
  --mapping src/StarArm/stararm_ros/config/mapping_stararm102LD_rebot601rs.yaml
```

The sliders display feedback; they do not move either arm. The mapping is a
candidate, not validated for this pair. Physically check the pose, signs and
gripper conversion before saving; the resulting file remains unvalidated and
is not used for hardware control. See the [calibration guide](stararm_calibration/README.md)
for reference preparation, limitations and the two-position capture tool.

## Other commands

```bash
# Separate simulation windows; neither commands hardware
ros2 launch stararm_ros leader_sim.launch.py
ros2 launch stararm_ros follower_sim.launch.py

# Monitoring-only tools by default
ros2 launch stararm_ros tools.launch.py

# Raw recording; configure a new output and the actual topics first
ros2 launch stararm_bag_recorder record.launch.py config:=/path/to/rosbag.yaml
```

- [Launch options](docs/leader_follower.md) and [simulation preview guide](docs/README.md#teleoperation-preview)
- [Raw bag recording](docs/recording.md) and [LeRobot observation recording](stararm_lerobot/README.md)
- [Full guide](docs/README.md), [中文指南](docs/README.zh.md) and [package list](docs/README.md#workspace)

## Packages

| Package | Purpose |
|---|---|
| [stararm_bag_recorder](stararm_bag_recorder/) | Raw ROS bag recording and legacy joint recording |
| [stararm_calibration](stararm_calibration/) | Read-only leader–follower alignment and mapping capture |
| [stararm_description](stararm_description/) | Robot models, meshes and visualization resources |
| [stararm_driver](stararm_driver/) | StarArm hardware driver and read-only leader feedback |
| [stararm_gazebo](stararm_gazebo/) | Gazebo Classic simulation; not supported by the Jazzy devcontainer |
| [stararm_lerobot](stararm_lerobot/) | Observation-only LeRobot dataset recording |
| [stararm_moveit_config](stararm_moveit_config/) | MoveIt planning and visualization configuration |
| [stararm_msgs](stararm_msgs/) | Custom ROS message and service interfaces |
| [stararm_ros](stararm_ros/) | Bringup, leader and follower launch files |
| [stararm_tools](stararm_tools/) | Monitoring, command tools and simulation previews |
