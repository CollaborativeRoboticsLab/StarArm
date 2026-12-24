# Recording observations

## Raw ROS bag

Copy [rosbag.yaml](../stararm_bag_recorder/config/rosbag.yaml), set a new
output directory, the actual leader, follower, raw gripper and two camera
topics, and distinct camera labels. Then start recording:

```bash
ros2 launch stararm_bag_recorder record.launch.py config:=/path/to/rosbag.yaml
```

Recording starts immediately and does not start hardware. Stop it with
Ctrl-C. The recorder can run without every publisher being present; check the
streams and inspect the resulting bag:

```bash
ros2 bag info /path/to/bag
```

Camera topic and label mappings are stored as bag custom metadata when
supported; older rosbag versions use an adjacent `<output>.sources.yaml`
sidecar that must be kept with the bag. The older `bag_recorder` executable is
separate and writes converted StarArm joint commands instead of raw messages.

## LeRobot

The [LeRobot observation recorder](../stararm_lerobot/README.md) records
leader and follower joint states and two labeled camera streams. It does not
record actions; its datasets are not yet ready for action-policy training.
