# StarArm LeRobot observations

This package records one observation-only LeRobot 0.4.1 episode per run.
It subscribes to leader and follower `sensor_msgs/msg/JointState` and two
`sensor_msgs/msg/Image` topics. It does not start either arm or send commands.
The installed Python environment must have `lerobot==0.4.1` and its dependencies;
the recorder has been tested with ROS 2 Jazzy. For example, install that version
in the Python environment used to build and run the ROS workspace:

```bash
python3 -m pip install 'lerobot==0.4.1'
```

Copy [lerobot.yaml](config/lerobot.yaml) to a writable location, set a **new**
`dataset_root`, the four real topic names, camera labels and task description,
then run:

```bash
ros2 launch stararm_lerobot record.launch.py config:=/path/to/lerobot.yaml
```

Recording starts automatically once all four streams are present. Ctrl-C saves
and finalizes the episode. Each run requires a new dataset directory. Nothing
is uploaded. Camera labels become feature names, for example
`observation.images.topview` and `observation.images.gripperview`, and topic
and label mappings are saved in `source_metadata.json`. Labels must be distinct
and contain only letters, digits and underscores, starting with a letter.

The `fps` default is 10; `max_age_s` defaults to 2.0 seconds. Each frame requires
a **new message** from each stream, received within `max_age_s`, and source
header timestamps no more than `max_age_s` apart. All sources must use a common
clock. Once recording starts, a missing new message, stale or mismatched
timestamp, malformed state, or unsupported image stops recording with an error
and saves prior frames. It does not fill gaps by repeating old messages. The
recorder waits for all streams before the first frame; use `ros2 topic hz` and
check camera startup if it stays waiting. The leader currently publishes at
20 Hz, so 60 Hz with this fresh-sample policy is not possible with that reader.
Processing and camera rates must also keep up with the configured FPS.

Source header timestamps in nanoseconds are stored for every frame under
`observation.source_timestamp_ns.*`; the standard LeRobot frame timestamps
are the nominal `frame_index / fps`. Joint names and ordering and image sizes
must remain stable. Position and any complete velocity and effort arrays
present in the first message are stored; the set of fields must remain stable.
Gripper joints are included when present in `JointState`. The separate reBot
raw gripper motor state is **not** included in this dataset; use the raw bag
recorder for that topic. Images support `rgb8`, `bgr8`, `rgba8`, `bgra8`
and `mono8` and are stored as RGB images.

There is deliberately **no `action` feature**. Leader feedback is uncalibrated
and is not evidence of commands executed by the follower. These episodes can be
loaded and inspected as LeRobot datasets but are not ready for action-policy
training. A validated command mapping and action recording are future work.
Physical leader/follower control has not been validated.

See [TODO.md](TODO.md) for the remaining recording work. The ROS recorder
does not require a LeRobot robot or teleoperator plugin. The reBotArm dev
container separately installs `lerobot-teleoperator-rebot-arm-102==1.0.1`
and `lerobot-robot-seeed-b601==1.0.5` for direct LeRobot workflows; they are
not the StarArm-FL plugins.
