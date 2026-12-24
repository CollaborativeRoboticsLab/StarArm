# StarArm mapping capture

This package provides an rqt alignment window and a separate two-position
terminal capture tool. Both only subscribe to ROS feedback;
neither commands motors, unlocks joints, changes servo origins, or writes
hardware calibration. The existing physical follower launches remain disabled.

**Captured mappings are unvalidated measurements, not safe motion limits.**
The two points do not establish linearity, collision clearance, a safe range,
or an emergency stop. No existing follower controller uses the resulting file.
Physical use requires independent calibration, command mapping, safety checks,
and hardware validation.

## Configure

Build and source the StarArm workspace. For a reBot follower, also build and
source `rebotarm_msgs` from the reBotArm workspace; it is only required for the
reBot raw gripper message. Start the relevant feedback publishers separately.
This tool does not launch them. **The reBot hardware driver can move the arm
on startup**; review its bringup behavior before starting it.

Edit [capture.yaml](config/capture.yaml):

- Set distinct `leader.id` and `follower.id` values.
- Set the actual topics and paired joint names in matching order.
- For a reBot follower, use `follower.type: rebotarm` and its raw
  `rebotarm_msgs/msg/JointMotorState` `follower.gripper_topic` and joint name.
- For a StarArm follower, use `follower.type: stararm`, set `follower.joint_states_topic`
  and set `follower.gripper_joint` to its actual `JointState` name (typically
  `joint7_left`). The separate gripper topic is not used.
- Choose a **new** `output_file` under [calibrations/](calibrations/). The
  default relative path assumes commands are run from the colcon workspace
  root. Existing files are never overwritten.

The YAML groups parameters under `leader` and `follower`; ROS exposes them as
dotted names such as `leader.id` and `leader.joint_states_topic`. The saved
mapping format is unchanged.

This repository may reside in a devcontainer's writable layer rather than a
host mount. Save calibration files and other checkout changes outside the
container before rebuilding it.

## Source profiles and reference preparation

The ROS parameter files [stararm_102ld.yaml](config/stararm_102ld.yaml) and
[rebotarm_601rs.yaml](config/rebotarm_601rs.yaml) record the ranges and motor
IDs from the pinned 102 leader and B601-RS LeRobot plugins. The optional
[pairing profile](../stararm_ros/config/mapping_stararm102LD_rebot601rs.yaml)
records their direction/scale values. YAML keeps the data inspectable and
editable without depending on the Python plugins; the calibration tools do
not load the plugins. These source profiles describe plugin coordinates, not
validated mechanical limits, and are not enforced by the ROS driver or this
package. They must not be used as hardware safety limits. The values have not
been validated for this 102-LD and B601-RS pair.

The [102-LD hardware BOM](https://github.com/CollaborativeRoboticsLab/StarArm-dev/blob/aa956945e200bcd037cbddb11a079143a29ebea3/hardware/102-ld/README.md#bill-of-materials)
lists RA8-U01H-M servos and a handle rest. The upstream
[102-HD and B601-RS pairing guide](https://github.com/CollaborativeRoboticsLab/StarArm-dev/blob/aa956945e200bcd037cbddb11a079143a29ebea3/python-sdk/102-hd-to-b601-rs/README.md)
calls for each arm to be calibrated separately using its factory zero
reference marks, with the gripper fully closed; it is an HD guide and does not
verify the LD zero procedure. The upstream
[LD assembly guidance](https://github.com/CollaborativeRoboticsLab/StarArm-dev/blob/aa956945e200bcd037cbddb11a079143a29ebea3/docs/diy-assembly/README.md#zero-calibration)
says its reference-pose images and zero-setting procedure are not yet available.
Confirm the procedure for your hardware revision with the manufacturer before
writing a hardware zero. If the marks or assembly orientation cannot be
confirmed, resolve that before writing a hardware zero.
Do not force joints against hard stops. This ROS package only reads feedback:
it does not establish a hardware zero or invoke the upstream calibration.
Preserve any existing per-device calibrations before using an external
calibration procedure.

Once appropriate reference calibration is established, the upstream guide
calls for checking small, individual joint movements and the gripper before
using teleoperation. Keep the follower supported and its workspace clear,
and stop if movement is mismatched, offset or discontinuous. A safe-home pose
alone does not establish matching origins or directions between the arms.

## Live rqt alignment

The window displays leader angle, mapped leader, follower feedback and their
signed difference for every joint. The centered sliders are **indicators**:
they follow feedback and cannot command the arm. Move the leader manually while
observing the actual arms. Arm values and deltas are in degrees. For a reBot,
the gripper comparison uses raw motor-position units, not degrees.

The `stararm_calibration_gui.ros__parameters` section of
[capture.yaml](config/capture.yaml) supplies the seven scales and offsets in
joint order. The included numbers reproduce the existing **uncalibrated
simulation preview**, including an RS gripper example; they are not validated
for either physical arm. URDF and MoveIt provide model limits and joint axes,
and the driver provides its configured gripper limits, but none proves the
leader-to-follower zero, direction or mechanical correspondence. Check and
replace those values for the actual arms before relying on the comparison.
For StarArm FL or reBot DM, the gripper preview values in particular must be
changed. `arm_tolerance_deg` defaults to 1 degree; `gripper_tolerance` is
in native motor units for reBot or degrees for StarArm. Indicator ranges only
affect display; exact deltas remain visible outside the range.

After building and sourcing both the ROS and workspace environments:

```bash
cd ~/colcon_ws
rqt --force-discover --standalone stararm_calibration.rqt_calibration.CalibrationPlugin \
  --args --config src/StarArm/stararm_calibration/config/capture.yaml
```

For an **opt-in, unverified 102-LD → B601-RS preview**, add:

```bash
rqt --force-discover --standalone stararm_calibration.rqt_calibration.CalibrationPlugin \
  --args --config src/StarArm/stararm_calibration/config/capture.yaml \
  --mapping src/StarArm/stararm_ros/config/mapping_stararm102LD_rebot601rs.yaml
```

The pairing profile assumes leader and follower motor readings in radians and
corresponding calibrated origins. Its zero offsets are assumptions, not
measured calibrations. Its scales come from the LeRobot follower plugin,
which clips commands in motor degrees; this GUI does not clip the comparison.
The leader plugin also unwraps and clamps its readings, while the ROS leader
reader publishes raw servo feedback. Verify zeros, signs, units, ranges and
gripper conversion on the actual devices before relying on the display.
The GUI checks that follower type and joint ordering match the profile and
rejects incompatible configurations. The source mapping is not used by any
hardware controller; saved alignments remain `hardware_validated: false`.

Or start `rqt` and select **Robot Tools → StarArm Calibration**; in that case
the installed configuration is used. Rebuild after editing the source
configuration, or use the command above with an edited ROS parameter file.

Each joint is marked as within tolerance immediately, with no hold timer.
Feedback must still be fresh, timestamped and synchronized; missing or stale
feedback makes that joint unavailable and prevents saving. After all joints
match, physically check the pose, directions and gripper conversion, check the
confirmation box, and select **Save unvalidated alignment**. The output
records the input scales, candidate comparison offsets, captured readings,
and offsets calculated at that one pose. A single pose does **not** validate
direction, scale, linearity or safe motion; nothing consumes the file for
hardware control.

## Two-position terminal capture

The terminal tool captures two corresponding feedback positions per joint and
fits an affine mapping: `follower = scale * leader + offset`.

```bash
cd ~/colcon_ws
ros2 run stararm_calibration capture --ros-args \
  --params-file src/StarArm/stararm_calibration/config/capture.yaml
```

For each paired joint, arrange the leader and follower at a corresponding
reference position and press Enter; repeat at a distinct second position.
Both devices must already publish feedback and share a ROS clock. Keep within
the equipment's verified operating limits and follow its safety procedures.
The tool waits for new messages after each Enter, rejects stale, mismatched,
missing or non-finite feedback, and rejects reference pairs with insufficient
span. The thresholds are configurable in the ROS parameter file. Review the
displayed coefficients and type `SAVE` to write the file.

Ctrl-C or closed input aborts the capture. A new output file is created only
after all pairs have been captured; incomplete results are not saved.
The resulting ROS parameter YAML records joint names, both measurements,
source timestamps, coefficients, device IDs, and `hardware_validated: false`.
Joint-state angles use radians. The reBot raw gripper is stored in its native
motor-position units, not as the visual finger position. A raw gripper status
code is stored for each gripper sample; `-1` means no status was available
from the `JointState` stream.
