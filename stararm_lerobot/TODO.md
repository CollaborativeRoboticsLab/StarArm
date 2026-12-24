# LeRobot recording follow-up

- [ ] Define and record a validated follower action representation, including
  gripper commands and the mapping/calibration version used for each episode.
- [ ] Record the reBot raw gripper motor state alongside joint observations.
- [ ] Validate source-clock synchronization and sampling rates with real
  cameras and both supported follower types.
- [ ] Add dataset and policy-training interoperability tests once action
  semantics and hardware mappings have been validated.
- [ ] Add dataset resume and multiple-episode support without overwriting
  existing recordings.
- [ ] Validate the complete recording workflow on hardware; keep physical
  follower control disabled until its mapping and stop behavior are validated.
