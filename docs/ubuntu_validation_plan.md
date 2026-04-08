# Ubuntu Validation Plan

## Goal

Validate the refactored active real-car runtime on Ubuntu 20.04 + ROS Noetic
before any further deep cleanup.

## Preconditions

- Ubuntu release is `20.04 (focal)`
- ROS Noetic is installed
- Linux-local workspace exists at `~/real-car-ws/chajian`
- custom ROS messages have been built successfully
- repository is available at:
  `/mnt/d/My_Research_data/programs/real-car/onsite-structured-test-master`

## Fastest Path

Prefer the existing smoke-test script first:

```bash
chmod +x /mnt/d/My_Research_data/programs/real-car/setup/run-minimal-ros-smoketest.sh
/mnt/d/My_Research_data/programs/real-car/setup/run-minimal-ros-smoketest.sh
```

## Manual Four-Terminal Validation

### Terminal 1

```bash
source /opt/ros/noetic/setup.bash
source ~/real-car-ws/chajian/devel/setup.bash
roscore
```

### Terminal 2

```bash
source /opt/ros/noetic/setup.bash
source ~/real-car-ws/chajian/devel/setup.bash
cd /mnt/d/My_Research_data/programs/real-car/onsite-structured-test-master
python3 demo/mock_inputs.py
```

### Terminal 3

```bash
source /opt/ros/noetic/setup.bash
source ~/real-car-ws/chajian/devel/setup.bash
cd /mnt/d/My_Research_data/programs/real-car/onsite-structured-test-master
export REAL_CAR_CONTROL_TOPIC=/debug/cicv_control_cmd
export REAL_CAR_LOCAL_PATH_TOPIC=/debug/Local_Path
export REAL_CAR_GLOBAL_PATH_TOPIC=/debug/Global_Path
python3 -u main.py
```

### Terminal 4

```bash
source /opt/ros/noetic/setup.bash
source ~/real-car-ws/chajian/devel/setup.bash
rosbag play /mnt/d/My_Research_data/programs/real-car/onsite-structured-test-master/2025-03-20-11-43-06.bag
```

### Real-time observation terminal

During bag replay, watch the control output in real time:

```bash
source /opt/ros/noetic/setup.bash
source ~/real-car-ws/chajian/devel/setup.bash
rostopic echo /debug/cicv_control_cmd
```

Do not wait until replay has ended and then use `echo -n 1`; that is a timing
mistake rather than a code verdict.

## Mandatory Checks

### Workspace checks

```bash
rosmsg show control_msgs/ControlCmd
rosmsg show perception_msgs/PerceptionLocalization
rosmsg show perception_msgs/PerceptionObjects
rosmsg show device_msgs/participantTrajectories
```

### Bag checks

```bash
rosbag info /mnt/d/My_Research_data/programs/real-car/onsite-structured-test-master/2025-03-20-11-43-06.bag
```

Expected limitation:

- this bag includes `/cicv_location`
- it does not fully provide all runtime inputs
- `demo/mock_inputs.py` is part of the current minimum integration path

## What Not To Use

Do not use `start.sh` as the authoritative Ubuntu launch method in its current
form, because it still contains historical hard-coded paths like:

- `/home/nvidia/jihousai/chajian/devel/setup.bash`
- `/home/nvidia/jihousai/onsite-structured-test-master/main.py`

## Pass Criteria

- `main.py` starts normally under Ubuntu
- ROS message packages resolve correctly
- bag replay + mock inputs drive the planner loop
- `/debug/cicv_control_cmd` emits messages during replay
- no new import/path breakage appears from the refactor

## If Validation Fails

Check in this order:

1. ROS environment sourcing
2. custom message workspace build status
3. topic names and debug topic overrides
4. map / trajectory path environment overrides
5. runtime traceback from `main.py`

## Recommended Evidence To Save

- terminal logs from the smoke test
- one captured `/debug/cicv_control_cmd` sample
- `rosbag info` output
- any traceback from `main.py`

## 2026-04-08 Result

The minimum Ubuntu validation path has now been executed successfully on local
`Ubuntu-20.04 + ROS Noetic`.

Observed result:

- the smoke-test script completes
- `main.py` runs end to end in the debug-topic flow
- `/debug/cicv_control_cmd` emits messages during replay
- current successful log set:
  `D:\My_Research_data\programs\real-car\onsite-structured-test-master\.smoketest_logs\20260408-172431`

Important limitation:

- this is still a `debug` topic replay validation result, not direct vehicle
  deployment clearance
- see `docs/pre_drive_checklist.md` for the current `GO / NO-GO` gate
