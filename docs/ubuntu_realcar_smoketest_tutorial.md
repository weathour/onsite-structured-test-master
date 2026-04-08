# Ubuntu Real-Car Smoketest Tutorial

## Purpose

This tutorial is the shortest reproducible path for validating the active
real-car runtime on local `Ubuntu 20.04 + ROS Noetic` without using the
historical `start.sh`.

## Preconditions

- WSL / Ubuntu distro: `Ubuntu-20.04`
- ROS Noetic installed
- Linux-local message workspace built:
  `~/real-car-ws/chajian`
- repository mounted at:
  `/mnt/d/My_Research_data/programs/real-car/onsite-structured-test-master`

## Fast Path

Run:

```bash
chmod +x /mnt/d/My_Research_data/programs/real-car/setup/run-minimal-ros-smoketest.sh
/mnt/d/My_Research_data/programs/real-car/setup/run-minimal-ros-smoketest.sh
```

What this script does:

1. sources ROS and the local message workspace
2. starts `roscore`
3. starts `python3 -u demo/mock_inputs.py`
4. starts `python3 -u main.py`
5. replays `2025-03-20-11-43-06.bag`
6. captures one sample from `/debug/cicv_control_cmd`

## Manual Path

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
python3 -u demo/mock_inputs.py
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

### Observation Terminal

```bash
source /opt/ros/noetic/setup.bash
source ~/real-car-ws/chajian/devel/setup.bash
rostopic echo /debug/cicv_control_cmd
```

Do not wait until replay is over and then call `rostopic echo -n 1`. The topic
must be observed during replay.

## Expected Success Signals

- `main.py` keeps printing planner cycles
- no traceback appears in `main.log`
- `/debug/cicv_control_cmd` emits messages during replay
- captured command is not stuck at an obviously broken default forever

Example of a valid captured command from the `2026-04-08` smoke test:

```text
speed: 2.9480691273335826
acceleration: 1.0
wheel_angle: -0.5039073902357551
gear: 3
light: 4
```

## Mandatory Sanity Commands

```bash
rosmsg show control_msgs/ControlCmd
rosmsg show perception_msgs/PerceptionLocalization
rosmsg show perception_msgs/PerceptionObjects
rosmsg show device_msgs/participantTrajectories
rosbag info /mnt/d/My_Research_data/programs/real-car/onsite-structured-test-master/2025-03-20-11-43-06.bag
```

## Current Known Limits

- the bag only provides `/cicv_location`
- `demo/mock_inputs.py` fills the current minimum perception and trajectory path
- obstacle handling is still constrained by the current converter logic and is
  not yet a full real-vehicle acceptance result

## What Not To Use

- do not use `start.sh` as the Ubuntu launch method
- do not treat debug-topic replay success as direct vehicle clearance
- do not switch to the live control topic before bench-side sign/unit checks
