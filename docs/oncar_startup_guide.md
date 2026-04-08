# On-Car Startup Guide

## Scope

This guide describes how to start the current real-car runtime on Ubuntu when
the project is moving from replay validation to actual vehicle use.

It assumes the following are already true because of the previously successful
vehicle setup history:

- the vehicle-side ROS topic contract is unchanged
- `ControlCmd` sign and unit interpretation on the vehicle side is unchanged
- the custom message workspace has already been built successfully
- the live control chain has its own site safety process, takeover process, and
  estop process outside this document

If any of those assumptions changed, return to bench-side validation first.

## Current Recommended Startup Method

Use the current Python entrypoint:

`main.py -> app/bootstrap.py -> app/runtime.py`

Do **not** use the archived historical launch script `start.sh`.

## Inputs and Outputs

### Default runtime subscriptions

- ego topic: `cicv_location`
- perception topic: `tpperception`
- trajectory topic: `test_trajectory_req`

### Default runtime publications

- control topic: `cicv_control_cmd`
- local path topic: `Local_Path`
- global path topic: `Global_Path`

These can all be overridden with environment variables.

## Environment Variables

### Common topic overrides

```bash
export REAL_CAR_LOCATION_TOPIC=cicv_location
export REAL_CAR_PERCEPTION_TOPIC=tpperception
export REAL_CAR_TRAJECTORY_TOPIC=test_trajectory_req
export REAL_CAR_CONTROL_TOPIC=cicv_control_cmd
export REAL_CAR_LOCAL_PATH_TOPIC=Local_Path
export REAL_CAR_GLOBAL_PATH_TOPIC=Global_Path
```

### Optional map / trajectory overrides

```bash
export REAL_CAR_XODR_PATH=/absolute/path/to/changan-v1.2-20241019.xodr
export REAL_CAR_TRAJECTORY_CSV=/absolute/path/to/location_xxx.csv
```

### Optional obstacle-id narrowing for special debug sessions only

Leave this **unset** in normal vehicle use:

```bash
unset REAL_CAR_OBSTACLE_ID_FILTER
```

Only set it if you intentionally want to process specific obstacle ids:

```bash
export REAL_CAR_OBSTACLE_ID_FILTER=5215
```

## Standard Startup Sequence

### Terminal 1: ROS environment

```bash
source /opt/ros/noetic/setup.bash
source ~/real-car-ws/chajian/devel/setup.bash
roscore
```

### Terminal 2: Observe critical topics

```bash
source /opt/ros/noetic/setup.bash
source ~/real-car-ws/chajian/devel/setup.bash
rostopic echo cicv_location
```

In separate extra terminals as needed:

```bash
rostopic echo tpperception
rostopic echo test_trajectory_req
```

Confirm all three are alive before starting the planner.

### Terminal 3: Start the planner runtime

```bash
source /opt/ros/noetic/setup.bash
source ~/real-car-ws/chajian/devel/setup.bash
cd /mnt/d/My_Research_data/programs/real-car/onsite-structured-test-master

export REAL_CAR_LOCATION_TOPIC=cicv_location
export REAL_CAR_PERCEPTION_TOPIC=tpperception
export REAL_CAR_TRAJECTORY_TOPIC=test_trajectory_req
export REAL_CAR_CONTROL_TOPIC=cicv_control_cmd
export REAL_CAR_LOCAL_PATH_TOPIC=Local_Path
export REAL_CAR_GLOBAL_PATH_TOPIC=Global_Path
unset REAL_CAR_OBSTACLE_ID_FILTER

python3 -u main.py
```

### Terminal 4: Observe planner outputs

```bash
source /opt/ros/noetic/setup.bash
source ~/real-car-ws/chajian/devel/setup.bash
rostopic echo cicv_control_cmd
```

Optional:

```bash
rostopic echo Local_Path
rostopic echo Global_Path
```

## Startup Checklist

Before enabling motion, confirm:

- `main.py` starts without traceback
- `cicv_location` is updating continuously
- `tpperception` is updating continuously
- `test_trajectory_req` is present and valid
- `cicv_control_cmd` is being published
- operator and safety driver are ready
- takeover / estop path is confirmed on-site

## Safe Rollout Strategy

Recommended order:

1. start with observation only
2. confirm topics and rates
3. start planner runtime
4. observe `cicv_control_cmd` before motion enable
5. enable controlled low-speed rollout first
6. keep a direct operator takeover path active

## If Something Looks Wrong

Stop and check in this order:

1. wrong ROS environment sourcing
2. wrong topic names
3. missing trajectory topic
4. stale or malformed perception topic
5. wrong map / CSV override path
6. unexpected obstacle-id filter still set

## Quick Fallback To Debug Mode

If you want to fall back from live publication to debug publication:

```bash
export REAL_CAR_CONTROL_TOPIC=/debug/cicv_control_cmd
export REAL_CAR_LOCAL_PATH_TOPIC=/debug/Local_Path
export REAL_CAR_GLOBAL_PATH_TOPIC=/debug/Global_Path
python3 -u main.py
```

## Related Docs

- `docs/pre_drive_checklist.md`
- `docs/ubuntu_realcar_smoketest_tutorial.md`
- `docs/ubuntu_validation_plan.md`
