# Pre-Drive Checklist

## Current Verdict

As of `2026-04-08`, the repository has passed the **local Ubuntu 20.04 + ROS
Noetic minimum integration path**, but it is **not yet cleared for direct
vehicle deployment**.

What is verified:

- `main.py` starts under Ubuntu 20.04 + ROS Noetic
- custom ROS messages resolve correctly
- `demo/mock_inputs.py` + bag replay drive the runtime loop
- `/debug/cicv_control_cmd` emits control commands during replay
- the refactored runtime path works end to end in the debug-topic flow

What is not yet verified:

- direct publication to the live vehicle control topic
- control sign/unit correctness on the real actuator chain
- multi-object obstacle handling on real perception input
- emergency stop / takeover behavior on the actual vehicle platform

## Latest Evidence

- Smoke-test script:
  `D:\My_Research_data\programs\real-car\setup\run-minimal-ros-smoketest.sh`
- Latest successful smoke-test logs:
  `D:\My_Research_data\programs\real-car\onsite-structured-test-master\.smoketest_logs\20260408-172431`
- Captured debug control sample:
  `D:\My_Research_data\programs\real-car\onsite-structured-test-master\.smoketest_logs\20260408-172431\control_once.log`

## Hard Blocking Items Before Vehicle Use

### 1. Obstacle filtering review

File:

- `adapters/ros/converters.py`

Previous behavior:

- obstacle handling was hardcoded to id `5215`

Current behavior:

- default behavior is now to accept all obstacle ids
- optional debug-only narrowing can still be enabled with:
  `REAL_CAR_OBSTACLE_ID_FILTER`

Current decision:

- this is no longer a code blocker by default
- if the vehicle test wants to temporarily narrow objects, do it explicitly by
  environment variable rather than hidden code logic

### 2. Safety gating is still lightweight only

File:

- `domain/services/safety_service.py`

Current behavior:

- clamps acceleration to `[-6.0, 3.0]`
- clamps wheel angle to `[-45.0, 45.0]`
- keeps speed non-negative

Missing protections:

- no explicit drive-enable gate
- no estop state integration
- no vehicle-state handshake
- no stale perception / stale trajectory shutdown path
- no separate bench mode vs live mode output lock

Vehicle decision:

- `NO-GO` until an external or internal hard safety layer is confirmed

### 3. Control sign and unit must match the previously validated vehicle contract

Message definition:

- `pyrosmsg/chajian/src/redis/msgs/control_msgs/msg/ControlCmd.msg`

Message comment meaning:

- `speed`: `m/s`
- `acceleration`: `m/s^2`, positive accelerate, negative decelerate
- `wheel_angle`: degrees, left positive, right negative

Current code path:

- `adapters/ros/publishers.py`
- `adapters/ros/converters.py`

Current judgment:

- if the vehicle-side topic contract is unchanged from the previously
  successful deployment path, this item is likely already satisfied
- if any actuator bridge, topic mapping, or interpretation layer changed, redo a
  bench-side sign test before live publication

### 4. Validation so far uses debug topics, while vehicle use requires live topic mapping

Current validated flow:

- `REAL_CAR_CONTROL_TOPIC=/debug/cicv_control_cmd`

Not yet validated:

- direct switch from `/debug/cicv_control_cmd` to the real vehicle topic
- any live actuator subscription chain

Current judgment:

- this is an operational confirmation item, not necessarily a code blocker
- if the same live topic mapping as the historical successful setup is reused,
  move this item to the final startup checklist and confirm on-site

### 5. Input completeness is still only minimum-path complete

Current minimum integration path:

- bag provides `/cicv_location`
- `demo/mock_inputs.py` fills `tpperception` and `test_trajectory_req`

Risk:

- the live vehicle may provide different timing, density, object ids, or field
  conventions than the current mock path

Vehicle decision:

- `NO-GO` until live topic capture or equivalent real interface replay is checked

## Medium-Risk Review Items

### 6. AEB/TTC behavior needs platform-side interpretation

Files:

- `planning/idm/ttc.py`
- `planner/IDM/TTC_0320.py`

Observed behavior in replay:

- command output transitions from positive acceleration / non-zero steering to
  repeated `acceleration=-1.5`

This may be acceptable or may be over-conservative, but it is not yet tied to
vehicle-level braking expectations.

### 7. Fresh-ego gating exists, but stale-input policy is incomplete

Files:

- `app/runtime.py`
- `demo/RosMsg.py`

Current behavior:

- loop waits for fresh ego messages

Missing:

- equivalent hard stop on stale perception
- equivalent hard stop on stale trajectory

## Go / No-Go Rule

### GO only if all are true

- live topic names are confirmed
- wheel-angle sign and acceleration sign are bench-verified
- obstacle filter no longer silently ignores non-`5215` ids, or that behavior is
  explicitly approved for the vehicle test
- estop / takeover / disable path is operational
- stale-input handling is confirmed acceptable
- one non-debug bench test passes without unexpected command direction

### Current status

- **Current status: GO for controlled vehicle startup only if the historical vehicle interface contract is unchanged**
- **Current status: otherwise treat as bench-first before live topic publication**
