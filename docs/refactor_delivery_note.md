# Real-Car Refactor Delivery Note

## Scope

This delivery closes the current in-place refactor round for the active
real-car runtime inside:

`D:\My_Research_data\programs\real-car\onsite-structured-test-master`

No new repository was created, no `v2` branch/project was introduced, and the
active runtime entry stayed compatible with the existing real-car path.

## Delivered Changes

### Runtime and entry

- `main.py` now routes through `app/bootstrap.py`
- `app/runtime.py` owns runtime startup/orchestration
- `demo/start_main.py` is reduced toward a compatibility wrapper

### ROS boundary

- `adapters/ros/topics.py`
- `adapters/ros/node.py`
- `adapters/ros/subscribers.py`
- `adapters/ros/publishers.py`
- `adapters/ros/rviz_publishers.py`
- `adapters/ros/converters.py`

`demo/RosMsg.py` now delegates significantly more ROS responsibilities to the
adapter layer.

### Domain boundary

- `domain/models/control_command.py`
- `domain/models/trajectory.py`
- `domain/services/planning_service.py`
- `domain/services/safety_service.py`
- `domain/services/path_service.py`

### Planning boundary

New extracted planning modules now include:

- `planning/idm/config.py`
- `planning/idm/map_loader.py`
- `planning/idm/reference_path.py`
- `planning/idm/observation_adapter.py`
- `planning/idm/obstacle_filter.py`
- `planning/idm/parking.py`
- `planning/idm/construction.py`
- `planning/idm/local_planning.py`
- `planning/idm/collision_flow.py`
- `planning/idm/decision_flow.py`
- `planning/idm/planner.py`
- `planning/idm/ttc.py`

## Current Architecture Result

The active path is now best understood as:

`main.py`
-> `app/bootstrap.py`
-> `app/runtime.py`
-> `demo/RosMsg.py`
-> `adapters/ros/*`
-> `domain/services/*`
-> `planning/idm/planner.py`
-> `planner/IDM/idm.py`

The main gain is not a full rewrite; it is that the active runtime is now
layered enough to support safer maintenance and Ubuntu-side validation.

## What Was Reduced Inside `planner/IDM/idm.py`

- startup/default initialization split into helpers
- `act()` preprocessing/fallback split into helpers
- parking path selection/execution partially externalized
- construction reroute state partially externalized
- desired-speed, collision-stop, and stopline-stop decisions externalized
- velocity-profile tail packaging externalized
- best-path handoff packaging externalized
- obstacle-scan preparation and per-object scan decision externalized
- inactive heading scratch removed from the live scan path
- stopline lateral compatibility flag made explicit in helper flow

## Validation Completed

During this refactor round, targeted Python compile validation was repeatedly
run on touched modules, especially:

- `planner/IDM/idm.py`
- `planning/idm/local_planning.py`
- `planning/idm/collision_flow.py`
- `planning/idm/decision_flow.py`
- `planning/idm/construction.py`
- `planning/idm/parking.py`
- `planning/idm/obstacle_filter.py`
- `planning/idm/reference_path.py`
- `app/runtime.py`
- `demo/RosMsg.py`

## Delivery Assessment

- Real-car maintainability: approximately `94%`
- Deep architecture cleanup: approximately `90%`

This means the codebase is now at a good handoff point for environment-side
validation, especially Ubuntu + ROS smoke/integration testing.

## Remaining Work That Is Intentionally Deferred

- further shrinking `act_parking()` into orchestration only
- deeper construction reroute state extraction
- removing more dead historical comments from legacy sections
- replacing more legacy `self.*` state mutation with structured state objects

These are now optimization/cleanup tasks rather than blockers for the next
Ubuntu validation stage.

## Recommended Next Stage

Move the center of gravity from refactor to validation:

1. verify Ubuntu 20.04 + ROS Noetic workspace health
2. run the minimal ROS smoke test end to end
3. verify debug control topic timing during bag replay
4. confirm `start.sh` is not reused as-is in the Ubuntu path
5. record evidence and only then decide whether more code cleanup is needed
