# Real-Car Refactor Blueprint

## Goal

Refactor the active real-car runtime inside the existing repository without
renaming the repository and without cloning a second copy of the codebase.

The first migration target is the active path:

`main.py -> demo/start_main.py -> demo/RosMsg.py -> planner/IDM/idm.py`

## Design Rules

1. `app/` owns runtime startup and orchestration only.
2. `adapters/ros/` owns ROS node, topics, publishers, subscribers, and
   message conversion only.
3. `domain/models/` owns pure data structures and does not depend on ROS.
4. `domain/services/` owns orchestration between adapters and planning.
5. `planning/` owns planning and safety logic and must not publish ROS topics.
6. Existing code stays runnable while modules are extracted incrementally.

## Responsibility Checklist

### app/

- `app/bootstrap.py`
  - Validate repository layout.
  - Choose the active runtime entrypoint.
- `app/runtime.py`
  - Own the long-running process startup.
  - Keep temporary delegation to the legacy runtime until extraction finishes.
- `app/healthcheck.py`
  - Fail fast if required files are missing.

### adapters/ros/

- `node.py`
  - Initialize the ROS node once.
- `topics.py`
  - Provide a single source of truth for topic names.
- `subscribers.py`
  - Register and hold subscriber callbacks.
- `publishers.py`
  - Publish control and path outputs.
- `rviz_publishers.py`
  - Publish Marker messages only.
- `converters.py`
  - Convert ROS messages to domain models and back.

### domain/models/

- `observation.py`
  - Canonical observation import path.
- `control_command.py`
  - Planner output contract before ROS serialization.
- `trajectory.py`
  - Canonical trajectory point structure.

### domain/services/

- `planning_service.py`
  - Call planner facade.
- `safety_service.py`
  - Apply safety gating and limit checks.
- `path_service.py`
  - Package path outputs for downstream publishers.

### planning/idm/

- `planner.py`
  - Stable facade around the current IDM implementation.
- `config.py`
  - Centralize repo-relative path defaults.
- `map_loader.py`
  - Resolve map path and map loading entry.
- `reference_path.py`
  - Hold reference-line conversion, nearest-point, waypoint slicing, and light/speed helpers.
- `parking.py`
  - Hold parking-mode detection, slot selection, path building, and slot reach checks.
- `construction.py`
  - Hold construction-area enable/disable geometry rules.
- `local_planning.py`
  - Hold local-planner runtime-state packing, velocity-profile tail helpers, and lookahead helper logic.
- `collision_flow.py`
  - Hold collision-precheck state transforms and future-obstacle helper logic.
- `decision_flow.py`
  - Hold desired-speed seed, collision stop, and stopline-stop decision helpers.
- `observation_adapter.py`
  - Adapt domain observation to legacy IDM internal dict shape.
- `ttc.py`
  - Stable import path for TTC/AEB logic.
- `obstacle_filter.py`
  - Hold obstacle iteration, relative-metric, filtering, per-type threshold, and branch helper logic.

## Old-to-New Mapping

| Current file | Current responsibility | Target module |
| --- | --- | --- |
| `main.py` | Mixed entrypoint with dead historical comments | `app/bootstrap.py` |
| `demo/start_main.py` | Runtime loop, observation conversion, planner call | `app/runtime.py`, `adapters/ros/converters.py`, `domain/services/planning_service.py` |
| `demo/RosMsg.py` | ROS node init, subscriptions, publications, RViz path publish | `adapters/ros/node.py`, `adapters/ros/subscribers.py`, `adapters/ros/publishers.py`, `adapters/ros/rviz_publishers.py`, `adapters/ros/converters.py` |
| `planner/IDM/idm.py` | Planner facade, map loading, path planning, control, TTC interaction | `planning/idm/planner.py`, `planning/idm/map_loader.py`, `planning/idm/*` |
| `planner/IDM/TTC_0320.py` | TTC/AEB logic | `planning/idm/ttc.py` |
| `utils/observation.py` | Core observation model | `domain/models/observation.py` |
| Runtime action list assembly | Ad-hoc speed/light append and clamp concerns | `adapters/ros/converters.py`, `domain/services/safety_service.py` |
| Runtime path handoff | Planner path tuple passed through inline | `domain/services/path_service.py` |
| `start.sh` | Historical launch script with hardcoded machine paths | `scripts/run_realcar.sh` |

## Current Runtime Flow

`main.py`
→ `app/bootstrap.py`
→ `app/runtime.py`
→ `demo/RosMsg.py`
→ `adapters/ros/converters.py`
→ `domain/services/planning_service.py`
→ `planning/idm/planner.py`
→ `planner/IDM/idm.py`
→ `domain/services/safety_service.py`
→ `adapters/ros/publishers.py`

## Current Refactor Status

- Done
  - Entrypoint routing moved into `app/`.
  - ROS topic/node/subscriber/publisher boundaries extracted.
  - Observation conversion extracted.
  - Planner facade introduced.
  - Map path and trajectory path resolution extracted.
  - Reference path conversion helpers extracted.
  - `IDM.act()` preprocessing and fallback handling split into internal helpers.
  - Legacy observation dict assembly extracted behind `planning/idm/observation_adapter.py`.
  - Obstacle iteration and relative-position helper logic extracted into `planning/idm/obstacle_filter.py`.
  - Pedestrian / crossing / stopline threshold and state evaluation partially extracted into `planning/idm/obstacle_filter.py`.
  - Vehicle waypoint-offset and cone/construction hit logic partially extracted into `planning/idm/obstacle_filter.py`.
  - Construction logging and skip-type policies extracted into `planning/idm/obstacle_filter.py`.
  - Lead-vehicle tracking, vehicle array packaging, and construction-distance thresholds extracted into `planning/idm/obstacle_filter.py`.
  - Nearest-path search, waypoint slicing, signal-light inference, and desired-speed-from-curvature logic extracted into `planning/idm/reference_path.py`.
  - Parking detection, slot selection, path building, and slot-reach checks extracted into `planning/idm/parking.py`.
  - Construction-area enable geometry extracted into `planning/idm/construction.py`.
  - Local planner runtime-state packing, reference-waypoint slicing, and lead-lookahead helper logic extracted into `planning/idm/local_planning.py`.
  - Velocity-profile packaging, local-waypoint fallback selection, turn-speed bias, and jerk-limit clamp helpers extracted into `planning/idm/local_planning.py`.
  - Collision precheck state transforms and future-obstacle helper logic extracted into `planning/idm/collision_flow.py`.
  - Desired-speed seed and stop / stopline decision helpers extracted into `planning/idm/decision_flow.py`.
  - Legacy `obs_change()` compatibility entry removed from `planner/IDM/idm.py`.
  - Runtime command packaging now goes through service/model boundaries.
  - Best-path handoff, control-tail context, per-object scan decision, and stopline-lateral compatibility flow were further externalized into helper modules.
- Next
  - Shift the primary focus from refactor to Ubuntu/ROS validation.
  - Keep only low-risk cleanup on `act_parking()` and construction reroute paths.
  - Shrink or retire remaining legacy compatibility methods in `planner/IDM/idm.py` only after Ubuntu validation evidence is collected.

## Delivery Snapshot

- Repository strategy: in-place refactor, no `v2`, no duplicate project
- Practical maintainability: about `94%`
- Deep architecture cleanup: about `90%`
- Recommended stage gate: validate on Ubuntu 20.04 + ROS Noetic before deeper cleanup

See also:

- `docs/refactor_delivery_note.md`
- `docs/ubuntu_validation_plan.md`

## Migration Phases

### Phase 1

- Establish new packages and import boundaries.
- Route `main.py` through `app/bootstrap.py`.
- Keep legacy runtime behaviour unchanged.

### Phase 2

- Extract topic constants and ROS node setup out of `demo/RosMsg.py`.
- Introduce explicit domain command model.

### Phase 3

- Split planner facade from `planner/IDM/idm.py`.
- Pull map loading and TTC access into dedicated modules.

### Phase 4

- Move ROS conversion and publication logic fully into `adapters/ros/`.
- Shrink `demo/start_main.py` to zero or retire it.

## First Concrete Extraction Targets

1. Topic names and environment-based overrides.
2. ROS node initialization.
3. Planner facade object.
4. Observation import path unification.
5. Runtime entrypoint stabilization.
