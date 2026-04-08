# Next Stage Execution Plan

## Objective

Finish the second-stage in-place refactor of the active real-car runtime without
creating a new repository and without changing the active runtime behavior.

The current plan is now at a stage gate: refactor is good enough to hand off to
Ubuntu validation before any deeper cleanup continues.

## Current State

- `app/` already owns bootstrap and runtime entry.
- `adapters/ros/` already owns ROS node, publishers, subscribers, and message conversion.
- `domain/services/` already owns planning/safety/path service boundaries.
- `planning/idm/` now owns:
  - config and runtime path defaults
  - map and trajectory loading
  - observation adaptation
  - obstacle filtering and per-type helper logic
  - reference-path slicing and light/speed helper logic
  - parking helper logic
  - construction area enable/disable helper logic

## Remaining Heavy Areas

### 1. `planner/IDM/idm.py`

- Remaining responsibilities:
  - parking control path execution
  - construction reroute state transitions
  - legacy planner state mutation via many `self.*` fields
  - local planner / behavioural planner coordination
  - final control generation details

### 2. Legacy compatibility layer

- Historical comments and dead branches still occupy large blocks.

## Phase-Two Work Breakdown

### Track A: Parking isolation

- Goal
  - Keep all parking-slot selection and parking-path creation out of `idm.py`.
- Already done
  - `planning/idm/parking.py` created.
  - Parking-specific stop decision and speed shaping moved into `planning/idm/parking.py`.
- Next
  - Reduce `act_parking()` to orchestration only.

### Track B: Construction reroute isolation

- Goal
  - Keep construction enable/disable and reroute state transitions outside the main obstacle loop.
- Already done
  - `planning/idm/construction.py` created for geometric enable rules.
  - Distance-threshold helper moved to `planning/idm/obstacle_filter.py`.
  - Reroute start/refresh/restore condition helpers moved into `planning/idm/construction.py`.
  - Reroute request packaging moved into `planning/idm/construction.py`.
- Next
  - Continue reducing direct `find_surround(...)` orchestration inside `idm.py`.

### Track C: Planner-state cleanup

- Goal
  - Separate long-lived planner state from local loop scratch variables.
- Already done
  - `planning/idm/local_planning.py` created for runtime-state packing and lead-lookahead helper logic.
  - `planning/idm/collision_flow.py` created for collision-precheck state and future-obstacle helper logic.
  - Future-collision scan and collision-context override logic moved into `planning/idm/collision_flow.py`.
  - `planning/idm/decision_flow.py` created for desired-speed seed and stop/stopline state update logic.
  - Stop and stopline counters/timestamps now go through `StopState` helper objects in `planning/idm/decision_flow.py`.
  - Construction reroute flags and route-anchor state now start flowing through `ConstructionState`.
  - Local planner tail now starts flowing through `LocalPlanningState`.
- Next
  - Group transient loop values into helper return structs/dicts.
  - Reduce direct writes to scattered `self.*` fields where safe.
  - Keep shrinking the final control tail after desired-speed selection.

### Track D: Legacy cleanup

- Goal
  - Remove or shrink compatibility methods after new paths are stable.
- Already done
  - `obs_change()` legacy compatibility method removed from `planner/IDM/idm.py`.
  - Several stale imports tied to already-extracted helpers removed.
- Next
  - Continue removing dead commented blocks in touched areas only.
  - Keep trimming direct planner-file dependencies that now belong to `planning/idm/`.

## Responsibility Map

| Area | Owner module |
| --- | --- |
| Parking slot selection | `planning/idm/parking.py` |
| Parking path construction | `planning/idm/parking.py` |
| Construction enable geometry | `planning/idm/construction.py` |
| Construction obstacle thresholds | `planning/idm/obstacle_filter.py` |
| Reference path slicing | `planning/idm/reference_path.py` |
| Runtime orchestration | `app/runtime.py` |
| ROS I/O | `adapters/ros/*` |

## Execution Order

1. Finish parking helper extraction.
2. Finish construction reroute helper extraction.
3. Shrink the final velocity-profile and control tail.
4. Shrink legacy wrappers and imports.
5. Re-run targeted compile validation after each step.

## Latest Completed Slice

- `planning/idm/local_planning.py` now owns:
  - best-path handoff context assembly
  - velocity-profile call packaging
  - path-yaw derivation helper
  - local-waypoint cache/fallback selection
  - control-tail context assembly
  - control-command build orchestration
  - turn-speed bias orchestration
  - jerk-limit acceleration clamp helper
- `planning/idm/collision_flow.py` now also owns:
  - obstacle-scan state initialization
  - front/back obstacle presence tracking
  - scan slow-distance selection
  - waypoint stop-index selection for future collision scan
  - per-object collision-scan decision assembly
- `planner/IDM/idm.py` now reads more like control-tail orchestration after
  desired-speed selection, with fewer inline velocity-profile details.

## Next Safe Target

- Extract the remaining final-control scratch values into a single helper-owned
  context object or helper result bundle.
- Continue reducing direct list-index assumptions in the control tail without
  changing the active real-car behavior.
- Next, start targeting the remaining `act_real()` branch-local scratch state
  before the final control tail, especially around best-path and lane-change
  handoff boundaries.
- Best-path selection and the temporary single-path handoff have now started
  moving behind helper-owned context objects; the next safe step is the
  obstacle-scan preparation block around `path_len`, `dis_slow`, and related
  branch-local scratch values.
- That obstacle-scan preparation block is now partially extracted; the next safe
  target is the remaining per-object loop scratch and stopline/lateral flags
  handling inside the main scan loop.
- The per-object collision-scan decision has now been extracted too; the next
  safe target is removing leftover unused heading scratch and clarifying the
  stopline/lateral flag path in the same loop.
- The unused heading scratch in the active per-object scan loop has now been
  removed from the live path; the next safe target is deciding whether the
  stopline/lateral flag should remain an explicit compatibility placeholder or
  be folded into the stopline decision helper path.
- That stopline/lateral flag has now been made explicit as a stopline lateral
  block input to the stopline decision path, while still preserving the current
  compatibility behavior.

## Completion Criteria

- `idm.py` no longer directly owns parking path creation details.
- `idm.py` no longer directly owns construction enable geometry.
- Obstacle scan loop reads as orchestration rather than raw policy code.
- All touched Python modules pass `py_compile`.

## Handoff To Ubuntu Validation

Primary next action:

1. run `docs/ubuntu_validation_plan.md`
2. gather smoke-test evidence
3. only resume deep cleanup if validation exposes a concrete issue
