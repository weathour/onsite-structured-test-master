"""Local-planning helper functions for legacy IDM orchestration."""

from dataclasses import dataclass
import math


@dataclass
class LocalPlanningState:
    current_x: float
    current_y: float
    current_yaw: float
    current_speed: float
    ego_length: float
    current_timestamp: float
    prev_timestamp: float
    open_loop_speed: float = 0.0
    ego_state: list = None
    lead_car_state: list = None
    follow_car_state: list = None
    lead_vehicle_lookahead: float = 0.0
    goal_state_set: list = None
    ref_waypoints: list = None


@dataclass
class ControlTailContext:
    local_waypoints: list
    active_waypoints: list
    previous_local_waypoints: list
    control_waypoints: list
    desired_speed: float
    ego_speed: float
    dt: float
    correction: float


@dataclass
class PathHandoffContext:
    best_path: list
    selected_paths: list
    selected_path_length: float


def build_ego_runtime_state(obs):
    return [obs['vehicle_info']['ego'][key] for key in ['x', 'y', 'yaw', 'v', 'length']]


def compute_current_timestamp(obs):
    return obs['test_setting']['t'] + obs['test_setting']['dt']


def build_car_state_arrays(current_x, current_y, current_yaw, open_loop_speed, ego_length, lead_car_pos, lead_car_speed, lead_car_length, follow_car_pos, follow_car_speed, follow_car_length):
    ego_state = [current_x, current_y, current_yaw, open_loop_speed, ego_length]
    lead_car_state = [
        lead_car_pos[0][0],
        lead_car_pos[0][1],
        lead_car_pos[0][2],
        lead_car_speed[0][0],
        lead_car_length[0][0],
    ]
    follow_car_state = [
        follow_car_pos[0][0],
        follow_car_pos[0][1],
        follow_car_pos[0][2],
        follow_car_speed[0][0],
        follow_car_length[0][0],
    ]
    return ego_state, lead_car_state, follow_car_state


def compute_lead_vehicle_lookahead(current_speed, follow_speed, lead_speed, ego_rear_dist, ego_front_dist, max_accel, dist_gap=18.0, min_follow_index=0, follow_index=0):
    ego_rear_dist = ego_rear_dist if ego_rear_dist > 0 else 1e-8
    ego_front_dist = ego_front_dist if ego_front_dist > 0 else 1e-8
    acceleration = (2 * follow_speed - current_speed) * current_speed / (2 * ego_rear_dist)
    bounded_acceleration = max(1e-8, min(max_accel, acceleration))
    min_follow_dist = (current_speed ** 2 - lead_speed ** 2) / (2 * max_accel) + dist_gap + min_follow_index
    follow_dist = current_speed ** 2 / (2 * bounded_acceleration) - lead_speed ** 2 / (2 * max_accel) + follow_index
    if follow_dist > ego_front_dist:
        follow_dist = min_follow_dist
    return follow_dist if follow_dist > 0 else 0


def build_reference_waypoints(waypoints, stop_index):
    reference_waypoints = []
    for index in range(min(len(waypoints), stop_index)):
        reference_waypoints.append(waypoints[index])
    return reference_waypoints


def build_local_planning_state(obs):
    current_x, current_y, current_yaw, current_speed, ego_length = build_ego_runtime_state(obs)
    current_timestamp = compute_current_timestamp(obs)
    prev_timestamp = obs['test_setting']['t']
    return LocalPlanningState(
        current_x=current_x,
        current_y=current_y,
        current_yaw=current_yaw,
        current_speed=current_speed,
        ego_length=ego_length,
        current_timestamp=current_timestamp,
        prev_timestamp=prev_timestamp,
    )


def compute_velocity_profile(lp, best_path, desired_speed, ego_state, current_speed, decelerate_to_stop, lead_car_state, follow_lead_vehicle):
    return lp._velocity_planner.compute_velocity_profile(
        best_path,
        desired_speed,
        ego_state,
        current_speed,
        decelerate_to_stop,
        lead_car_state,
        follow_lead_vehicle,
    )


def cache_local_waypoints(local_waypoints, previous_local_waypoints):
    if local_waypoints is not None:
        return local_waypoints, local_waypoints
    return previous_local_waypoints, previous_local_waypoints


def compute_path_yaw(local_waypoints):
    path_yaw = []
    for index in range(1, len(local_waypoints)):
        x1 = local_waypoints[index - 1][0]
        y1 = local_waypoints[index - 1][1]
        x2 = local_waypoints[index][0]
        y2 = local_waypoints[index][1]
        delta_x = x2 - x1
        delta_y = y2 - y1
        path_yaw.append((math.degrees(math.atan2(delta_y, delta_x)) + 360) % 360 * 3.14 / 180)
    return path_yaw


def select_control_waypoints(local_waypoints, previous_local_waypoints):
    if local_waypoints is not None and local_waypoints != []:
        return local_waypoints
    return previous_local_waypoints


def update_control_acceleration_from_waypoints(u0, active_waypoints, ego_speed, dt):
    u0[0] = (active_waypoints[1][2] - ego_speed) / dt
    return u0


def apply_turn_speed_bias(u0, ego_speed, desired_speed, active_waypoints, correction):
    goal_speed = active_waypoints[2][2]
    speed_factor_1 = 0.93
    speed_factor_2 = 0.82
    speed_factor_3 = 0.68

    if 4 <= ego_speed < desired_speed and ego_speed > speed_factor_1 * desired_speed and active_waypoints[3][2] >= speed_factor_1 * ego_speed and ego_speed >= speed_factor_1 * goal_speed and abs(u0[1]) > 0:
        u0[0] = 0.18 + correction
        correction += 0.001
    if ego_speed < 4 and speed_factor_2 * desired_speed < ego_speed < desired_speed and active_waypoints[3][2] >= speed_factor_2 * ego_speed and ego_speed >= speed_factor_2 * goal_speed and abs(u0[1]) > 0:
        u0[0] = 0.13 + correction
        correction += 0.001
    if ego_speed < 3 and speed_factor_3 * desired_speed < ego_speed < desired_speed and active_waypoints[3][2] >= speed_factor_3 * ego_speed and ego_speed >= speed_factor_3 * goal_speed and abs(u0[1]) > 0:
        u0[0] = 0.10 + correction
        correction += 0.001
    return u0, correction


def clamp_acceleration_by_jerk(u0, previous_u0, jerk_limit, dt_elapsed, acc_limit, max_acc):
    acc_down = max(-acc_limit, previous_u0[0] - jerk_limit * dt_elapsed)
    acc_up = min(max_acc, previous_u0[0] + jerk_limit * dt_elapsed)

    if u0[0] < acc_down:
        u0[0] = acc_down
    elif u0[0] > acc_up:
        u0[0] = acc_up
    return u0


def normalize_control_correction(correction, reset_threshold=0.005, reset_value=0.001):
    if correction > reset_threshold:
        return reset_value
    return correction


def build_control_tail_context(local_waypoints, previous_local_waypoints, desired_speed, ego_speed, dt, correction):
    active_waypoints, cached_waypoints = cache_local_waypoints(local_waypoints, previous_local_waypoints)
    return ControlTailContext(
        local_waypoints=local_waypoints,
        active_waypoints=active_waypoints,
        previous_local_waypoints=cached_waypoints,
        control_waypoints=select_control_waypoints(local_waypoints, cached_waypoints),
        desired_speed=desired_speed,
        ego_speed=ego_speed,
        dt=dt,
        correction=normalize_control_correction(correction),
    )


def build_control_command(idm, control_context, obs):
    if control_context.control_waypoints is not None:
        u0 = idm.generate_control(control_context.control_waypoints, obs)
    else:
        u0 = idm.pre_u0

    u0 = update_control_acceleration_from_waypoints(
        u0,
        control_context.active_waypoints,
        control_context.ego_speed,
        control_context.dt,
    )
    u0, correction = apply_turn_speed_bias(
        u0,
        control_context.ego_speed,
        control_context.desired_speed,
        control_context.active_waypoints,
        control_context.correction,
    )
    return u0, correction


def compute_path_length(path):
    if not path or len(path) < 2 or not path[0]:
        return 0.0
    return ((path[0][0] - path[0][len(path[0]) - 1]) ** 2 + (path[1][0] - path[1][len(path[1]) - 1]) ** 2) ** 0.5


def build_path_handoff_context(paths, best_index):
    best_path = paths[best_index]
    selected_paths = [[]]
    selected_paths[0] = best_path
    return PathHandoffContext(
        best_path=best_path,
        selected_paths=selected_paths,
        selected_path_length=compute_path_length(best_path),
    )
