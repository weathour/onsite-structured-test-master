"""Speed and stop-decision helpers for legacy IDM orchestration."""

from dataclasses import dataclass
import math
import time

import numpy as np


@dataclass
class StopState:
    index: int = 0
    time: float = 0
    long_index: int = 0


def snapshot_stop_state(stop_state: StopState):
    return stop_state.index, stop_state.time, stop_state.long_index


def apply_stop_state(stop_state: StopState, state_update):
    stop_state.index = state_update["stop_index"]
    stop_state.time = state_update["stop_time"]
    stop_state.long_index = state_update["stop_long_index"]


def snapshot_stopline_state(stop_state: StopState):
    return stop_state.index, stop_state.time, stop_state.long_index


def apply_stopline_state(stop_state: StopState, state_update):
    stop_state.index = state_update["stop_line_index"]
    stop_state.time = state_update["stop_line_time"]
    stop_state.long_index = state_update["stop_line_long_index"]


def compute_desired_speed_seed(middle_lead_car_found, lead_car_speed, ego_front_dist, max_accel, goal_speed):
    if middle_lead_car_found:
        desired_speed = np.sqrt(lead_car_speed[0][0] ** 2 + 2 * ego_front_dist * max_accel) * 0.95
    else:
        desired_speed = goal_speed
    return min(desired_speed, goal_speed)


def clamp_desired_speed(desired_speed, max_speed_desired):
    return min(desired_speed, max_speed_desired)


def resolve_stop_timeout(ego_x):
    return 20 if ego_x < 306300 else 18


def update_collision_stop_state(coll_future, desired_speed, stop_index, stop_time, stop_long_index, ego_x, now_time=None):
    if now_time is None:
        now_time = time.time()

    stop_timeout = resolve_stop_timeout(ego_x)
    if stop_time != 0 and stop_index == 1 and now_time - stop_time > stop_timeout and stop_long_index < 8:
        return {
            "desired_speed": desired_speed,
            "stop_index": stop_index,
            "stop_time": stop_time,
            "stop_long_index": stop_long_index + 1,
            "print_stop_too_long": True,
        }

    stop_long_index = 0
    if coll_future:
        desired_speed = 0
        if stop_index == 0:
            stop_index = 1
            stop_time = now_time
    else:
        stop_index = 0
        stop_time = 0

    return {
        "desired_speed": desired_speed,
        "stop_index": stop_index,
        "stop_time": stop_time,
        "stop_long_index": stop_long_index,
        "print_stop_too_long": False,
    }


def compute_stopline_distance(self_x, self_y, self_yaw, self_v, acc_limit_set, stop_sign_pos):
    stop_x = self_x + math.cos(self_yaw) * 0.5 * self_v * (self_v / acc_limit_set)
    stop_y = self_y + math.sin(self_yaw) * 0.5 * self_v * (self_v / acc_limit_set)
    return ((stop_x - stop_sign_pos[0]) ** 2 + (stop_y - stop_sign_pos[1]) ** 2) ** 0.5


def update_stopline_state(stopline_front, lateral_blocked, desired_speed, stop_line_index, stop_line_time, stop_line_long_index, self_x, self_y, self_yaw, self_v, acc_limit_set, stop_sign_pos, now_time=None):
    if now_time is None:
        now_time = time.time()

    if stop_line_time != 0 and stop_line_index == 1 and now_time - stop_line_time > 20 and stop_line_long_index < 50:
        return {
            "desired_speed": desired_speed,
            "stop_line_index": stop_line_index,
            "stop_line_time": stop_line_time,
            "stop_line_long_index": stop_line_long_index + 1,
            "print_stopline_too_long": True,
        }

    stop_line_long_index = 0
    if stopline_front:
        stop_dis = compute_stopline_distance(
            self_x,
            self_y,
            self_yaw,
            self_v,
            acc_limit_set,
            stop_sign_pos,
        )
        if stop_dis < 18:
            desired_speed = 0
            if stop_line_index == 0:
                stop_line_index = 1
                stop_line_time = now_time
    else:
        stop_line_index = 0
        stop_line_time = 0

    if stopline_front and lateral_blocked:
        desired_speed = 0

    return {
        "desired_speed": desired_speed,
        "stop_line_index": stop_line_index,
        "stop_line_time": stop_line_time,
        "stop_line_long_index": stop_line_long_index,
        "print_stopline_too_long": False,
    }
