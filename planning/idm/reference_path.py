"""Reference-path helpers for the IDM stack."""

import math


def build_reference_points(path_points):
    return [[point[0], point[1]] for point in path_points]


def convert_waypoints_to_xy(lonlat_to_xy, waypoints):
    converted = []
    for waypoint in waypoints:
        temp_x, temp_y = lonlat_to_xy(waypoint[0], waypoint[1], inverse=False)
        converted.append([temp_x, temp_y, waypoint[2], waypoint[3]])
    return converted


def find_nearest_path_index(path_points, ego_x, ego_y):
    nearest_index = -1
    nearest_distance = 9999
    for index, point in enumerate(path_points):
        distance = ((ego_x - point[0]) ** 2 + (ego_y - point[1]) ** 2) ** 0.5
        if distance < nearest_distance:
            nearest_index = index
            nearest_distance = distance
    return nearest_index


def slice_waypoint_windows(path_points, near_index, future_count=300, history_count=200):
    future_waypoints = []
    history_waypoints = []
    for index, point in enumerate(path_points):
        if near_index + 1 < index < near_index + future_count:
            future_waypoints.append([point[0], point[1], 15])
        if near_index - history_count < index < near_index - 3:
            history_waypoints.append([point[0], point[1], 15])
    return future_waypoints, history_waypoints


def find_distance_target_index(waypoints, ego_x, ego_y, target_distance=33, fallback_index=50):
    selected_index = -1
    nearest_gap = 9999
    for index, waypoint in enumerate(waypoints):
        distance = ((ego_x - waypoint[0]) ** 2 + (ego_y - waypoint[1]) ** 2) ** 0.5
        gap = abs(distance - target_distance)
        if gap < nearest_gap:
            selected_index = index
            nearest_gap = gap
    if selected_index == -1:
        return fallback_index
    return selected_index


def compute_path_bearings(waypoints, stop_index):
    path_bear = []
    path_gap = []
    for index in range(min(len(waypoints), stop_index)):
        if index < 1:
            continue
        x1 = waypoints[index - 1][0]
        y1 = waypoints[index - 1][1]
        x2 = waypoints[index][0]
        y2 = waypoints[index][1]
        delta_x = x2 - x1
        delta_y = y2 - y1

        init_bear = math.atan2(delta_y, delta_x)
        init_bear = math.degrees(init_bear)
        comp_bear = (init_bear + 360) % 360
        path_bear.append(comp_bear)
        if index > 0:
            path_gap.append(comp_bear - path_bear[0])
    return path_bear, path_gap


def determine_signal_light(path_gap, default_light=4):
    if len(path_gap) == 0:
        return default_light
    if max(path_gap) > 5:
        return 1
    if min(path_gap) < -5:
        return 2
    return default_light


def compute_max_gap(path_bear):
    if len(path_bear) == 0:
        return 0
    return abs(max(path_bear) - min(path_bear))


def compute_desired_speed_from_gap(max_gap, min_speed_set, max_speed_set):
    if max_gap >= 100:
        return min_speed_set
    desired_speed = (1 - 0.03 * max_gap) * max_speed_set
    return max(desired_speed, min_speed_set)
