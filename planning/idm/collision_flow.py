"""Collision-flow helpers for legacy IDM orchestration."""

import math
from dataclasses import dataclass

from global_path_interpolation import interpolate_points


@dataclass
class ObstacleScanState:
    obs_front: bool = False
    obs_back: bool = False
    obs_front_lateral: bool = False
    obs_back_v: float = -1.0
    diff: float = 3.0


@dataclass
class ObstacleScanDecision:
    check_collision: bool
    stop_index: int


def compute_obstacle_relative_state(self_x, self_y, self_yaw, obstacle):
    vec_x = obstacle.x - self_x
    vec_y = obstacle.y - self_y
    long = vec_x * math.cos(self_yaw) + vec_y * math.sin(self_yaw)
    lat = -vec_x * math.sin(self_yaw) + vec_y * math.cos(self_yaw)
    distance = ((obstacle.x - self_x) ** 2 + (obstacle.y - self_y) ** 2) ** 0.5
    return vec_x, vec_y, long, lat, distance


def build_future_obstacle_points(obstacle):
    obstacle_yaw = ((obstacle.yaw + 360) % 360) * math.pi / 180
    obstacle_v = obstacle.v
    obstacle_a = obstacle.a
    future_points = []
    for horizon in [1.0, 2.0, 3.0, 4.0, 5.0]:
        pos_x = obstacle.x + (obstacle_v + obstacle_a * horizon) * math.cos(obstacle_yaw) * horizon
        pos_y = obstacle.y + (obstacle_v + obstacle_a * horizon) * math.sin(obstacle_yaw) * horizon
        future_points.append([pos_x, pos_y])
    return interpolate_points(future_points, 0.5)


def should_check_pedestrian_collision(lat, distance):
    return -6.5 < lat < 3.5 and distance < 45


def should_check_vehicle_collision(obstacle, long, lat, distance, ego_speed, pre_waypoints, best_path, min_check_v=1.0):
    if distance >= 50 or ego_speed <= min_check_v:
        return False

    if long > 0:
        return True

    back_distance_min = 999
    for waypoint in pre_waypoints:
        current_distance = ((obstacle.x - waypoint[0]) ** 2 + (obstacle.y - waypoint[1]) ** 2) ** 0.5
        if current_distance < back_distance_min:
            back_distance_min = current_distance
    if back_distance_min > 1.5 and abs(lat) > 1.5:
        return True
    return False


def scan_future_collision_along_waypoints(future_points, waypoints, stop_index, diff_threshold):
    min_offset = 999
    collision_found = False

    for index in range(min(len(waypoints), stop_index)):
        for point in future_points:
            current_offset = ((point[0] - waypoints[index][0]) ** 2 + (point[1] - waypoints[index][1]) ** 2) ** 0.5
            if current_offset < min_offset:
                min_offset = current_offset
            if current_offset < diff_threshold:
                collision_found = True
                break
        if collision_found:
            break

    return min_offset, collision_found


def apply_collision_context(collision_found, obs_front, obs_back, obs_back_v):
    if not collision_found:
        return False
    if not obs_front:
        if not obs_back:
            return False
        if obs_back and obs_back_v < 0.5:
            return False
    return True


def initialize_obstacle_scan_state():
    return ObstacleScanState()


def update_obstacle_presence(scan_state, distance, long_position, obstacle_speed, presence_distance=30):
    if distance >= presence_distance:
        return scan_state
    if long_position > 0:
        scan_state.obs_front = True
    if long_position < 0:
        scan_state.obs_back = True
        if obstacle_speed > scan_state.obs_back_v:
            scan_state.obs_back_v = obstacle_speed
    return scan_state


def resolve_stopline_lateral_block(scan_state):
    return scan_state.obs_front_lateral


def compute_scan_slow_distance(object_type, path_length, self_x, self_y, self_v):
    if object_type == 'pedestrian':
        return 25

    distance_slow = path_length
    if self_x > 306200 and self_y < 3805525:
        distance_slow = min((18 + self_v * 2), 22)
    if self_x > 306920:
        distance_slow = min((18 + self_v * 2), 22)
    if self_x > 306880 and self_y > 3805740:
        distance_slow = min((18 + self_v * 2), 22)
    if self_x > 306550 and self_y < 3805650:
        distance_slow = min((18 + self_v * 2), 22)
    return distance_slow


def find_scan_stop_index(waypoints, self_x, self_y, target_distance, default_index=300):
    distance_slow_id = -1
    distance_slow_near = 9999

    for index in range(len(waypoints)):
        current_distance = ((self_x - waypoints[index][0]) ** 2 + (self_y - waypoints[index][1]) ** 2) ** 0.5
        if abs(current_distance - target_distance) < distance_slow_near:
            distance_slow_id = index
            distance_slow_near = abs(current_distance - target_distance)

    if distance_slow_id < 0:
        return default_index
    return distance_slow_id


def should_check_object_collision(object_type, obstacle, long_position, lat_position, distance, ego_speed, pre_waypoints, best_path):
    if object_type == 'pedestrian':
        return should_check_pedestrian_collision(lat_position, distance)
    if object_type == 'vehicle':
        return should_check_vehicle_collision(
            obstacle,
            long_position,
            lat_position,
            distance,
            ego_speed,
            pre_waypoints,
            best_path,
        )
    return False


def build_obstacle_scan_decision(object_type, obstacle, long_position, lat_position, distance, ego_speed, pre_waypoints, best_path, path_length, self_x, self_y, self_v, waypoints):
    check_collision = should_check_object_collision(
        object_type,
        obstacle,
        long_position,
        lat_position,
        distance,
        ego_speed,
        pre_waypoints,
        best_path,
    )
    slow_distance = compute_scan_slow_distance(
        object_type,
        path_length,
        self_x,
        self_y,
        self_v,
    )
    stop_index = find_scan_stop_index(
        waypoints,
        self_x,
        self_y,
        slow_distance,
    )
    return ObstacleScanDecision(
        check_collision=check_collision,
        stop_index=stop_index,
    )
