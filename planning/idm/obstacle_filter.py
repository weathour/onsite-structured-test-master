"""Obstacle filtering policies."""

import math

import numpy as np


def keep_all_obstacles(obstacles):
    return obstacles


def iter_obstacle_items(object_info):
    for obstacle_type, obstacle_group in object_info.items():
        for obstacle in obstacle_group.values():
            yield obstacle_type, obstacle


def compute_relative_metrics(ego_x, ego_y, ego_yaw, obstacle):
    vec_x = obstacle.x - ego_x
    vec_y = obstacle.y - ego_y
    long = vec_x * math.cos(ego_yaw) + vec_y * math.sin(ego_yaw)
    lat = -vec_x * math.sin(ego_yaw) + vec_y * math.cos(ego_yaw)
    distance = ((obstacle.x - ego_x) ** 2 + (obstacle.y - ego_y) ** 2) ** 0.5
    return {
        "vec_x": vec_x,
        "vec_y": vec_y,
        "long": long,
        "lat": lat,
        "distance": distance,
    }


def build_lane_tracking_info():
    return {
        'middle': {'pre_long': float('inf')},
        'left': {'pre_long': float('inf')},
        'right': {'pre_long': float('inf')},
    }


def build_follow_tracking_info():
    return {
        'middle': {'pre_long': -float('inf')},
        'left': {'pre_long': -float('inf')},
        'right': {'pre_long': -float('inf')},
    }


def filter_forward_points(points, ego_x, ego_y, ego_yaw):
    filtered = []
    for point_x, point_y in points:
        long = (point_x - ego_x) * math.cos(ego_yaw) + (point_y - ego_y) * math.sin(ego_yaw)
        if long > 0:
            filtered.append([point_x, point_y])
    return filtered


def default_obstacle_thresholds(obstacle_type, cross_front):
    lat_off_1 = -3
    lat_off_2 = 3
    dis_off = 85

    if obstacle_type == 'vehicle':
        lat_off_1 = -1.5
        lat_off_2 = 1.5
    elif obstacle_type == 'bicycle':
        lat_off_1 = -2.5
        lat_off_2 = 2.5
    elif obstacle_type == 'pedestrian':
        if cross_front:
            lat_off_1 = -7.5
            lat_off_2 = 4.5
        else:
            lat_off_1 = -2.5
            lat_off_2 = 2.5
        dis_off = 40

    return lat_off_1, lat_off_2, dis_off


def evaluate_stopline_state(longitudinal, distance, obstacle):
    if longitudinal > 0 and distance < 35:
        return True, True, [obstacle.x, obstacle.y], 'front'
    if longitudinal < 0 and distance < 8:
        return True, True, [obstacle.x, obstacle.y], 'back'
    return False, False, None, None


def evaluate_crossing_state(longitudinal, distance, max_speed_desired):
    crossing_ahead = longitudinal > 0 and distance < 60
    if crossing_ahead and max_speed_desired > 5.0:
        max_speed_desired = 5.0
    return crossing_ahead, max_speed_desired


def evaluate_pedestrian_state(longitudinal, lateral, distance, lat_off_1, lat_off_2, dis_off, max_speed_desired):
    pedestrian_ahead = longitudinal > 0 and lat_off_1 < lateral < lat_off_2 and distance < dis_off
    if pedestrian_ahead and max_speed_desired > 5.0:
        max_speed_desired = 5.0
    return pedestrian_ahead, max_speed_desired


def compute_waypoint_offset(obstacle, waypoints, upper_bound):
    obs_err = 999
    for index in range(min(len(waypoints), upper_bound)):
        obs_offset = ((obstacle.x - waypoints[index][0]) ** 2 + (obstacle.y - waypoints[index][1]) ** 2) ** 0.5
        if obs_offset < obs_err:
            obs_err = obs_offset
    return obs_err


def evaluate_cone_state(obstacle, lateral, longitudinal, distance, waypoints_ori, min_speed_set, max_speed_desired):
    result = {
        "max_speed_desired": max_speed_desired,
        "con_now": False,
        "construction_front": False,
        "cone_dis": None,
        "con_pos": None,
        "con_pos_last": None,
        "matched": False,
    }
    if abs(lateral) < 2.0:
        result["max_speed_desired"] = min_speed_set
    if longitudinal <= 0:
        return result

    for waypoint in waypoints_ori:
        obs_offset = ((obstacle.x - waypoint[0]) ** 2 + (obstacle.y - waypoint[1]) ** 2) ** 0.5
        if obs_offset < 1.6:
            result["con_now"] = True
            result["construction_front"] = True
            result["cone_dis"] = distance
            result["con_pos"] = [obstacle.x, obstacle.y]
            result["con_pos_last"] = [obstacle.x, obstacle.y]
            result["matched"] = True
            return result
    return result


def should_skip_obstacle_type(obstacle_type):
    return obstacle_type in {'parking', 'tunnel', 'others'}


def construction_log_message(obstacle):
    return ('construction in front!', 'width:', obstacle.width, 'len:', obstacle.length)


def update_middle_lead_vehicle(lead_car_info, obstacle, longitudinal, obstacle_type):
    long_stand = lead_car_info['middle']['pre_long']
    if longitudinal >= long_stand:
        return False

    lead_car_info['middle']['pre_long'] = longitudinal
    lead_car_info['middle']['x'] = obstacle.x
    lead_car_info['middle']['y'] = obstacle.y
    lead_car_info['middle']['v'] = 0 if obstacle_type == 'pedestrian' else obstacle.v
    lead_car_info['middle']['a'] = obstacle.a
    lead_car_info['middle']['yaw'] = ((obstacle.yaw + 360) % 360) * math.pi / 180
    lead_car_info['middle']['width'] = obstacle.width
    lead_car_info['middle']['length'] = obstacle.length
    return True


def build_vehicle_tracking_arrays(car_found, car_info):
    if car_found:
        return (
            np.array([[car_info['middle']['x'], car_info['middle']['y'], car_info['middle']['yaw']]]),
            np.array([[car_info['middle']['length']]]),
            np.array([[car_info['middle']['v']]]),
        )

    return (
        np.array([[99999.0, 99999.0, 0.0]]),
        np.array([[99999.0]]),
        np.array([[99999.0]]),
    )


def evaluate_construction_distance_state(distance_to_cone, longitudinal_to_cone):
    return {
        "hold_min_speed_back_close": distance_to_cone < 18 and longitudinal_to_cone < 0,
        "hold_min_speed_front_close": distance_to_cone < 30 and longitudinal_to_cone > 0,
        "reroute_restore_window": 15 < distance_to_cone < 100 and longitudinal_to_cone < 0,
        "restore_original_window": 25 < distance_to_cone < 100 and longitudinal_to_cone < 0,
    }
