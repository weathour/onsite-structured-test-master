"""Conversions between ROS-adjacent data and domain objects."""

import os
import time

import numpy as np
from pyproj import Proj

from domain.models.control_command import ControlCommand
from domain.models.observation import Observation, ObjectStatus
from domain.models.trajectory import TrajectoryPoint


_LONLAT_TO_XY = Proj(proj="utm", zone=49, ellps="WGS84", preserve_units="m")
_EMPTY_OBSTACLE_MAP = {
    "vehicle": {},
    "bicycle": {},
    "pedestrian": {},
    "stopline": {},
    "construction": {},
    "tunnel": {},
    "parking": {},
    "cone": {},
    "crossing": {},
    "others": {},
}
_OBSTACLE_TYPE_MAP = {
    0: "vehicle",
    1: "vehicle",
    2: "pedestrian",
    3: "bicycle",
    5: "cone",
    17: "construction",
    18: "tunnel",
    19: "stopline",
    20: "parking",
    21: "crossing",
}


def _load_obstacle_id_filter():
    raw_value = os.environ.get("REAL_CAR_OBSTACLE_ID_FILTER", "").strip()
    if not raw_value:
        return None
    return {item.strip() for item in raw_value.split(",") if item.strip()}


_OBSTACLE_ID_FILTER = _load_obstacle_id_filter()


def new_observation() -> Observation:
    return Observation()


def build_observation_from_ros(ego, obstacles) -> Observation:
    observation = Observation()

    ego_x, ego_y = _LONLAT_TO_XY(ego[1], ego[2], inverse=False)
    observation.ego_info.x = ego_x
    observation.ego_info.y = ego_y
    observation.ego_info.v = ego[3]
    observation.ego_info.a = ego[4]
    observation.ego_info.yaw = ego[5]
    observation.ego_info.width = 2
    observation.ego_info.length = 5

    observation.erase_object_info()
    for obstacle_type, obstacle_map in obstacles.items():
        for obstacle_id, msg in obstacle_map.items():
            if _OBSTACLE_ID_FILTER is not None and obstacle_id not in _OBSTACLE_ID_FILTER:
                continue

            now_time = time.time()
            if np.abs(now_time - msg["time"]) > 2:
                print("obs time stamp not match")
                print(
                    "ros time: ",
                    now_time,
                    ", obs time: ",
                    msg["time"],
                    ", det time: ",
                    np.abs(now_time - msg["time"]),
                )
                continue

            if obstacle_type in observation.object_info.keys():
                obj_name = str(obstacle_id)
                if obj_name not in observation.object_info[obstacle_type].keys():
                    observation.object_info[obstacle_type][obj_name] = ObjectStatus()
                observation.object_info[obstacle_type][obj_name].x = msg["x"]
                observation.object_info[obstacle_type][obj_name].y = msg["y"]
                observation.object_info[obstacle_type][obj_name].v = msg["v"]
                observation.object_info[obstacle_type][obj_name].a = msg["a"]
                observation.object_info[obstacle_type][obj_name].yaw = msg["yaw"]
                observation.object_info[obstacle_type][obj_name].width = msg["width"]
                observation.object_info[obstacle_type][obj_name].length = msg["length"]
                observation.object_info[obstacle_type][obj_name].time = msg["time"]

    return observation


def build_control_command(action, speed, light, gear=3) -> ControlCommand:
    return ControlCommand(
        acceleration=action[0],
        wheel_angle=action[1],
        speed=speed,
        light=light,
        gear=gear,
    )


def control_command_to_action_list(command: ControlCommand):
    return [
        command.acceleration,
        command.wheel_angle,
        command.speed,
        command.light,
    ]


def build_trajectory_points_from_ros(message_points):
    return [
        TrajectoryPoint(
            longitude=point.longitude,
            latitude=point.latitude,
            course_angle=point.courseAngle,
            speed=point.speed,
            site_type=getattr(point, "siteType", 2),
        )
        for point in message_points
    ]


def build_obstacle_map_from_ros(message_objects, timestamp):
    obstacle_map = {key: {} for key in _EMPTY_OBSTACLE_MAP}
    for message_object in message_objects:
        obstacle_type = _OBSTACLE_TYPE_MAP.get(message_object.type, "others")
        obstacle_map[obstacle_type][str(message_object.id)] = {
            "x": message_object.xabs,
            "y": message_object.yabs,
            "v": message_object.speed,
            "a": 0,
            "yaw": message_object.heading,
            "width": message_object.width,
            "length": message_object.length,
            "time": timestamp,
        }
    return obstacle_map
