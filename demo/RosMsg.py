import math
import time

from adapters.ros.converters import (
    build_obstacle_map_from_ros,
    build_trajectory_points_from_ros,
)
from adapters.ros.node import ensure_node
from adapters.ros.publishers import ControlPublisher
from adapters.ros.rviz_publishers import PathMarkerPublishers
from adapters.ros.subscribers import RosSubscriberSet
from adapters.ros.topics import load_topic_config


class RosMsg:
    def __init__(self):
        self.ego = [0, 0, 0, 0, 0, 0, 2, 5, 0, 0]
        self.obs = {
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
        self.trajectory = []
        self.last_ego = []
        self.ego_update_wall_time = 0.0
        self.ego_msg_count = 0

        self.topic_config = load_topic_config()
        self.control_topic = self.topic_config.control_topic
        self.local_path_topic = self.topic_config.local_path_topic
        self.global_path_topic = self.topic_config.global_path_topic

        ensure_node("msg_node")
        self.subscribers = RosSubscriberSet(
            self.topic_config, self.UpdateEgo, self.UpdateObs, self.UpdateTrajectory
        )
        self.control_publisher = ControlPublisher(self.topic_config)
        self.path_publishers = PathMarkerPublishers(self.topic_config)

        print(f"control_topic: {self.control_topic}")
        print(f"local_path_topic: {self.local_path_topic}")
        print(f"global_path_topic: {self.global_path_topic}")
        print(len(self.trajectory))

    def UpdateEgo(self, data):
        self.last_ego = self.ego
        self.ego = [
            data.frame_unmber,
            data.longitude,
            data.latitude,
            math.sqrt(data.velocity_x**2 + data.velocity_y**2),
            math.sqrt(data.accel_x**2 + data.accel_y**2),
            data.yaw,
            2,
            5,
            data.position_x,
            data.position_y,
        ]
        self.ego_update_wall_time = time.time()
        self.ego_msg_count += 1

    def UpdateObs(self, data):
        self.obs = build_obstacle_map_from_ros(data.objs, data.header.time_stamp)

    def UpdateTrajectory(self, data):
        self.trajectory = [
            [
                point.longitude,
                point.latitude,
                point.course_angle,
                point.speed,
                point.site_type,
            ]
            for point in build_trajectory_points_from_ros(data.value)
        ]

    def PubControl(self, action, global_path, local_path):
        self.control_publisher.publish(action)
        self.path_publishers.publish_paths(self.ego, global_path, local_path)
