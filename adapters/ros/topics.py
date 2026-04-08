"""Centralized topic lookup."""

import os
from dataclasses import dataclass


@dataclass(frozen=True)
class TopicConfig:
    ego_topic: str = os.environ.get("REAL_CAR_LOCATION_TOPIC", "cicv_location")
    perception_topic: str = os.environ.get("REAL_CAR_PERCEPTION_TOPIC", "tpperception")
    trajectory_topic: str = os.environ.get(
        "REAL_CAR_TRAJECTORY_TOPIC", "test_trajectory_req"
    )
    control_topic: str = os.environ.get(
        "REAL_CAR_CONTROL_TOPIC", "cicv_control_cmd"
    )
    local_path_topic: str = os.environ.get(
        "REAL_CAR_LOCAL_PATH_TOPIC", "Local_Path"
    )
    global_path_topic: str = os.environ.get(
        "REAL_CAR_GLOBAL_PATH_TOPIC", "Global_Path"
    )


def load_topic_config() -> TopicConfig:
    return TopicConfig()
