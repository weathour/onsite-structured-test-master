"""ROS subscriber registration."""

import rospy
from device_msgs.msg import participantTrajectories
from perception_msgs.msg import PerceptionLocalization, PerceptionObjects


class RosSubscriberSet:
    def __init__(self, topic_config, on_ego, on_obstacles, on_trajectory):
        self.ego_subscriber = rospy.Subscriber(
            topic_config.ego_topic, PerceptionLocalization, on_ego
        )
        self.obstacle_subscriber = rospy.Subscriber(
            topic_config.perception_topic, PerceptionObjects, on_obstacles
        )
        self.trajectory_subscriber = rospy.Subscriber(
            topic_config.trajectory_topic, participantTrajectories, on_trajectory
        )
