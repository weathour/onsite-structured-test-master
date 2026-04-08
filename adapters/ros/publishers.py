"""ROS control output publishers."""

import rospy
from control_msgs.msg import ControlCmd

from domain.models.control_command import ControlCommand


class ControlPublisher:
    def __init__(self, topic_config):
        self.publisher = rospy.Publisher(
            topic_config.control_topic, ControlCmd, queue_size=1
        )

    def publish(self, action):
        if isinstance(action, ControlCommand):
            acceleration = action.acceleration
            wheel_angle = action.wheel_angle
            gear = action.gear
            speed = action.speed
            light = action.light
        else:
            acceleration = action[0]
            wheel_angle = action[1]
            gear = 3
            speed = action[2]
            light = action[3]

        message = ControlCmd()
        message.acceleration = acceleration
        message.wheel_angle = wheel_angle
        message.gear = gear
        message.speed = speed
        message.light = light
        self.publisher.publish(message)
