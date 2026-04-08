"""RViz path marker publishers."""

import numpy as np
import rospy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker


class PathMarkerPublishers:
    def __init__(self, topic_config):
        self.local_path_publisher = rospy.Publisher(
            topic_config.local_path_topic, Marker, queue_size=10
        )
        self.global_path_publisher = rospy.Publisher(
            topic_config.global_path_topic, Marker, queue_size=10
        )

    def publish_paths(self, ego, global_path, local_path):
        current_x = ego[8]
        current_y = ego[9]
        current_yaw = -1 * ((ego[5] - 90) % 360) * 3.14 / 180

        vehicle_global_path = []
        for point in global_path:
            translated_x = point[0] - current_x
            translated_y = point[1] - current_y
            rotated_x = translated_x * np.cos(current_yaw) - translated_y * np.sin(
                current_yaw
            )
            rotated_y = translated_x * np.sin(current_yaw) + translated_y * np.cos(
                current_yaw
            )
            vehicle_global_path.append((rotated_x, rotated_y))

        global_marker = self._new_marker(0.0, 1.0, 1.0)
        for point in vehicle_global_path:
            global_marker.points.append(
                Point(x=float(point[0]), y=float(point[1]), z=0.0)
            )
        self.global_path_publisher.publish(global_marker)

        vehicle_local_path = []
        for i in range(len(local_path[0])):
            translated_x = local_path[0][i] - current_x
            translated_y = local_path[1][i] - current_y
            rotated_x = translated_x * np.cos(current_yaw) - translated_y * np.sin(
                current_yaw
            )
            rotated_y = translated_x * np.sin(current_yaw) + translated_y * np.cos(
                current_yaw
            )
            vehicle_local_path.append((rotated_x, rotated_y))

        local_marker = self._new_marker(1.0, 0.0, 0.0)
        for point in vehicle_local_path:
            local_marker.points.append(
                Point(x=float(point[0]), y=float(point[1]), z=0.0)
            )
        self.local_path_publisher.publish(local_marker)

    @staticmethod
    def _new_marker(red, green, blue):
        marker = Marker()
        marker.header.frame_id = "car"
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.1
        marker.color.a = 1.0
        marker.color.r = red
        marker.color.g = green
        marker.color.b = blue
        return marker
