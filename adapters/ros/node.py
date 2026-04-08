"""ROS node bootstrap helpers."""

import rospy


def ensure_node(node_name: str = "msg_node") -> None:
    if not rospy.core.is_initialized():
        rospy.init_node(node_name, anonymous=True)
