#!/usr/bin/env python3
import csv
import math
import os
import time

import rospy

from common_msgs.msg import Header
from device_msgs.msg import participantTrajectories, posArray
from perception_msgs.msg import Object, PerceptionLocalization, PerceptionObjects


class MockInputsNode:
    def __init__(self):
        repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
        self.trajectory_csv = os.environ.get(
            'REAL_CAR_TRAJECTORY_CSV',
            os.path.join(repo_root, '20250320114306', 'location_20250320114306.csv'),
        )
        self.trajectory_sample_step = int(os.environ.get('REAL_CAR_TRAJECTORY_SAMPLE_STEP', '50'))
        self.obstacle_distance = float(os.environ.get('REAL_CAR_MOCK_OBS_DISTANCE', '30'))
        self.obstacle_speed_delta = float(os.environ.get('REAL_CAR_MOCK_OBS_SPEED_DELTA', '1'))
        self.perception_topic = os.environ.get('REAL_CAR_PERCEPTION_TOPIC', 'tpperception')
        self.trajectory_topic = os.environ.get('REAL_CAR_TRAJECTORY_TOPIC', 'test_trajectory_req')
        self.location_topic = os.environ.get('REAL_CAR_LOCATION_TOPIC', 'cicv_location')

        self.sequence_num = 0
        self.latest_ego = None

        rospy.init_node('mock_inputs_node', anonymous=True)
        self.perception_pub = rospy.Publisher(self.perception_topic, PerceptionObjects, queue_size=1)
        self.trajectory_pub = rospy.Publisher(self.trajectory_topic, participantTrajectories, queue_size=1, latch=True)
        rospy.Subscriber(self.location_topic, PerceptionLocalization, self.update_ego)

        self.trajectory_msg = self.build_trajectory_msg()
        self.trajectory_pub.publish(self.trajectory_msg)
        print(f"trajectory_topic: {self.trajectory_topic}")
        print(f"perception_topic: {self.perception_topic}")
        print(f"location_topic: {self.location_topic}")
        print(f"trajectory_points: {len(self.trajectory_msg.value)}")

    def update_ego(self, msg):
        self.latest_ego = msg

    def build_trajectory_msg(self):
        msg = participantTrajectories()
        msg.timestamp = int(time.time() * 1000)
        msg.timestampType = 'unix_ms'
        with open(self.trajectory_csv, newline='', encoding='utf-8') as csvfile:
            reader = csv.DictReader(csvfile)
            rows = list(reader)

        if not rows:
            raise RuntimeError(f'No trajectory rows found: {self.trajectory_csv}')

        sampled_rows = rows[::self.trajectory_sample_step]
        if sampled_rows[-1] is not rows[-1]:
            sampled_rows.append(rows[-1])

        for row in sampled_rows:
            point = posArray()
            point.longitude = float(row['field.longitude'])
            point.latitude = float(row['field.latitude'])
            point.courseAngle = float(row['field.yaw'])
            speed_mps = math.hypot(float(row['field.velocity_x']), float(row['field.velocity_y']))
            point.speed = max(1, int(round(speed_mps * 3.6)))
            msg.value.append(point)
        return msg

    def build_perception_msg(self):
        msg = PerceptionObjects()
        msg.header = Header()
        msg.header.sequence_num = self.sequence_num
        msg.header.time_stamp = time.time()
        msg.header.module_name = 'mock_inputs'
        msg.header.version = '1.0'

        if self.latest_ego is None:
            return msg

        ego_speed = math.hypot(self.latest_ego.velocity_x, self.latest_ego.velocity_y)
        obj = Object()
        obj.id = 5215
        obj.type = 0
        obj.x = self.obstacle_distance
        obj.y = 0.0
        obj.z = 0.0
        obj.xabs = self.latest_ego.position_x + self.obstacle_distance
        obj.yabs = self.latest_ego.position_y
        obj.vxabs = max(0.0, ego_speed - self.obstacle_speed_delta)
        obj.vyabs = 0.0
        obj.speed = max(0.0, ego_speed - self.obstacle_speed_delta)
        obj.heading = self.latest_ego.yaw
        obj.width = 2.0
        obj.length = 5.0
        obj.height = 1.8
        obj.confidence = 1.0
        msg.objs.append(obj)
        return msg

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            self.sequence_num += 1
            self.perception_pub.publish(self.build_perception_msg())
            rate.sleep()


if __name__ == '__main__':
    node = MockInputsNode()
    node.run()
