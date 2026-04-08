import numpy as np

from utils.observation import Observation


class TTC_Deceleration_Controller:
    def __init__(self, observation: Observation):
        self.max_deceleration = -3.0
        self.observation = observation

    def calculate_ttc(self, ego_velocity, target_velocity, relative_distance):
        relative_velocity = ego_velocity - target_velocity
        if relative_velocity <= 0.1:
            return np.inf

        return relative_distance / relative_velocity

    def get_deceleration(self, ttc):
        if ttc > 3.0:
            return 0.0, "No activation"
        if ttc > 2.0:
            return 0.0, "Warning"
        if ttc > 1.8:
            return 0.3 * self.max_deceleration, "30% deceleration"
        if ttc > 1.5:
            return 0.6 * self.max_deceleration, "60% deceleration"
        return self.max_deceleration, "100% deceleration"

    def calculate_distance(self, ego_x, ego_y, obj_x, obj_y, observation: Observation):
        _ = observation
        return np.sqrt((ego_x - obj_x) ** 2 + (ego_y - obj_y) ** 2)

    def process_all(self, observation: Observation):
        min_ttc = np.inf

        ego_x = self.observation.ego_info.x
        ego_y = self.observation.ego_info.y
        ego_v = self.observation.ego_info.v

        for obj_type in self.observation.object_info:
            for _, obj_info in self.observation.object_info[obj_type].items():
                obj_x = obj_info.x
                obj_y = obj_info.y
                obj_v = obj_info.v

                distance = self.calculate_distance(
                    ego_x, ego_y, obj_x, obj_y, observation
                )
                ttc = self.calculate_ttc(ego_v, obj_v, distance)
                if ttc < min_ttc:
                    min_ttc = ttc

        return min_ttc
