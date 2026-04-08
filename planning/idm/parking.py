"""Parking-mode helpers for legacy IDM."""

from parking_planner import ParkingPathPlanner


PARKING_START_POS = (306882, 3805746.5)


def detect_parking_mode(ego_x, ego_y, anchor_x=306882, anchor_y=3805746.5, threshold=3):
    distance = ((ego_x - anchor_x) ** 2 + (ego_y - anchor_y) ** 2) ** 0.5
    return distance < threshold


def build_parking_path(parking_index, start_pos=PARKING_START_POS):
    planner = ParkingPathPlanner(start_pos, parking_index, plot=False)
    return planner.get_path_points()


def filter_parking_waypoints(parking_line, ego_x):
    local_waypoints = []
    for waypoint in parking_line:
        if waypoint[0] <= ego_x:
            local_waypoints.append(waypoint)
    return local_waypoints


def find_available_parking_index(object_info, centroid_points, threshold, default_index=-1):
    candidate_index = default_index
    for index in range(5):
        parking_distance = 999
        for obstacle_type, obstacle_group in object_info.items():
            if obstacle_type == 'parking':
                continue
            for obstacle in obstacle_group.values():
                distance = ((obstacle.x - centroid_points[index][0]) ** 2 + (obstacle.y - centroid_points[index][1]) ** 2) ** 0.5
                if distance < parking_distance:
                    parking_distance = distance
        if parking_distance > threshold:
            candidate_index = index + 1
    return candidate_index


def reached_parking_slot(ego_x, ego_y, centroid_points, parking_index, threshold=2.0):
    distance = ((ego_x - centroid_points[parking_index - 1][0]) ** 2 + (ego_y - centroid_points[parking_index - 1][1]) ** 2) ** 0.5
    return distance < threshold, distance


def should_stop_parking(local_waypoints, reached_slot):
    return len(local_waypoints) < 3 or reached_slot


def apply_parking_speed_profile(control, local_waypoints, ego_speed, dt):
    control[0] = (local_waypoints[1][2] - ego_speed) / dt
    return control


def prepare_parking_execution(parking_line, ego_x, ego_y, centroid_points, parking_index):
    local_waypoints = filter_parking_waypoints(parking_line, ego_x)
    reached_slot, distance = reached_parking_slot(
        ego_x,
        ego_y,
        centroid_points,
        parking_index,
    )
    should_stop = should_stop_parking(local_waypoints, reached_slot)
    return {
        "local_waypoints": local_waypoints,
        "reached_slot": reached_slot,
        "distance": distance,
        "should_stop": should_stop,
    }
