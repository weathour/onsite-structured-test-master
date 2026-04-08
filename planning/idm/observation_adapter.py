"""Observation adaptation helpers for legacy IDM internals."""


def build_legacy_planner_observation(observation):
    return {
        'vehicle_info': {
            'ego': {
                'a': observation.ego_info.a,
                'rot': observation.ego_info.rot,
                'x': observation.ego_info.x,
                'y': observation.ego_info.y,
                'v': observation.ego_info.v,
                'yaw': observation.ego_info.yaw,
                'width': observation.ego_info.width,
                'length': observation.ego_info.length,
            },
        },
        'test_setting': {
            't': observation.test_info['t'],
            'dt': observation.test_info['dt'],
            'end': observation.test_info['end'],
        },
        'test_info:': {
            't': observation.test_info['t'],
            'dt': observation.test_info['dt'],
            'end': observation.test_info['end'],
        },
    }
