"""Map and trajectory path resolution for IDM."""

import os
from pathlib import Path

from planning.idm.config import load_runtime_config


def resolve_xodr_path() -> Path:
    config = load_runtime_config()
    return Path(os.environ.get("REAL_CAR_XODR_PATH", str(config.default_xodr_path)))


def resolve_trajectory_csv_path() -> Path:
    config = load_runtime_config()
    return Path(
        os.environ.get(
            "REAL_CAR_TRAJECTORY_CSV", str(config.default_trajectory_path)
        )
    )


def load_downsampled_trajectory(step: int = 100):
    import pandas as pd
    from pyproj import Proj

    file_path = resolve_trajectory_csv_path()
    if not file_path.exists():
        raise FileNotFoundError(f"trajectory csv not found: {file_path}")

    data = pd.read_csv(file_path)
    latitude_values = data["field.latitude"]
    longitude_values = data["field.longitude"]
    yaw_values = data["field.yaw"]

    lonlat_to_xy = Proj(proj="utm", zone=49, ellps="WGS84", preserve_units="m")
    ego_x, ego_y = lonlat_to_xy(longitude_values, latitude_values, inverse=False)

    trajectory = []
    for i in range(len(ego_x)):
        trajectory.append([ego_x[i], ego_y[i], yaw_values[i], 15])

    downsampled = [trajectory[i] for i in range(0, len(trajectory), step)]
    if trajectory and downsampled[-1] != trajectory[-1]:
        downsampled.append(trajectory[-1])
    return downsampled
