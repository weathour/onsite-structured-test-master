"""Configuration access for the IDM stack."""

from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class IdmRuntimeConfig:
    repo_root: Path
    default_xodr_path: Path
    default_trajectory_path: Path


@dataclass(frozen=True)
class IdmPlanningDefaults:
    acc_limit_set: float = 3.0
    jerk_limit: float = 49 * 0.02
    rot_limit: float = 0.68
    rot_rate_limit: float = 1.4 * 1.2
    global_max_speed: float = 50.0
    mac_acc: float = 1.0
    max_speed_set: float = 30 / 3.6
    min_speed_set: float = 1 / 3.6
    default_dt: float = 0.05
    cor: float = 0.001
    cor_init: float = -0.05
    num_paths: int = 1
    bp_lookahead_base: float = 6.5
    bp_lookahead_time: float = 1.5
    bp_lookahead_base_city: float = 15.0
    bp_lookahead_time_city: float = 1.5
    path_offset: float = 3.8
    circle_offsets: tuple = (-1.0, 1.0, 3.0)
    circle_radii: tuple = (1.5, 1.5, 1.5)
    time_gap: float = 0.5
    path_select_weight: float = 10.0
    slow_speed: float = 0.0
    high_speed: float = 40.0
    stop_line_buffer: float = 3.5
    lp_frequency_divisor: int = 1
    lp_frequency_divisor_highway: int = 1
    lp_frequency_divisor_city: int = 1
    interp_distance_res: float = 0.001


def load_runtime_config() -> IdmRuntimeConfig:
    repo_root = Path(__file__).resolve().parents[2]
    return IdmRuntimeConfig(
        repo_root=repo_root,
        default_xodr_path=repo_root / "changan-v1.2-20241019.xodr",
        default_trajectory_path=repo_root
        / "20250320114306"
        / "location_20250320114306.csv",
    )


def load_planning_defaults() -> IdmPlanningDefaults:
    return IdmPlanningDefaults()
