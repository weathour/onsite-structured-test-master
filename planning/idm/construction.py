"""Construction/reroute helpers for legacy IDM."""

from dataclasses import dataclass, field


@dataclass
class ConstructionState:
    all_line_flag: int = 1
    con_last: bool = False
    con_now: bool = False
    con_now_long: bool = False
    con_hold: bool = False
    con_time: float = 0
    con_pos_last: list = field(default_factory=lambda: [0, 0])
    id_now1: list = field(default_factory=list)
    id_next1: list = field(default_factory=list)
    id_next_use: list = field(default_factory=list)


def should_enable_construction_logic(ego_x, ego_y):
    if ego_x < 306320 and ego_y < 3805580:
        return False
    if ego_x > 306680 and ego_y < 3805700:
        return False
    if ego_x > 306880 and ego_y < 3805780:
        return False
    if ego_x > 306400 and ego_y < 3805550:
        return False
    return True


def should_start_construction_reroute(construction_front, all_line_flag):
    return construction_front and all_line_flag == 1


def should_refresh_construction_reroute(construction_state, all_line_flag):
    return construction_state['reroute_restore_window'] and all_line_flag == 0


def should_restore_original_route(construction_state, all_line_flag):
    return construction_state['restore_original_window'] and all_line_flag == 2


def build_construction_reroute_request(
    ego_x,
    ego_y,
    con_pos_list,
    map_mid_x,
    map_mid_y,
    left_id,
    right_id,
    next_id,
    base_line,
    passing_id,
    mode,
    route_anchor,
):
    return {
        'ego_xy': [ego_x, ego_y],
        'con_pos_list': con_pos_list,
        'map_mid_x': map_mid_x,
        'map_mid_y': map_mid_y,
        'left_id': left_id,
        'right_id': right_id,
        'next_id': next_id,
        'base_line': base_line,
        'passing_id': passing_id,
        'mode': mode,
        'route_anchor': route_anchor,
    }
