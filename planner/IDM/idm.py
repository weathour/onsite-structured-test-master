from __future__ import print_function
from __future__ import division

# System level imports
import os
import sys
import traceback
script_directory = os.path.dirname(os.path.abspath(__file__))
sys.path.append(script_directory)
import math
import numpy as np
import controller2d
import local_planner
import behavioural_planner
import velocity_planner
import matplotlib.pyplot as plt
import random
import time
from pyproj import Proj
import linecache
import xml.etree.ElementTree as ET
import pandas as pd

from scipy.interpolate import interp1d
from scipy.optimize import minimize
from scipy.linalg import lstsq
from scipy.signal import savgol_filter

from global_path_planner import global_path, AStar_Global_Planner
from opendrive2discretenet.opendrive_pa import parse_opendrive
# from map_utm import test_all_line
# from map_utm import map_utm
# from map_utm_new import map_utm, pa_wa,wa_po_cir
from global_path_interpolation import interpolate_points
from global_path_12 import map_data_process, find_surround
# from global_path_2 import data, data_27, data_29, data_28

from test03 import cal_refer_path_info, obs_process, cal_egoinfo
from test11 import dynamic_programming
from test05 import GenerateConvexSpace, path_index2s
from test06 import cal_plan_start_s_dotanddot2, SpeedPlanningwithQuadraticPlanning
from test09 import project_curvature_and_heading, cal_localwaypoints
from collision_checker_1 import collision_check
from obstacle_prediction import extract_nearby_vehicles
from obstacle_prediction import obstacle_prediction

from position_pid import PositionPID
from PID_controll import PIDAngleController
from planning.idm.collision_flow import (
    apply_collision_context,
    build_obstacle_scan_decision,
    build_future_obstacle_points,
    compute_obstacle_relative_state,
    initialize_obstacle_scan_state,
    resolve_stopline_lateral_block,
    scan_future_collision_along_waypoints,
    update_obstacle_presence,
)
from planning.idm.config import load_planning_defaults
from planning.idm.decision_flow import (
    StopState,
    apply_stop_state,
    apply_stopline_state,
    clamp_desired_speed,
    compute_desired_speed_seed,
    snapshot_stop_state,
    snapshot_stopline_state,
    update_collision_stop_state,
    update_stopline_state,
)
from planning.idm.local_planning import (
    build_control_command,
    build_control_tail_context,
    build_car_state_arrays,
    build_local_planning_state,
    build_path_handoff_context,
    build_reference_waypoints,
    clamp_acceleration_by_jerk,
    compute_path_yaw,
    compute_velocity_profile,
    compute_lead_vehicle_lookahead,
)
from planning.idm.construction import (
    ConstructionState,
    build_construction_reroute_request,
    should_enable_construction_logic,
    should_refresh_construction_reroute,
    should_restore_original_route,
    should_start_construction_reroute,
)
from planning.idm.map_loader import (
    load_downsampled_trajectory,
    resolve_xodr_path,
)
from planning.idm.observation_adapter import build_legacy_planner_observation
from planning.idm.parking import (
    apply_parking_speed_profile,
    build_parking_path,
    detect_parking_mode,
    filter_parking_waypoints,
    find_available_parking_index,
    prepare_parking_execution,
    reached_parking_slot,
    should_stop_parking,
)
from planning.idm.obstacle_filter import (
    build_follow_tracking_info,
    build_lane_tracking_info,
    build_vehicle_tracking_arrays,
    compute_relative_metrics,
    compute_waypoint_offset,
    construction_log_message,
    default_obstacle_thresholds,
    evaluate_cone_state,
    evaluate_construction_distance_state,
    evaluate_crossing_state,
    evaluate_pedestrian_state,
    evaluate_stopline_state,
    filter_forward_points,
    iter_obstacle_items,
    should_skip_obstacle_type,
    update_middle_lead_vehicle,
)
from planning.idm.reference_path import (
    build_reference_points,
    compute_desired_speed_from_gap,
    compute_max_gap,
    compute_path_bearings,
    convert_waypoints_to_xy,
    determine_signal_light,
    find_distance_target_index,
    find_nearest_path_index,
    slice_waypoint_windows,
)
from planning.idm.ttc import TTC_Deceleration_Controller

# Script level imports
sys.path.append(os.path.abspath(sys.path[0] + '/..'))
CONTROLLER_OUTPUT_FOLDER = os.path.dirname(os.path.realpath(__file__)) +\
                           '/controller_output/'

class IDM():

    def __init__(self):
        planning_defaults = load_planning_defaults()
        self.repo_root = os.path.abspath(os.path.join(script_directory, '..', '..'))
        # self.start_pos = {}
        # self.goal_pos = {}

        self.start_pos = {
            'x': 0,
            'y': 0,
        }
        self.goal_pos = {
            'x': [0,0],
            'y': [0,0],
        }

        self.map_mid_x = []
        self.map_mid_y = []
        self.next_id = []
        self.pre_id = []
        self.left_id = []
        self.right_id = []
        self.point2id = []
        self.all_line1 = []
        self.passing_id = []
        self.construction_state = ConstructionState()

        self.scenario_info = {}
        self.frame = 0
        self.dt = 0
        self.scene_t = 0
        self.hyperparameters = {
            'max_accel': 2.0,
            'max_steering': 0.68,
            'overtaking_speed': 15.0
        }
        self.con_ite = 1
        self.high_state = 0
        self.scene_round = False
        self.scene_mixed = False
        self.scene_merge = False
        self.scene_mid_inter = False
        self.scene_mix_straight = False
        self.scene_crossing = False
        self.scene_intersection = False
        self.scene_straight_straight = False

        self.None_later_control = True
        self.None_later_control_highway = True
        self.None_later_control_city = True

        self.path_all_false = False

        self.middle_follow_distance = -1
        self.init_yaw = 0
        self.Initial_v = 10

        # 动力学约束
        self.ACC_LIMIT_SET = 3 # m/s^2 9.8 2.5
        self._apply_planning_defaults(planning_defaults)

        self.pre_obs_id = [[], [], [], [], [], []]
        self.pre_obs = [{}, {}, {}, {}, {}, {}]
        self.obs_check_time = 3
        self.stop_state = StopState()
        self.stopline_state = StopState()
        self.stop_ped_index = 0
        self.stop_ped_time = 0
        self.stop_ped_long_index = 0
        self.default_dt = planning_defaults.default_dt
        self.cor = planning_defaults.cor
        self.cor_init = planning_defaults.cor_init
        self.path_yaw = []

        self.parking_mode = False
        self.parking_line = []

        self.waypoints = []
        self.pre_waypoints = []
        self.waypoints_ori = []
        self.pre_local_waypoints = None
        self.pre_u0 = np.array([0.0, 0.0])
        self.controller = []
        self.pre_control = []
        """
        Configurable params
        """
        # Planning Constants
        self.NUM_PATHS = planning_defaults.num_paths
        self.BP_LOOKAHEAD_BASE = planning_defaults.bp_lookahead_base
        self.BP_LOOKAHEAD_TIME = planning_defaults.bp_lookahead_time
        self.BP_LOOKAHEAD_BASE_CITY = planning_defaults.bp_lookahead_base_city
        self.BP_LOOKAHEAD_TIME_CITY = planning_defaults.bp_lookahead_time_city
        self.PATH_OFFSET = planning_defaults.path_offset
        self.CIRCLE_OFFSETS = list(planning_defaults.circle_offsets)
        self.CIRCLE_RADII = list(planning_defaults.circle_radii)
        self.TIME_GAP = planning_defaults.time_gap
        self.PATH_SELECT_WEIGHT = planning_defaults.path_select_weight
        self.A_MAX = self.hyperparameters['max_accel']  # m/s^2
        self.SLOW_SPEED = planning_defaults.slow_speed
        self.HIGH_SPEED = planning_defaults.high_speed
        self.STOP_LINE_BUFFER = planning_defaults.stop_line_buffer
        self.LP_FREQUENCY_DIVISOR = planning_defaults.lp_frequency_divisor  # Frequency divisor to make the
                                    # local planner operate at a lower
                                    # frequency than the controller
                                    # (which operates at the simulation
                                    # frequency). Must be a natural
                                    # number.
        self.LP_FREQUENCY_DIVISOR_HIGHWAY = planning_defaults.lp_frequency_divisor_highway
        self.LP_FREQUENCY_DIVISOR_CITY = planning_defaults.lp_frequency_divisor_city

        # Path interpolation parameters
        self.INTERP_DISTANCE_RES = planning_defaults.interp_distance_res
        self.lp = []
        self.bp = []
        self.scene_info = {}

        self.all_line = []  # [[x, y, heading(rad), speed(km/h)], []]
        self.all_line_ori = []
        self.ref_line = []  # [[x, y, heading(rad), speed(km/h)], []]
        self.lonlat2xy = Proj(proj='utm', zone=49, ellps='WGS84', preserve_units='m')
        self.lonlat2xy_2 = Proj('+proj=tmerc +lon_0=108.90577060170472 +lat_0=34.37650478465651 +ellps=WGS84')
        self.map = []  # [{'mid' : [lon, lat], 'left' : [lon, lat], 'right' : [lon, lat]}, {}]
        self.map_mid = [[], []]
        self.map_left = [[], []]
        self.map_right = [[], []]
        self.glo_time = 0
        self.dur_time = 0
        self.pre_time = 0
        self.last_path_id = 0
        self.light = 0
        self.xodr_map = 0
        self.long_con_pos = [0,0]
        self.long_con_len = 0

        self.construction_logic = True
        self.parking_index = -1
        self.cross_front = False
        self.cost_time = 0

        self.con_pos_list_temp = []
        self.con_pos_list = []
        self.con_pos_list_long = []
        self.construction_front_long = False
        self.construction_state.con_now_long = False

        front_off = 0
        self.yaw = 351.6584167480469
        self.centroid_points = [
            (306844.96605773113 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
             3805730.6312567405 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)),
            (306845.40139754774 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
             3805733.1049620174 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)),
            (306845.8250695863 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
             3805735.570586978 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)),
            (306846.2300618015 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
             3805738.0227288734 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)),
            (306846.63988169364 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
             3805740.485866761 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180))
        ]

        # xodr_path = 'changda_centerpoint.xodr'
        # xodr_path = 'changan-v1.2-20241019.xodr'
        self._initialize_map_resources()

        # self.map = map_utm
        # for i in self.map:
        #     for xx in range(len(i['mid'])):
        # #         # self.map_mid[0].append(round(i['mid'][xx][0],5))
        # #         # self.map_mid[1].append(round(i['mid'][xx][1],5))
        #         self.map_mid[0].append(i['mid'][xx][0])
        #         self.map_mid[1].append(i['mid'][xx][1])
        #     for xx in range(len(i['left'])):
        #         self.map_left[0].append(i['left'][xx][0])
        #         self.map_left[1].append(i['left'][xx][1])
        #     for xx in range(len(i['right'])):
        #         self.map_right[0].append(i['right'][xx][0])
        #         self.map_right[1].append(i['right'][xx][1])
        # data_1 = interpolate_points(data, 10)
        # test_all_line = find_global_path(map_utm, data_1)
        # line_x,line_y = [], []
        # for i in range(len(test_all_line)):
        #     line_x.append(test_all_line[i][0])
        #     line_y.append(test_all_line[i][1])
        # # road_x,road_y = self.get_discretelanes_road(xodr_path,5)
        # # plt.scatter(road_x,road_y, color="C7", s=1)
        # plt.scatter(self.map_mid[0], self.map_mid[1], color="C1", s=1)
        # plt.scatter(self.map_left[0], self.map_left[1], color="C7", s=1)
        # plt.scatter(self.map_right[0], self.map_right[1], color="C7", s=1)
        # plt.scatter(line_x, line_y, color="C3", s=1)
        # plt.scatter(data_1[:,0], data_1[:,1], color="C2", s=1)
        # centroid_points = [
        #     (306844.9660617672, 3805730.6311736056),
        #     (306845.4014015838, 3805733.1048788824),
        #     (306845.8250736222, 3805735.5705038416),
        #     (306846.2300658374, 3805738.0226457366),
        #     (306846.6398857295, 3805740.485783625)
        # ]
        # # 绘制中心点
        # for center in centroid_points:
        #     plt.scatter(center[0], center[1], color='blue', marker='o', label='Parking Center')
        #     plt.scatter(306882, 3805746.5, color='blue', marker='o')
        # line_1_xy = [[], []]
        # for i in line_1:
        #     line_1_xy[0].append(i[0])
        #     line_1_xy[1].append(i[1])
        # plt.scatter(line_1_xy[0], line_1_xy[1], color="C2", s=1)
        # plt.show()
        # file_road = open('test_road_10.txt', 'a')
        # file_road.write(str(self.map) + '\n')
        # file_road.close()

    def _apply_planning_defaults(self, planning_defaults):
        self.ACC_LIMIT_SET = planning_defaults.acc_limit_set
        self.ACC_LIMIT = self.ACC_LIMIT_SET
        self.JERK_LIMIT = planning_defaults.jerk_limit
        self.ROT_LIMIT = planning_defaults.rot_limit
        self.ROT_RATE_LIMIT = planning_defaults.rot_rate_limit
        self.GLOBAL_MAX_SPEED = planning_defaults.global_max_speed
        self.MAC_ACC = planning_defaults.mac_acc
        self.max_speed_set = planning_defaults.max_speed_set
        self.min_speed_set = planning_defaults.min_speed_set
        self.max_speed_desired = self.max_speed_set
        self.default_dt = planning_defaults.default_dt
        self.cor = planning_defaults.cor
        self.cor_init = planning_defaults.cor_init

    def _initialize_map_resources(self):
        xodr_path = resolve_xodr_path()
        if not os.path.exists(xodr_path):
            raise FileNotFoundError(f"IDM map file not found: {xodr_path}")
        self.calmap(str(xodr_path))

    def _initialize_runtime_components(self):
        stopsign_fences = np.array([
            [self.goal_pos['x'][0], self.goal_pos['y'][0], self.goal_pos['x'][1], self.goal_pos['y'][1]]
        ])
        self.A_MAX = self.ACC_LIMIT
        self.lp = local_planner.LocalPlanner(
            self.NUM_PATHS,
            self.PATH_OFFSET,
            self.CIRCLE_OFFSETS,
            self.CIRCLE_RADII,
            self.PATH_SELECT_WEIGHT,
            self.TIME_GAP,
            self.A_MAX,
            self.SLOW_SPEED,
            self.STOP_LINE_BUFFER,
        )
        self.bp = behavioural_planner.BehaviouralPlanner(self.BP_LOOKAHEAD_BASE, stopsign_fences)
        self.controller = controller2d.Controller2D(self.waypoints)
        self.waypoints = []

    def _load_reference_trajectory(self):
        self.all_line = load_downsampled_trajectory()
        self.all_line_ori = self.all_line

    def _prepare_map_indices(self):
        self.map_mid_x, self.map_mid_y, self.next_id, self.pre_id, self.left_id, self.right_id = map_data_process(
            self.map)

    def init(self, scenario_dict):
        print("-------------------------LATTICE_2 INIT-------------------------")
        # print(scenario_dict)
        # self.LineLonLat2XY(scenario_dict)
        # print('xodr:', scenario_dict['source_file']['xodr'])
        # print('init_scenario_dict:', scenario_dict)
        self.glo_time = time.time()
        self.scenario_info = scenario_dict
        self._initialize_runtime_components()
        # self.all_line = []
        print('all_line_len:', len(self.all_line))
        # exit(0)

        self._load_reference_trajectory()
        
        print(len(self.all_line))
        # exit(0)
        # self.LineLonLat2XY(scenario_dict)
        self._prepare_map_indices()
        ref_point = build_reference_points(self.all_line)
        # print(111,  ref_point)
        # exit(0)

        # self.all_line, self.point2id, self.passing_id = find_global_path(ref_point, ref_point[0],
        #                                                                     self.map_mid_x,
        #                                                                     self.map_mid_y, self.left_id,
        #                                                                     self.right_id,
        #                                                                     self.next_id, self.pre_id)
        # self.all_line = data_path
        # self.map_mid_x, self.map_mid_y, self.next_id, self.pre_id, self.left_id, self.right_id = map_data_process(
        #     self.map)
        # ref_point = []
        # for i1 in range(len(self.all_line)):
        #     ref_point.append([self.all_line[i1][0], self.all_line[i1][1]])
        # self.all_line, self.point2id = find_global_path(ref_point, ref_point[0], self.map_mid_x,
        #                                                 self.map_mid_y, self.left_id, self.right_id,
        #                                                 self.next_id, self.pre_id)

        # self.cost_time = time.time() - now_time
        # print('map_cal_time:', self.cost_time)
        #
        # aa = [[], []]
        # for glpa in self.all_line:
        #     aa[0].append(glpa[0])
        #     aa[1].append(glpa[1])
        # for i in self.map:
        #     for xx in range(len(i['mid'])):
        #         self.map_mid[0].append(i['mid'][xx][0])
        #         self.map_mid[1].append(i['mid'][xx][1])
        #     for xx in range(len(i['left'])):
        #         self.map_left[0].append(i['left'][xx][0])
        #         self.map_left[1].append(i['left'][xx][1])
        #     for xx in range(len(i['right'])):
        #         self.map_right[0].append(i['right'][xx][0])
        #         self.map_right[1].append(i['right'][xx][1])
        #
        # plt.scatter(self.map_mid[0], self.map_mid[1], color="C1", s=1)
        # plt.scatter(self.map_left[0], self.map_left[1], color="C7", s=1)
        # plt.scatter(self.map_right[0], self.map_right[1], color="C7", s=1)
        # plt.scatter(aa[0], aa[1], color="C2", s=1)
        # plt.show()

            # self.init_replay()
        print("----------------------------------------------------------------")
        return self.all_line
        # parse_opendrive(scenario_dict['source_file']['xodr'])

    def LineLonLat2XY(self, scenario_dict):
        """??????????xy"""
        if len(scenario_dict['task_info']['waypoints']) != 0:
            self.all_line.extend(
                convert_waypoints_to_xy(
                    self.lonlat2xy,
                    scenario_dict['task_info']['waypoints'],
                )
            )

    def _normalize_observation_for_act(self, observation):
        self.start_pos = {
            'x': observation.ego_info.x,
            'y': observation.ego_info.y,
        }
        if observation.test_info['dt'] == 0:
            observation.test_info['dt'] = 0.1
        self.dt = observation.test_info['dt']
        observation.ego_info.yaw = ((observation.ego_info.yaw + 360) % 360) * np.pi / 180
        return observation

    def _run_act_real_with_fallback(self, observation):
        try:
            action, best_path, self.waypoints = self.act_real(observation)
        except Exception:
            traceback.print_exc()
            action = [0, 0]
            best_path = [[], []]
            self.waypoints = []
        return action, best_path, self.waypoints

    def _apply_ttc_guard(self, action, observation):
        ttc_controller = TTC_Deceleration_Controller(observation)
        ttc = ttc_controller.process_all(observation)

        if ttc <= 1:
            action[0] = -3
        elif ttc <= 2:
            action[0] = -2
        elif ttc <= 3:
            action[0] = -1
        return action

    def _build_internal_observation(self, observation):
        return build_legacy_planner_observation(observation)

    def act(self, observation):

        # observation.ego_info.x = 306198.66597001685
        # observation.ego_info.y = 3805557.6506158547
        # init_bear = math.atan2(3805557.6506158547 - 3805558.8000898366, 306198.66597001685 - 306198.8830632826)
        # observation.ego_info.yaw = math.degrees(init_bear)

        start_time = time.time()
        observation = self._normalize_observation_for_act(observation)

        print('map_cal_time:', self.cost_time)
        print(observation.ego_info.x)
        print(observation.ego_info.y)
        print(observation.ego_info.v)

        action, best_path, self.waypoints = self._run_act_real_with_fallback(observation)
        end_time = time.time()
        dur_time = end_time - start_time
        print(f"cost_time: {dur_time:.6f} s")

        action = self._apply_ttc_guard(action, observation)
        action[1] = action[1] * 180 / np.pi

        self.pre_time = time.time()
        return [action[0], action[1]], best_path, self.waypoints

    def act_parking(self, observation):
        obs = self._build_internal_observation(observation)
        self_v = obs['vehicle_info']['ego']['v']
        self_x = obs['vehicle_info']['ego']['x']
        self_y = obs['vehicle_info']['ego']['y']
        self_yaw = obs['vehicle_info']['ego']['yaw']
        self_width = obs['vehicle_info']['ego']['width']
        self_length = obs['vehicle_info']['ego']['length']

        parking_index = 5
        print('This is parking mode, parking_index = ', parking_index)
        # if self_x < 306375:
        #     self.path_all_false = False
        # elif self_x > 306650 and self_y < 3805680:
        #     self.path_all_false = False
        # # elif self_y > 3805730:
        # #     self.path_all_false = False
        # else:
        #     self.path_all_false = True

        if self.parking_line == []:
            self.parking_line = build_parking_path(parking_index)
        parking_execution = prepare_parking_execution(
            self.parking_line,
            self_x,
            self_y,
            self.centroid_points,
            parking_index,
        )
        if parking_execution['should_stop']:
            return [-2, 0]
        u0 = self.generate_control(parking_execution['local_waypoints'], obs)
        u0 = apply_parking_speed_profile(
            u0,
            parking_execution['local_waypoints'],
            self_v,
            self.dt,
        )

        return u0

    def act_real(self, observation):
        hi_start_time = time.time()
        # print('observation:', observation)
        # print('observation:', observation.test_info['t'])
        observation = self.check_obs(observation)

        self.scene_t = observation.test_info['t']
        obs = self._build_internal_observation(observation)
        # print('obs:', obs)
        middle_lead_car_found = False
        middle_follow_car_found = False
        front_obs_exist = False
        stopline_front = False
        ped_front = False
        cross_front = False
        construction_front = False
        construction_front_long = True
        long_constru = False

        coll_future = False
        stop_sign_pos = [0, 0]
        best_path = [[], []]
        cone_dis = 99
        con_pos = [0, 0]
        # con_pos_list = []

        # print(observation)
        # print(obs['vehicle_info']['ego']['x'],obs['vehicle_info']['ego']['y'])
        # temp_x, temp_y = self.lonlat2xy(obs['vehicle_info']['ego']['x'], obs['vehicle_info']['ego']['y'], inverse=False)
        # print(temp_x,temp_y)

        # print('vehi:', vehi)
        self_v = obs['vehicle_info']['ego']['v']
        self_x = obs['vehicle_info']['ego']['x']
        self_y = obs['vehicle_info']['ego']['y']
        self_yaw = obs['vehicle_info']['ego']['yaw']
        self_width = obs['vehicle_info']['ego']['width']
        self_length = obs['vehicle_info']['ego']['length']
        road_offset = 0.5
        # road_info = parse_opendrive(str(self.scenario_info['name']))
        # road_width = abs(road_info.discretelanes[0].left_vertices[0][1] - \
        #                  road_info.discretelanes[0].right_vertices[0][1])
        road_width = 3.5

        # if self_x < 306375:
        #     self.construction_logic = False
        # elif self_x > 306650 and self_y < 3805680:
        #     self.construction_logic = False
        # # elif self_y > 3805730:
        # #     self.construction_logic = False
        # else:
        #     self.construction_logic = True
        self.construction_logic = should_enable_construction_logic(self_x, self_y)

        obs_now_id = []
        for id in observation.object_info:
            obs_now_id.append(id)
        if obs_now_id == []:
            self.ACC_LIMIT = 0.8
        else:
            self.ACC_LIMIT = self.ACC_LIMIT_SET

        #if self_v < 1.5:
        #    self.ACC_LIMIT = 0.8
        #else:
        #    self.ACC_LIMIT = self.ACC_LIMIT_SET
        if self.cor_init > 0.05:
            self.cor_init = 0.01

        if detect_parking_mode(self_x, self_y):
            self.parking_mode = True

        self.waypoints = []
        if self.parking_mode:
            self.construction_logic = False
            # parking_index = -1
            if self.parking_line == []:
                if self_x >= 0 and self_y >= 0:
                    self.parking_index = find_available_parking_index(
                        observation.object_info,
                        self.centroid_points,
                        threshold=2.0,
                        default_index=self.parking_index,
                    )
                    if self.parking_index < 0:
                        self.parking_index = 5
                    self.parking_line = build_parking_path(self.parking_index)

            parking_index_now = find_available_parking_index(
                observation.object_info,
                self.centroid_points,
                threshold=1.5,
                default_index=-1,
            )
            if parking_index_now < self.parking_index and parking_index_now > 0:
                self.parking_index = parking_index_now
                self.parking_line = build_parking_path(self.parking_index)
            print('This is parking mode, parking_index = ', self.parking_index)
            self.waypoints = self.parking_line
            reached_slot, _ = reached_parking_slot(
                self_x,
                self_y,
                self.centroid_points,
                self.parking_index,
            )
            if reached_slot:
                return [-1.0, 0], best_path, self.waypoints

        if self.waypoints == []:
            if self.all_line == []:
                return [-1.5, 0], best_path, self.waypoints
                # self.cor_init += 0.01
                # return [-1.5, -0.021]  # arm003
                # return [-1.5 - self.cor_init, self.cor_init]

                self.waypoints = []
                small_path_x = []
                small_path_y = []
                for m in range(0, 500, 1):
                    path_y = m * 0.1 * math.sin(obs['vehicle_info']['ego']['yaw']) + obs['vehicle_info']['ego']['y']
                    path_x = m * 0.1 * math.cos(obs['vehicle_info']['ego']['yaw']) + obs['vehicle_info']['ego']['x']
                    small_path_x.append(path_x)
                    small_path_y.append(path_y)
                v_max_global = np.ones(len(small_path_x)) * 10
                self.waypoints = np.stack((small_path_x, small_path_y, v_max_global), axis=1)

            else:
                # for waypo in self.all_line:
                #     self.waypoints.append([waypo[0], waypo[1], 15])

                id_near = find_nearest_path_index(self.all_line, self_x, self_y)
                self.waypoints, self.pre_waypoints = slice_waypoint_windows(
                    self.all_line,
                    id_near,
                )

                if len(self.all_line) != len(self.all_line_ori):
                    id_near_ori = find_nearest_path_index(self.all_line_ori, self_x, self_y)
                    self.waypoints_ori, _ = slice_waypoint_windows(
                        self.all_line_ori,
                        id_near_ori,
                        history_count=0,
                    )
                else:
                    id_near_ori = id_near
                    self.waypoints_ori = []
                    self.waypoints_ori = self.waypoints


        if len(self.waypoints) < 5:
            return [-1.5, 0], best_path, self.waypoints
            # self.cor_init += 0.01
            # return [-1.5 - self.cor_init, self.cor_init]
        # self.waypoints = self.weighted_least_squares_smoothing(self.waypoints)

        # self.waypoints = sort_points_by_distance(self.waypoints, (self_x,self_y))
        self.waypoints = self.savgol_smoothing(self.waypoints, window_length=5, polyorder=2)

        dis_slow_id = find_distance_target_index(self.waypoints, self_x, self_y)
        path_bear, path_gap = compute_path_bearings(self.waypoints, dis_slow_id)
        self.light = determine_signal_light(path_gap)
        print('light:', self.light)

        max_gap = compute_max_gap(path_bear)
        self.max_speed_desired = compute_desired_speed_from_gap(
            max_gap,
            self.min_speed_set,
            self.max_speed_set,
        )
        # if observation.ego_info.x < 306230:
        #     if self.max_speed_desired > 0.8 * self.max_speed_set:
        #         self.max_speed_desired = 0.8 * self.max_speed_set

        if self.max_speed_desired < self.min_speed_set:
            self.max_speed_desired = self.min_speed_set
        print('max_gap:', max_gap)
        # print('desire_speed:', self.max_speed_desired)
        if self.parking_mode:
            self.max_speed_desired = self.min_speed_set
            dis_min = 99
            min_index = 0
            for i in range(len(self.waypoints)):
                dis = ((self.waypoints[i][0] - self_x) ** 2 + (self.waypoints[i][1] - self_y) ** 2) ** 0.5
                if dis < dis_min:
                    dis_min = dis
                    min_index = i
            self.max_speed_desired = self.waypoints[min_index][2]

        lead_car_info = build_lane_tracking_info()
        follow_car_info = build_follow_tracking_info()
        if not self.parking_mode:
            for id, vehi in iter_obstacle_items(observation.object_info):
                    metrics = compute_relative_metrics(self_x, self_y, self_yaw, vehi)
                    long = metrics['long']
                    lat = metrics['lat']
                    dis = metrics['distance']
                    lat_off_1, lat_off_2, dis_off = default_obstacle_thresholds(
                        id,
                        self.cross_front,
                    )
                    obs_err = 999
                    if id == 'vehicle':
                        vehi_yaw = ((vehi.yaw + 360) % 360) * np.pi / 180
                        gap_theta = abs((self_yaw - vehi_yaw + np.pi) % (2 * np.pi) - np.pi)
                        obs_err = compute_waypoint_offset(
                            vehi,
                            self.waypoints,
                            dis_slow_id,
                        )
                    elif id == 'bicycle':
                        pass
                    elif id == 'pedestrian':
                        ped_front, self.max_speed_desired = evaluate_pedestrian_state(
                            long,
                            lat,
                            dis,
                            lat_off_1,
                            lat_off_2,
                            dis_off,
                            self.max_speed_desired,
                        )
                    elif id == 'stopline':
                        front_obs_exist, stopline_front, stopline_pos, stopline_side = evaluate_stopline_state(
                            long,
                            dis,
                            vehi,
                        )
                        if stopline_front and stopline_pos is not None:
                            stop_sign_pos = stopline_pos
                            print(f'stopline in {stopline_side}!', 'width:', vehi.width, 'len:', vehi.length)
                        continue
                    elif id == 'construction':
                        print(*construction_log_message(vehi))
                        continue
                    elif should_skip_obstacle_type(id):
                        continue
                    elif id == 'cone':
                        self.con_pos_list.append([vehi.x, vehi.y])
                        cone_state = evaluate_cone_state(
                            vehi,
                            lat,
                            long,
                            dis,
                            self.waypoints_ori,
                            self.min_speed_set,
                            self.max_speed_desired,
                        )
                        self.max_speed_desired = cone_state['max_speed_desired']
                        self.construction_state.con_now = cone_state['con_now']
                        if cone_state['con_pos_last'] is not None:
                            self.construction_state.con_pos_last = cone_state['con_pos_last']
                        if cone_state['con_pos'] is not None:
                            con_pos = cone_state['con_pos']
                        if cone_state['cone_dis'] is not None:
                            cone_dis = cone_state['cone_dis']
                        if cone_state['construction_front']:
                            construction_front = True
                            print('cone in front!', 'width:', vehi.width, 'len:', vehi.length, 'dis:', dis)
                        continue
                    elif id == 'crossing':
                        self.cross_front, self.max_speed_desired = evaluate_crossing_state(
                            long,
                            dis,
                            self.max_speed_desired,
                        )
                        print('crossing in front!', 'width:', vehi.width, 'len:', vehi.length, 'dis:', dis)
                        continue
                        # if ped_front and cross_front:
                        #     pass
                        # else:
                        #     continue
                    else:
                        continue
                        # dis_off = 85

                    if long > 0 and dis < dis_off:
                        front_obs_exist = True
                        if lat_off_1 < lat < lat_off_2 or obs_err < 2.0:  # (vehi.width + self_width) / 2 + road_offset:
                            # if id == 'pedestrian':
                            #     long_stand = dis_off
                            # else:
                            #     long_stand = lead_car_info['middle']['pre_long']
                            middle_lead_car_found = update_middle_lead_vehicle(
                                lead_car_info,
                                vehi,
                                long,
                                id,
                            ) or middle_lead_car_found
        # if self.parking_mode:
        #     lead_car_info = {
        #         'middle': {
        #             'pre_long': float('inf')
        #         },
        #         'left': {
        #             'pre_long': float('inf')
        #         },
        #         'right': {
        #             'pre_long': float('inf')
        #         },
        #     }

        self.con_pos_list_temp = self.con_pos_list
        self.con_pos_list = filter_forward_points(
            self.con_pos_list_temp,
            self_x,
            self_y,
            self_yaw,
        )

        # if self.construction_logic:
        #     if construction_front:
        #         # print('!!!!!!!!!!!!!!!????????????????????!?!?????????!')
        #         if self.construction_state.all_line_flag == 1:
        #             self.all_line1 = self.all_line
        #             # print('!!!!!!!!!!!!!!!????????????????????!?!?????????!', self.construction_state.id_now1)
        #             self.all_line = find_surround([self_x, self_y], con_pos, self.map_mid_x, self.map_mid_y,
        #                                           self.left_id, self.right_id, 1, self.construction_state.id_now1, self.next_id)
        #             self.construction_state.id_next_use = self.construction_state.id_next1
        #             self.construction_state.all_line_flag = 0
        #         self.max_speed_desired = self.min_speed_set
        #         self.construction_state.con_time = time.time()
        #     # if self.construction_state.con_last and self.construction_state.con_now == False:
        #     #     self.construction_state.con_hold = True
        #     #     self.construction_state.con_time = time.time()
        #     if time.time() - self.construction_state.con_time < 15:
        #         self.max_speed_desired = self.min_speed_set
        #     if time.time() - self.construction_state.con_time > 12:
        #         self.max_speed_desired = self.min_speed_set
        #         if self.construction_state.all_line_flag == 0:
        #             self.all_line = find_surround([self_x, self_y], con_pos, self.map_mid_x, self.map_mid_y,
        #                                       self.left_id, self.right_id, 0, self.construction_state.id_next_use, self.next_id)
        #             print('id_next:', self.construction_state.id_next1)
        #             self.construction_state.all_line_flag = 2
        #         # self.construction_state.con_hold = False
        #     if time.time() - self.construction_state.con_time > 18:
        #         if self.construction_state.all_line_flag == 2:
        #             self.all_line = self.all_line1
        #             self.construction_state.all_line_flag = 1



        dis_con = ((self_x - self.construction_state.con_pos_last[0]) ** 2 + (self_y - self.construction_state.con_pos_last[1]) ** 2) ** 0.5
        long_con = (self.construction_state.con_pos_last[0] - self_x) * math.cos(self_yaw) + (self.construction_state.con_pos_last[1] - self_y) * math.sin(
            self_yaw)
        if self.construction_logic:
            construction_state = evaluate_construction_distance_state(dis_con, long_con)
            if should_start_construction_reroute(construction_front, self.construction_state.all_line_flag):
                try:
                    self.all_line1 = self.all_line
                    print('!!!!!!!!!!!!!!!????????????????????!?!?????????!::::::::::::::::::::::::::::::', id_near)
                    self.construction_state.id_now1 = self.point2id[id_near]
                    self.construction_state.id_next1 = self.point2id[id_near + 100]
                    reroute_request = build_construction_reroute_request(
                        self_x,
                        self_y,
                        self.con_pos_list,
                        self.map_mid_x,
                        self.map_mid_y,
                        self.left_id,
                        self.right_id,
                        self.next_id,
                        self.all_line1,
                        self.passing_id,
                        mode=1,
                        route_anchor=self.construction_state.id_now1,
                    )
                    self.all_line, _ = find_surround(
                        reroute_request['ego_xy'],
                        reroute_request['con_pos_list'],
                        reroute_request['map_mid_x'],
                        reroute_request['map_mid_y'],
                        reroute_request['left_id'],
                        reroute_request['right_id'],
                        reroute_request['mode'],
                        reroute_request['route_anchor'],
                        reroute_request['next_id'],
                        reroute_request['base_line'],
                        reroute_request['passing_id'],
                    )
                    self.construction_state.id_next_use = self.construction_state.id_next1
                    self.construction_state.all_line_flag = 0
                except:
                    self.construction_state.all_line_flag = 1
                self.max_speed_desired = self.min_speed_set
                self.construction_state.con_time = time.time()
            if construction_state['hold_min_speed_back_close']:
                self.max_speed_desired = self.min_speed_set
            if construction_state['hold_min_speed_front_close']:
                self.max_speed_desired = self.min_speed_set

            if should_refresh_construction_reroute(construction_state, self.construction_state.all_line_flag):
                try:
                    id_n = self.point2id[id_near_ori]
                    reroute_request = build_construction_reroute_request(
                        self_x,
                        self_y,
                        self.con_pos_list,
                        self.map_mid_x,
                        self.map_mid_y,
                        self.left_id,
                        self.right_id,
                        self.next_id,
                        self.all_line_ori,
                        self.passing_id,
                        mode=0,
                        route_anchor=id_n,
                    )
                    self.all_line, _ = find_surround(
                        reroute_request['ego_xy'],
                        reroute_request['con_pos_list'],
                        reroute_request['map_mid_x'],
                        reroute_request['map_mid_y'],
                        reroute_request['left_id'],
                        reroute_request['right_id'],
                        reroute_request['mode'],
                        reroute_request['route_anchor'],
                        reroute_request['next_id'],
                        reroute_request['base_line'],
                        reroute_request['passing_id'],
                    )
                    self.construction_state.all_line_flag = 2
                except:
                    self.construction_state.all_line_flag = 0
            if should_restore_original_route(construction_state, self.construction_state.all_line_flag):
                self.all_line = self.all_line1
                self.construction_state.all_line_flag = 1

        # Obtain Lead / Follow Vehicle information.
        lead_car_pos, lead_car_length, lead_car_speed = build_vehicle_tracking_arrays(
            middle_lead_car_found,
            lead_car_info,
        )
        follow_car_pos, follow_car_length, follow_car_speed = build_vehicle_tracking_arrays(
            middle_follow_car_found,
            follow_car_info,
        )

        # 当前参数获取
        # current planning-state snapshot
        planning_state = build_local_planning_state(obs)

        local_waypoints = None

        best_path = []
        if self.frame % self.LP_FREQUENCY_DIVISOR_HIGHWAY == 0:

            planning_state.open_loop_speed = self.lp._velocity_planner.get_open_loop_speed(planning_state.current_timestamp - planning_state.prev_timestamp,
                                                                            obs['vehicle_info']['ego']['v'])

            # car_state
            planning_state.ego_state, planning_state.lead_car_state, planning_state.follow_car_state = build_car_state_arrays(
                planning_state.current_x,
                planning_state.current_y,
                planning_state.current_yaw,
                planning_state.open_loop_speed,
                planning_state.ego_length,
                lead_car_pos,
                lead_car_speed,
                lead_car_length,
                follow_car_pos,
                follow_car_speed,
                follow_car_length,
            )

            self.bp.set_lookahead(self.BP_LOOKAHEAD_BASE + self.BP_LOOKAHEAD_TIME * planning_state.open_loop_speed)

            # Perform a state transition in the behavioural planner.
            self.bp.transition_state(self.waypoints, planning_state.ego_state, planning_state.current_speed)

            # Check to see if we need to follow the lead vehicle.
            dist_gap = 18.0
            ego_rear_dist = self.calc_car_dist(planning_state.ego_state, planning_state.follow_car_state) - dist_gap
            ego_front_dist = self.calc_car_dist(planning_state.ego_state, planning_state.lead_car_state) - dist_gap
            planning_state.lead_vehicle_lookahead = compute_lead_vehicle_lookahead(
                planning_state.current_speed,
                follow_car_speed[0][0],
                lead_car_speed[0][0],
                ego_rear_dist,
                ego_front_dist,
                self.hyperparameters['max_accel'],
                dist_gap=dist_gap,
            )
            self.bp.check_for_lead_vehicle(planning_state.ego_state, lead_car_pos[0], planning_state.lead_vehicle_lookahead)

            planning_state.goal_state_set = self.lp.get_goal_state_set(self.bp._goal_index, self.bp._goal_state, self.waypoints,
                                                        planning_state.ego_state)

            planning_state.ref_waypoints = build_reference_waypoints(self.waypoints, dis_slow_id)
            paths, path_validity = self.lp.plan_paths(planning_state.goal_state_set, planning_state.ref_waypoints)
            paths = local_planner.transform_paths(paths, planning_state.ego_state)
            best_index = int(len(paths) / 2)
            # if self.construction_logic:
            #     if construction_front and self_v < 1.3 * self.min_speed_set:
            #         # best_index = 1
            #         if self_y > 3805730:
            #             best_index = 0
            #         else:
            #             best_index = -1
            #     if construction_front and cone_dis < 13:
            #         if self_y > 3805730:
            #             best_index = 0
            #         else:
            #             best_index = -1
            path_handoff = build_path_handoff_context(paths, best_index)
            best_path = path_handoff.best_path

            # best_path = self.savgol_smoothing_path(best_path, window_length=5, polyorder=2)

            # # get the long path for coll check
            # self.bp.set_lookahead(self.BP_LOOKAHEAD_BASE_CITY + self.BP_LOOKAHEAD_TIME_CITY * open_loop_speed)
            # self.bp.transition_state(self.waypoints, ego_state, current_speed)
            # self.bp.check_for_lead_vehicle(ego_state, lead_car_pos[0], LEAD_VEHICLE_LOOKAHEAD)
            # goal_state_set = self.lp.get_goal_state_set(self.bp._goal_index, self.bp._goal_state, self.waypoints,
            #                                             ego_state)
            # path_coll, path_validity = self.lp.plan_paths(goal_state_set)
            # path_coll = local_planner.transform_paths(path_coll, ego_state)


            # now_dt = self.dt
            # now_dt = time.time() - self.pre_time
            # 障碍物预测
            # nearby_vehicles_ago = extract_nearby_vehicles(observation, True)
            # predict_array = obstacle_prediction(nearby_vehicles_ago, now_dt)

            paths = path_handoff.selected_paths
            path_len = path_handoff.selected_path_length
            print('lead_car', middle_lead_car_found, 'len:',path_len)

            scan_state = initialize_obstacle_scan_state()
            # for vehi in observation.object_info['vehicle'].values():
            for vid in observation.object_info:
                if vid == 'vehicle' or vid == 'pedestrian':  # or vid == 'bicycle':
                    for id, vehi in observation.object_info[vid].items():
                        if coll_future:
                            continue
                        vec_x, vec_y, long, lat, dis = compute_obstacle_relative_state(
                            self_x,
                            self_y,
                            self_yaw,
                            vehi,
                        )
                        vehi_v = vehi.v
                        vehi_a = vehi.a

                        scan_decision = build_obstacle_scan_decision(
                            vid,
                            vehi,
                            long,
                            lat,
                            dis,
                            self_v,
                            self.pre_waypoints,
                            best_path,
                            path_len,
                            self_x,
                            self_y,
                            self_v,
                            self.waypoints,
                        )

                            # if dis < path_len:
                            #     if long > 0:
                            #         check_coll_index = True
                            #         # if obs_path_diff > 0.5:
                            #         #     check_coll_index = True
                            #     else:
                            #         if abs(lat) > 2.0:
                            #             check_coll_index = True
                            #         # if dis < 1.0 * path_len:
                            #         #     if abs(lat) > 2.5:
                            #         #         check_coll_index = True
                            #         # else:
                            #         #     check_coll_index = True
                            # else:
                            #     if long > 0:
                            #         check_coll_index = True
                            #     else:
                            #         if abs(lat) > 2.0:
                            #             check_coll_index = True

                            # if not check_coll_index:
                            #     if dis > path_len:
                            #         check_coll_index = True
                            #     else:
                            #         if abs(lat) > 1.0:
                            #             check_coll_index = True

                        # if not check_coll_index:
                        #     continue

                        scan_state = update_obstacle_presence(
                            scan_state,
                            dis,
                            long,
                            vehi_v,
                        )

                        if scan_decision.check_collision:
                            pos_veh = build_future_obstacle_points(vehi)
                            obs_err, coll_future = scan_future_collision_along_waypoints(
                                pos_veh,
                                self.waypoints,
                                scan_decision.stop_index,
                                scan_state.diff,
                            )
                            coll_future = apply_collision_context(
                                coll_future,
                                scan_state.obs_front,
                                scan_state.obs_back,
                                scan_state.obs_back_v,
                            )
                            if coll_future:
                                print('Coll occur in future!')
                                break

                            # # OLD VERSION
                            # obs_err = 999
                            # for i in range(len(self.waypoints)):
                            #     obs_offset = ((vehi.x - self.waypoints[i][0]) ** 2 + (
                            #                 vehi.y - self.waypoints[i][1]) ** 2) ** 0.5
                            #     if obs_offset < obs_err:
                            #         obs_err = obs_offset
                            # # `print('obs_err:', obs_err)
                            # pos_x_1 = vehi.x + vehi.v * math.cos(((vehi.yaw + 360) % 360) * 3.14 / 180) * 1
                            # pos_y_1 = vehi.y + vehi.v * math.sin(((vehi.yaw + 360) % 360) * 3.14 / 180) * 1
                            # obs_err_1 = 999
                            # for i in range(len(self.waypoints)):
                            #     obs_offset = ((pos_x_1 - self.waypoints[i][0]) ** 2 + (
                            #                 pos_y_1 - self.waypoints[i][1]) ** 2) ** 0.5
                            #     if obs_offset < obs_err_1:
                            #         obs_err_1 = obs_offset
                            #
                            # pos_x_2 = vehi.x + vehi.v * math.cos(((vehi.yaw + 360) % 360) * 3.14 / 180) * 2
                            # pos_y_2 = vehi.y + vehi.v * math.sin(((vehi.yaw + 360) % 360) * 3.14 / 180) * 2
                            # obs_err_2 = 999
                            # for i in range(len(self.waypoints)):
                            #     obs_offset = ((pos_x_2 - self.waypoints[i][0]) ** 2 + (
                            #                 pos_y_2 - self.waypoints[i][1]) ** 2) ** 0.5
                            #     if obs_offset < obs_err_2:
                            #         obs_err_2 = obs_offset
                            #
                            # pos_x_3 = vehi.x + vehi.v * math.cos(((vehi.yaw + 360) % 360) * 3.14 / 180) * 3
                            # pos_y_3 = vehi.y + vehi.v * math.sin(((vehi.yaw + 360) % 360) * 3.14 / 180) * 3
                            # obs_err_3 = 999
                            # for i in range(len(self.waypoints)):
                            #     obs_offset = ((pos_x_3 - self.waypoints[i][0]) ** 2 + (
                            #                 pos_y_3 - self.waypoints[i][1]) ** 2) ** 0.5
                            #     if obs_offset < obs_err_3:
                            #         obs_err_3 = obs_offset
                            #
                            # pos_x_4 = vehi.x + vehi.v * math.cos(((vehi.yaw + 360) % 360) * 3.14 / 180) * 4
                            # pos_y_4 = vehi.y + vehi.v * math.sin(((vehi.yaw + 360) % 360) * 3.14 / 180) * 4
                            # obs_err_4 = 999
                            # for i in range(len(self.waypoints)):
                            #     obs_offset = ((pos_x_4 - self.waypoints[i][0]) ** 2 + (
                            #                 pos_y_4 - self.waypoints[i][1]) ** 2) ** 0.5
                            #     if obs_offset < obs_err_4:
                            #         obs_err_4 = obs_offset
                            # # OLD_VERSION DONE


                            # if obs_err < diff or obs_err_1 < diff or obs_err_2 < diff or obs_err_3 < diff or obs_err_4 < diff:
                            #     # collision_check_array_min[0] = False
                            #     coll_future = True
                            #     break
            # diff = 3.0
            # if obs_err < diff or obs_err_1 < diff or obs_err_2 < diff or obs_err_3 < diff or obs_err_4 < diff:
            #     # collision_check_array_min[0] = False
            #     coll_future = True
            #     # if not obs_front:
            #     #     if not obs_back:
            #     #         coll_future = False
            #     #     if obs_back and obs_back_v < 0.5:
            #     #         coll_future = False

            print('coll_check:', coll_future)

            desired_speed = compute_desired_speed_seed(
                middle_lead_car_found,
                lead_car_speed,
                ego_front_dist,
                self.hyperparameters['max_accel'],
                self.bp._goal_state[2],
            )
            desired_speed = clamp_desired_speed(desired_speed, self.max_speed_desired)

            collision_stop_state = update_collision_stop_state(
                coll_future,
                desired_speed,
                *snapshot_stop_state(self.stop_state),
                observation.ego_info.x,
            )
            desired_speed = collision_stop_state['desired_speed']
            apply_stop_state(self.stop_state, collision_stop_state)
            if collision_stop_state['print_stop_too_long']:
                print('stop too long!')

            stopline_state = update_stopline_state(
                stopline_front,
                resolve_stopline_lateral_block(scan_state),
                desired_speed,
                *snapshot_stopline_state(self.stopline_state),
                self_x,
                self_y,
                self_yaw,
                self_v,
                self.ACC_LIMIT_SET,
                stop_sign_pos,
            )
            desired_speed = stopline_state['desired_speed']
            apply_stopline_state(self.stopline_state, stopline_state)
            if stopline_state['print_stopline_too_long']:
                print('stop line too long!')
            # if coll_future:
            #     desired_speed = 0

            # if self.stop_ped_time != 0 and self.stop_ped_index == 1 and time.time() - self.stop_ped_time > 30 and self.stop_ped_long_index < 20:
            #     print('stop ped too long!')
            #     self.stop_ped_long_index += 1
            # else:
            #     # if not follow and obs in front: stop
            #     self.stop_ped_long_index = 0
            #     if ped_front:
            #         desired_speed = 0
            #         if self.stop_ped_index == 0:
            #             self.stop_ped_index = 1
            #             self.stop_ped_time = time.time()
            #     else:
            #         self.stop_ped_index = 0
            #         self.stop_ped_time = 0

            '''
            for vehi in observation.object_info['vehicle'].values():
                veh_yaw = ((vehi.yaw + 360) % 360) * 3.14/180
                delta_x = vehi.x - self_x
                delta_y = vehi.y - self_y
                init_bear = math.atan2(delta_y, delta_x)
                init_bear = math.degrees(init_bear)
                comp_bear = ((init_bear + 360) % 360) * 3.14 / 180
                gap_bear = abs(self_yaw - comp_bear)
                long = vec_x * math.cos(self_yaw) + vec_y * math.sin(self_yaw)
                lat = - vec_x * math.sin(self_yaw) + vec_y * math.cos(self_yaw)
                # err = road_width + (vehi.width + self_width) / 2
                dis = ((vehi.x - self_x) ** 2 + (vehi.y - self_y) ** 2) ** 0.5
                if long > 0 and dis < 35:
                #if gap_bear < 90 * 3.14 / 180 and dis < 25:
                    if 45 * 3.14 / 180 < abs(self_yaw - veh_yaw) < 120 * 3.14 / 180 :
                        print('Lateral obs in front')
                        desired_speed = 0
            '''

            # print(best_path)
            # draw path and map
            # road_x, road_y = [], []
            # for i in range(len(self.waypoints)):
            #     road_x.append(self.waypoints[i][0])
            #     road_y.append(self.waypoints[i][1])
            # path_x, path_y = [], []
            # for i in range(len(best_path[0])):
            #     path_x.append(best_path[0][i])
            #     path_y.append(best_path[1][i])
            # #
            # line_x, line_y = [], []
            # for i in range(len(self.all_line)):
            #     line_x.append(self.all_line[i][0])
            #     line_y.append(self.all_line[i][1])
            # pa_x = []
            # pa_y = []
            # for i in range(len(pa_wa[0])):
            #     pa_x.append(pa_wa[0][i])
            #     pa_y.append(pa_wa[1][i])
            # plt.scatter(self.map_mid[0], self.map_mid[1], color="C1", s=1)
            # plt.scatter(self.map_left[0], self.map_left[1], color="C7", s=1)
            # plt.scatter(self.map_right[0], self.map_right[1], color="C7", s=1)
            # plt.scatter(line_x, line_y, color="C3", s=1)
            # plt.scatter(road_x, road_y, color="C4", s=1)
            # # plt.scatter(path_x, path_y, color="C5", s=10)
            # plt.scatter(pa_x, pa_y, color="C5", s=10)
            # plt.show()

            local_waypoints = compute_velocity_profile(
                self.lp,
                best_path,
                desired_speed,
                planning_state.ego_state,
                planning_state.current_speed,
                self.bp._state == behavioural_planner.DECELERATE_TO_STOP,
                planning_state.lead_car_state,
                self.bp._follow_lead_vehicle,
            )
            print('desired_speed:', desired_speed)

        # local_waypoints = self.savgol_smoothing(local_waypoints, window_length=5, polyorder=2)
        # if self.parking_mode:
        #     min_id = 0
        #     for i in range(len(self.parking_line)):
        #         if self.parking_line[i][0] < self_x:
        #             min_id = i
        #     local_waypoints = []
        #     local_waypoints = self.parking_line[min_id:]

        self.path_yaw = compute_path_yaw(local_waypoints)
        self.path_yaw = []

        # print(local_waypoints)
        control_context = build_control_tail_context(
            local_waypoints,
            self.pre_local_waypoints,
            desired_speed,
            self_v,
            self.dt,
            self.cor,
        )
        self.pre_local_waypoints = control_context.previous_local_waypoints
        u0, self.cor = build_control_command(self, control_context, obs)
        # print(self_v)
        #print(local_waypoints[:,2])
        #print(local_waypoints[0][2])
        # for i in local_waypoints:
        #    print(i[2])
        # if self.parking_mode:
        #     goal_speed = local_waypoints[1][2]
        #
        # else:
        #     goal_speed = local_waypoints[-8][2]
        # if not self.parking_mode:
        #     if self_v < 0.1 and desired_speed < 0.1 and local_waypoints[-1][2] < 0.1:
        #         u0[0] = - 1.0 + self.cor
        #         self.cor += 0.001

        now_dt = time.time() - self.pre_time
        if now_dt < 1e-5:
            now_dt = self.default_dt
        u0 = clamp_acceleration_by_jerk(
            u0,
            self.pre_u0,
            self.JERK_LIMIT,
            now_dt,
            self.ACC_LIMIT,
            self.MAC_ACC,
        )

        self.construction_state.con_last = self.construction_state.con_now
        self.frame += 1
        # print('action:', u0)
        self.pre_u0 = u0
        return u0, best_path, self.waypoints

    def check_obs(self, observation):
        obs_loss = False
        # print(len(self.pre_obs))
        for m in range(len(self.pre_obs)):
            # print(m)
            if m < len(self.pre_obs)-1:
                self.pre_obs[m] = self.pre_obs[m+1]
            else:
                self.pre_obs[m] = observation.object_info

        for n in range(len(self.pre_obs_id)):
            self.pre_obs_id[n] = []
            for id in self.pre_obs[n]:
                for key in self.pre_obs[n][id]:
                    self.pre_obs_id[n].append(key)

        max_len = -1
        max_id = -1
        for i in range(len(self.pre_obs_id)):
            if len(self.pre_obs_id[i]) > max_len:
                max_id = i
                max_len = len(self.pre_obs_id[i])

        for part_pre in self.pre_obs_id[max_id]:
            show_time = 0
            if part_pre not in self.pre_obs_id[len(self.pre_obs)-1]:
                for i in range(len(self.pre_obs_id)):
                    if part_pre in self.pre_obs_id[i]:
                        show_time += 1
                print(show_time)
                if show_time > self.obs_check_time:
                    obs_loss = True

        if obs_loss:
            observation.object_info = self.pre_obs[max_id]
            print('obs info lost in this frame!')
        # print(max_id, max_len)
        # print('pre_obs_0:', self.pre_obs[0])
        # print(self.pre_obs_id)
        # print('obsversation:', observation.object_info)
        return observation

    def weighted_least_squares_smoothing(self, points, degree=3):
        points = np.array(points)

        A = np.vander(np.arange(len(points)), degree + 1)
        x_coeffs, _, _, _ = lstsq(A, points[:, 0])
        y_coeffs, _, _, _ = lstsq(A, points[:, 1])
        x_smooth = np.polyval(x_coeffs, np.arange(len(points)))
        y_smooth = np.polyval(y_coeffs, np.arange(len(points)))
        return np.stack((x_smooth, y_smooth, points[:,2]), axis=1)

    def savgol_smoothing(self, points, window_length, polyorder):
        points = np.array(points)

        x_smooth = savgol_filter(points[:, 0], window_length, polyorder)
        y_smooth = savgol_filter(points[:, 1], window_length, polyorder)
        return np.stack((x_smooth, y_smooth, points[:,2]), axis=1)

    def savgol_smoothing_path(self, points, window_length, polyorder):
        points = np.array(points)

        x_smooth = savgol_filter(points[:, 0], window_length, polyorder)
        y_smooth = savgol_filter(points[:, 1], window_length, polyorder)
        return np.stack((x_smooth, y_smooth), axis=1)

    def get_waypoints(self):
        scene_judge = AStar_Global_Planner(self.start_pos, self.goal_pos, self.scenario_info['source_file']['xodr'])
        scene_judge.scene_choose()
        self.scene_merge = scene_judge.scene_merge
        self.scene_round = scene_judge.scene_round
        self.scene_mid_inter = scene_judge.scene_mid_inter
        self.scene_mix_straight = scene_judge.scene_mix_straight
        self.scene_crossing = scene_judge.scene_crossing
        self.scene_intersection = scene_judge.scene_intersection
        self.scene_straight_straight = scene_judge.scene_straight_straight
        # print(self.scene_mid_inter)
        # print('round:', self.scene_round)
        # print('merge:', self.scene_merge)
        # if self.scene_straight_straight or self.scene_mid_inter:
        #     self.BP_LOOKAHEAD_BASE_CITY = 18  # m 25
        #     self.BP_LOOKAHEAD_TIME_CITY = 1.8  # s 2.5
        # else:
        #     self.BP_LOOKAHEAD_BASE_CITY = 25  # m 25
        #     self.BP_LOOKAHEAD_TIME_CITY = 2.5  # s 2.5

        if self.scene_mid_inter:
        # if self.scene_mid_inter:
            if abs(self.start_pos['x'] - np.mean(self.goal_pos['x'])) < 5 or abs(
                        self.start_pos['y'] - np.mean(self.goal_pos['y'])) < 5:
                self.None_later_control_city = False
        # # print('city_none_control:', self.None_later_control_city)
        # path_ang = math.atan2((self.waypoints[k][1] - obs['vehicle_info']['ego']['y']), (self.waypoints[k][0] - obs['vehicle_info']['ego']['x']))


        if self.None_later_control == True:
            gp = global_path(self.start_pos, self.goal_pos, self.scenario_info['source_file']['xodr'])
            waypoint = gp.global_path_planning()
        else:

            if 'follow' in self.scenario_info['name'] or \
                    'lanechanging' in self.scenario_info['name'] or \
                    'cutin' in self.scenario_info['name']:  # or \
                    # 'highway' in self.scenario_info['name']:
                # print('highway!')
                gp_high = global_path(self.start_pos, self.goal_pos, self.scenario_info['source_file']['xodr'])
                waypoint = gp_high.global_path_planning()

            elif 'highway' in self.scenario_info['name']:
                # astar_path = AStar_Global_Planner(self.start_pos, self.goal_pos,
                #                                   self.scenario_info['source_file']['xodr'])
                # waypoint = astar_path.get_astar_path()
                gp_high = global_path(self.start_pos, self.goal_pos, self.scenario_info['source_file']['xodr'])
                waypoint = gp_high.global_path_planning()
            # 否则采用A*方式规划全局路径
            else:
                # print('not highway!')
                if self.None_later_control_city == True:
                    gp = global_path(self.start_pos, self.goal_pos, self.scenario_info['source_file']['xodr'])
                    waypoint = gp.global_path_planning()
                elif self.scenario_info['type'] == 'SERIAL':
                    gp = global_path(self.start_pos, self.goal_pos, self.scenario_info['source_file']['xodr'])
                    waypoint = gp.global_path_planning()
                else:
                    astar_path = AStar_Global_Planner(self.start_pos, self.goal_pos, self.scenario_info['source_file']['xodr'])
                    waypoint = astar_path.get_astar_path()

            # 若A*规划失败，使用折线规划
            if waypoint == [] or len(waypoint) < 5:
                # print('waypoint is empty!')
                gp_none = global_path(self.start_pos, self.goal_pos, self.scenario_info['source_file']['xodr'])
                waypoint = gp_none.global_path_planning()

        # plt.scatter(waypoint[:][0], waypoint[:][1], color="C3", s=0.1)
        # print("waypoint:", waypoint)
        # print("get waypoint")

        return waypoint

    def generate_control(self, local_waypoints, obs):
        # theta = self.later_control(local_waypoints, obs)
        local_waypoints = np.vstack(local_waypoints)
        result_x = local_waypoints[:, 0]
        result_y = local_waypoints[:, 1]
        yaw_global = np.arctan2(np.diff(result_y), np.diff(result_x))
        yaw_global = np.append(yaw_global, yaw_global[-1])
        yaw_global = np.where(yaw_global < 0, yaw_global + 2 * math.pi, yaw_global)
        yaw_global = yaw_global.reshape(-1, 1)
        local_waypoints = np.concatenate((local_waypoints, yaw_global), axis=1)

        speeds_x = local_waypoints[:, 2] * np.cos(local_waypoints[:, 3])
        speeds_y = local_waypoints[:, 2] * np.sin(local_waypoints[:, 3])

        init_state = {
            'px': obs['vehicle_info']['ego']['x'],
            'py': obs['vehicle_info']['ego']['y'],
            'v': obs['vehicle_info']['ego']['v'],
            'heading': obs['vehicle_info']['ego']['yaw'],
        }
        target_state = {
            'px': result_x[1],
            'py': result_y[1],
            # 'px': result_x[2],
            # 'py': result_y[2],
            # 'px': self.waypoints[0][0],
            # 'py': self.waypoints[0][1],
            'vx': speeds_x[1],
            'vy': speeds_y[1],
        }

        # if self.parking_mode:
        #     target_state = {
        #         'px': result_x[1],
        #         'py': result_y[1],
        #         # 'px': result_x[2],
        #         # 'py': result_y[2],
        #         # 'px': self.waypoints[0][0],
        #         # 'py': self.waypoints[0][1],
        #         'vx': speeds_x[1],
        #         'vy': speeds_y[1],
        #     }
        # else:
        #     target_state = {
        #         # 'px': result_x[1],
        #         # 'py': result_y[1],
        #         'px': self.waypoints[0][0],
        #         'py': self.waypoints[0][1],
        #         'vx': speeds_x[1],
        #         'vy': speeds_y[1],
        #     }

        # vel_len = obs['vehicle_info']['ego']['length'] / 1.7
        # dt = obs['test_setting']['dt']
        dt = self.dt
        vel_len = 2.490
        #dt = time.time() - self.pre_time
        #if dt < 1e5:
        #    dt = self.default_dt

        # dis = ((target_state['px'] - init_state['px']) ** 2 + (target_state['py'] - init_state['py']) ** 2) ** 0.5
        # forward_feed = math.atan2((2*vel_len*math.sin(self.path_yaw[2] - init_state['heading']))/dis)
        forward_feed = self.pure_pursuit(init_state['px'], init_state['py'], init_state['heading'], target_state['px'], target_state['py'], vel_len)


        x0_vals = np.array([init_state['px'], init_state['py'],
                            init_state['v'], init_state['heading']])
        x1_vals = np.array(
            [target_state['px'], target_state['py'], target_state['vx'], target_state['vy']])

        # u0 = np.array([0, 0])
        u0 = np.array([0, forward_feed])

        # u0 = self.pre_u0
        # bnds = ((-self.hyperparameters['max_accel'], self.hyperparameters['max_accel']),
        #         (-self.hyperparameters['max_steering'], self.hyperparameters['max_steering']))
        # bnds = ((-self.ACC_LIMIT, self.MAC_ACC),
        #         (-self.ROT_LIMIT, self.ROT_LIMIT))
        # self.dt = 0.1
        # bnds = ((self.pre_u0[0] - self.JERK_LIMIT * self.dt *2, self.pre_u0[0] + self.JERK_LIMIT * self.dt*2),
        #         (self.pre_u0[1] - self.ROT_RATE_LIMIT * self.dt*2, self.pre_u0[1] + self.ROT_RATE_LIMIT * self.dt*2))
        # bnds = ((self.pre_u0[0] - self.JERK_LIMIT * self.dt, self.pre_u0[0] + self.JERK_LIMIT * self.dt),
        #         (-self.ROT_LIMIT, self.ROT_LIMIT))
        # bnds = ((-self.hyperparameters['max_accel'], self.hyperparameters['max_accel']),
        #         (self.pre_u0[1] - self.ROT_RATE_LIMIT * self.dt, self.pre_u0[1] + self.ROT_RATE_LIMIT * self.dt))

        # print(self.pre_u0)
        # now_dt = self.dt
        now_dt = time.time() - self.pre_time
        if now_dt < 1e-5:
            now_dt = self.default_dt
        pre_rot = self.pre_u0[1] * 3.14 / 180
        if (self.pre_u0[0] - self.JERK_LIMIT * now_dt) < -self.ACC_LIMIT:
            acc_down = -self.ACC_LIMIT
        else:
            acc_down = self.pre_u0[0] - self.JERK_LIMIT * now_dt

        if (self.pre_u0[0] + self.JERK_LIMIT * now_dt) > self.MAC_ACC:
            acc_up = self.MAC_ACC
        else:
            acc_up = self.pre_u0[0] + self.JERK_LIMIT * now_dt

        if acc_up <= acc_down:
            acc_down = acc_up -0.1

        if (pre_rot - self.ROT_RATE_LIMIT * now_dt) < -self.ROT_LIMIT:
            rot_down = -self.ROT_LIMIT
        else:
            rot_down = pre_rot - self.ROT_RATE_LIMIT * now_dt
        if (pre_rot + self.ROT_RATE_LIMIT * now_dt) > self.ROT_LIMIT:
            rot_up = self.ROT_LIMIT
        else:
            rot_up = pre_rot + self.ROT_RATE_LIMIT * now_dt

        if rot_up <= rot_down:
            rot_up = rot_down + 0.14

        bnds = ((acc_down, acc_up),
                (rot_down, rot_up))

        # bnds = ((-self.ACC_LIMIT, self.MAC_ACC),
        #         (-self.ROT_LIMIT, self.ROT_LIMIT))

        print(bnds)
        # print('x0:', x0_vals)
        # print('x1:', x1_vals)

        # Minimize difference between simulated state and next state by varying input u
        u0 = minimize(self.position_orientation_objective, u0, args=(x0_vals, x1_vals, vel_len, dt),
                      options={'disp': False, 'maxiter': 100, 'ftol': 1e-9},  # 100 1e-9
                      method='SLSQP', bounds=bnds).x

        # u0[1] = u0[1] * 180 / 3.14
        # print(u0)

        return u0

    def pure_pursuit(self, x, y, yaw, x_goal, y_goal, wheel_base):
        # 计算车辆和目标点之间的相对位置
        dx = x_goal - x
        dy = y_goal - y

        # 计算目标点到车辆的距离
        Ld = math.sqrt(dx ** 2 + dy ** 2)

        # 计算目标点相对于车辆的角度
        angle_to_goal = math.atan2(dy, dx)

        # 计算航向角误差（目标点相对于车辆当前方向的角度差）
        alpha = angle_to_goal - yaw
        # 将角度规范到 -pi 到 pi 之间
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))

        # 使用纯跟踪公式计算前轮转角
        delta = math.atan2(2 * wheel_base * math.sin(alpha), Ld)

        return delta

    def calmap(self, path):
        """read xodr to lonlat"""
        # 打开并解析OpenDRIVE文件
        tree = ET.parse(path)
        root = tree.getroot()
        # 找到header元素
        header = root.find('header')
        # 找到geoReference元素
        geo_reference = header.find('geoReference')
        # 获取geoReference元素的文本内容
        proj_string = geo_reference.text
        # 打印投影信息
        proj_string = proj_string.replace(" +geoidgrids=egm96_15.gtx", "")
        # 定义投影坐标系
        # projection = Proj(proj_string)
        projection = self.lonlat2xy_2
        # 读xodr
        road_info = parse_opendrive(path)  # 局部坐标xy
        temp_id = 0
        self.map = []
        for i in road_info.discretelanes:
            temp_id += 1
            temp_dic = {'id': i.lane_id, 'mid': [], 'left': [], 'right': [], 'next_id': i.successor,
                        'pre_id': i.predecessor}  # , 'pre_id': int(str(i.predecessor[0]).split('.')[0])
            #
            # temp_dic = {'id': temp_id, 'mid': [], 'left': [], 'right': [], 'next_id': []}
            for j in i.center_vertices:
                # 输入xy坐标
                x = j[0]
                y = j[1]
                # 转换为经纬度
                # lon, lat = projection(x, y, inverse=True)
                # temp_dic['mid'].append([lon, lat])

                lon, lat = projection(x, y, inverse=True)
                temp_x, temp_y = self.lonlat2xy(lon, lat, inverse=False)
                temp_dic['mid'].append([temp_x, temp_y])

                # temp_dic['mid'].append([x,y])
            for j in i.left_vertices:
                # 输入xy坐标
                x = j[0]
                y = j[1]
                # 转换为经纬度
                # lon, lat = projection(x, y, inverse=True)
                # temp_dic['left'].append([lon, lat])
                # temp_dic['mid'].append([x, y])
                lon, lat = projection(x, y, inverse=True)
                temp_x, temp_y = self.lonlat2xy(lon, lat, inverse=False)
                temp_dic['left'].append([temp_x, temp_y])
            for j in i.right_vertices:
                # 输入xy坐标
                x = j[0]
                y = j[1]
                # 转换为经纬度
                # lon, lat = projection(x, y, inverse=True)
                # temp_dic['right'].append([lon, lat])
                # temp_dic['mid'].append([x, y])
                lon, lat = projection(x, y, inverse=True)
                temp_x, temp_y = self.lonlat2xy(lon, lat, inverse=False)
                temp_dic['right'].append([temp_x, temp_y])
            self.map.append(temp_dic)
        for i in self.map:
            if len(i['mid']) == 1:
                i['mid'][0].append(0)
            for xx in range(len(i['mid'])):
                if xx < len(i['mid']) - 1:
                    temp_x1,temp_y1 = self.lonlat2xy(i['mid'][xx][0], i['mid'][xx][1], inverse=True)
                    temp_x2, temp_y2 = self.lonlat2xy(i['mid'][xx + 1][0], i['mid'][xx + 1][1], inverse=True)
                    temp_utm_x1, temp_utm_y1 = self.lonlat2xy(temp_x1, temp_y1, inverse=False)
                    temp_utm_x2, temp_utm_y2 = self.lonlat2xy(temp_x2, temp_y2, inverse=False)
                    # temp_utm_x1, temp_utm_y1 = self.lonlat2xy(i['mid'][xx][0], i['mid'][xx][1], inverse=False)
                    # temp_utm_x2, temp_utm_y2 = self.lonlat2xy(i['mid'][xx + 1][0], i['mid'][xx + 1][1], inverse=False)
                    # temp_utm_x1, temp_utm_y1 = i['mid'][xx][0], i['mid'][xx][1]
                    # temp_utm_x2, temp_utm_y2 = i['mid'][xx + 1][0], i['mid'][xx + 1][1]
                    # print('temp_utm_x1,temp_utm_x1:', temp_utm_x1, temp_utm_y1)
                    temp_angle = math.atan2((temp_utm_y2 - temp_utm_y1), (temp_utm_x2 - temp_utm_x1)) / math.pi * 180
                    if temp_angle < 0:
                        temp_angle += 360
                    elif temp_angle > 360:
                        temp_angle -= 360
                    i['mid'][xx].append(temp_angle)
                else:
                    i['mid'][xx].append(i['mid'][xx - 1][2])
            for j in self.map:
                if j['id'] == i['id']:
                    continue
                temp_dis = self.callonlatdis(i['mid'][-1][0], i['mid'][-1][1], j['mid'][0][0], j['mid'][0][1], 0)
                if temp_dis < 1.0:
                    i['next_id'].append(j['id'])
            # print(i['id'], ', list: ', i['next_id'])
        # print(self.map)

    def callonlatdis(self, lon1, lat1, lon2, lat2, type):
        """cal lonlat dis"""
        temp_x1, temp_y1 = lon1, lat1
        if type == 0:
            temp_x1, temp_y1 = self.lonlat2xy(lon1, lat1, inverse=False)
        temp_x2, temp_y2 = self.lonlat2xy(lon2, lat2, inverse=False)
        temp_dis = math.sqrt((temp_x1 - temp_x2) ** 2 + (temp_y1 - temp_y2) ** 2)
        return temp_dis

    def get_discretelanes_road(self, xodr_path, preci):

        road_info = parse_opendrive(xodr_path)
        # 将观察值中的discrete_lanes转换为字典，方便后续处理
        discrete_lanes_dict = road_info._discretelanes
        discrete_lanes = {}
        for i, key in enumerate(discrete_lanes_dict):
            discrete_lane = discrete_lanes_dict[key]
            discrete_lane_dict = vars(discrete_lane)
            discrete_lanes[i] = discrete_lane_dict

        # 创建一个空的集合，用于存储所有点
        all_points = set()
        mid_points_x = []
        mid_points_y = []

        # 遍历discrete_lanes列表中的每个字典元素
        for lane_dict in discrete_lanes.values():
            # 获取道路中点的列表
            center_vertices = lane_dict['_center_vertices']
            # print(center_vertices)
            len_c = len(center_vertices)
            for i in range(len_c):
                # point_x = center_vertices[i][0]
                # point_y = center_vertices[i][1]

                point_x = round(center_vertices[i][0], preci)
                point_y = round(center_vertices[i][1], preci)
                point_x, point_y = self.lonlat2xy(point_x, point_y, inverse=False)
                mid_points_x.append(point_x)
                mid_points_y.append(point_y)

        return mid_points_x, mid_points_y

    def generate_global_path(self, x0, y0, x1, y1):
        # Create an array of x and y values for the two points
        x = np.array([x0, x1])
        y = np.array([y0, y1])

        # Create a function that interpolates between the two points
        f = interp1d(x, y, kind='linear')

        # Create an array of x values for the smooth path
        x_global = np.linspace(x0, x1, num=100)

        # Use the interpolation function to get the corresponding y values
        y_global = f(x_global)

        # yaw
        yaw_global = np.arctan2(np.diff(y_global), np.diff(x_global))
        yaw_global = np.append(yaw_global, yaw_global[-1])
        yaw_global = np.where(yaw_global < 0, yaw_global + 2 * math.pi, yaw_global)

        waypoints = np.stack((x_global, y_global, yaw_global), axis=1)

        # Return the x and y values of the smooth path
        return waypoints

    def later_control(self, local_waypoints, obs):
        vel_dis = (obs['vehicle_info']['ego']['v'] + 0.5 * obs['vehicle_info']['ego']['a'] * self.dt) * self.dt
        init_dis = 10
        init_pos = 0
        for i in range(len(local_waypoints)):
            way_distance = pow(pow((local_waypoints[i][0] - obs['vehicle_info']['ego']['x']), 2) + pow((local_waypoints[i][1] - obs['vehicle_info']['ego']['y']), 2), 0.5)
            if abs(way_distance - vel_dis) < init_dis:
                init_dis = way_distance
                init_pos = i
        # print(init_dis, init_pos, len(local_waypoints), vel_dis)
        target_x = local_waypoints[init_pos][0]
        target_y = local_waypoints[init_pos][1]

        # local_waypoints = np.vstack(local_waypoints)
        # result_x = local_waypoints[:, 0]
        # result_y = local_waypoints[:, 1]
        # target_x = result_x[1]
        # target_y = result_y[1]
        init_x = obs['vehicle_info']['ego']['x']
        init_y = obs['vehicle_info']['ego']['y']
        inityaw = obs['vehicle_info']['ego']['yaw']
        vel_wb = obs['vehicle_info']['ego']['length'] / 1.7
        # vel_dis = (obs['vehicle_info']['ego']['v'] + 0.5 * obs['vehicle_info']['ego']['a'] * self.dt) * self.dt
        diff_x = target_x - init_x
        diff_y = target_y - init_y
        # print(diff_x, diff_y)
        target_l = pow(pow((target_x - init_x), 2) + pow((target_y - init_y), 2), 0.5)
        # target_a = math.atan2((result_y - init_y), (result_x - init_x))
        target_a = math.atan2(diff_y, diff_x)
        alfa = target_a - inityaw
        # alfa_sin = math.sin(alfa)
        # the = 2*vel_wb*math.sin(alfa)/target_l
        # print('the:', the)

        theta = math.atan(2*vel_wb*math.sin(alfa)/target_l)
        # print('later_theta:', theta)
        return theta

    def vehicle_dynamic(self, state, action, vel_len, dt):
        init_state = state
        a, rot = action

        final_state = {
            'px': 0,
            'py': 0,
            'v': 0,
            'heading': 0
        }
        # 首先根据旧速度更新本车位置
        # 更新本车转向角
        final_state['heading'] = init_state['heading'] + \
            init_state['v'] / vel_len * np.tan(rot) * dt

        # 更新本车速度
        final_state['v'] = init_state['v'] + a * dt

        # 更新X坐标
        final_state['px'] = init_state['px'] + init_state['v'] * \
            dt * np.cos(init_state['heading'])  # *np.pi/180

        # 更新Y坐标
        final_state['py'] = init_state['py'] + init_state['v'] * \
            dt * np.sin(init_state['heading'])  # *np.pi/180

        return final_state

    def position_orientation_objective(self, u: np.array, x0_array: np.array, x1_array: np.array, vel_l: float, dt: float, e: np.array = np.array([2e-3, 2e-3, 3e-3])) -> float:
        """
        Position-Orientation objective function to be minimized for the state transition feasibility.

        Simulates the next state using the inputs and calculates the norm of the difference between the
        simulated next state and actual next state. Position, velocity and orientation state fields will
        be used for calculation of the norm.

        :param u: input values
        :param x0: initial state values
        :param x1: next state values
        :param dt: delta time
        :param vehicle_dynamics: the vehicle dynamics model to be used for forward simulation
        :param ftol: ftol parameter used by the optimizer
        :param e: error margin, function will return norm of the error vector multiplied with 100 as cost
            if the input violates the friction circle constraint or input bounds.
        :return: cost
        """
        x0 = {
            'px': x0_array[0],
            'py': x0_array[1],
            'v': x0_array[2],
            'heading': x0_array[3],
        }

        x1_target = x1_array
        x1_sim = self.vehicle_dynamic(x0, u, vel_l, dt)
        x1_sim_array = np.array([x1_sim['px'], x1_sim['py'], x1_sim['v'] *
                                np.cos(x1_sim['heading']), x1_sim['v']*np.sin(x1_sim['heading'])])

        # if the input violates the constraints
        if x1_sim is None:
            return np.linalg.norm(e * 100)

        else:
            diff = np.subtract(x1_target, x1_sim_array)
            cost = np.linalg.norm(diff)
            # if self.path_yaw != []:
            #     yaw_gap = abs(x1_sim['heading'] - self.path_yaw[1])
            #     print('cost plus yaw gap')
            #     cost = cost + yaw_gap

            return cost

    def calc_car_dist(self, car_1, car_2):
        dist = np.linalg.norm([car_1[0] - car_2[0], car_1[1] - car_2[1]]) - \
            (car_1[4] + car_2[4]) / 2
        return dist

    def get_lead_follow_car_info(self, car_found, car_info, which_lane):
        if car_found:
            car_pos = np.array([
                [car_info[which_lane]['x'], car_info[which_lane]['y'], car_info[which_lane]['yaw']]])
            car_length = np.array([
                [car_info[which_lane]['length']]])
            car_speed = np.array([
                [car_info[which_lane]['v']]])
        else:
            car_pos = np.array([
                [99999.0, 99999.0, 0.0]])
            car_length = np.array([
                [99999.0]])
            car_speed = np.array([
                [99999.0]])

        return car_pos, car_length, car_speed

    def create_controller_output_dir(self, output_folder):
        if not os.path.exists(output_folder):
            os.makedirs(output_folder)

    def write_control_file(self, u0):
        self.create_controller_output_dir(CONTROLLER_OUTPUT_FOLDER)
        file_name = os.path.join(CONTROLLER_OUTPUT_FOLDER, 'control.txt')
        with open(file_name, 'a') as control_file:
                control_file.write('%.2f\t%.2f\n' %\
                                    (u0[0], u0[1]))
