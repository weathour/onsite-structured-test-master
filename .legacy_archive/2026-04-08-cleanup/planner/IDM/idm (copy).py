from __future__ import print_function
from __future__ import division

# System level imports
import os
import sys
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

from scipy.interpolate import interp1d
from scipy.optimize import minimize
from scipy.linalg import lstsq
from scipy.signal import savgol_filter

from global_path_planner import global_path, AStar_Global_Planner
from opendrive2discretenet.opendrive_pa import parse_opendrive
# from map_utm import test_all_line
# from map_utm import map_utm
# from map_utm_new import map_utm, pa_wa,wa_po_cir
from parking_planner import ParkingPathPlanner
from path_optimizer import PathOptimizer, data_path
from global_path_interpolation import interpolate_points
from global_path_7 import find_global_path as find_global_path_7
from global_path_7 import sort_points_by_distance
from global_path_12 import map_data_process, find_surround, find_global_path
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

# Script level imports
sys.path.append(os.path.abspath(sys.path[0] + '/..'))
CONTROLLER_OUTPUT_FOLDER = os.path.dirname(os.path.realpath(__file__)) +\
                           '/controller_output/'

class IDM():

    def __init__(self):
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
        self.id_now1 = []
        self.id_next1 = []
        self.id_next_use = []
        self.all_line1 = []
        self.passing_id = []
        self.all_line_flag = 1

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
        self.ACC_LIMIT_SET = 2.5  # m/s^2 9.8
        self.ACC_LIMIT = self.ACC_LIMIT_SET  # m/s^2 9.8
        self.JERK_LIMIT = 49 * 0.02  # m/s^3  49
        self.ROT_LIMIT = 0.68  # rad 0.7
        self.ROT_RATE_LIMIT = 1.4 * 1.2  # rad/s 1.4
        self.GLOBAL_MAX_SPEED = 50.0  # m/s 55.0

        self.MAC_ACC = 1.0
        self.max_speed_set = 30 / 3.6
        self.min_speed_set = 3.8
        self.max_speed_desired = self.max_speed_set

        self.pre_obs_id = [[], [], [], [], [], []]
        self.pre_obs = [{}, {}, {}, {}, {}, {}]
        self.obs_check_time = 3
        self.stop_index = 0
        self.stop_time = 0
        self.stop_long_index = 0
        self.stop_line_index = 0
        self.stop_line_time = 0
        self.stop_line_long_index = 0
        self.stop_ped_index = 0
        self.stop_ped_time = 0
        self.stop_ped_long_index = 0
        self.default_dt = 0.05
        self.cor = 0.001
        self.cor_init = -0.05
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
        self.NUM_PATHS = 1 #11
        self.BP_LOOKAHEAD_BASE = 6.5   # m 15
        self.BP_LOOKAHEAD_TIME = 1.5  # s 1.5
        self.BP_LOOKAHEAD_BASE_CITY = 15  # m 25
        self.BP_LOOKAHEAD_TIME_CITY = 1.5  # s 2.5
        self.PATH_OFFSET = 3.8  # m 1.0
        self.CIRCLE_OFFSETS = [-1.0, 1.0, 3.0]  # m
        self.CIRCLE_RADII = [1.5, 1.5, 1.5]  # m
        self.TIME_GAP = 0.5  # s 1.0
        self.PATH_SELECT_WEIGHT = 10
        self.A_MAX = self.hyperparameters['max_accel']  # m/s^2
        self.SLOW_SPEED = 0.0  # m/s
        self.HIGH_SPEED = 40.0  # m/s
        self.STOP_LINE_BUFFER = 3.5  # m 3.5
        self.LP_FREQUENCY_DIVISOR = 1  # Frequency divisor to make the
                                    # local planner operate at a lower
                                    # frequency than the controller
                                    # (which operates at the simulation
                                    # frequency). Must be a natural
                                    # number.
        self.LP_FREQUENCY_DIVISOR_HIGHWAY = 1
        self.LP_FREQUENCY_DIVISOR_CITY = 1

        # Path interpolation parameters
        self.INTERP_DISTANCE_RES = 0.001  # distance between interpolated points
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
        self.con_last = False
        self.con_now = False
        self.con_hold = False
        self.con_time = 0
        self.parking_index = -1
        self.cross_front = False
        self.cost_time = 0

        self.con_pos_list_temp = []
        self.con_pos_list = []
        self.con_pos_list_long = []
        self.con_pos_last = [0, 0]
        self.construction_front_long = False
        self.con_now_long = False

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
        xodr_path = '/home/wanji/onsite-structured-test-master/changan-v1.2-20241019.xodr'
        self.calmap(xodr_path)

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

    def init(self, scenario_dict):
        print("-------------------------LATTICE_2 INIT-------------------------")
        # print(scenario_dict)
        # self.LineLonLat2XY(scenario_dict)
        # print('xodr:', scenario_dict['source_file']['xodr'])
        # print('init_scenario_dict:', scenario_dict)
        self.glo_time = time.time()
        self.scenario_info = scenario_dict
        stopsign_fences = np.array([
            [self.goal_pos['x'][0], self.goal_pos['y'][0], self.goal_pos['x'][1], self.goal_pos['y'][1]]
        ])
        self.A_MAX = self.ACC_LIMIT

        self.lp = local_planner.LocalPlanner(self.NUM_PATHS,
                                             self.PATH_OFFSET,
                                             self.CIRCLE_OFFSETS,
                                             self.CIRCLE_RADII,
                                             self.PATH_SELECT_WEIGHT,
                                             self.TIME_GAP,
                                             self.A_MAX,
                                             self.SLOW_SPEED,
                                             self.STOP_LINE_BUFFER)
        self.bp = behavioural_planner.BehaviouralPlanner(self.BP_LOOKAHEAD_BASE, stopsign_fences)
        self.controller = controller2d.Controller2D(self.waypoints)
        self.waypoints = []
        # self.all_line = []
        print('all_line_len:', len(self.all_line))
        exit(0)
        if self.all_line == []:
            now_time = time.time()
            self.LineLonLat2XY(scenario_dict)
            # self.all_line = data_path
            # # self.all_line = data
            # self.all_line = data_path
            print('all_line_len:', len(self.all_line))
            # file_road = open('test_road_31_3.txt', 'w')
            # file_road.write(str(self.all_line) + '\n')
            # file_road.close()
            if len(self.all_line) == 0:
                pass
            # elif len(self.all_line) > 100:
            #     pass
            # elif len(self.all_line) > 80:
            #     self.all_line = interpolate_points(self.all_line)
            else:
                # # self.all_line = find_global_path(map_utm)
                # all_line_inter = interpolate_points(self.all_line, 20)
                # self.all_line = find_global_path_7(self.map, all_line_inter, plot=True)
                # self.map_mid_x, self.map_mid_y, self.next_id, self.pre_id, self.left_id, self.right_id = map_data_process(
                #     self.map)
                # ref_point = []
                # for i1 in range(len(self.all_line)):
                #     ref_point.append([self.all_line[i1][0], self.all_line[i1][1]])
                # self.all_line, self.point2id = find_global_path(ref_point, ref_point[0], self.map_mid_x, self.map_mid_y,
                #                                                 self.left_id, self.right_id, self.next_id, self.pre_id)
                # try:
                #     self.map_mid_x, self.map_mid_y, self.next_id, self.pre_id, self.left_id, self.right_id = map_data_process(self.map)
                #     ref_point = []
                #     for i1 in range(len(self.all_line)):
                #         ref_point.append([self.all_line[i1][0],self.all_line[i1][1]])
                #     self.all_line,self.point2id,self.passing_id = find_global_path(ref_point, ref_point[0], self.map_mid_x, self.map_mid_y, self.left_id, self.right_id, self.next_id, self.pre_id)
                # except:
                #     self.all_line = data_path
                #     self.map_mid_x, self.map_mid_y, self.next_id, self.pre_id, self.left_id, self.right_id = map_data_process(self.map)
                #     ref_point = []
                #     for i1 in range(len(self.all_line)):
                #         ref_point.append([self.all_line[i1][0], self.all_line[i1][1]])
                #     self.all_line, self.point2id,self.passing_id = find_global_path(ref_point, ref_point[0], self.map_mid_x,
                #                                                     self.map_mid_y, self.left_id, self.right_id,
                #                                                     self.next_id, self.pre_id)
                # file_road = open('test_road_31_3.txt', 'w')
                # file_road.write(str(self.all_line) + '\n')
                # file_road.close()
                self.all_line = []
                self.all_line = data_path
                # self.LineLonLat2XY(scenario_dict)

                self.map_mid_x, self.map_mid_y, self.next_id, self.pre_id, self.left_id, self.right_id = map_data_process(
                    self.map)
                ref_point = []
                for i1 in range(len(self.all_line)):
                    ref_point.append([self.all_line[i1][0], self.all_line[i1][1]])
                self.all_line, self.point2id, self.passing_id = find_global_path(ref_point, ref_point[0],
                                                                                 self.map_mid_x,
                                                                                 self.map_mid_y, self.left_id,
                                                                                 self.right_id,
                                                                                 self.next_id, self.pre_id)

                self.all_line_ori = self.all_line
                # self.all_line = data_path
                # self.map_mid_x, self.map_mid_y, self.next_id, self.pre_id, self.left_id, self.right_id = map_data_process(
                #     self.map)
                # ref_point = []
                # for i1 in range(len(self.all_line)):
                #     ref_point.append([self.all_line[i1][0], self.all_line[i1][1]])
                # self.all_line, self.point2id = find_global_path(ref_point, ref_point[0], self.map_mid_x,
                #                                                 self.map_mid_y, self.left_id, self.right_id,
                #                                                 self.next_id, self.pre_id)

                self.cost_time = time.time() - now_time
                print('map_cal_time:', self.cost_time)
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
        """全局地图经纬度转全局xy"""
        if len(scenario_dict['task_info']['waypoints']) != 0:
            for one_point in scenario_dict['task_info']['waypoints']:
                # self.all_line.append([one_point[0], one_point[1], one_point[2], one_point[3]])
                temp_x, temp_y = self.lonlat2xy(one_point[0], one_point[1], inverse=False)
                self.all_line.append([temp_x, temp_y, one_point[2], one_point[3]])
                # self.all_line.append(one_point)

    def act(self, observation):

        # observation.ego_info.x = 306198.66597001685
        # observation.ego_info.y = 3805557.6506158547
        # init_bear = math.atan2(3805557.6506158547 - 3805558.8000898366, 306198.66597001685 - 306198.8830632826)
        # observation.ego_info.yaw = math.degrees(init_bear)

        start_time = time.time()
        self.start_pos = {
            'x': observation.ego_info.x,
            'y': observation.ego_info.y,
        }

        if observation.test_info['dt'] == 0:
            observation.test_info['dt']=0.1
        self.dt = observation.test_info['dt']
        observation.ego_info.yaw = ((observation.ego_info.yaw + 360) % 360) * np.pi/180


        # print(observation)
        # action = self.act_highway(observation)
        print('map_cal_time:', self.cost_time)
        print(observation.ego_info.x)
        print(observation.ego_info.y)
        print(observation.ego_info.v)

        # if self.parking_mode:
        #    action = self.act_parking(observation)
        # else:
        #     action = self.act_real(observation)

        # action, best_path, self.waypoints = self.act_real(observation)

        try:
            action, best_path, self.waypoints = self.act_real(observation)
        except:
            action = [0, 0]
            best_path = [[],[]]
            self.waypoints = []
        end_time = time.time()
        dur_time = end_time - start_time
        # action[1] = action[1] * 180 / 3.14
        # print(action)
        print(f"cost_time: {dur_time:.6f} s")

        action[1] = action[1] * 180 / np.pi

        # file_act = open('test_act_20.txt', 'a')
        # # file_act.write(str(self.all_line) + '\n' + str(action) + '\n' + str(observation) + str(time.time()-self.glo_time) + '\n' + str(observation.ego_info.x) + '\n' + str(observation.ego_info.y) + '\n')
        # file_act.write(str(observation.ego_info.x) + '\n' + str(observation.ego_info.y) + '\n' + str(observation.ego_info.yaw) + '\n' + '\n')
        # file_act.close()

        self.pre_time = time.time()
        # return [action[0], action[1]-0.021] # arm003
        # return [action[0], action[1]+0.22], best_path, self.waypoints
        return [action[0], action[1]], best_path, self.waypoints

    def act_parking(self, observation):
        obs = self.obs_change(observation)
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
            #start_pos = (self_x, self_y)
            start_pos = (306882, 3805746.5)
            planner = ParkingPathPlanner(start_pos, parking_index, plot=False)
            self.parking_line = planner.get_path_points()
            # local_waypoints = line_1
        local_waypoints = []
        for wapo in self.parking_line:
            if wapo[0] > self_x:
                pass
            else:
                local_waypoints.append(wapo)

        if len(local_waypoints) < 3:
            return [-2, 0]
        u0 = self.generate_control(local_waypoints, obs)
        u0[0] = (local_waypoints[1][2] - self_v)/self.dt
        dis = ((self_x - self.centroid_points[parking_index - 1][0]) ** 2 + (
                    self_y - self.centroid_points[parking_index - 1][1]) ** 2) ** 0.5
        if dis < 2:
            return [-2, 0]

        return u0

    def act_real(self, observation):
        hi_start_time = time.time()
        # print('observation:', observation)
        # print('observation:', observation.test_info['t'])
        observation = self.check_obs(observation)

        self.scene_t = observation.test_info['t']
        obs = self.obs_change(observation)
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
        if self_x < 306320 and self_y < 3805580:
            self.construction_logic = False
        elif self_x > 306680 and self_y < 3805700:
            self.construction_logic = False
        elif self_x > 306880 and self_y < 3805780:
            self.construction_logic = False
        elif self_x > 306400 and self_y < 3805550:
            self.construction_logic = False
            # elif self_y > 3805730:
            #     self.construction_logic = False
        else:
            self.construction_logic = True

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

        dis_now_park = ((self_x - 306882) ** 2 + (self_y - 3805746.5) ** 2) ** 0.5
        if dis_now_park < 3:
            self.parking_mode = True

        self.waypoints = []
        if self.parking_mode:
            self.construction_logic = False
            # parking_index = -1
            if self.parking_line == []:
                if self_x < 0 or self_y < 0:
                    pass
                else:
                    for i in range(5):
                        dis_park = 999
                        for id in observation.object_info:
                            # if id == 'vehicle':
                            if id != 'parking':
                                for vehi in observation.object_info[id].values():
                                    dis = ((vehi.x - self.centroid_points[i][0]) ** 2 + (vehi.y - self.centroid_points[i][1]) ** 2) ** 0.5
                                    if dis < dis_park:
                                        dis_park = dis
                        if dis_park > 2.0:
                            self.parking_index = i + 1
                        # if dis_park < 1:
                        #     continue
                        # else:
                        #     self.parking_index = i+1

                    if self.parking_index < 0:
                        self.parking_index = 5
                    # start_pos = (self_x, self_y)
                    start_pos = (306882, 3805746.5)
                    # print('This is parking mode, parking_index = ', parking_index)
                    planner = ParkingPathPlanner(start_pos, self.parking_index, plot=False)
                    self.parking_line = planner.get_path_points()

            # parking_index_now = self.parking_index
            parking_index_now = -1
            for i in range(5):
                # print(i)
                # mindis = 999
                dis_park = 999
                for id in observation.object_info:
                    # if id == 'vehicle':
                    if id != 'parking':
                        for vehi in observation.object_info[id].values():
                            dis = ((vehi.x - self.centroid_points[i][0]) ** 2 + (
                                        vehi.y - self.centroid_points[i][1]) ** 2) ** 0.5
                            if dis < dis_park:
                                dis_park = dis
                # if dis_park < 1:
                #     continue
                # else:
                #     parking_index_now = i + 1
                if dis_park > 1.5:
                    parking_index_now = i + 1
            if parking_index_now < self.parking_index and parking_index_now > 0:
                self.parking_index = parking_index_now
                start_pos = (306882, 3805746.5)
                # print('This is parking mode, parking_index = ', parking_index)
                planner = ParkingPathPlanner(start_pos, self.parking_index, plot=False)
                self.parking_line = planner.get_path_points()
            print('This is parking mode, parking_index = ', self.parking_index)
            self.waypoints = self.parking_line
            # self.waypoints = line_1
            dis = ((self_x - self.centroid_points[self.parking_index - 1][0]) ** 2 + (self_y - self.centroid_points[self.parking_index - 1][1]) ** 2) ** 0.5
            if dis < 2.0:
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

                id_near = -1
                id_now = -1
                dis_near = 9999

                for waypo in self.all_line:
                   id_now += 1
                   dis_now = ((self_x - waypo[0]) ** 2 + (self_y - waypo[1]) ** 2) ** 0.5
                   if dis_now < dis_near:  # and abs(id_now - self.last_path_id) < 200:
                       id_near = id_now
                       dis_near = dis_now

                id_now = -1
                self.pre_waypoints = []
                for waypo in self.all_line:
                   id_now += 1
                   if id_near + 1 < id_now < id_near + 300:
                       self.waypoints.append([waypo[0], waypo[1], 15])
                   if id_near - 200 < id_now < id_near - 3:
                       self.pre_waypoints.append([waypo[0], waypo[1], 15])

                if len(self.all_line) != len(self.all_line_ori):
                    id_near_ori = -1
                    id_now = -1
                    dis_near = 9999

                    for waypo in self.all_line_ori:
                        id_now += 1
                        dis_now = ((self_x - waypo[0]) ** 2 + (self_y - waypo[1]) ** 2) ** 0.5
                        if dis_now < dis_near:  # and abs(id_now - self.last_path_id) < 200:
                            id_near_ori = id_now
                            dis_near = dis_now

                    id_now = -1
                    for waypo in self.all_line_ori:
                        id_now += 1
                        if id_near_ori + 1 < id_now < id_near_ori + 300:
                            self.waypoints_ori.append([waypo[0], waypo[1], 15])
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

        dis_slow = 33
        dis_slow_id = -1
        dis_slow_near = 9999
        for m in range(len(self.waypoints)):
            dis_now = ((self_x - self.waypoints[m][0]) ** 2 + (self_y - self.waypoints[m][1]) ** 2) ** 0.5
            if abs(dis_now - dis_slow) < dis_slow_near:
                dis_slow_id = m
                dis_slow_near = abs(dis_now - dis_slow)

        if dis_slow_id == -1:
            dis_slow_id = 50
        path_bear = []
        path_gap = []
        for i in range(min(len(self.waypoints), dis_slow_id)):
            if i < 1:
                continue
            x1 = self.waypoints[i-1][0]
            y1 = self.waypoints[i-1][1]
            x2 = self.waypoints[i][0]
            y2 = self.waypoints[i][1]
            delta_x = x2 - x1
            delta_y = y2 - y1

            init_bear = math.atan2(delta_y, delta_x)
            init_bear = math.degrees(init_bear)
            comp_bear = (init_bear + 360) % 360
            path_bear.append(comp_bear)
            if i > 0:
                path_gap.append(comp_bear - path_bear[0])

        if len(path_gap) > 0:
            if max(path_gap) > 5:
                self.light = 1
            elif min(path_gap) < -5:
                self.light = 2
            else:
                self.light = 4
        # print('real_gap:', real_gap)
        print('light:', self.light)

        if len(path_bear) > 0:
            max_gap = abs(max(path_bear) - min(path_bear))
        else:
            max_gap = 0

        if max_gap >= 100:
            self.max_speed_desired = self.min_speed_set
        #elif max_gap <= 5:
        #    self.max_speed_desired = self.max_speed_set
        else:
            self.max_speed_desired = (1-0.03*max_gap) * self.max_speed_set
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

        lead_car_info = {
            'middle': {
                'pre_long': float('inf')
            },
            'left': {
                'pre_long': float('inf')
            },
            'right': {
                'pre_long': float('inf')
            },
        }

        follow_car_info = {
            'middle': {
                'pre_long': -float('inf')
            },
            'left': {
                'pre_long': -float('inf')
            },
            'right': {
                'pre_long': -float('inf')
            },
        }
        if not self.parking_mode:
            for id in observation.object_info:
                for vehi in observation.object_info[id].values():
                    vec_x = vehi.x - self_x
                    vec_y = vehi.y - self_y
                    # print('vec_x:', vec_x)

                    long = vec_x * math.cos(self_yaw) + vec_y * math.sin(self_yaw)
                    lat = - vec_x * math.sin(self_yaw) + vec_y * math.cos(self_yaw)
                    # err = road_width + (vehi.width + self_width) / 2
                    dis = ((vehi.x - self_x) ** 2 + (vehi.y - self_y) ** 2) ** 0.5
                    lat_off_1 = -3
                    lat_off_2 = 3
                    obs_err = 999
                    dis_off = 85
                    if id == 'vehicle':
                        lat_off_1 = -1.5
                        lat_off_2 = 1.5
                        dis_off = 85
                        # obs_err = 999

                        # if abs(lat) < 1.5 and vehi.v < 0.5 and self_x > 306850 and self_y > 3805740:
                        #     cone_dis = dis
                        #     construction_front = True
                        #     self.con_now = True
                        #     print('cone in front!', 'width:', vehi.width, 'len:', vehi.length, 'dis:', dis)
                        #     if self.construction_logic:
                        #         if construction_front:
                        #             self.max_speed_desired = self.min_speed_set
                        #         if self.con_last and self.con_now == False:
                        #             self.con_hold = True
                        #             self.con_time = time.time()
                        #         if self.con_hold and time.time() - self.con_time < 3:
                        #             self.max_speed_desired = self.min_speed_set
                        #         if time.time() - self.con_time > 5:
                        #             self.con_hold = False
                        #         continue
                        vehi_yaw = ((vehi.yaw + 360) % 360) * np.pi / 180
                        gap_theta = abs((self_yaw - vehi_yaw + np.pi) % (2 * np.pi) - np.pi)
                        if gap_theta > 90 * np.pi / 180:
                            continue
                        for i in range(min(len(self.waypoints), dis_slow_id)):
                            obs_offset = ((vehi.x - self.waypoints[i][0]) ** 2 + (vehi.y - self.waypoints[i][1]) ** 2) ** 0.5
                            if obs_offset < obs_err:
                                obs_err = obs_offset
                    elif id == 'bicycle':
                        lat_off_1 = -2.5
                        lat_off_2 = 2.5
                        dis_off = 85
                        # ped_front = True
                        # print('pedestrian in front!')
                    elif id == 'pedestrian':
                        # lat_off_1 = -7.5
                        # lat_off_2 = 4.5
                        # dis_off = 35
                        if self.cross_front:
                            lat_off_1 = -7.5
                            lat_off_2 = 4.5
                            dis_off = 40
                        else:
                            lat_off_1 = -2.5
                            lat_off_2 = 2.5
                            dis_off = 40
                        if long > 0 and lat_off_1 < lat < lat_off_2 and dis < dis_off:
                            if self.max_speed_desired > 5.0:
                                self.max_speed_desired = 5.0
                            ped_front = True
                        else:
                            ped_front = False
                    elif id == 'stopline':
                        if long > 0 and dis < 35:
                            front_obs_exist = True
                            stopline_front = True
                            stop_sign_pos = [vehi.x, vehi.y]
                            print('stopline in front!', 'width:', vehi.width, 'len:', vehi.length)
                        elif long < 0 and dis < 8:
                            front_obs_exist = True
                            stopline_front = True
                            stop_sign_pos = [vehi.x, vehi.y]
                            print('stopline in back!', 'width:', vehi.width, 'len:', vehi.length)
                        continue
                    elif id == 'construction':
                        print('construction in front!', 'width:', vehi.width, 'len:', vehi.length)
                        # if dis < 50:
                        #     for i in range(len(self.waypoints_ori)):
                        #         obs_offset = ((vehi.x - self.waypoints_ori[i][0]) ** 2 + (vehi.y - self.waypoints_ori[i][1]) ** 2) ** 0.5
                        #         if obs_offset < 2.0:
                        #             con_offset = vehi.length/2
                        #             construction_front = True
                        #             min_con = [vehi.x - con_offset * math.cos(((vehi.yaw + 360) % 360) * 3.14 / 180),
                        #                        vehi.y - con_offset * math.sin(((vehi.yaw + 360) % 360) * 3.14 / 180) + 1.0]
                        #             max_con = [vehi.x + con_offset * math.cos(((vehi.yaw + 360) % 360) * 3.14 / 180),
                        #                        vehi.y + con_offset * math.sin(((vehi.yaw + 360) % 360) * 3.14 / 180) + 1.0]
                        #             con_list = [min_con,[vehi.x, vehi.y + 1.0], max_con]
                        #             con_list = interpolate_points(con_list, 1)
                        #             for m in range(len(con_list)):
                        #                  self.con_pos_list.append(con_list[m])
                        #             self.con_pos_last = max_con

                        # # self.con_pos_list.append([vehi.x, vehi.y])
                        # if dis < 50:
                        #     for i in range(len(self.waypoints)):
                        #         obs_offset = ((vehi.x - self.waypoints[i][0]) ** 2 + (vehi.y - self.waypoints[i][1]) ** 2) ** 0.5
                        #         if obs_offset < 2.0:
                        #             construction_front_long = True
                        #             self.con_now_long = True
                        #             self.long_con_pos = [vehi.x, vehi.y]
                        #             self.long_con_len = vehi.length
                        #
                        #             # long_constru = True
                        #             con_offset = vehi.length/2
                        #             min_con = [vehi.x - con_offset * math.cos(((vehi.yaw + 360) % 360) * 3.14 / 180),
                        #                        vehi.y - con_offset * math.sin(((vehi.yaw + 360) % 360) * 3.14 / 180)]
                        #             max_con = [vehi.x + con_offset * math.cos(((vehi.yaw + 360) % 360) * 3.14 / 180),
                        #                        vehi.y + con_offset * math.sin(((vehi.yaw + 360) % 360) * 3.14 / 180)]
                        #             con_list = [min_con,[vehi.x, vehi.y], max_con]
                        #             con_list = interpolate_points(con_list, 1)
                        #             for m in range(len(con_list)):
                        #                 self.con_pos_list_long.append(con_list[m])
                        #             print(con_list)
                        # if dis < 35:
                        #     front_obs_exist = True
                        #     construction_front = True
                        #     self.con_now = True
                        #     print('construction in front!', 'width:', vehi.width, 'len:', vehi.length)
                        #     # stopline_front = True
                        # else:
                        #     self.con_now = False
                        continue
                    elif id == 'parking':
                        continue
                    elif id == 'tunnel':
                        # print('tunnel in front!', 'width:', vehi.width, 'len:', vehi.length,  'dis:', dis)
                        continue
                    elif id == 'cone':
                        # pass
                        # self.con_pos_last = []
                        # self.con_pos_last = [vehi.x, vehi.y]
                        self.con_pos_list.append([vehi.x, vehi.y])
                        # print('cone in front!', 'width:', vehi.width, 'len:', vehi.length, 'dis:', dis)
                        if abs(lat) < 2.0:
                            self.max_speed_desired = self.min_speed_set
                        if long > 0:
                            # min_offset = 999
                            for i in range(len(self.waypoints_ori)):
                                obs_offset = ((vehi.x - self.waypoints_ori[i][0]) ** 2 + (vehi.y - self.waypoints_ori[i][1]) ** 2) ** 0.5
                                if obs_offset < 1.6:
                                    self.con_pos_last = [vehi.x, vehi.y]
                                    con_pos = [vehi.x, vehi.y]
                                    cone_dis = dis
                                    construction_front = True
                                    self.con_now = True
                                    print('cone in front!', 'width:', vehi.width, 'len:', vehi.length, 'dis:', dis, 'offset:', obs_offset)
                                    # if self.construction_logic:
                                    #     if construction_front:
                                    #         print('!!!!!!!!!!!!!!!????????????????????!?!?????????!')
                                    #         if self.all_line_flag == 1:
                                    #             self.all_line1 = self.all_line.copy()
                                    #             print('!!!!!!!!!!!!!!!????????????????????!?!?????????!', self.id_now1)
                                    #             self.all_line = []
                                    #             self.all_line = find_surround([self_x, self_y], [vehi.x, vehi.y],
                                    #                                           self.map_mid_x, self.map_mid_y,
                                    #                                           self.left_id, self.right_id, 1, self.id_now1,
                                    #                                           self.next_id)
                                    #             plt.plot(self.all_line[:,0],self.all_line[:,1])
                                    #             plt.show()
                                    #             self.all_line_flag = 0
                                    #         self.max_speed_desired = self.min_speed_set
                                    #     if self.con_last and self.con_now == False:
                                    #         self.con_hold = True
                                    #         self.con_time = time.time()
                                    #     if self.con_hold and time.time() - self.con_time < 3:
                                    #         self.max_speed_desired = self.min_speed_set
                                    #     if time.time() - self.con_time > 5:
                                    #         if self.all_line_flag == 0:
                                    #             self.all_line = find_surround([self_x, self_y], [vehi.x, vehi.y],
                                    #                                           self.map_mid_x, self.map_mid_y,
                                    #                                           self.left_id, self.right_id, 0, self.id_next1,
                                    #                                           self.next_id)
                                    #             self.all_line_flag = 2
                                    #         self.con_hold = False
                                    #     if time.time() - self.con_time > 15:
                                    #         if self.all_line_flag == 2:
                                    #             self.all_line = self.all_line1
                                    #             self.all_line_flag = 1
                                    # break
                                    # if self.construction_logic:
                                    #     if construction_front:
                                    #         self.max_speed_desired = self.min_speed_set
                                    #     if self.con_last and self.con_now == False:
                                    #         self.con_hold = True
                                    #         self.con_time = time.time()
                                    #     if self.con_hold and time.time() - self.con_time < 3:
                                    #         self.max_speed_desired = self.min_speed_set
                                    #     if time.time() - self.con_time > 5:
                                    #         self.con_hold = False
                                    #     continue
                                else:
                                    self.con_now = False
                        continue
                    elif id == 'crossing':
                        if long > 0 and dis < 60:
                            self.cross_front = True
                            if self.max_speed_desired > 5.0:
                                self.max_speed_desired = 5.0
                        else:
                            self.cross_front = False
                        print('crossing in front!', 'width:', vehi.width, 'len:', vehi.length, 'dis:', dis)
                        continue
                        # if ped_front and cross_front:
                        #     pass
                        # else:
                        #     continue
                    elif id == 'others':
                        continue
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
                            long_stand = lead_car_info['middle']['pre_long']
                            if long < long_stand:
                                lead_car_info['middle']['pre_long'] = long
                                lead_car_info['middle']['x'] = vehi.x
                                lead_car_info['middle']['y'] = vehi.y
                                lead_car_info['middle']['v'] = vehi.v
                                lead_car_info['middle']['a'] = vehi.a
                                lead_car_info['middle']['yaw'] = ((vehi.yaw + 360) % 360) * np.pi / 180
                                lead_car_info['middle']['width'] = vehi.width
                                lead_car_info['middle']['length'] = vehi.length
                                middle_lead_car_found = True
                                if id == 'pedestrian':
                                    lead_car_info['middle']['v'] = 0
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
        self.con_pos_list = []
        for k in range(len(self.con_pos_list_temp)):
            long = (self.con_pos_list_temp[k][0] - self_x) * math.cos(self_yaw) + (self.con_pos_list_temp[k][1] - self_y) * math.sin(self_yaw)
            if long > 0:
                self.con_pos_list.append(self.con_pos_list_temp[k])

        # if self.construction_logic:
        #     if construction_front:
        #         # print('!!!!!!!!!!!!!!!????????????????????!?!?????????!')
        #         if self.all_line_flag == 1:
        #             self.all_line1 = self.all_line
        #             # print('!!!!!!!!!!!!!!!????????????????????!?!?????????!', self.id_now1)
        #             self.all_line = find_surround([self_x, self_y], con_pos, self.map_mid_x, self.map_mid_y,
        #                                           self.left_id, self.right_id, 1, self.id_now1, self.next_id)
        #             self.id_next_use = self.id_next1
        #             self.all_line_flag = 0
        #         self.max_speed_desired = self.min_speed_set
        #         self.con_time = time.time()
        #     # if self.con_last and self.con_now == False:
        #     #     self.con_hold = True
        #     #     self.con_time = time.time()
        #     if time.time() - self.con_time < 15:
        #         self.max_speed_desired = self.min_speed_set
        #     if time.time() - self.con_time > 12:
        #         self.max_speed_desired = self.min_speed_set
        #         if self.all_line_flag == 0:
        #             self.all_line = find_surround([self_x, self_y], con_pos, self.map_mid_x, self.map_mid_y,
        #                                       self.left_id, self.right_id, 0, self.id_next_use, self.next_id)
        #             print('id_next:', self.id_next1)
        #             self.all_line_flag = 2
        #         # self.con_hold = False
        #     if time.time() - self.con_time > 18:
        #         if self.all_line_flag == 2:
        #             self.all_line = self.all_line1
        #             self.all_line_flag = 1


        # ##### long start
        # dis_con_long = ((self_x - self.long_con_pos[0]) ** 2 + (self_y - self.long_con_pos[1]) ** 2) ** 0.5
        # long_con_long = (self.long_con_pos[0] - self_x) * math.cos(self_yaw) + (self.long_con_pos[1] - self_y) * math.sin(self_yaw)
        # if self.construction_logic:
        #     if construction_front_long:
        #         # print('!!!!!!!!!!!!!!!????????????????????!?!?????????!')
        #         if self.all_line_flag == 1:
        #             try:
        #                 self.id_now1 = self.point2id[id_near]
        #                 self.id_next1 = self.point2id[id_near + 300]
        #                 self.all_line1 = self.all_line
        #                 # print('!!!!!!!!!!!!!!!????????????????????!?!?????????!', self.id_now1)
        #                 self.all_line, point2id1 = find_surround([self_x, self_y], self.con_pos_list_long, self.map_mid_x, self.map_mid_y,
        #                                               self.left_id, self.right_id, 1, self.id_now1, self.next_id)
        #                 self.all_line_flag = 0
        #
        #             except:
        #                 self.all_line_flag = 1
        #         self.max_speed_desired = self.min_speed_set
        #         self.con_time = time.time()
        #     if dis_con_long < self.long_con_len / 1.8 and long_con_long < 0:
        #         self.max_speed_desired = self.min_speed_set
        #     if dis_con_long < self.long_con_len / 1.8 and long_con_long > 0:
        #         self.max_speed_desired = self.min_speed_set
        #
        #     if self.long_con_len/1.8 < dis_con_long < self.long_con_len and long_con_long < 0:
        #         # self.max_speed_desired = self.min_speed_set
        #         if self.all_line_flag == 0:
        #             try:
        #                 self.all_line, point2id1 = find_surround([self_x, self_y], self.con_pos_list, self.map_mid_x, self.map_mid_y,
        #                                           self.left_id, self.right_id, 0, self.id_next1, self.next_id)
        #                 # print('id_next:', self.id_next1)
        #                 self.all_line_flag = 2
        #             except:
        #                 self.all_line_flag = 0
        #         # self.con_hold = False
        #     # if len(self.waypoints) <
        #     if self.long_con_len/1.5 < dis_con_long < self.long_con_len and long_con_long < 0:
        #         if self.all_line_flag == 2:
        #             self.all_line = self.all_line1
        #             self.all_line_flag = 1
        #
        # ######long done

        dis_con = ((self_x - self.con_pos_last[0]) ** 2 + (self_y - self.con_pos_last[1]) ** 2) ** 0.5
        long_con = (self.con_pos_last[0] - self_x) * math.cos(self_yaw) + (self.con_pos_last[1] - self_y) * math.sin(
            self_yaw)
        if self.construction_logic:
            if construction_front:
                # print('!!!!!!!!!!!!!!!????????????????????!?!?????????!')
                if self.all_line_flag == 1:
                    try:
                        self.all_line1 = self.all_line
                        print('!!!!!!!!!!!!!!!????????????????????!?!?????????!::::::::::::::::::::::::::::::', id_near)
                        self.id_now1 = self.point2id[id_near]
                        self.id_next1 = self.point2id[id_near + 100]
                        self.all_line, _ = find_surround([self_x, self_y], self.con_pos_list, self.map_mid_x,
                                                                 self.map_mid_y,
                                                                 self.left_id, self.right_id, 1, self.id_now1,
                                                                 self.next_id, self.all_line1 ,self.passing_id)
                        self.id_next_use = self.id_next1
                        self.all_line_flag = 0
                        # self.con_pos_last = self.con_pos_list[-1]
                    except:
                        self.all_line_flag = 1
                self.max_speed_desired = self.min_speed_set
                self.con_time = time.time()
            if dis_con < 18 and long_con < 0:
                self.max_speed_desired = self.min_speed_set
            if dis_con < 30 and long_con > 0:
                self.max_speed_desired = self.min_speed_set

            if 15 < dis_con < 100 and long_con < 0:
                # self.max_speed_desired = self.min_speed_set
                if self.all_line_flag == 0:
                    try:
                        id_n = self.point2id[id_near_ori]
                        self.all_line, _ = find_surround([self_x, self_y], self.con_pos_list, self.map_mid_x,
                                                                 self.map_mid_y,
                                                                 self.left_id, self.right_id, 0, id_n,
                                                                 self.next_id, self.all_line_ori, self.passing_id)

                        # print('id_next:', self.id_next1)
                        self.all_line_flag = 2
                    except:
                        self.all_line_flag = 0
                # self.con_hold = False
            # if len(self.waypoints) <
            if 25 < dis_con < 100 and long_con < 0:
                if self.all_line_flag == 2:
                    self.all_line = self.all_line1
                    self.all_line_flag = 1

        # if self.construction_logic:
        #     if construction_front:
        #         self.max_speed_desired = self.min_speed_set
        #     if self.con_last and self.con_now == False:
        #         self.con_hold = True
        #         self.con_time = time.time()
        #     if self.con_hold and time.time() - self.con_time < 3:
        #         self.max_speed_desired = self.min_speed_set
        #     if time.time() - self.con_time > 5:
        #         self.con_hold = False

        # Obtain Lead Vehicle information.
        if middle_lead_car_found:
            lead_car_pos = np.array([
                [lead_car_info['middle']['x'], lead_car_info['middle']['y'], lead_car_info['middle']['yaw']]])
            lead_car_length = np.array([
                [lead_car_info['middle']['length']]])
            lead_car_speed = np.array([
                [lead_car_info['middle']['v']]])
        else:
            lead_car_pos = np.array([
                [99999.0, 99999.0, 0.0]])
            lead_car_length = np.array([
                [99999.0]])
            lead_car_speed = np.array([
                [99999.0]])

        # Obtain Follow Vehicle information.
        if middle_follow_car_found:
            follow_car_pos = np.array([
                [follow_car_info['middle']['x'], follow_car_info['middle']['y'], follow_car_info['middle']['yaw']]])
            follow_car_length = np.array([
                [follow_car_info['middle']['length']]])
            follow_car_speed = np.array([
                [follow_car_info['middle']['v']]])
        else:
            follow_car_pos = np.array([
                [99999.0, 99999.0, 0.0]])
            follow_car_length = np.array([
                [99999.0]])
            follow_car_speed = np.array([
                [99999.0]])

        # 当前参数获取
        current_x, current_y, current_yaw, current_speed, ego_length = \
            [obs['vehicle_info']['ego'][key] for key in ['x', 'y', 'yaw', 'v', 'length']]
        current_timestamp = obs['test_setting']['t'] + \
                            obs['test_setting']['dt']

        local_waypoints = None

        # Update pose and timestamp
        prev_timestamp = obs['test_setting']['t']
        best_path = []
        if self.frame % self.LP_FREQUENCY_DIVISOR_HIGHWAY == 0:

            open_loop_speed = self.lp._velocity_planner.get_open_loop_speed(current_timestamp - prev_timestamp,
                                                                            obs['vehicle_info']['ego']['v'])

            # car_state
            ego_state = [current_x, current_y, current_yaw, open_loop_speed, ego_length]
            lead_car_state = [lead_car_pos[0][0], lead_car_pos[0][1], lead_car_pos[0][2], lead_car_speed[0][0],
                              lead_car_length[0][0]]
            follow_car_state = [follow_car_pos[0][0], follow_car_pos[0][1], follow_car_pos[0][2],
                                follow_car_speed[0][0], follow_car_length[0][0]]

            # Set lookahead based on current speed.
            # if ped_front:
            #     self.bp.set_lookahead(max((self.BP_LOOKAHEAD_BASE + self.BP_LOOKAHEAD_TIME * open_loop_speed), 30))
            # else:
            #     self.bp.set_lookahead(self.BP_LOOKAHEAD_BASE + self.BP_LOOKAHEAD_TIME * open_loop_speed)
            self.bp.set_lookahead(self.BP_LOOKAHEAD_BASE + self.BP_LOOKAHEAD_TIME * open_loop_speed)

            # Perform a state transition in the behavioural planner.
            self.bp.transition_state(self.waypoints, ego_state, current_speed)

            # Check to see if we need to follow the lead vehicle.
            dist_gap = 18.0
            min_foll_index = 0
            foll_index = 0

            ego_rear_dist = self.calc_car_dist(ego_state, follow_car_state) - dist_gap
            ego_rear_dist = ego_rear_dist if ego_rear_dist > 0 else 1e-8
            ego_front_dist = self.calc_car_dist(ego_state, lead_car_state) - dist_gap
            # ego_front_dist = self.calc_car_dist(ego_state, lead_car_state) + dist_gap
            ego_front_dist = ego_front_dist if ego_front_dist > 0 else 1e-8
            a = (2 * follow_car_speed[0][0] - current_speed) * current_speed / (2 * ego_rear_dist)
            a_x = max(1e-8, min(self.hyperparameters['max_accel'], a))
            min_follow_dist = (current_speed ** 2 - lead_car_speed[0][0] ** 2) / (
                        2 * self.hyperparameters['max_accel']) + dist_gap + min_foll_index
            follow_dist = current_speed ** 2 / (2 * a_x) - lead_car_speed[0][0] ** 2 / (
                        2 * self.hyperparameters['max_accel']) + foll_index
            if follow_dist > ego_front_dist:
                follow_dist = min_follow_dist
            LEAD_VEHICLE_LOOKAHEAD = follow_dist if follow_dist > 0 else 0
            # LEAD_VEHICLE_LOOKAHEAD = 15
            self.bp.check_for_lead_vehicle(ego_state, lead_car_pos[0], LEAD_VEHICLE_LOOKAHEAD)

            # Compute the goal state set from the behavioural pl5956anner's computed goal state.
            goal_state_set = self.lp.get_goal_state_set(self.bp._goal_index, self.bp._goal_state, self.waypoints,
                                                        ego_state)

            # Calculate planned paths in the local frame.
            ref_waypoints = []
            for m in range(min(len(self.waypoints), dis_slow_id)):
                ref_waypoints.append(self.waypoints[m])
            paths, path_validity = self.lp.plan_paths(goal_state_set, ref_waypoints)
            # Transform those paths back to the global frame.
            paths = local_planner.transform_paths(paths, ego_state)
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
            best_path = paths[best_index]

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

            paths_temp = paths
            paths = [[]]
            paths[0] = paths_temp[best_index]
            # path_coll_temp = path_coll
            # path_coll = [[]]
            # path_coll[0] = path_coll_temp[best_index]

            # coll 0428
            # self_car = [self_v, self_yaw, self_width, self_length]
            # collision_check_array_min = collision_check(paths, predict_array, self_car, now_dt)
            path_len = ((paths[0][0][0] - paths[0][0][len(paths[0][0])-1])**2 + (paths[0][1][0] - paths[0][1][len(paths[0][1])-1])**2)**0.5
            # collision_check_array_far = collision_check(path_coll, predict_array, self_car, now_dt)
            # print('min_coll', collision_check_array_min, 'len:',path_len)
            # print('far_coll', collision_check_array_far, 'len:',((path_coll[0][0][0] - path_coll[0][0][len(path_coll[0][0])-1])**2 + (path_coll[0][1][0] - path_coll[0][1][len(path_coll[0][1])-1])**2)**0.5)
            print('lead_car', middle_lead_car_found, 'len:',path_len)

            obs_front = False
            obs_back = False
            obs_front_lateral = False
            obs_back_v = -1
            # for vehi in observation.object_info['vehicle'].values():
            diff = 3.0
            for vid in observation.object_info:
                if vid == 'vehicle' or vid == 'pedestrian':  # or vid == 'bicycle':
                    for id, vehi in observation.object_info[vid].items():
                        if coll_future:
                            continue
                        vec_x = vehi.x - self_x
                        vec_y = vehi.y - self_y
                        # delta_x = vehi.x - self_x
                        # delta_y = vehi.y - self_y
                        vehi_v = vehi.v
                        vehi_a = vehi.a
                        vehi_yaw = ((vehi.yaw + 360) % 360) * np.pi / 180
                        check_coll_index = False

                        # vehi_v_list = []
                        # vehi_a_list = []
                        # # print('vec_x:', vec_x)
                        # for i in range(len(self.pre_obs_id)):
                        #     if id in self.pre_obs_id[i]:
                        #         print('obsfind')
                        #         vehi_v_list.append(self.pre_obs[0][id].v)
                        #         vehi_a_list.append(self.pre_obs[0][id].a)
                        # # for j in range(len(vehi_v_list)):
                        # #     if j > 0:
                        # #         vehi_a_list.append()
                        # # vehi_v = sum(vehi_v_list)/len(vehi_v_list)
                        # vehi_v = max(vehi_v_list)
                        # vehi_a = max(vehi_a_list)

                        long = vec_x * math.cos(self_yaw) + vec_y * math.sin(self_yaw)
                        lat = - vec_x * math.sin(self_yaw) + vec_y * math.cos(self_yaw)
                        # err = road_width + (vehi.width + self_width) / 2
                        dis = ((vehi.x - self_x) ** 2 + (vehi.y - self_y) ** 2) ** 0.5

                        init_bear = math.atan2(vec_y, vec_x)
                        init_bear = math.degrees(init_bear)
                        comp_bear = ((init_bear + 360) % 360) * np.pi / 180
                        gap_bear = abs(self_yaw - comp_bear)
                        gap_bear = abs((gap_bear + np.pi) % (2 * np.pi) - np.pi)
                        # vehi_yaw = ((vehi.yaw + 360) % 360) * np.pi / 180
                        gap_theta = abs((self_yaw - vehi_yaw + np.pi) % (2 * np.pi) - np.pi)

                        if vid == 'pedestrian':
                            if -6.5 < lat < 3.5 and dis < 45:
                                check_coll_index = True
                                # if vehi_v < 1.5:
                                #     vehi_v = 1.5
                        min_check_v = 1.0
                        if vid == 'vehicle' and dis < 50 and self_v > min_check_v:
                            front_diff_angle = 10
                            back_diff_angle = 10
                            obs_path_diff = 999
                            for m in range(min(len(best_path[0]), len(best_path[1]))):
                                obs_path = ((vehi.x - best_path[0][m]) ** 2 + (
                                        vehi.y - best_path[1][m]) ** 2) ** 0.5
                                if obs_path < obs_path_diff:
                                    obs_path_diff = obs_path

                            if long > 0:
                                check_coll_index = True
                                # if dis < path_len:
                                #     check_coll_index = True.
                            else:
                                # if abs(lat) > 2.0:
                                #     check_coll_index = True
                                dis_back_min = 999
                                for m in range(len(self.pre_waypoints)):
                                    dis_now = ((vehi.x - self.pre_waypoints[m][0]) ** 2 + (vehi.y - self.pre_waypoints[m][1]) ** 2) ** 0.5
                                    if dis_now < dis_back_min:
                                        dis_back_min = dis_now
                                if dis_back_min > 1.5:
                                    if abs(lat) > 1.5:
                                        check_coll_index = True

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

                            # if abs(lat) > 1.0 and self_v > min_check_v:
                            #     check_coll_index = True
                            # # if abs(vehi_yaw - self_yaw) > 60 * 3.14 / 180 and self_v > min_check_v:
                            # if gap_theta > 30 * np.pi / 180 and self_v > min_check_v:
                            #     check_coll_index = True
                            # if front_diff_angle * np.pi / 180 < gap_bear < (180-back_diff_angle) * np.pi / 180 and self_v > min_check_v:
                            #     check_coll_index = True
                            # if (180 + back_diff_angle) * np.pi / 180 < gap_bear < (360 - front_diff_angle) * np.pi / 180 and self_v > min_check_v:
                            #     check_coll_index = True
                            # if front_diff_angle * np.pi / 180 < comp_bear < (180 - back_diff_angle) * np.pi / 180 and self_v > min_check_v:
                            #     obs_front_lateral = True
                            # if (180 + back_diff_angle) * np.pi / 180 < comp_bear < (360 - front_diff_angle) * np.pi / 180 and self_v > min_check_v:
                            #     obs_front_lateral = True

                        # if not check_coll_index:
                        #     continue

                        if dis < 30:
                            if long > 0:
                                obs_front = True
                            if long < 0:
                                obs_back = True
                                if vehi_v > obs_back_v:
                                    obs_back_v = vehi_v

                        if vid == 'pedestrian':
                            dis_slow = 25
                            # dis_slow_id = -1

                        else:
                            dis_slow = path_len
                            # dis_slow = min((15 + self_v * 2),22)
                            # dis_slow_id = len(self.waypoints)
                            if self_x > 306200 and self_y < 3805525:
                                dis_slow = min((18 + self_v * 2),22)
                            if self_x > 306920: #  and self_y < 3805730:
                                dis_slow = min((18 + self_v * 2),22)
                            if self_x > 306880 and self_y > 3805740:
                                dis_slow = min((18 + self_v * 2), 22)
                            if self_x > 306550 and self_y < 3805650:
                                dis_slow = min((18 + self_v * 2), 22)


                        dis_slow_id = -1
                        dis_slow_near = 9999
                        for m in range(len(self.waypoints)):
                            dis_now = ((self_x - self.waypoints[m][0]) ** 2 + (
                                    self_y - self.waypoints[m][1]) ** 2) ** 0.5
                            if abs(dis_now - dis_slow) < dis_slow_near:
                                dis_slow_id = m
                                dis_slow_near = abs(dis_now - dis_slow)

                        if dis_slow_id < 0:
                            dis_slow_id = 300

                        if check_coll_index:
                            obs_err = 999
                            obs_err_1 = 999
                            obs_err_2 = 999
                            obs_err_3 = 999
                            obs_err_4 = 999

                            pos_x_1 = vehi.x + (vehi_v + vehi_a * 1) * math.cos(vehi_yaw) * 1
                            pos_y_1 = vehi.y + (vehi_v + vehi_a * 1) * math.sin(vehi_yaw) * 1
                            pos_x_2 = vehi.x + (vehi_v + vehi_a * 2) * math.cos(vehi_yaw) * 2
                            pos_y_2 = vehi.y + (vehi_v + vehi_a * 2) * math.sin(vehi_yaw) * 2
                            pos_x_3 = vehi.x + (vehi_v + vehi_a * 3.0) * math.cos(vehi_yaw) * 3.0
                            pos_y_3 = vehi.y + (vehi_v + vehi_a * 3.0) * math.sin(vehi_yaw) * 3.0
                            pos_x_4 = vehi.x + (vehi_v + vehi_a * 4.0) * math.cos(vehi_yaw) * 4.0
                            pos_y_4 = vehi.y + (vehi_v + vehi_a * 4.0) * math.sin(vehi_yaw) * 4.0
                            pos_x_5 = vehi.x + (vehi_v + vehi_a * 5.0) * math.cos(vehi_yaw) * 5.0
                            pos_y_5 = vehi.y + (vehi_v + vehi_a * 5.0) * math.sin(vehi_yaw) * 5.0
                            # pos_veh_pre = [[pos_x_1, pos_y_1], [pos_x_2, pos_y_2],
                            #                [pos_x_3, pos_y_3],[pos_x_4,pos_y_4]]
                            pos_veh_pre = [[pos_x_1, pos_y_1], [pos_x_2, pos_y_2],
                                           [pos_x_3, pos_y_3], [pos_x_4, pos_y_4], [pos_x_5, pos_y_5]]
                            # pos_veh_pre = [[pos_x_1,pos_y_1],[pos_x_2,pos_y_2],[pos_x_3,pos_y_3]]  # ,[pos_x_4,pos_y_4]]
                            pos_veh = interpolate_points(pos_veh_pre, 0.5)

                            for i in range(min(len(self.waypoints), dis_slow_id)):
                            # for i in range(min(len(best_path[0]), len(best_path[1]))):
                                for j in range(len(pos_veh)):
                                    obs_offset_0 = ((pos_veh[j][0] - self.waypoints[i][0]) ** 2 + (
                                                pos_veh[j][1] - self.waypoints[i][1]) ** 2) ** 0.5
                                    if obs_offset_0 < obs_err:
                                        obs_err = obs_offset_0
                                    if obs_offset_0 < diff:
                                        coll_future = True
                                    if coll_future:
                                        break

                                # for j in range(len(pos_veh)):
                                #     obs_offset_0 = ((pos_veh[j][0] - best_path[0][i]) ** 2 + (
                                #                 pos_veh[j][1] - best_path[1][i]) ** 2) ** 0.5
                                #     if obs_offset_0 < obs_err:
                                #         obs_err = obs_offset_0
                                #     if obs_offset_0 < diff:
                                #         coll_future = True
                                #     if coll_future:
                                #         break

                                # obs_offset_0 = ((vehi.x - best_path[0][i]) ** 2 + (
                                #             vehi.y - best_path[1][i]) ** 2) ** 0.5
                                # if obs_offset_0 < obs_err:
                                #     obs_err = obs_offset_0
                                # obs_offset_1 = ((pos_x_1 - best_path[0][i]) ** 2 + (
                                #             pos_y_1 - best_path[1][i]) ** 2) ** 0.5
                                # if obs_offset_1 < obs_err_1:
                                #     obs_err_1 = obs_offset_1
                                # obs_offset_2 = ((pos_x_2 - best_path[0][i]) ** 2 + (
                                #             pos_y_2 - best_path[1][i]) ** 2) ** 0.5
                                # if obs_offset_2 < obs_err_2:
                                #     obs_err_2 = obs_offset_2
                                # obs_offset_3 = ((pos_x_3 - best_path[0][i]) ** 2 + (
                                #             pos_y_3 - best_path[1][i]) ** 2) ** 0.5
                                # if obs_offset_3 < obs_err_3:
                                #     obs_err_3 = obs_offset_3
                                # obs_offset_4 = ((pos_x_4 - best_path[0][i]) ** 2 + (
                                #         pos_y_4 - best_path[1][i]) ** 2) ** 0.5
                                # if obs_offset_4 < obs_err_4:
                                #     obs_err_4 = obs_offset_4

                                # obs_offset_0 = ((vehi.x - self.waypoints[i][0]) ** 2 + (
                                #         vehi.y - self.waypoints[i][1]) ** 2) ** 0.5
                                # if obs_offset_0 < obs_err:
                                #     obs_err = obs_offset_0
                                # obs_offset_1 = ((pos_x_1 - self.waypoints[i][0]) ** 2 + (
                                #         pos_y_1 - self.waypoints[i][1]) ** 2) ** 0.5
                                # if obs_offset_1 < obs_err_1:
                                #     obs_err_1 = obs_offset_1
                                # obs_offset_2 = ((pos_x_2 - self.waypoints[i][0]) ** 2 + (
                                #         pos_y_2 - self.waypoints[i][1]) ** 2) ** 0.5
                                # if obs_offset_2 < obs_err_2:
                                #     obs_err_2 = obs_offset_2
                                # obs_offset_3 = ((pos_x_3 - self.waypoints[i][0]) ** 2 + (
                                #         pos_y_3 - self.waypoints[i][1]) ** 2) ** 0.5
                                # if obs_offset_3 < obs_err_3:
                                #     obs_err_3 = obs_offset_3
                                # obs_offset_4 = ((pos_x_4 - self.waypoints[i][0]) ** 2 + (
                                #         pos_y_4 - self.waypoints[i][1]) ** 2) ** 0.5
                                # if obs_offset_4 < obs_err_4:
                                #     obs_err_4 = obs_offset_4

                                if obs_err < diff or obs_err_1 < diff or obs_err_2 < diff or obs_err_3 < diff or obs_err_4 < diff:
                                    # collision_check_array_min[0] = False
                                    coll_future = True
                                    if not obs_front:
                                        if not obs_back:
                                            coll_future = False
                                        if obs_back and obs_back_v < 0.5:
                                            coll_future = False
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

            if middle_lead_car_found:
                desired_speed = np.sqrt(
                    lead_car_speed[0][0] ** 2 + 2 * ego_front_dist * self.hyperparameters['max_accel']) * 0.95
            else:
                desired_speed = self.bp._goal_state[2]

            if desired_speed > self.bp._goal_state[2]:
                desired_speed = self.bp._goal_state[2]

            if desired_speed > self.max_speed_desired:
                desired_speed = self.max_speed_desired

            if observation.ego_info.x < 306300:
                stop_time = 20
            else:
                stop_time = 18

            if self.stop_time != 0 and self.stop_index == 1 and time.time() - self.stop_time > stop_time and self.stop_long_index < 8: #  and self_v < 0.1
                print('stop too long!')
                self.stop_long_index += 1
            else:
                # if not follow and obs in front: stop
                self.stop_long_index = 0
                # if collision_check_array_min[0] == False and middle_lead_car_found == False and front_obs_exist == True:
                #     desired_speed = 0
                #     if self.stop_index == 0:
                #         self.stop_index = 1
                #         self.stop_time = time.time()
                if coll_future:
                    desired_speed = 0
                    if self.stop_index == 0:
                        self.stop_index = 1
                        self.stop_time = time.time()
                else:
                    self.stop_index = 0
                    self.stop_time = 0

            if self.stop_line_time != 0 and self.stop_line_index == 1 and time.time() - self.stop_line_time > 20 and self.stop_line_long_index < 50:
                print('stop line too long!')
                self.stop_line_long_index += 1
            else:
                # if not follow and obs in front: stop
                self.stop_line_long_index = 0
                if stopline_front:
                    stop_x = self_x + math.cos(self_yaw) * 0.5 * self_v * (self_v / self.ACC_LIMIT_SET)
                    stop_y = self_y + math.sin(self_yaw) * 0.5 * self_v * (self_v / self.ACC_LIMIT_SET)
                    stop_dis = ((stop_x - stop_sign_pos[0]) ** 2 + (stop_y - stop_sign_pos[1]) ** 2) ** 0.5
                    if stop_dis < 18:
                        desired_speed = 0
                        if self.stop_line_index == 0:
                            self.stop_line_index = 1
                            self.stop_line_time = time.time()
                else:
                    self.stop_line_index = 0
                    self.stop_line_time = 0

            if stopline_front and obs_front_lateral:
                desired_speed = 0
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

            decelerate_to_stop = self.bp._state == behavioural_planner.DECELERATE_TO_STOP
            local_waypoints = self.lp._velocity_planner.compute_velocity_profile(best_path, desired_speed, ego_state,
                                                                                 current_speed, decelerate_to_stop,
                                                                                 lead_car_state,
                                                                                 self.bp._follow_lead_vehicle)
            print('desired_speed:', desired_speed)

        # local_waypoints = self.savgol_smoothing(local_waypoints, window_length=5, polyorder=2)
        # if self.parking_mode:
        #     min_id = 0
        #     for i in range(len(self.parking_line)):
        #         if self.parking_line[i][0] < self_x:
        #             min_id = i
        #     local_waypoints = []
        #     local_waypoints = self.parking_line[min_id:]

        self.path_yaw = []
        for i in range(len(local_waypoints)):
            if i < 1:
                continue
            x1 = local_waypoints[i-1][0]
            y1 = local_waypoints[i-1][1]
            x2 = local_waypoints[i][0]
            y2 = local_waypoints[i][1]
            delta_x = x2 - x1
            delta_y = y2 - y1

            init_bear = math.atan2(delta_y, delta_x)
            init_bear = math.degrees(init_bear)
            comp_bear = (init_bear + 360) % 360 * 3.14 / 180
            self.path_yaw.append(comp_bear)
            # if i > 0:
            #     path_gap.append(comp_bear - path_bear[0])
        self.path_yaw = []

        # print(local_waypoints)
        if local_waypoints != None:
            self.pre_local_waypoints = local_waypoints

        if local_waypoints != None and local_waypoints != []:
            u0 = self.generate_control(local_waypoints, obs)
        elif self.pre_local_waypoints != None:
            u0 = self.generate_control(self.pre_local_waypoints, obs)
        else:
            u0 = self.pre_u0

        u0[0] = (local_waypoints[1][2] - self_v)/self.dt
        if self.cor > 0.005:
            self.cor = 0.001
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
        goal_speed = local_waypoints[2][2]
        speed_factor_1 = 0.93
        speed_factor_2 = 0.82
        speed_factor_3 = 0.68

        if 4 <= self_v < desired_speed and self_v > speed_factor_1 * desired_speed and local_waypoints[3][2] >= speed_factor_1 * self_v and self_v >= speed_factor_1 * goal_speed and abs(u0[1]) > 0:  # and local_waypoints[1][2] >= 0.98 * self_v
            # if self_v > 4.5:
            #     u0[0] = 0.16 + self.cor
            # else:
            #     u0[0] = 0.1 + self.cor
            u0[0] = 0.18 + self.cor
            self.cor += 0.001
        if self_v < 4 and speed_factor_2 * desired_speed < self_v < desired_speed and local_waypoints[3][2] >= speed_factor_2 * self_v and self_v >= speed_factor_2 * goal_speed and abs(u0[1]) > 0:  #  and local_waypoints[1][2] >= 0.88 * self_v
            u0[0] = 0.13 + self.cor
            self.cor += 0.001
        if self_v < 3 and speed_factor_3 * desired_speed < self_v < desired_speed and local_waypoints[3][2] >= speed_factor_3 * self_v and self_v >= speed_factor_3 * goal_speed and abs(u0[1]) > 0:  #  and local_waypoints[1][2] >= 0.88 * self_v
            u0[0] = 0.10 + self.cor
            self.cor += 0.001

        # if not self.parking_mode:
        #     if self_v < 0.1 and desired_speed < 0.1 and local_waypoints[-1][2] < 0.1:
        #         u0[0] = - 1.0 + self.cor
        #         self.cor += 0.001

        now_dt = time.time() - self.pre_time
        if now_dt < 1e-5:
            now_dt = self.default_dt
        if (self.pre_u0[0] - self.JERK_LIMIT * now_dt) < -self.ACC_LIMIT:
            acc_down = -self.ACC_LIMIT
        else:
            acc_down = self.pre_u0[0] - self.JERK_LIMIT * now_dt
        if (self.pre_u0[0] + self.JERK_LIMIT * now_dt) > self.MAC_ACC:
            acc_up = self.MAC_ACC
        else:
            acc_up = self.pre_u0[0] + self.JERK_LIMIT * now_dt

        if u0[0] < acc_down:
            u0[0] = acc_down
        elif u0[0] > acc_up:
            u0[0] = acc_up

        self.con_last = self.con_now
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

    def obs_change(self, observation):
        # observation = controller.observation
        # scenario_info = controller.scenario_info
        obs = {
            'vehicle_info': {
                'ego': {
                    'a': observation.ego_info.a,
                    'rot': observation.ego_info.rot,
                    # 'x': test_all_line[0][0], # observation.ego_info.x,
                    # 'y': test_all_line[0][1] + 3.5, # observation.ego_info.y,
                    'x': observation.ego_info.x,
                    'y': observation.ego_info.y,
                    'v': observation.ego_info.v,
                    'yaw': observation.ego_info.yaw,
                    'width': observation.ego_info.width,
                    'length': observation.ego_info.length,
                },

            },
            'test_setting': {
                # 'goal': {
                #     'x': [self.scenario_info['task_info']['targetPos'][0][0], self.scenario_info['task_info']['targetPos'][1][0]],
                #     'y': [self.scenario_info['task_info']['targetPos'][0][1], self.scenario_info['task_info']['targetPos'][1][1]],
                # },
                't': observation.test_info['t'],
                'dt': observation.test_info['dt'],
                'end': observation.test_info['end'],
            },
            'test_info:': {
                't': observation.test_info['t'],
                'dt': observation.test_info['dt'],
                'end': observation.test_info['end'],

            }
        }

        # print('veh_info:', obs)
        return obs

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

