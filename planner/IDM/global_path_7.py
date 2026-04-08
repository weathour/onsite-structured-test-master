import numpy as np
# from global_path_interpolation import data as data_71
# from global_path_2 import data,data_27,data_29, data_28
# from map_utm_new import map_utm,pa_wa, wa_po_cir
from global_path_interpolation import interpolate_points
import matplotlib.pyplot as plt
import time
from scipy.interpolate import CubicSpline

def find_global_path(map_data_1, guide_points, plot=False):
    global_path = []
    global_path_pre = []
    glo_path_id = []
    skip_id = [369, 69, 334, 277, 149, 369, 87, 88,47,127,128,16,48,324,58,126,25,153,146,134,90,211,201,35]
    map_id = [248, 254, 425, 246, 112, 187, 143, 80, 2, 215, 265, 105, 41, 40, 12, 154, 390, 340, 377, 310, 240, 129, 220, 236, 8, 7, 54, 204, 242, 115, 85, 89, 210, 57, 147, 413, 202, 15, 46, 163, 189, 361, 24, 158,248, 254, 425, 246, 112, 187, 143, 80, 2, 215, 265, 105, 41, 12, 154, 390, 340, 377, 310, 240, 129, 220, 236, 8, 55, 205, 204, 242, 115, 85, 89, 210, 57, 147, 413, 202, 15, 46, 163, 189, 361, 24, 158]

    # skip_id = []
    pass_par_id = [303, 310,254,202,15,57,147, 154]
    last_mid_point = None  # 记录上一段的中间点，用于检查是否出现平行路径
    x_range_min, x_range_max = 306195, 306940  # 定义 x 坐标的范围
    y_threshold = 3805452  # 定义 y 坐标的下限
    interpolation_threshold = 0.5  # 定义插值阈值
    interpolation_max = 10000

    # 定义需要反转路径点的范围
    reverse_x_min, reverse_x_max = 306900, 306916
    reverse_y_min, reverse_y_max = 3805790, 3805780
    map_data = []
    for map_fr in map_data_1:
        # map_data.append(map_fr)
        if map_fr['id'] == 189:
            map_insert = []
            insert_index = 1
            for map_ba in map_data_1:
                if map_ba['id'] == 134 and insert_index == 1:
                    for point in map_ba['mid']:
                        map_fr['mid'].append([point[0], point[1]])
                    insert_index += 1
                if map_ba['id'] == 259 and insert_index == 2:
                    for point in map_ba['mid']:
                        map_fr['mid'].append([point[0], point[1]])
                    insert_index += 1
                if map_ba['id'] == 383 and insert_index == 3:
                    for point in map_ba['mid']:
                        map_fr['mid'].append([point[0], point[1]])
                    insert_index += 1
            for map_ba in map_data_1:
                if map_ba['id'] == 376 and insert_index == 4:
                    for point in map_ba['mid']:
                        map_fr['mid'].append([point[0], point[1]])
                    insert_index += 1
            for map_ba in map_data_1:
                if map_ba['id'] == 367 and insert_index == 5:
                    for point in map_ba['mid']:
                        map_fr['mid'].append([point[0], point[1]])
                    # insert_index += 1
            # map_fr['mid'].append(map_insert)
            map_data.append(map_fr)
        else:
            map_data.append(map_fr)

    # 遍历每个引导点
    for i in range(len(guide_points)):
        guide_point = guide_points[i]
        closest_section = None
        min_distance = float('inf')

        # 遍历地图中的每个段，找到距离最近的mid点
        for section in map_data:
            if all(x_range_min <= mid_point[0] <= x_range_max and mid_point[1] > y_threshold for mid_point in section['mid']):
                if any(mid_point[0] > 306920 and mid_point[1] < 3805710 for mid_point in section['mid']):
                    continue  # 跳过该段
                if any(306909 < mid_point[0] < 306923 and 3805715 < mid_point[1] < 3805727 for mid_point in section['mid']):
                    continue  # 跳过该段

                for mid_point in section['mid']:
                    # if 306890 < mid_point[0] < 306895 and 3805696 < mid_point[1] < 3805703:
                    #     print('mid_point', section['id'])
                    # if 306780 < mid_point[0] < 306800 and 3805655 < mid_point[1] < 3805670:
                    #     print('reverse_up', closest_section['id'])
                    if section['id'] in skip_id:
                        continue
                    if section['id'] not in map_id:
                        continue
                    # if section['id'] in glo_path_id:
                    #     continue
                    #     closest_section = section
                    distance = np.sqrt((guide_point[0] - mid_point[0]) ** 2 + (guide_point[1] - mid_point[1]) ** 2)
                    if distance < min_distance:
                        min_distance = distance
                        closest_section = section


                    # if 306280 < mid_point[0] < 306285 and 3805470 < mid_point[1] < 3805472:
                    #     print('mid_point', section['id'])

        if closest_section and closest_section['id'] not in glo_path_id:
            glo_path_id.append(closest_section['id'])
            mid_points = closest_section['mid']

            # 检查是否有mid_points位于需要反转的坐标范围内
            # if any(reverse_x_min < point[0] < reverse_x_max and reverse_y_min < point[1] < reverse_y_max for point in mid_points):
            #     print('reverse_1', closest_section['id'])
            #     mid_points.reverse()  # 反转路径点

            # if any(306915 < point[0] < 306935 and 3805710 < point[1] < 3805730 for point in mid_points):
            #     print('reverse_2', closest_section['id'])
            #     mid_points.reverse()  # 反转路径点
            # if closest_section['id'] == 45:
            #     mid_points.reverse()
            # if any(306220 < point[0] < 306235 and 3805470 < point[1] < 3805475 for point in mid_points):
            #     print('reverse_2', closest_section['id'])
            # if any(306245 < point[0] < 306250 and 3805455 < point[1] < 3805460 for point in mid_points):
            #     print('reverse_2', closest_section['id'])
            # if any(306880 < point[0] < 306920 and 3805735 < point[1] < 3805745 for point in mid_points):
            #     print('reverse_2', closest_section['id'])
            # if any(306770 < point[0] < 306775 and 3805740 < point[1] < 3805745 for point in mid_points):
            #     print('reverse_2', closest_section['id'])
            # if any(306892 < point[0] < 306896 and 3805696 < point[1] < 3805703 for point in mid_points):
            #     print('reverse_up', closest_section['id'])
            # if any(306860 < point[0] < 306870 and 3805683 < point[1] < 3805693 for point in mid_points):
            #     print('reverse_up', closest_section['id'])
            # # if any(306892 < point[0] < 306896 and 3805690 < point[1] < 3805695 for point in mid_points):
            # #     print('reverse_down', closest_section['id'])
            # if any(306922 < point[0] < 306926 and 3805734 < point[1] < 3805742 for point in mid_points):
            #     print('reverse_down', closest_section['id'])
            # if any(306925 < point[0] < 306930 and 3805747 < point[1] < 3805752 for point in mid_points):
            #     print('reverse_down', closest_section['id'])
            # if any(306928 < point[0] < 306932 and 3805755 < point[1] < 3805765 for point in mid_points):
            #     print('reverse_down', closest_section['id'])
            # if any(306920 < point[0] < 306925 and 3805764 < point[1] < 3805772 for point in mid_points):
            #     print('reverse_down', closest_section['id'])
            # if any(306905 < point[0] < 306915 and 3805768 < point[1] < 3805772 for point in mid_points):
            #     print('reverse_down', closest_section['id'])
            # if any(306898 < point[0] < 306902 and 3805756 < point[1] < 3805765 for point in mid_points):
            #     print('reverse_down', closest_section['id'])
            # if any(306890 < point[0] < 306895 and 3805696 < point[1] < 3805703 for point in mid_points):
            #     print('reverse_down', closest_section['id'])
            # if any(306770 < point[0] < 306800 and 3805660 < point[1] < 3805680 for point in mid_points):
            #     print('reverse_down', closest_section['id'])
            # if any(306220 < point[0] < 306240 and 3805580 < point[1] < 3805590 for point in mid_points):
            #     print('reverse_down', closest_section['id'])
            # if any(306220 < point[0] < 306240 and 3805580 < point[1] < 3805590 for point in mid_points):
            #     print('reverse_down', closest_section['id'])



            if last_mid_point is not None:
                if len(last_mid_point) > 0:  # is not None:
                    # print(len(last_mid_point))
                    # print(last_mid_point)
                    start_current = mid_points[0]
                    end_current = mid_points[-1]
                    direction_current = np.arctan2(end_current[1] - start_current[1], end_current[0] - start_current[0])
                    start_last = last_mid_point[0]
                    end_last = last_mid_point[-1]
                    direction_last = np.arctan2(end_last[1] - start_last[1], end_last[0] - start_last[0])
                    if np.abs(direction_current - direction_last) < 0.1 and closest_section['id'] not in pass_par_id:
                        mid_points = [mid_point for mid_point in mid_points if np.sqrt(
                            (guide_point[0] - mid_point[0]) ** 2 + (guide_point[1] - mid_point[1]) ** 2) < 10]

            if i > 2:  # 0
                # previous_guide_point = guide_points[i - 1]
                # guide_direction = np.arctan2(guide_point[1] - previous_guide_point[1], guide_point[0] - previous_guide_point[0])
                # guide_direction = np.arctan2(guide_points[i][1] - previous_guide_point[1], guide_points[i][0] - previous_guide_point[0])
                guide_direction_1 = np.arctan2(guide_points[i-2][1] - guide_points[i-1][1], guide_points[i-2][0] - guide_points[i-1][0])
                guide_direction_2 = np.arctan2(guide_points[i-1][1] - guide_points[i][1], guide_points[i-1][0] - guide_points[i][0])
                guide_direction = (guide_direction_1 + guide_direction_2)/2

            else:
                guide_direction = 0

            # 检查每一段曲线点之间的航向角，确保一致性
            if len(mid_points) > 1:
                curve_direction_list = []
                for j in range(len(mid_points) - 1):
                    point_a = mid_points[j]
                    point_b = mid_points[j + 1]
                    curve_direction = np.arctan2(point_b[1] - point_a[1], point_b[0] - point_a[0])
                    curve_direction_list.append(curve_direction)

                    # 计算当前曲线点与引导线方向的角度差
                    angle_diff = np.abs(curve_direction - guide_direction)

                    # 如果角度差异过大，校正当前段
                    if angle_diff > np.pi / 4:  # 4
                        # 方向不一致，反转mid_points
                        # mid_points.reverse()
                        break  # 一旦反转，跳出循环

                    # 判断是否有180°的方向差异，如果有则反转
                    if np.abs(np.abs(curve_direction - guide_direction) - np.pi) < 0.5:
                        # mid_points.reverse()
                        break  # 反转后跳出循环
                curve_direction_mean = sum(curve_direction_list)/len(curve_direction_list)
                angle_diff_cur = np.abs(curve_direction_mean - guide_direction)
                # if angle_diff_cur > np.pi / 2:  # np.pi / 2:
                #     mid_points.reverse()

            global_path_pre.extend(mid_points)
            last_mid_point = mid_points

            # 检查并剔除不符合条件的点
            global_path = []
            for pa in global_path_pre:
                if 306775 < pa[0] and pa[1] < 3805664:
                    continue
                if 306789 < pa[0] and pa[1] < 3805669:
                    continue
                if 306240 < pa[0] and pa[1] < 3805455:
                    continue
                if 306245 < pa[0] and pa[1] < 3805457:
                    continue
                if 306780 < pa[0] < 306810 and pa[1] < 0.369 * pa[0] + 3692463.841 + 3 - 0.5:
                    continue
                if 306789 < pa[0] < 306840 and pa[1] < 0.369 * pa[0] + 3692463.841 - 0.5:
                    continue
                # if 306825 < pa[0] < 306875 and pa[1] < 0.369 * pa[0] + 3692463.841 - 5 - 0.5:
                #     continue
                if 306820 < pa[0] < 306890 and 3805720 > pa[1] > 0.369 * pa[0] + 3692463.841 - 5 + 0.5:
                    continue
                # if 306885 < pa[0] < 306928 and 3805690 < pa[1] < 3805714:
                if 306825 < pa[0] < 306935 and 3805660 < pa[1] < 3805735:
                    if pa[1] < 3805730:
                        global_path.append([pa[0] - 1.3, pa[1] + 0.2, 15])
                    else:
                        global_path.append([pa[0] - (1.3 * 0.18 * abs(pa[1]-3805735)), pa[1] + (0.2 * 0.18 * abs(pa[1] - 3805735)), 15])
                    continue
                # if 306255 < pa[0] < 306280 and 3805470 > pa[1] > 0.369 * pa[0] + 3692463.841 - 15 - 0.5:
                #     continue
                if 306650 < pa[0] < 306685 and 3805520 < pa[1] < 0.369 * pa[0] + 3692463.841 + 1:
                    continue
                # if 306893 < pa[0] < 306935 and 3805735 < pa[1] < 3805775:
                #     dis_min = 999
                #     dis_index = -1
                #     for i in range(len(pa_wa[0])):
                #         dis = ((pa[0] - pa_wa[0][i]) ** 2 + (pa[1] - pa_wa[1][i]) ** 2) ** 0.5
                #         if dis < dis_min:
                #             dis_min = dis
                #             dis_index = i
                #     if dis_index > 0:
                #         global_path.append([pa_wa[0][dis_index], pa_wa[1][dis_index],15])
                #     else:
                #         global_path.append(pa)
                #     # for i in range(len(wa_po_cir[0])):
                #     #     global_path.append([pa_wa[0][i], pa_wa[1][i], 15])
                #     continue
                # if 306218 < pa[0] < 306220 and 3805545 < pa[1] < 3805580.5:
                #     continue
                if 306196 < pa[0] < 306220 and 3805545 < pa[1] < 3805580:
                    # if pa[0] > 306218:
                    #     continue
                    if pa[0] < 306218:
                        if pa[1] < 3805550:
                            global_path.append([pa[0] + 0.8 * (0.18 * (pa[1] - 3805545)), pa[1] + 0.3 * (0.18 * (pa[1] - 3805545)), 15])
                        else:
                            global_path.append([pa[0] + 0.8, pa[1] + 0.3, 15])
                    continue
                # if 306218 < pa[0] < 306220 and 3805545 < pa[1] < 3805580.5:
                #     continue
                if 306245 < pa[0] < 306400 and 3805440 < pa[1] < 3805500 and pa[1] > 3805445 + (
                        pa[0] - 306235) * 0.4:
                    global_path.append([pa[0], pa[1] - 0.6, 15])
                    continue
                if len(global_path) > 1:
                    dis = ((pa[0] - global_path[-1][0]) ** 2 + (pa[1] - global_path[-1][1]) ** 2)**0.5
                    if dis > 0.4:
                        global_path.append(pa)
                else:
                    global_path.append(pa)



    # 对全局路径进行插值，确保相邻点之间距离不超过0.5米
    interpolated_global_path = []
    for i in range(len(global_path) - 1):
        start_point = global_path[i]
        end_point = global_path[i + 1]
        interpolated_global_path.append(start_point)

        # 计算两点之间的距离
        # distance = np.linalg.norm(np.array(start_point) - np.array(end_point))
        distance = ((start_point[0] - end_point[0]) ** 2 + (start_point[1] - end_point[1]) ** 2)**0.5

        # 如果距离超过0.5米，则进行插值
        if interpolation_max > distance > interpolation_threshold:
            num_interpolated_points = int(np.ceil(distance / interpolation_threshold))
            for j in range(1, num_interpolated_points):
                interpolated_point = [
                    start_point[0] + j * (end_point[0] - start_point[0]) / num_interpolated_points,
                    start_point[1] + j * (end_point[1] - start_point[1]) / num_interpolated_points
                ]
                interpolated_global_path.append(interpolated_point)

    interpolated_global_path.append(global_path[-1])

    # 将插值后的路径转换为二维数组
    # interpolated_global_path = np.array(interpolated_global_path)
    # interpolated_global_path = sort_path_to_guides(interpolated_global_path, guide_points)

    global_path_mid = interpolated_global_path
    interpolated_global_path = []
    for pa in global_path_mid:
        if len(interpolated_global_path) > 1:
            dis = ((pa[0] - interpolated_global_path[-1][0]) ** 2 + (pa[1] - interpolated_global_path[-1][1]) ** 2) ** 0.5
            if dis > 0.5:
                interpolated_global_path.append(pa)
        else:
            interpolated_global_path.append(pa)

    # 可选的绘图功能，画出引导点和匹配到的路径
    if plot:
        # guide_points_arr = np.array(guide_points)
        # global_path_arr = np.array(interpolated_global_path)

        time.time()
        map = map_data_1
        map_mid = [[],[]]
        map_left = [[],[]]
        map_right = [[],[]]
        for i in map:
            for xx in range(len(i['mid'])):
        #         # self.map_mid[0].append(round(i['mid'][xx][0],5))
        #         # self.map_mid[1].append(round(i['mid'][xx][1],5))
                map_mid[0].append(i['mid'][xx][0])
                map_mid[1].append(i['mid'][xx][1])
            for xx in range(len(i['left'])):
                map_left[0].append(i['left'][xx][0])
                map_left[1].append(i['left'][xx][1])
            for xx in range(len(i['right'])):
                map_right[0].append(i['right'][xx][0])
                map_right[1].append(i['right'][xx][1])
        # data_1 = interpolate_points(data, 10)
        test_all_line = interpolated_global_path
        line_x,line_y = [], []
        for i in range(len(test_all_line)):
            line_x.append(test_all_line[i][0])
            line_y.append(test_all_line[i][1])
        # map_x, map_y = [], []
        # for map in map_utm:
        #     if map['id'] == 147:
        #         for pa in map['mid']:
        #             map_x.append(pa[0])
        #             map_y.append(pa[1])
        #
        # road_x,road_y = self.get_discretelanes_road(xodr_path,5)
        # plt.scatter(road_x,road_y, color="C7", s=1)
        plt.scatter(map_mid[0], map_mid[1], color="C1", s=1)
        plt.scatter(map_left[0], map_left[1], color="C7", s=1)
        plt.scatter(map_right[0], map_right[1], color="C7", s=1)
        plt.scatter(line_x, line_y, color="C3", s=1)
        plt.scatter(guide_points[:,0], guide_points[:,1], color="C2", s=1)

        # plt.scatter(data[:,0], data[:,1], color="C2", s=1)
        # plt.scatter(map_x,map_y,s=1, color='C4')  # 306203.52203552495 3805569.0784682245
        # # plt.scatter(306203.52203552495, 3805569.0784682245,s=10, color='C4')

        # plt.scatter(guide_points_arr[:, 0], guide_points_arr[:, 1], s=10, label='Guide Points', color='red')
        # plt.scatter(global_path_arr[:, 0], global_path_arr[:, 1], s=1, label='Global Path', color='blue')

        plt.legend()
        plt.xlabel('X')
        plt.ylabel('Y')
        plt.title('Guide Points and Global Path with Directions')
        plt.grid(True)
        plt.axis('equal')  # 保持x,y轴比例相同
        plt.show()
    # print(glo_path_id)


    return interpolated_global_path


def sort_points_by_distance(points, current_position):
    """
    将点列表按照与当前位置的距离从小到大排序。

    参数：
    points: list of lists, 每个点的格式为 [x, y, v]
    current_position: list, 当前的位置，格式为 [x, y]

    返回：241356442
    list: 排序后的点列表
    """
    # 计算每个点到当前位置的距离
    distances = np.linalg.norm(np.array(points)[:, :2] - np.array(current_position), axis=1)

    # 按距离排序
    sorted_indices = np.argsort(distances)
    sorted_points = [points[i] for i in sorted_indices]

    return sorted_points


def sort_path_to_guides(global_path, guide_points):
    """
    将全局路径点排序以确保它们跟随引导点的方向。
    """
    sorted_path = []
    guide_points_arr = np.array(guide_points)[:, :2]  # 只考虑前两个坐标

    for guide_point in guide_points_arr:
        # 找到全局路径中距离引导点最近的点
        distances = np.linalg.norm(global_path[:, :2] - guide_point, axis=1)
        closest_index = np.argmin(distances)
        sorted_path.append(global_path[closest_index])

    return sorted_path

# noe_time = time.time()
#
# data = interpolate_points(data_71, 20)
# # print('cost_time:', time.time() - noe_time)
# path = find_global_path(map_utm, data, plot=False)
# path = find_global_path(map_utm, data, plot=True)
# print('cost_time:', time.time() - noe_time)
# path = find_global_path(map_utm, data, plot=False)
# path_x, path_y = [], []
# for i in path:
#     path_x.append(i[0])
#     path_y.append(i[1])
# map_x, map_y = [], []
# for map in map_utm:
#     if map['id'] == 45:
#         for pa in map['mid']:
#             map_x.append(pa[0])
#             map_y.append(pa[1])
# plt.scatter(path_x,path_y,s=1, color='C1')
# plt.scatter(map_x,map_y,s=1,color='C3')
# plt.show()
# print(path)
# map_utm_1 = []
# for map_fr in map_utm:
#     # map_utm_1.append(map_fr)
#     if map_fr['id'] == 189:
#         map_insert = []
#         insert_index = 1
#         for map_ba in map_utm:
#             if map_ba['id'] == 134 and insert_index == 1:
#                 for point in map_ba['mid']:
#                     map_fr['mid'].append([point[0], point[1]])
#                 insert_index += 1
#             if map_ba['id'] == 259 and insert_index == 2:
#                 for point in map_ba['mid']:
#                     map_fr['mid'].append([point[0], point[1]])
#                 insert_index += 1
#             if map_ba['id'] == 383 and insert_index == 3:
#                 for point in map_ba['mid']:
#                     map_fr['mid'].append([point[0], point[1]])
#                 insert_index += 1
#         for map_ba in map_utm:
#             if map_ba['id'] == 376 and insert_index == 4:
#                 for point in map_ba['mid']:
#                     map_fr['mid'].append([point[0], point[1]])
#                 insert_index += 1
#         for map_ba in map_utm:
#             if map_ba['id'] == 367 and insert_index == 5:
#                 for point in map_ba['mid']:
#                     map_fr['mid'].append([point[0], point[1]])
#                 # insert_index += 1
#         # map_fr['mid'].append(map_insert)
#         map_utm_1.append(map_fr)
#     else:
#         map_utm_1.append(map_fr)
# print(map_utm_1)


# noe_time = time.time()
# map = map_utm_1
# map_mid = [[],[]]
# map_left = [[],[]]
# map_right = [[],[]]
# for i in map:
#     for xx in range(len(i['mid'])):
# #         # self.map_mid[0].append(round(i['mid'][xx][0],5))
# #         # self.map_mid[1].append(round(i['mid'][xx][1],5))
#         map_mid[0].append(i['mid'][xx][0])
#         map_mid[1].append(i['mid'][xx][1])
#     for xx in range(len(i['left'])):
#         map_left[0].append(i['left'][xx][0])
#         map_left[1].append(i['left'][xx][1])
#     for xx in range(len(i['right'])):
#         map_right[0].append(i['right'][xx][0])
#         map_right[1].append(i['right'][xx][1])
# data_1 = interpolate_points(data_27, 10)
# test_all_line = find_global_path(map_utm_1, data_1)
# line_x,line_y = [], []
# for i in range(len(test_all_line)):
#     line_x.append(test_all_line[i][0])
#     line_y.append(test_all_line[i][1])
# map_x, map_y = [], []
# for map in map_utm_1:
#     if map['id'] == 189:  # or map['id'] == 134 or map['id'] == 259 or map['id'] == 383 or map['id'] == 376 or map['id'] == 367:
#         for pa in map['mid']:
#             map_x.append(pa[0])
#             map_y.append(pa[1])
#
# # road_x,road_y = self.get_discretelanes_road(xodr_path,5)
# # plt.scatter(road_x,road_y, color="C7", s=1)
# plt.scatter(map_mid[0], map_mid[1], color="C1", s=1)
# plt.scatter(map_left[0], map_left[1], color="C7", s=1)
# plt.scatter(map_right[0], map_right[1], color="C7", s=1)
# plt.scatter(line_x, line_y, color="C3", s=1)
# plt.scatter(data_1[:,0], data_1[:,1], color="C2", s=1)
# plt.scatter(map_x,map_y,s=1, color='C4')
# # plt.scatter(306203.52203552495, 3805569.0784682245,s=10, color='C4')
# plt.show()
# print('cost_time:', time.time() - noe_time)


# path_x = []
# path_y = []
# file_read = open('test_act_10.txt', 'r')
# id = 1
# for line in file_read:
#     line = line.strip()
#     # line = float(line)
#     if id == 1:
#         path_x.append(float(line))
#     if id == 2:
#         path_y.append(float(line))
#
#     id += 1
#     if id > 4:
#         id = 1
# file_read.close()
#
#
# path = [path_x,path_y]
# file_road = open('test_act_21.txt', 'a')
# file_road.write(str(path) + '\n')
# file_road.close()
