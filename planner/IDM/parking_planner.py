import numpy as np
import math
import time
# import matplotlib.pyplot as plt
from scipy.interpolate import splprep, splev


class ParkingPathPlanner:
    def __init__(self, start_pos, parking_index, plot=False):
        self.start_pos = start_pos  # (306877, 3805750)
        # self.goal_pos = goal_pos  # (306844.9660617672, 3805730.6311736056)
        self.parking_index = parking_index-1
        self.yaw = 351.6584167480469

        # self.centroid_points = [
        #     (306844.9660617672 -2.3, 3805730.6311736056 +2.5),
        #     (306845.4014015838 - 5, 3805733.1048788824 + 2.3),
        #     (306845.8250736222 - 5, 3805735.5705038416 + 2.3),
        #     (306846.2300658374 - 4, 3805738.0226457366 + 2.3),
        #     (306846.6398857295 - 5, 3805740.485783625 + 2.3)
        # ]
        front_off = 3.0
        if parking_index == 1:
            front_off = 4.0
        elif parking_index == 2:
            front_off = 2.5
        elif parking_index == 3:
            front_off = 2.5
        elif parking_index == 4:
            front_off = 2.5
        elif parking_index == 5:
            front_off = 2.5
        self.centroid_points = [
            (306844.96605773113 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
             3805730.6312567405 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)+0.85),
            (306845.40139754774 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
              3805733.1049620174 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)+0.55),
             (306845.8250695863 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
              3805735.570586978 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)+0.5),
             (306846.2300618015 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
              3805738.0227288734 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180) + 0.5),
             (306846.63988169364 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
              3805740.485866761 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180) + 0.4)
         ]

        #front_off = 3
        #self.centroid_points = [
        #    (306844.96605773113 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
        #     3805730.6312567405 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)),
        #    (306845.40139754774 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
        #     3805733.1049620174 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)),
        #    (306845.8250695863 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
        #     3805735.570586978 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)),
        #    (306846.2300618015 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
        #     3805738.0227288734 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)),
        #    (306846.63988169364 - front_off * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
        #     3805740.485866761 - front_off * math.sin(((self.yaw + 360) % 360) * 3.14 / 180))
        #]

        self.goal_pos = self.centroid_points[parking_index-1]
        #self.goal_pos[0] = self.goal_pos[0] - 5
        #self.goal_pos[1] = self.goal_pos[1] + 1 

        # 计算延伸点
        self.extension_length_start_x = -1  # 起点向左延伸10米
        self.extension_length_start_y = -0.3  # 起点向左延伸10米
        self.extension_length_goal_x = (front_off + 3 + 5)*math.cos(((self.yaw + 360) % 360) * 3.14 / 180)  # 终点向右延伸10米 5
        self.extension_length_goal_y = (front_off + 3 + 5)*math.sin(((self.yaw + 360) % 360) * 3.14 / 180)  # 终点向右延伸10米 -1.7
        self.extended_start = (self.start_pos[0] + self.extension_length_start_x, self.start_pos[1] + self.extension_length_start_y)
        self.extended_goal = (self.goal_pos[0] + self.extension_length_goal_x, self.goal_pos[1] + self.extension_length_goal_y)

        # 定义停车区域
        self.converted_points = [
            (306843.9678825595, 3805742.183323326),
            (306843.53041578666, 3805739.7179841013),
            (306843.11248988437, 3805737.3077199967),
            (306842.72100408864, 3805734.841428514),
            (306842.2922736645, 3805732.3537164764),
            (306841.90101726237, 3805729.89851623),
            (306847.3493683134, 3805728.65389145),
            (306848.07766108366, 3805731.390606813),
            (306848.4776526891, 3805733.8234343873),
            (306848.92523333314, 3805736.332948139),
            (306849.3254543105, 3805738.7768669534),
            (306849.7438379525, 3805741.2093136725),
        ]

        # 选择停车区域
        self.parking_areas = self.define_parking_areas(parking_index)

        # 是否绘图
        self.plot = plot

        if self.plot:
            self.plot_path()

    def define_parking_areas(self, index):
        # 根据停车位序号定义停车区域
        if index == 1:
            return [self.converted_points[0], self.converted_points[1], self.converted_points[10],
                    self.converted_points[11]]
        elif index == 2:
            return [self.converted_points[1], self.converted_points[2], self.converted_points[9],
                    self.converted_points[10]]
        elif index == 3:
            return [self.converted_points[2], self.converted_points[3], self.converted_points[8],
                    self.converted_points[9]]
        elif index == 4:
            return [self.converted_points[3], self.converted_points[4], self.converted_points[7],
                    self.converted_points[8]]
        elif index == 5:
            return [self.converted_points[4], self.converted_points[5], self.converted_points[6],
                    self.converted_points[7]]
        else:
            raise ValueError("Invalid parking index. Please choose a value between 1 and 5.")

    def generate_path(self):
        # 生成路径点，按照顺序：起点 -> 起点延伸点 -> 终点延伸点 -> 终点
        return [self.start_pos, self.extended_start, self.extended_goal, self.goal_pos]

    def smooth_path(self, points):
        if len(points) < 4:
            raise ValueError("At least 4 points are required for cubic spline.")

        tck, u = splprep(np.array(points).T, s=0, k=3)  # 使用三次样条
        unew = np.linspace(0, 1, num=100)  # 生成100个点
        smooth_coords = np.array(splev(unew, tck)).T

        return smooth_coords

    def draw_parking_area(self, parking_area):
        x_coords, y_coords = zip(*parking_area)
        plt.plot(x_coords + (x_coords[0],), y_coords + (y_coords[0],), color='orange', label='Parking Area')  # 形成封闭图形

    def plot_path(self):
        plt.figure(figsize=(10, 10))
        plt.xlim(306830, 306950)
        plt.ylim(3805700, 3805800)

        # 绘制起点
        plt.scatter(self.start_pos[0], self.start_pos[1], color='green', marker='x', label='Start Point')

        # 绘制终点
        plt.scatter(self.goal_pos[0], self.goal_pos[1], color='red', marker='o', label='Goal Point')

        # 绘制延伸起点和终点
        plt.scatter(self.extended_start[0], self.extended_start[1], color='blue', marker='s',
                    label='Extended Start Point')
        plt.scatter(self.extended_goal[0], self.extended_goal[1], color='purple', marker='s',
                    label='Extended Goal Point')

        # 生成路径点
        path_points = self.generate_path()

        # 平滑路径
        smoothed_path = self.smooth_path(np.array(path_points))

        # 绘制平滑路径
        path_x, path_y = zip(*smoothed_path)
        plt.plot(path_x, path_y, color='blue', label='Smooth Path')
        park_start = [self.centroid_points[self.parking_index][0],
                      self.centroid_points[self.parking_index][1]]
        park_end = [self.centroid_points[self.parking_index][0] - 6 * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
                    self.centroid_points[self.parking_index][1] - 6 * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)]
        park_waypoints = self.linear_interpolation(park_start, park_end, 20)
        park_x, park_y = [], []
        for pa in park_waypoints:
            park_x.append(pa[0])
            park_y.append(pa[1])
        plt.plot(park_x, park_y, color='blue', label='Smooth Path')

        # 绘制车位
        for index in range(1, 6):  # 假设有5个车位
            parking_area = self.define_parking_areas(index)
            self.draw_parking_area(parking_area)

            # 绘制车位中心点
            center_point = self.calculate_center(parking_area)
            plt.scatter(center_point[0], center_point[1], color='black', marker='o',
                        label='Center Point' if index == 1 else "")

        # 添加图例和标题
        plt.title('Parking Path Planning')
        plt.xlabel('X Coordinate')
        plt.ylabel('Y Coordinate')
        plt.legend()
        plt.grid()
        plt.axis('equal')  # 保持坐标轴比例
        plt.show()

    def calculate_center(self, parking_area):
        # 计算车位中心点
        x_coords, y_coords = zip(*parking_area)
        center_x = sum(x_coords) / len(parking_area)
        center_y = sum(y_coords) / len(parking_area)
        return (center_x, center_y)

    def linear_interpolation(self, start, end, num_points):
        # 解压起点和终点的坐标
        x_start, y_start = start
        x_end, y_end = end

        # 分别对x和y坐标进行线性插值
        x_values = np.linspace(x_start, x_end, num_points)
        y_values = np.linspace(y_start, y_end, num_points)

        # 将x和y值组合成[x, y]的序列
        interpolated_points = list(zip(x_values, y_values))

        return interpolated_points

    def get_path_points(self):
        # 返回路径点的序列
        path_waypoints = self.smooth_path(np.array(self.generate_path())).tolist()
        park_start = [self.centroid_points[self.parking_index][0],
                      self.centroid_points[self.parking_index][1]]
        park_end = [self.centroid_points[self.parking_index][0] - 8 * math.cos(((self.yaw + 360) % 360) * 3.14 / 180),
                    self.centroid_points[self.parking_index][1] - 8 * math.sin(((self.yaw + 360) % 360) * 3.14 / 180)]
        park_waypoints = self.linear_interpolation(park_start, park_end, 20)
        # park_waypoints.append(park_waypoints)
        # print(park_waypoints)


        for i in path_waypoints:
            i.append(2.5)

        for j in range(15):
            path_waypoints[-j][2] = 1.0
        for j in range(15):
            path_waypoints[-j][2] = 1.0
        #for j in range(5):
        #    path_waypoints[-j][2] = 0
        # path_waypoints[-1][2] = 0
        path_waypoints[0][2] = 2.5
        return path_waypoints

        # return self.smooth_path(np.array(self.generate_path())).tolist()


# # 使用类创建对象
# start_t = time.time()
# parking_index = 5  # 选择车位序号
# # start_pos = (306877, 3805750)
# start_pos = (306882, 3805746.5)
# # start_pos = (306916, 3805770)
# planner = ParkingPathPlanner(start_pos,  parking_index, plot=True)
# path_points = planner.get_path_points()
# print("Path Points:", path_points)
# print('cost_time:', time.time() - start_t)
