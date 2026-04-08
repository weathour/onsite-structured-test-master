import numpy as np
# import matplotlib.pyplot as plt


def interpolate_points(data, desired_distance=0.5, plot=False):
    """
    对给定的 [x, y, v] 数据进行插值。

    参数:
    data : list
        输入数据列表，格式为 [[x1, y1, v1], [x2, y2, v2], ...]
    desired_distance : float
        插值点之间的期望距离，默认为 0.5 米
    plot : bool
        是否绘制插值结果的图形，默认为 False

    返回:
    np.array
        插值后的点，格式为 [[x, y, v], ...]
    """

    # 拆分 x, y 列表
    x = [point[0] for point in data]
    y = [point[1] for point in data]

    # 用于存储最终的插值结果
    interpolated_points = []  # 存储[x, y, v]

    # 用于存储每个插值段的起始和结束点
    for i in range(len(x) - 1):
        # 获取当前点和下一个点
        x1, y1 = x[i], y[i]
        x2, y2 = x[i + 1], y[i + 1]

        # 计算两点之间的欧几里得距离
        dist = np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

        # 如果距离大于插值距离，则进行插值
        if dist > desired_distance:
            # 计算在这两个点之间需要的插值点数
            num_points_between = int(np.floor(dist / desired_distance))

            # 计算每个插值点的增量
            t = np.linspace(0, 1, num_points_between + 2)  # 包括起点和终点
            x_new_points = x1 + t * (x2 - x1)
            y_new_points = y1 + t * (y2 - y1)

            # 将插值点（不包括第一个点）加入结果
            for j in range(len(x_new_points) - 1):
                interpolated_points.append([x_new_points[j], y_new_points[j], 15])  # v = 15

        # 将最后的点加入插值结果
        interpolated_points.append([x2, y2, 15])  # v = 15

    # 转换为 numpy 数组以便后续处理
    interpolated_points = np.array(interpolated_points)

    # 可选绘图
    if plot:
        plt.plot(x, y, 'o', label='Original data')  # 原始数据点
        plt.plot(interpolated_points[:, 0], interpolated_points[:, 1], '-',
                 label='Interpolated straight lines')  # 插值后的直线
        plt.scatter(interpolated_points[:, 0], interpolated_points[:, 1])
        plt.legend()
        plt.xlabel('X')
        plt.ylabel('Y')
        plt.title('Piecewise Linear Interpolation with Fixed Distance of 0.5m')
        plt.show()

    return interpolated_points


# 示例数据


# # 调用函数并绘制图形
# result = interpolate_points(data, desired_distance=0.5, plot=True)
#
# # 打印插值结果
# print(result)
