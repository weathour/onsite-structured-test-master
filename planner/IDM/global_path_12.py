# from test_road_12 import map_utm
# # from test_act_21 import ref_point21
# # from test_road_27 import ref_point27
# from test_road_31_2 import ref_point312
# # from test_road_31_4 import ref_point314
# ref_point1 = ref_point312
# from map_utm_new import pa_wa, wa_po_cir
from scipy.interpolate import CubicSpline
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

# class wobuzhidao():
#     def __init__(self):
#         self.map_mid_x = []
#         self.map_mid_y = []
#         self.next_id = []
#         self.pre_id = []
#         self.left_id = []
#         self.right_id = []

def map_data_process(map):
    map_data = [[], [], [], [], [], [], [], []]
    map_mid_x = [[]]
    map_mid_y = [[]]
    next_data = [[]]
    pre_data = [[]]
    map_id_data = [[], []]
    map_id = 0
    plt_flag = 0
    # map里的每一个点进行搜索，找到他们的id点和与前后id
    for i in map:
        for xx in range(len(i['mid'])):
            id = i['id'].split('.')[0]
            id1 = i['id'].split('.')[2]
            map_mid_x[map_id].append(i['mid'][xx][0])
            map_mid_y[map_id].append(i['mid'][xx][1])
        map_id_data[0].append(int(id))
        map_id_data[1].append(abs(int(id1)))
        map_mid_x.append([])
        map_mid_y.append([])

        if len(i['next_id'])!=0:
            for next_d in i['next_id']:
                next_id = next_d.split('.')[0]
                next_id1 = next_d.split('.')[2]
                if next_id1 == 'None':
                    next_id1 =1
                next_data[map_id].append(int(next_id))
                next_data[map_id].append(abs(int(next_id1)))
        else:
            next_data[map_id].append(0)
        if len(i['pre_id'])!=0:
            for pre_d in i['pre_id']:
                pre_id = pre_d.split('.')[0]
                pre_id1 = pre_d.split('.')[2]
                if pre_id1 == 'None':
                    pre_id1 =1
                pre_data[map_id].append(int(pre_id))
                pre_data[map_id].append(abs(int(pre_id1)))
        else:
            pre_data[map_id].append(0)
        map_id = map_id+1
        next_data.append([])
        pre_data.append([])

    # 将前后id转换为能看的index
    map_id = 0
    next_data_final = [[]]
    pre_data_final = [[]]
    for next2id in next_data:
        for id3 in range(len(next2id)//2):
            id_main = next2id[id3*2]
            id_sub = next2id[id3*2+1]
            id4 = []
            for index in range(len(map_id_data[0])):
                if id_main == map_id_data[0][index]:
                    id4.append(index)
            for id5 in id4:
                if id_sub == map_id_data[1][id5]:
                    next_data_final[map_id].append(id5)
                    break
        map_id = map_id+1
        next_data_final.append([])
    map_id = 0
    for pre2id in pre_data:
        for id3 in range(len(pre2id)//2):
            id_main = pre2id[id3*2]
            id_sub = pre2id[id3*2+1]
            id4 = []
            for index in range(len(map_id_data[0])):
                if id_main == map_id_data[0][index]:
                    id4.append(index)
            for id5 in id4:
                if id_sub == map_id_data[1][id5]:
                    pre_data_final[map_id].append(id5)
                    break
        map_id = map_id+1
        pre_data_final.append([])
    next_id = next_data_final
    pre_id = pre_data_final

    # 找到左右id
    left_id = [[]]
    right_id = [[]]
    for ori_point in range(len(map_id_data[0])):
        par_id_all = []
        for id6 in range(len(map_id_data[0])):
            if map_id_data[0][id6] == map_id_data[0][ori_point]:
                par_id_all.append(id6)
        for par_id in par_id_all:
            gap_of_id = map_id_data[1][par_id]-map_id_data[1][ori_point]
            if gap_of_id == 1:
                right_id[ori_point].append(par_id)
            if gap_of_id == -1:
                left_id[ori_point].append(par_id)
        right_id.append([])
        left_id.append([])

    map_mid_x.pop()
    map_mid_y.pop()
    next_id.pop()
    next_id.pop()
    pre_id.pop()
    pre_id.pop()
    left_id.pop()
    right_id.pop()

    # 115,116,210: 瓷板路等
    # 263,103,39,396: 比利时路
    # 218: 隧道
    # 217,233,5: 波波路
    ban_id = [115,116,210,218,217,233,5]
    for lnxt in range(len(next_id)):
        nxt = next_id[lnxt]
        if len(nxt) != 0:
            for ban in ban_id:
                if nxt[0] == ban:
                    nxt = []
                    break
        next_id[lnxt] = nxt.copy()
    for lnxt in range(len(left_id)):
        nxt = left_id[lnxt]
        if len(nxt) != 0:
            for ban in ban_id:
                if nxt[0] == ban:
                    nxt = []
                    break
        left_id[lnxt] = nxt.copy()
    for lnxt in range(len(right_id)):
        nxt = right_id[lnxt]
        if len(nxt) != 0:
            for ban in ban_id:
                if nxt[0] == ban:
                    nxt = []
                    break
        right_id[lnxt] = nxt.copy()

    return map_mid_x,map_mid_y,next_id,pre_id,left_id,right_id

# def map_data2matlab(a):
#     map = []
#     for i1 in range(len(map_mid_x)):
#         for i2 in range(len(map_mid_x[i1])):
#             map1 = [i1+1,map_mid_x[i1][i2],map_mid_y[i1][i2]]
#             map.append(map1)
#     map = np.array(map)
#     df = pd.DataFrame(map, columns=['id', 'x', 'y'])
#     df.to_csv('map.csv', index=False)
#     a = 1

def search_map_id(ego_pos, map_mid_x, map_mid_y):
    limitation_x = [ego_pos[0]+2,ego_pos[0]-2]
    limitation_y = [ego_pos[1]+2,ego_pos[1]-2]
    distance = 114514
    for i in range(len(map_mid_x)):
        for i1 in range(len(map_mid_x[i])):
            ifx = (map_mid_x[i][i1]<limitation_x[0]) and (map_mid_x[i][i1]>limitation_x[1])
            ify = (map_mid_y[i][i1]<limitation_y[0]) and (map_mid_y[i][i1]>limitation_y[1])
            if ifx and ify:
                a = np.array([map_mid_x[i][i1],map_mid_y[i][i1]])
                b = np.array(ego_pos)
                distance = np.linalg.norm(a - b)
                if distance<1:
                    break
        if distance<1:
            now_id = i
            now_path_point = i1
            break
    return now_id, now_path_point
    
def detect_now_lane(i_id, ego_pos, passing_id, map_mid_x, map_mid_y):
    now_id = passing_id[i_id]
    tar_pos = [map_mid_x[now_id][-1], map_mid_y[now_id][-1]]
    distance = np.linalg.norm(np.array(tar_pos) - np.array(ego_pos))
    if distance<4:
        i_id = i_id+1
    return i_id
    
def find_surround(ego_pos, obs_pos, map_mid_x, map_mid_y, left_id, right_id, change_flag, now_id, next_id, global_path, passing_id):
    # A = ego_pos[0]>306422.5 and ego_pos[0]<306495.5
    # B = ego_pos[1]>3805521.8 and ego_pos[1]<3805550.4
    # C = obs_pos[0][0] != 306474
    # if A and B and C:
    #     return global_path, True
    # print(now_id)
    # point2id1 = np.full(3000, -1)
    # point2id = np.full(3000, -1)
    # 找一下obs_pos里面有几个obs
    obs_len = len(obs_pos)
    change_id = -1
    change_lane_pre = []
    # change_flag是变出/变回的逻辑
    if change_flag == 1:
        # 先判断它能不能往左往右变道，尽量往左
        current_left_id = left_id[now_id]
        current_right_id = right_id[now_id]
        change_id_right = -1
        change_id_left = -1
        if len(current_right_id)!=0:
            change_id_right = current_right_id[0]
            change_id = current_right_id[0]
        if len(current_left_id)!=0:
            change_id = current_left_id[0]
            change_id_left = current_left_id[0]
            print('????????????????????????????????????????????????????????????????????????????????????????????????????????????!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!???????????????????????????????????')
        # 找一下当前的规划路径上有没有障碍物，找找现在和下两个路径
        if obs_len>1:
            if change_id_left != -1 and change_id_right != -1:
                for obs in obs_pos:
                    # 找到哪个obs会挡路
                    obs_dis = [0]
                    obs_dis[0], _ = find_dis(obs, change_id, map_mid_x, map_mid_y)
                    next_id_seq = change_id
                    for i in range(2):
                        next_id_seq = next_id[next_id_seq]
                        if len(next_id_seq) == 1:
                            next_id_seq = next_id_seq[0]
                            obs_dis1,_ = find_dis(obs, next_id_seq, map_mid_x, map_mid_y)
                            obs_dis.append(obs_dis1)
                    min_dis = min(obs_dis)
                    if min_dis<2:
                        change_id = change_id_right
                        break
                # 找到最近的桩筒作为障碍物
                ori_dis = 114514
                for obs in obs_pos:
                    obs_dis = np.linalg.norm(np.array(obs)-np.array(ego_pos))
                    if obs_dis<ori_dis:
                        ori_dis = obs_dis
                        fin_obs = obs
                obs_pos = fin_obs
        else:
            obs_pos = obs_pos[0]

        if change_id == -1:
            back2ori_path = True
            return global_path, back2ori_path
        # 建立变道后的目标车道，往前延伸三个lane
        lane_dire = map_mid_x[change_id][1]-map_mid_x[change_id][0]
        signResult1 = np.sign(lane_dire)
        change_lane = np.array([map_mid_x[change_id],map_mid_y[change_id]])
        change_lane = np.transpose(change_lane)
        # point2id1[0:change_lane.shape[0]] = change_id
        next_id_seq = change_id
        for i in range(5):
            next_id_seq = next_id[next_id_seq]
            if len(next_id_seq) == 1: # and next_id_seq in passing_id:
                next_id_seq = next_id_seq[0]
                a = np.array([map_mid_x[next_id_seq],map_mid_y[next_id_seq]])
                a = np.transpose(a)
                # point2id1[change_lane.shape[0]:change_lane.shape[0]+a.shape[0]] = next_id_seq
                change_lane = np.append(change_lane,a,axis=0)
            else:
                break
        # 找到车辆位置和障碍物之间的距离，同时按这个距离来找目标性线段上的距离
        set_gap_distance = np.linalg.norm(np.array(ego_pos) - np.array(obs_pos))-4
        # 加上为了刹车的直行
        A = np.array(ego_pos)
        B = np.array(obs_pos)
        length_AB = np.linalg.norm(A-B)
        spacing = 0.5
        # 计算需要添加的点的数量
        num_points = 10
        # 计算每个点的步长（按长度比例）
        step_size = int(length_AB/spacing)
        # 生成点的数组
        points = np.linspace(A, B, num = step_size)
        # 将点转换为NumPy数组
        change_lane_pre = np.array(points)
        change_lane_pre = change_lane_pre[0:9,:]
        ego_pos = [change_lane_pre[-1,0],change_lane_pre[-1,1]]

        for change_point in range(change_lane.shape[0]):
            tar_pos = [change_lane[change_point,0],change_lane[change_point,1]]
            gap_distance = np.linalg.norm(np.array(ego_pos) - np.array(tar_pos))
            if abs(gap_distance-set_gap_distance) < 1.5:
                lane_dire = tar_pos[0]-ego_pos[0]
                signResult2 = np.sign(lane_dire)
                if signResult1 == signResult2:
                    break   
        next_change_lane = change_lane[change_point:-1,:]
        # point2id1 = point2id1[change_point:-1]
        # plt.plot(next_change_lane[:,0],next_change_lane[:,1])
        # plt.scatter(ego_pos[0],ego_pos[1])
        # plt.show()
    else:
        # 先找一下当前位置是不是在本来就要在的id上或下一个id上
        # if obs_pos[0][0] != 306474:
        #     if now_id == -1 or now_id == 7 or now_id == 54:
        #         back2ori_path = True
        #         return global_path, back2ori_path
        distance_min, _ = find_dis(ego_pos, now_id, map_mid_x, map_mid_y)
        change_id = now_id
        if distance_min<1.5:
            back2ori_path = True
            return global_path, back2ori_path
        # now_id1 = next_id[now_id]
        # if len(now_id1)!=0:
        #     distance_min, _ = find_dis(ego_pos, now_id1, map_mid_x, map_mid_y)
        #     change_id = now_id
        #     if distance_min<1.5:
        #         back2ori_path = True
        #         return global_path, back2ori_path
        # 建立原本要变回去的车道，往前延伸三个lane
        lane_dire = map_mid_x[now_id][1]-map_mid_x[now_id][0]
        signResult1 = np.sign(lane_dire)
        change_lane = np.array([map_mid_x[now_id],map_mid_y[now_id]])
        change_lane = np.transpose(change_lane)
        # point2id1[0:change_lane.shape[0]] = now_id
        next_id_seq = now_id
        for i in range(5):
            next_id_seq = next_id[next_id_seq]
            if len(next_id_seq) == 1:
                next_id_seq = next_id_seq[0]
                if next_id_seq in passing_id:
                    a = np.array([map_mid_x[next_id_seq],map_mid_y[next_id_seq]])
                    a = np.transpose(a)
                    # point2id1[change_lane.shape[0]:change_lane.shape[0]+a.shape[0]] = next_id_seq
                    change_lane = np.append(change_lane,a,axis=0)
                else:
                    break
            else:
                break
        # 找到车辆位置和障碍物之间的距离，同时按这个距离来找目标性线段上的距离
        set_gap_distance = 25
        have_solution_flag = False
        for change_point in range(change_lane.shape[0]):
                    tar_pos = [change_lane[change_point,0],change_lane[change_point,1]]
                    gap_distance = np.linalg.norm(np.array(ego_pos) - np.array(tar_pos))
                    if abs(gap_distance-set_gap_distance) < 1.5:
                        lane_dire = tar_pos[0]-ego_pos[0]
                        signResult2 = np.sign(lane_dire)
                        if signResult1 == signResult2:
                            have_solution_flag = True
                            break
        # 判断前方有没有点 如果没有那就是要变道了 直接跟全局
        if have_solution_flag != True:
            back2ori_path = True
            return global_path, back2ori_path
        next_change_lane = change_lane[change_point:-1,:]
        # point2id1 = point2id1[change_point:-1]
        #print(next_change_lane[0, :])
    # 五次多项式插值
    lane_direction,_ = np.polyfit([next_change_lane[1,0],next_change_lane[2,0]], [next_change_lane[1,1],next_change_lane[2,1]],1)
    if ego_pos[0]<tar_pos[0]:
        cs = CubicSpline([ego_pos[0],tar_pos[0]], [ego_pos[1],tar_pos[1]], bc_type=((1, lane_direction), (1, lane_direction)))
    else:
            cs = CubicSpline([tar_pos[0],ego_pos[0]], [tar_pos[1],ego_pos[1]], bc_type=((1, lane_direction), (1, lane_direction)))
    coeffs = cs.c
    gap_distance = int(set_gap_distance/0.4)
    change_lane = [[],[]]
    change_lane[0] = np.linspace(ego_pos[0],tar_pos[0],gap_distance)
    change_lane[1] = cs(change_lane[0])
    change_lane = np.array(change_lane)
    change_lane = np.transpose(change_lane)
    change_lane = change_lane[1:-2,:]
    len_id = int(change_lane.shape[0])
    half_len_id = int(len_id/2)
    # all_len_id = point2id.shape[0]-len_id
    # point2id[0:half_len_id] = now_id
    # point2id[half_len_id:len_id] = change_id
    # point2id[len_id-1:-1] = point2id1[0:all_len_id]
    temp_global_path = np.append(change_lane,next_change_lane,axis=0)
    back2ori_path = False
    if change_flag == 1:
        temp_global_path = np.append(change_lane_pre,temp_global_path,axis=0)
    return temp_global_path, back2ori_path

def find_dis(ref_point, path_id, map_mid_x, map_mid_y):
    if isinstance(path_id, list):
        path_id = path_id[0]
    ref_point = np.array(ref_point)
    search_path = [[],[]]
    search_path[0] = map_mid_x[path_id]
    search_path[1] = map_mid_y[path_id]
    distance = 114514
    distance_min = 114514
    distance_min_index = 1010100
    # print('now_id:',path_id)
    for i in range(len(search_path[0])):
        path_point = np.array([search_path[0][i],search_path[1][i]])
        distance = np.linalg.norm(path_point-ref_point)
        if distance<distance_min:
            distance_min = distance
            distance_min_index = i
    return distance_min, distance_min_index

def find_global_path(ref_point, ego_pos, map_mid_x, map_mid_y, left_id, right_id, next_id, pre_id):
    for i1 in range(42):
        map_mid_x[56].append(map_mid_x[144][i1])
        map_mid_y[56].append(map_mid_y[144][i1])
    # 1.找到当前初始点
    id_start, _ = search_map_id(ego_pos,map_mid_x,map_mid_y)
    # 1.1 删掉四变道中的那些点，只留一个占位符
    ref_point_ = []
    a = 1
    b = 1
    for i1 in range(len(ref_point)):
        xx = ref_point[i1][0]
        xxx = xx < 306886.9306 and xx > 306773.1677
        yy = ref_point[i1][1]
        yyy = yy < 3805697.8285 and yy > 3805666.3815
        if xxx and yyy:
            b = 0
            a = 0
            c = ref_point[i1]
        else:
            a = 1
            if b == 0 and a == 1:
                ref_point_.append(c)
                b = 1
            ref_point_.append(ref_point[i1])
    ref_point = ref_point_
    ref_point_ = []
    a = 1
    b = 1
    for i1 in range(len(ref_point)):
        xx = ref_point[i1][0]
        xxx = xx < 306930 and xx > 306914
        yy = ref_point[i1][1]
        yyy = yy < 3805730 and yy > 3805705
        if xxx and yyy:
            b = 0
            a = 0
            c = ref_point[i1]
        else:
            a = 1
            if b == 0 and a == 1:
                ref_point_.append(c)
                b = 1
            ref_point_.append(ref_point[i1])
    ref_point = ref_point_
    # 2.开启循环
    id_now = id_start
    ref_id = 1
    passing_id = [id_start]
    jump_flag = 0
    flag56 = 1
    flag239 = 1
  
    while ref_id != len(ref_point)-1:
        if isinstance(id_now, list):
            id_now = id_now[0]
        # 2.1 找一下下一个参考点是不是在当前的路径上
        distance_min, _ = find_dis(ref_point[ref_id], id_now, map_mid_x, map_mid_y)
        if distance_min < 1.5:
            ref_id = ref_id + 1
            continue

        # 2.2 判定当前路径的下一条是否有分叉，并判断在不在线上
        id_next = next_id[id_now]
        temp_id_sequence = [[]]
        if len(id_next) == 1:
            id_next = id_next[0]
            # 2.2.1 如果没有分叉，那就继续沿着线往前搜索
            distance_min, _ = find_dis(ref_point[ref_id], id_next, map_mid_x, map_mid_y)
            # 看看是不是当前线上
            if distance_min < 1.5:
                id_now = id_next
                ref_id = ref_id + 1
                passing_id.append(id_now)
                continue
            temp_id_sequence[0] = [1,id_now]
            # 看看是不是平行两边的变道
            l_id = left_id[id_now]
            r_id = right_id[id_now]
            if len(l_id) != 0:
                distance_min, _ = find_dis(ref_point[ref_id],left_id[id_now], map_mid_x, map_mid_y)
                if distance_min < 1:
                    id_now = id_next
                    ref_id = ref_id + 1
                    passing_id.append(id_now)
                    continue
                temp_id_sequence.append([])
                temp_id_sequence[-1] = [0,l_id[0]]
            if len(r_id) != 0:
                distance_min, _ = find_dis(ref_point[ref_id],right_id[id_now], map_mid_x, map_mid_y)
                if distance_min < 1.5:
                    id_now = id_next
                    ref_id = ref_id + 1
                    passing_id.append(id_now)
                    continue
                temp_id_sequence.append([])
                temp_id_sequence[-1] = [2,r_id[0]]
        else:
            for i1 in id_next:
                distance_min, _ = find_dis(ref_point[ref_id],i1, map_mid_x, map_mid_y)
                if distance_min < 1.5:
                    id_now = i1
                    ref_id = ref_id + 1
                    passing_id.append(id_now)
                    continue
                temp_id_sequence.append([])
                temp_id_sequence[-1] = [-1,id_now,i1]
                print(temp_id_sequence, id_now)
            temp_id_sequence_new = [temp_id_sequence[1]]
            for i1 in range(len(id_next)-1):
                temp_id_sequence_new.append([])
                temp_id_sequence_new[-1] = temp_id_sequence[i1+2]
            temp_id_sequence = temp_id_sequence_new

        # 2.2.2都不在线上，那就往前延长，并判断在不在线上
        id_sequence_final = []
        judge_flag = True
        while judge_flag:
            # 取最新的几个路的id
            # 先给他们往后延伸，判定他们是不是断头路，同时根据第一位判定谁向左变道谁向右变道
            temp_id_sequence_new = []
            id_end_sequence = []
            for id_sequence in temp_id_sequence:
                next_id_sequence = next_id[id_sequence[-1]]
                if len(next_id_sequence) == 0:
                    continue
                temp_id_sequence_new.append(id_sequence)
            temp_id_sequence = temp_id_sequence_new
            # 如果现在在56点上，剩下的四变道直接人工接管
            for temp_ in temp_id_sequence:
                if temp_[-1] == 56 and flag56 == 1:
                    temp_.append(145)
                    temp_.append(201)
                    id_sequence_final = temp_
                    jump_flag = 1
                    flag56 = 0
                    break
                elif temp_[-1] == 239 and flag239 == 1:
                    temp_.append(48)
                    id_sequence_final = temp_
                    jump_flag = 1
                    flag239 = 0
                    break
            if jump_flag == 1:
                jump_flag = 0
                break
            # if temp_id_sequence[0][-1] == 56 and flag56 == 1:
            #     for temp_ in temp_id_sequence:
            #         if temp_[-1] == 56:
            #             temp_.append(145)
            #             temp_.append(201)
            #             temp_id_sequence1 = temp_
            #     # len_path = 114514
            #     # if len(temp_id_sequence1) == 0:
            #     #     for temp_ in temp_id_sequence:
            #     #         len_pa = len(temp_)
            #     #         if len_pa<=len_path:
            #     #             temp_.append(145)
            #     #             temp_.append(201)
            #     #             temp_id_sequence1 = temp_
            #     #             len_path = len_pa
            #     id_sequence_final = temp_id_sequence1
            #     flag56 = 0
            #     break
            # if temp_id_sequence[0][-1] == 239 and flag239 == 1:
            #     temp_id_sequence1 = []
            #     for temp_ in temp_id_sequence:
            #         if temp_[0] == 1:
            #             temp_.append(49)
            #             temp_id_sequence1 = temp_
            #     # len_path = 114514
            #     # if len(temp_id_sequence1) == 0:
            #     #     for temp_ in temp_id_sequence:
            #     #         len_pa = len(temp_)
            #     #         if len_pa<=len_path:
            #     #             temp_.append(49)
            #     #             temp_id_sequence1 = temp_
            #     #             len_path = len_pa
            #     id_sequence_final = temp_id_sequence1
            #     flag239 = 0
            #     break
            ori_length = len(temp_id_sequence)
            # 先把所有的下一条路径续上，顺便找找点在不在上面
            for i in range(ori_length):
                id_sequence = temp_id_sequence[i].copy()
                # 首先判定下一个id，是否有转弯一类的
                next_id_sequence = next_id[id_sequence[-1]]
                # 如果有多条车道，那就先加上多条的量，同时把标志位打到-1（有多条车道就不管他的平行车道了）
                if len(next_id_sequence) == 1:
                    next_id_sequence = next_id_sequence[0]
                    temp_id_sequence[i].append(next_id_sequence)
                else:
                    temp_id_sequence[i].append(next_id_sequence[0])
                    temp_id_sequence[i][0] = -1
                    for i1 in range(len(next_id_sequence)-1):
                        temp_id_sequence.append([])
                        temp_id_sequence[-1] = temp_id_sequence[i].copy()
                        temp_id_sequence[-1][-1] = next_id_sequence[i1+1]
                        temp_id_sequence[-1][0] = -1
                        continue
            for id_sequence in temp_id_sequence:
                distance_min, _ = find_dis(ref_point[ref_id],id_sequence[-1], map_mid_x, map_mid_y)
                if distance_min < 1.5:
                    id_sequence_final = id_sequence
                    judge_flag = False
                    break

            # 2.2.3 找找是不是在延长之后变道
            # 找到最后一条路径
            if judge_flag:
                id_end_sequence = []
                for id_sequence in temp_id_sequence:
                    id_end_sequence.append(id_sequence[-1])
                ori_length = len(temp_id_sequence)
                # 对当前的所有路径进行循环
                for i in range(ori_length):
                    id_sequence = temp_id_sequence[i].copy()
                    # 如果需要左右变道
                    if id_sequence[0] == 0 or id_sequence[0] == 1:
                        a = left_id[id_sequence[-1]]
                        flag = 0
                        if (len(a)) != 0:
                            for i1 in id_end_sequence:
                                if i1 == a[0]:
                                    flag = 1
                            if flag == 0:
                                temp_id_sequence.append([])
                                temp_id_sequence[-1] = id_sequence
                                temp_id_sequence[-1][-1] = a[0]
                                temp_id_sequence[-1][0] = -2
                    if id_sequence[0] == 2 or id_sequence[0] == 1:
                        b = right_id[id_sequence[-1]]
                        flag = 0
                        if (len(b)) != 0:
                            for i1 in id_end_sequence:
                                if i1 == b[0]:
                                    flag = 1
                            if flag == 0:
                                temp_id_sequence.append([])
                                temp_id_sequence[-1] = id_sequence
                                temp_id_sequence[-1][-1] = b[0]
                                temp_id_sequence[-1][0] = -3
                # 用更新完的temp_id_sequence再循环找点
                for id_sequence in temp_id_sequence:
                    distance_min, _ = find_dis(ref_point[ref_id],id_sequence[-1], map_mid_x, map_mid_y)
                    if distance_min < 1.5:
                        id_sequence_final = id_sequence
                        judge_flag = False
                        break
                for id_sequence in temp_id_sequence:
                    if id_sequence[0] == -2:
                        id_sequence[0] = 0
                    if id_sequence[0] == -3:
                        id_sequence[0] = 2
        for i1 in range(len(id_sequence_final)-2):
            passing_id.append(id_sequence_final[i1+2])
        ref_id = ref_id+1
        id_now = passing_id[-1]
        # passing_id_np = np.array(passing_id)
        # df = pd.DataFrame(passing_id_np, columns=['id'])
        # df.to_csv(r'C:\Users\G83\Documents\MATLAB\planner\matlab\passing_ip.csv', index=False)
    # for pa in range(len(passing_id)):
    #     if passing_id[pa] == 7:
    #         passing_id[pa] = 6
    # 找路径
    lane_id = passing_id
    loop_time = len(lane_id)
    global_path = np.zeros([1,2])
    now_lane = [map_mid_x[lane_id[0]],map_mid_y[lane_id[0]]]
    now_lane = np.array(now_lane)
    now_lane = np.transpose(now_lane)
    global_path = np.append(global_path,now_lane,axis=0)
    global_path_len_old = global_path.shape[0]
    next_flag = 0
    change_point = -1
    continue_flag = False
    point2id = np.full(10000, -1)
    point2id[0:global_path_len_old] = lane_id[0]
    for id in range(loop_time-1):
        technology_change_lane = False
        if continue_flag:
            continue_flag = False
            continue
        max_gap_distance = 30
        # 读取当前的id与
        id_now_lane = lane_id[id]
        now_lane = [map_mid_x[id_now_lane],map_mid_y[id_now_lane]]
        # 检查是否需要变道
        id_next_lane = lane_id[id+1]
        id_next_map = next_id[lane_id[id]]
        # 上科技，手动控制变道
        if id_now_lane == 239:
            id_next_lane = lane_id[id+2]
            max_gap_distance = 15
            continue_flag = True
        if id_next_lane != id_next_map[0] or technology_change_lane:
            # 通过对当前线与下一条线方向的对比得到现在是不是在拐弯，是的话就缩小间距
            next_lane = [map_mid_x[id_next_lane],map_mid_y[id_next_lane]]
            # 找当前路径中最适合的连接位置，距离变道点大概10米或者其他米
            now_lane_change = [global_path[-1,0],global_path[-1,1]]

            for change_point in range(len(next_lane[0])):
                next_lane_change = [next_lane[0][change_point],next_lane[1][change_point]]
                gap_distance = np.linalg.norm(np.array(now_lane_change) - np.array(next_lane_change))
                if abs(gap_distance-max_gap_distance) < 1.5:
                    next_flag = 0
                    break
            if abs(gap_distance-max_gap_distance) > 1.5:
                next2_lane = [map_mid_x[lane_id[id+2]],map_mid_y[lane_id[id+2]]]
                for change_point in range(len(next2_lane[0])):
                    next_lane_change = [next2_lane[0][change_point],next2_lane[1][change_point]]
                    gap_distance = np.linalg.norm(np.array(now_lane_change) - np.array(next_lane_change))
                    if abs(gap_distance-max_gap_distance) < 1.5:
                        next_flag = 1
                        break
            if abs(gap_distance-max_gap_distance) > 1.5:
                id_pre_lane = pre_id[id_next_lane][0]
                next3_lane = [map_mid_x[id_pre_lane],map_mid_y[id_pre_lane]]
                for change_point in range(len(next3_lane[0])):
                    next_lane_change = [next3_lane[0][change_point],next3_lane[1][change_point]]
                    gap_distance = np.linalg.norm(np.array(now_lane_change) - np.array(next_lane_change))
                    if abs(gap_distance-max_gap_distance) < 1.5:
                        next_flag = -1
                        break
            # 五次多项式或者直接连接
            five_flag = 1
            if five_flag == 0:
                gap_distance = int(gap_distance/0.5)
                change_lane = [[],[]]
                change_lane[0] = np.linspace(now_lane_change[0],next_lane_change[0],gap_distance)
                change_lane[1] = np.linspace(now_lane_change[1],next_lane_change[1],gap_distance)
                change_lane = np.array(change_lane)
                change_lane = np.transpose(change_lane)
                change_lane = change_lane[1:-2,:]
                global_path = np.append(global_path,change_lane,axis=0)
                if next_flag == 0:
                    now_lane = [map_mid_x[id_next_lane],map_mid_y[id_next_lane]]
                    now_lane = np.array(now_lane)
                    now_lane = np.transpose(now_lane)
                    now_lane = now_lane[change_point:-1,:]
                    change_point = -1
                    global_path = np.append(global_path,now_lane,axis=0)
            else:
                if next_flag == 0:
                    nxt_lane = next_lane
                    next_lane_point = [next_lane[0][change_point],next_lane[1][change_point]]
                elif next_flag == 1:
                    nxt_lane = next2_lane
                    next_lane_point = [next2_lane[0][change_point],next2_lane[1][change_point]]
                elif next_flag == -1:
                    nxt_lane = next3_lane
                    next_lane_point = [next3_lane[0][change_point],next3_lane[1][change_point]]
                last_lane_point = global_path[-1]
                last_lane_direction,a = np.polyfit([global_path[-1,0],global_path[-2,0]], [global_path[-1,1],global_path[-2,1]],1)
                next_lane_direction,a = np.polyfit([nxt_lane[0][change_point-1],nxt_lane[0][change_point]], [nxt_lane[1][change_point-1],nxt_lane[1][change_point]],1)
                if last_lane_point[0]<next_lane_point[0]:
                    cs = CubicSpline([last_lane_point[0],next_lane_point[0]], [last_lane_point[1],next_lane_point[1]], bc_type=((1, last_lane_direction), (1, next_lane_direction)))
                else:
                    cs = CubicSpline([next_lane_point[0],last_lane_point[0]], [next_lane_point[1],last_lane_point[1]], bc_type=((1, next_lane_direction), (1, last_lane_direction)))
                coeffs = cs.c
                gap_distance = np.linalg.norm(next_lane_point - last_lane_point)
                gap_distance = int(gap_distance/0.4)
                change_lane = [[],[]]
                change_lane[0] = np.linspace(last_lane_point[0],next_lane_point[0],gap_distance)
                change_lane[1] = cs(change_lane[0])
                change_lane = np.array(change_lane)
                change_lane = np.transpose(change_lane)
                change_lane = change_lane[1:-2,:]
                global_path = np.append(global_path,change_lane,axis=0)
                global_path = global_path[1:-1,:]
                if next_flag == 0:
                    # now_lane = [map_mid_x[id_next_lane],map_mid_y[id_next_lane]]
                    if id_next_lane != 145:
                        now_lane = next_lane
                        now_lane = np.array(now_lane)
                        now_lane = np.transpose(now_lane)
                        now_lane = now_lane[change_point:-1,:]
                        change_point = -1
                        global_path = np.append(global_path,now_lane,axis=0)
                if next_flag == -1:
                    # now_lane = [map_mid_x[id_next_lane],map_mid_y[id_next_lane]]
                    now_lane = next3_lane
                    now_lane = np.array(now_lane)
                    now_lane = np.transpose(now_lane)
                    now_lane = now_lane[change_point:-1,:]
                    global_path = np.append(global_path,now_lane,axis=0)
                    now_lane = next_lane
                    now_lane = np.array(now_lane)
                    now_lane = np.transpose(now_lane)
                    change_point = -1
                    global_path = np.append(global_path,now_lane,axis=0)
        else:
            now_lane = [map_mid_x[id_next_lane],map_mid_y[id_next_lane]]
            now_lane = np.array(now_lane)
            now_lane = np.transpose(now_lane)
            if change_point != -1: 
                now_lane = now_lane[change_point:-1,:]
                change_point = -1
            global_path = np.append(global_path,now_lane,axis=0)
        global_path_len = global_path.shape[0]
        point2id[global_path_len_old:global_path_len] = id_next_lane
        global_path_len_old = global_path_len

    point2id = point2id[point2id != -1]
    global_path_pre = global_path[1:-1, :]
    global_path = []
    a = 0
    for pa in global_path_pre:
        if 306827 < pa[0] < 306935 and 3805660 < pa[1] < 3805735:
            if 306837 < pa[0] and pa[1] < 3805725:
                global_path.append([pa[0] - 1.3, pa[1] + 0.2, 15])
            elif pa[1] > 3805725:
                global_path.append(
                    [pa[0] - (1.3 * 0.1 * abs(pa[1] - 3805735)), pa[1] + (0.2 * 0.1 * abs(pa[1] - 3805735)), 15])
            elif pa[0] < 306837:
                global_path.append(
                    [pa[0] - (1.3 * 0.1 * abs(pa[0] - 306827)), pa[1] + (0.2 * 0.1 * abs(pa[0] - 306827)), 15]) 
            else:
                point2id = np.delete(point2id, a, axis=0)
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
        if 3805748 < pa[1] < 3805768 and 306925 < pa[0] < 306935:
            diff = 0.6
            if 3805755 < pa[1] < 3805763:
                global_path.append([pa[0] - diff, pa[1], 15])
            elif 3805755 > pa[1]:
                global_path.append([pa[0] - diff * 0.142857 * (pa[1] - 3805748), pa[1], 15])
            elif 3805763 < pa[1]:
                global_path.append([pa[0] - diff * 0.2 * (3805768 - pa[1]), pa[1], 15])
            else:
                point2id = np.delete(point2id, a, axis=0)
            continue
        if 306190 < pa[0] < 306220 and 3805540 < pa[1] < 3805580:
            # if pa[0] > 306218:
            #     continue
            # if pa[0] < 306218:
            if pa[0] < 306210 and pa[1] >3805550:
                global_path.append([pa[0] + 0.8, pa[1] + 0.3, 15])
            elif pa[1] < 3805550:
                global_path.append(
                    [pa[0] + 0.8 * (0.1 * (pa[1] - 3805540)), pa[1] + 0.3 * (0.1 * (pa[1] - 3805540)), 15])
            elif pa[0] > 306210:
                global_path.append(
                    [pa[0] + 0.8 * (0.1 * abs(pa[0] - 306220)), pa[1] + 0.3 * (0.1 * abs(pa[0] - 306220)), 15])
            # else:
            #     global_path.append([pa[0] + 0.8, pa[1] + 0.3, 15])
            else:
                point2id = np.delete(point2id, a, axis=0)
            continue

        if 306260 < pa[0] < 306360 and 3805440 < pa[1] < 3805500 and pa[1] > 3805445 + (
                pa[0] - 306235) * 0.4:
            diff = 0.4
            if 306270 < pa[0] < 306350:
                global_path.append([pa[0], pa[1] - diff, 15])
            elif pa[0] > 306350:
                global_path.append([pa[0], pa[1] - diff * 0.1 * (306360 - pa[0]), 15])
            elif pa[0] < 306270:
                global_path.append([pa[0], pa[1] - diff * 0.1 * (pa[0] - 306260), 15])
            else:
                point2id = np.delete(point2id, a, axis=0)
            continue
        if 306220 < pa[0] < 306250 and 3805450 < pa[1] < 3805470:
            # global_path.append([pa[0] + 0.4, pa[1] + 0.4, 15])
            diff = 0.5
            if 3805460 > pa[1] and pa[0] < 306240:
                global_path.append([pa[0] + diff, pa[1] + diff, 15])
            elif pa[1] > 3805460:
                global_path.append([pa[0] + diff * 0.1 * (3805470 - pa[1]), pa[1] + diff * 0.1 * (3805470 - pa[1]), 15])
            elif pa[0] > 306240:
                global_path.append([pa[0] + diff * 0.1 * (306250 - pa[0]), pa[1] + diff * 0.1 * (306250 - pa[0]), 15])
            else:
                point2id = np.delete(point2id, a, axis=0)
            continue
        if len(global_path) > 1:
            dis = ((pa[0] - global_path[-1][0]) ** 2 + (pa[1] - global_path[-1][1]) ** 2) ** 0.5
            if dis > 0.4:
                global_path.append(pa)
            else:
                point2id = np.delete(point2id, a, axis=0)
                continue
        else:
            global_path.append(pa)
        a = a+1
    # global_path = np.array(global_path)
    
    fucklo1 = [[306441,3805529]]
    fucklo2 = [[306474,3805540]]
    a = 1
    b = 1
    for pa in range(len(global_path)):
        now_lo = [global_path[pa][0],global_path[pa][1]]
        if np.linalg.norm(np.array(now_lo)-np.array(fucklo1))<25 and a == 1:
            a = 0
            glpa1 = global_path[0:pa]
            p2id1 = point2id[0:pa]
            p2id2 = np.full(62+67, -1)
            glpa2 , _ = find_surround(now_lo, fucklo1, map_mid_x, map_mid_y, left_id, right_id, 1, 7, next_id, global_path, passing_id)
            glpa2 = glpa2[0:62+67]
        if np.linalg.norm(np.array(now_lo)-np.array(fucklo2))<25 and b == 1:
            b = 0
            n_lo = glpa2[-1]
            glpa3 = global_path[pa+97:-1]
            p2id3 = point2id[pa+97:-1]
            glpa4 ,_ = find_surround(n_lo, fucklo2, map_mid_x, map_mid_y, left_id, right_id, 2, 54, next_id, global_path, passing_id)
            glpa4 = glpa4[0:62]
            p2id4 = np.full(len(glpa4), -1)
    global_path = []
    point2id = []
    for ggg in glpa1:
        global_path.append(ggg)
    for ggg in glpa2:
        global_path.append(ggg)
    for ggg in glpa4:
        global_path.append(ggg)
    for ggg in glpa3:
        global_path.append(ggg)

    for ggg in p2id1:
        point2id.append(ggg)
    for ggg in p2id2:
        point2id.append(ggg)
    for ggg in p2id4:
        point2id.append(ggg)
    for ggg in p2id3:
        point2id.append(ggg)
    # glpa5 = np.
    a= 2

    return global_path,point2id,passing_id

# map = map_utm
# map_mid_x,map_mid_y,next_id,pre_id,left_id,right_id = map_data_process(map)
# # plt.plot(real_path[:,0],real_path[:,1],'r')

# ref_point = []
# for i1 in range(len(ref_point1)):
#     ref_point.append([ref_point1[i1][0],ref_point1[i1][1]])
#     plt.scatter(ref_point1[i1][0],ref_point1[i1][1])
# global_path,point2id,passing_id = find_global_path(ref_point, ref_point[0], map_mid_x, map_mid_y, left_id, right_id, next_id, pre_id)
# base = 1900
# obs_pos = [[global_path[base+40][0],global_path[base+40][1]]] # ,[map_mid_x[203][40],map_mid_y[203][40]]]
# ego_pos = [global_path[base][0],global_path[base][1]]
# now_id = point2id[base]
# # ego_pos = [map_mid_x[now_id-1][0],map_mid_y[now_id-1][0]]
# plt.scatter(obs_pos[0][0],obs_pos[0][1])
# # plt.scatter(obs_pos[1][0],obs_pos[1][1])
# plt.scatter(ego_pos[0],ego_pos[1])
# aa = [[],[]]
# for glpa in global_path:
#     aa[0].append(glpa[0])
#     aa[1].append(glpa[1])
# # real_path = pd.read_csv('3.csv')
# # real_path = np.array(real_path)
# plt.plot(aa[0],aa[1])
# plt.plot(map_mid_x[now_id],map_mid_y[now_id])
# # plt.show()
# # plt.plot(real_path[:,0],real_path[:,1],'r')
# temp_global_path,FLAG1 = find_surround(ego_pos, obs_pos, map_mid_x, map_mid_y, left_id, right_id, 1, now_id, next_id,global_path,passing_id)
# if FLAG1 != True:
#     plt.plot(temp_global_path[:,0],temp_global_path[:,1])
# plt.show()

# a = 1
