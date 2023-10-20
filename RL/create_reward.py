import os
import json
from opencda.core.application.platooning.fsm import FSM
veh_max_num = 5
max_x = 2000
dt = 0.25
reward_max = 100
max_spd = 90
collision_w = 1
platoon_num_w = 0.2
dis_spd_reward_w = 1
# current_path = os.path.dirname(os.path.realpath(__file__))

# data_save_path = os.path.abspath(
#     os.path.join(current_path, '../../opencda_data/raw_data_multi_param')
# )

# supported = '.json'
# data_files = [os.path.join(data_save_path, i) for i in os.listdir(data_save_path)
#         if os.path.splitext(i)[-1] == supported] 

# for data_file in data_files:
#     with open(data_file, 'r', encoding='utf-8') as file:
#         data = json.load(file)
#     # print(data['vehs_info'])
#     keys = sorted([int(x) for x in data['vehs_info'].keys()])
#     print(keys)
#     frame_num = len(data['vehs_info'][str(0)]['spd'])
#     print(len(data['vehs_info'][str(0)]['spd']),len(data['vehs_info'][str(0)]['block_v']),len(data['vehs_info'][str(2)]['spd']))

#     reward_list = [] 
#     collision_flag = False
#     for i in range(frame_num):
#         collision = [-1]*veh_max_num
#         platoon_num = [-1]*veh_max_num
#         dis_spd_reward = [-1]*veh_max_num

#         collision_flag = True if data['collision'] == 1 else False
#         platoon_count = 0
#         for key in keys:
#             if i == 0:
#                 dis_spd_reward[key] = 0
#             else:
#                 dis = data['vehs_info'][str(key)]['x'][i] - data['vehs_info'][str(key)]['x'][0]
#                 dis_spd_reward[key] =round( dis_spd_reward_w*(dis/max_x)*reward_max*(data['vehs_info'][str(key)]['spd'][i]/max_spd),2)
#             if collision_flag:
#                 collision[key] = round(- reward_max * collision_w,2)
#             else:
#                 collision[key] = 0
#             # 满编时+1，全分解时-100*权重
#             platoon_num[key] = -round(platoon_num_w * (reward_max - data['platoon_num'][i] / len(keys) * reward_max), 2)

#         reward_list.append([dis_spd_reward,collision,platoon_num])
#     print(reward_list[0])
#     print(reward_list[1])
#     print(reward_list[2])
#     break

def reward(data,collision_flag,i,keys):
    collision = [-1]*veh_max_num
    platoon_num = [-1]*veh_max_num
    dis_spd_reward = [-1]*veh_max_num

    collision_flag = True if data['collision'] == 1 else False
    for key in keys:
        if i == 0:
            dis_spd_reward[key] = 0
        else:
            dis = data['vehs_info'][str(key)]['x'][i] - data['vehs_info'][str(key)]['x'][0]
            dis_spd_reward[key] =round( dis_spd_reward_w*(dis/max_x)*reward_max*(data['vehs_info'][str(key)]['spd'][i]/max_spd),2)
        if collision_flag:
            collision[key] = round(- reward_max * collision_w,2)
        else:
            collision[key] = 0
        # 满编时+1，全分解时-100*权重
        platoon_num[key] = -round(platoon_num_w * (reward_max - data['platoon_num'][i] / len(keys) * reward_max), 2)

    return [dis_spd_reward,collision,platoon_num],collision_flag
