import os
import json
from opencda.core.application.platooning.fsm import FSM

veh_max_num = 5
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

#     state_list = [] 
#     for i in range(frame_num):
#         spd = [-1]*veh_max_num
#         spd_dif = [-1]*veh_max_num
#         dis = [-1]*veh_max_num
#         left_lcv = [-1]*veh_max_num
#         right_lcv = [-1]*veh_max_num
#         lc_state = [-1]*veh_max_num
#         for key in keys:
#             spd[key] = data['vehs_info'][str(key)]['spd'][i]
#             left_lcv[key] = 0 if data['vehs_info'][str(key)]['left_block'][i] == True else 1
#             right_lcv[key] =  0 if data['vehs_info'][str(key)]['right_block'][i] == True else 1
#             lc_state[key] = data['vehs_info'][str(key)]['lc_state'][i]
#             if len(data['vehs_info'][str(key)]['block_v']) > i:
#                 if key == 0 or data['vehs_info'][str(key-1)]['spd'][i] in [FSM.SINGLE]:
#                      # 头车正常赋予前车速度差和前车距离
#                      # 非头车，如果前车换道结束，使用真实新前车速度差
#                     spd_dif[key] = data['vehs_info'][str(key)]['block_v'][i] - data['vehs_info'][str(key)]['spd'][i]
#                     dis[key] = data['vehs_info'][str(key)]['block_x'][i] - data['vehs_info'][str(key)]['x'][i]
#                 else: # 非头车，如果前车还没换道结束，使用前车速度差
#                     spd_dif[key] = data['vehs_info'][str(key-1)]['spd'][i] - data['vehs_info'][str(key)]['spd'][i]
#                     dis[key] = data['vehs_info'][str(key-1)]['x'][i] - data['vehs_info'][str(key)]['x'][i]
#         state_list.append([spd,spd_dif,dis,left_lcv,right_lcv,lc_state])
#     break

def state(data,i,keys):
    spd = [-1]*veh_max_num
    spd_dif = [-1]*veh_max_num
    dis = [-1]*veh_max_num
    left_lcv = [-1]*veh_max_num
    right_lcv = [-1]*veh_max_num
    lc_state = [-1]*veh_max_num
    for key in keys:
        spd[key] = data['vehs_info'][str(key)]['spd'][i]
        left_lcv[key] = 0 if data['vehs_info'][str(key)]['left_block'][i] == True else 1
        right_lcv[key] =  0 if data['vehs_info'][str(key)]['right_block'][i] == True else 1
        lc_state[key] = data['vehs_info'][str(key)]['lc_state'][i]
        if len(data['vehs_info'][str(key)]['block_v']) > i:
            if key == 0 or data['vehs_info'][str(key-1)]['spd'][i] in [FSM.SINGLE]:
                    # 头车正常赋予前车速度差和前车距离
                    # 非头车，如果前车换道结束，使用真实新前车速度差
                spd_dif[key] = data['vehs_info'][str(key)]['block_v'][i] - data['vehs_info'][str(key)]['spd'][i]
                dis[key] = data['vehs_info'][str(key)]['block_x'][i] - data['vehs_info'][str(key)]['x'][i]
            else: # 非头车，如果前车还没换道结束，使用前车速度差
                spd_dif[key] = data['vehs_info'][str(key-1)]['spd'][i] - data['vehs_info'][str(key)]['spd'][i]
                dis[key] = data['vehs_info'][str(key-1)]['x'][i] - data['vehs_info'][str(key)]['x'][i]
    return [spd,spd_dif,dis,left_lcv,right_lcv,lc_state]
