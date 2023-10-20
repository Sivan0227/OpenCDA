import os
import json
from opencda.core.application.platooning.fsm import FSM
from RL.create_state import state
from RL.create_reward import reward,collision_w,platoon_num_w,dis_spd_reward_w
from RL.create_state import veh_max_num
# default_action = [2.5,9,1.5] + [-1 for i in range(veh_max_num-3)]
default_action = [2.5,9,1.5]
def action(data,i,keys):
    all_single = True
    for key in keys:
        if data['vehs_info'][str(key)]['state'][i] not in [FSM.SINGLE]:
            all_single = False
    return all_single


current_path = os.path.dirname(os.path.realpath(__file__))

data_path = os.path.abspath(
    os.path.join(current_path, '../../opencda_data/raw_data_multi_param')
)

supported = '.json'
data_files = [os.path.join(data_path, i) for i in os.listdir(data_path)
        if os.path.splitext(i)[-1] == supported] 

reward_save_path =   os.path.abspath(os.path.join(current_path, '../../opencda_data/reward',str([collision_w,platoon_num_w,dis_spd_reward_w])[1:-1]))
if not os.path.exists(reward_save_path):
    os.mkdir(reward_save_path)

state_save_path =   os.path.abspath(os.path.join(current_path, '../../opencda_data/state',str([collision_w,platoon_num_w,dis_spd_reward_w])[1:-1]))
if not os.path.exists(state_save_path):
    os.mkdir(state_save_path)

action_save_path =   os.path.abspath(os.path.join(current_path, '../../opencda_data/action',str([collision_w,platoon_num_w,dis_spd_reward_w])[1:-1]))
if not os.path.exists(action_save_path):
    os.mkdir(action_save_path)

rsa_save_path =  os.path.abspath(os.path.join(current_path, '../../opencda_data/RSA',str([collision_w,platoon_num_w,dis_spd_reward_w])[1:-1]))
if not os.path.exists(rsa_save_path):
    os.mkdir(rsa_save_path)


for data_file in data_files:
    with open(data_file, 'r', encoding='utf-8') as file:
        data = json.load(file)
    action_lits = [i for i in range(len(os.path.basename(data_file).split(","))) if i in [1,2,6]] # ttc,cftb,lct
    keys = sorted([int(x) for x in data['vehs_info'].keys()])
    # action_lits += [-1 for i in range(veh_max_num-len(keys))]
    frame_num = len(data['vehs_info'][str(0)]['spd'])

    RSA_list = [] 
    state_list = []
    reward_list = []
    action_list = []
    collision_flag = False
    for i in range(frame_num):
        reward_output,collision_flag = reward(data,collision_flag,i,keys)
        action_finally = default_action if action(data,i,keys) else action_lits
        state_output = state(data,i,keys)
        RSA_list.append([state_output,reward_output,action_finally])
        state_list.append(state_output)
        reward_list.append(reward_output)
        action_list.append(action_finally)
    print(RSA_list[0][0])
    print(RSA_list[0][1])
    print(RSA_list[0][2])
   

    with open(os.path.join(reward_save_path,os.path.basename(data_file)), "w") as f:
        json.dump(reward_list, f)
    
    with open(os.path.join(action_save_path,os.path.basename(data_file)), "w") as f:
        json.dump(action_list, f)
    
    with open(os.path.join(state_save_path,os.path.basename(data_file)), "w") as f:
        json.dump(state_list, f)

    with open(os.path.join(rsa_save_path,os.path.basename(data_file)), "w") as f:
        json.dump(RSA_list, f)



    break



