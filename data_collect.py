import subprocess
import numpy as np
import json
from omegaconf import OmegaConf
import os
import sys
# 定义目标程序的命令，包括命令行参数
target_command = "python opencda.py -t data_gen_platoon_split_3lane_long_cosim -v 0.9.12"


front_veh_speed_candidate = [ i for i in range (0,90,10)]
TTC_candidate = list(map(float, np.arange(1.5,5.5,0.5)))
flow1_candidate = [i for i in range (200,2200,400)]
flow2_candidate = [i for i in range (200,2200,400)]
platoon_length_candidate = [i for i in range (3,7,1)]
cftb_acc_candidate = list(map(float, np.arange(2,9.5,0.5)))
lane_change_time_candidate = [i for i in range (1,4,1)]
training_data_label = []
for flow2 in flow2_candidate:
    for flow1 in flow1_candidate:
        for vc in front_veh_speed_candidate:
            for ttc in TTC_candidate:         
                for pl in platoon_length_candidate:
                    for cftb in cftb_acc_candidate:
                        for lct in lane_change_time_candidate:
                            training_data_label.append(tuple([vc,ttc,cftb,flow1,flow2,pl,lct]))
    # import numpy as np

supported = '.json'
current_path = os.path.dirname(os.path.realpath(__file__))

data_save_path = os.path.abspath(
    os.path.join(current_path, '../opencda_data/raw_data_multi_param')
)
data_files = [os.path.join(data_save_path, i) for i in os.listdir(data_save_path)
        if os.path.splitext(i)[-1] == supported] 


# print(data_files)



# iii = 0
# while True:
#     # 使用subprocess模块运行目标程序
#     try:
#         traning_idx,label_tpl = iii, training_data_label[iii]
#         print("current idx: ",traning_idx," progress: ",round(traning_idx/len(training_data_label),2), 
#         " label_name:",label_tpl)
#         data_save_path1 = os.path.join(data_save_path,str(label_tpl)[1:-1]) + supported
#         print(label_tpl)
#         if data_save_path1 in data_files or label_tpl != (20, 3.0, 8.0, 200, 200, 6, 3):
#             # print('yes')
#             iii += 1
#             continue
#         info = {"current_idx":traning_idx,"label_name":label_tpl}
#         with open('data_collect_info.json', "w") as f:
#             json.dump(info, f)
#         process = subprocess.Popen(target_command, shell=True)
#         process.wait()  # 等待目标程序执行完成
#         iii += 1
#         if iii >= len(training_data_label):
#             break
#     except Exception as e:
#         print(f"An error occurred: {str(e)}")

for iii in range(len(training_data_label)):
    traning_idx,label_tpl = iii, training_data_label[iii]
    print("current idx: ",traning_idx," progress: ",round(traning_idx/len(training_data_label),2), 
    " label_name:",label_tpl)
    data_save_path1 = os.path.join(data_save_path,str(label_tpl)[1:-1]) + supported
    print(label_tpl)
    if data_save_path1 in data_files or label_tpl != (10, 3.0, 8.0, 200, 200, 6, 3):
        continue
    info = {"current_idx":traning_idx,"label_name":label_tpl}
    with open('data_collect_info.json', "w") as f:
        json.dump(info, f)
    process = subprocess.Popen(target_command, shell=True)
    process.wait()  # 等待目标程序执行完成
    if iii >= len(training_data_label) or label_tpl == (10, 3.0, 8.0, 200, 200, 6, 3):
        break