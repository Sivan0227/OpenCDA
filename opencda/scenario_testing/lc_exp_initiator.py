import subprocess
import numpy as np
import json
from omegaconf import OmegaConf
import threading
import sys
import os
import shutil
import time
import pygetwindow as gw
import pyautogui
def monitor_input(processes):
    while True:
        user_input = input()
        if user_input == 'e':
            print('Exiting processes...')
            for process in processes:
                process.send_signal(subprocess.signal.SIGINT)
            break

def start_process(command, cwd):
    # 启动子进程并返回进程对象
    return subprocess.Popen(command, cwd=cwd, start_new_session=True)

def monitor_processes(processes):
    # 等待除游戏程序外的所有进程完成
    for proc in processes[1:]:
        proc.wait()
    # 结束游戏程序
    processes[0].terminate()
    os.system('taskkill /f /im CarlaUE4-Win64-Shipping.exe')
    print("游戏程序已关闭")

def create_participant_folder_with_prompt(path, folder_name):
    
    folder_path = os.path.join(path, folder_name)
    
    # 检查文件夹是否存在
    if os.path.exists(folder_path):
        
        # 文件夹存在
        print(f"实验者：'{folder_name}'已经存在。")
        return folder_path
    
    # 创建文件夹
    os.makedirs(folder_path)
    print(f"已成功创建文件夹 '{folder_name}'。")
    return folder_path

def create_folder_with_prompt(path, folder_name):
    
    folder_path = os.path.join(path, folder_name)
    
    # 检查文件夹是否存在
    if os.path.exists(folder_path):
        # 文件夹存在，询问用户是否覆盖
        response = input(f"文件夹 '{folder_name}' 已经存在。是否覆盖？(y/n): ").strip().lower()
        if response == 'y':
            # 如果用户选择覆盖，删除原文件夹
            shutil.rmtree(folder_path)
            print(f"已删除文件夹 '{folder_name}'。")
        else:
            # 如果用户选择不覆盖，提示输入新的文件夹名字
            
            return folder_path
    
    # 创建文件夹
    os.makedirs(folder_path)
    print(f"已成功创建文件夹 '{folder_name}'。")
    return folder_path
'cav_speed, cav_time_gap, front_veh_speed, platoon_size'
discretionary = [
    [72,0.6,72*0.9,7],[72,0.6,72*0.8,7],[72,0.9,72*0.9,7],[72,0.9,72*0.8,7],[72,1.2,72*0.9,7],[72,1.2,72*0.8,7],             
    [108,0.6,108*0.9,7],[108,0.6,108*0.8,7],[108,0.9,108*0.9,7],[108,0.9,108*0.8,7],[108,1.2,108*0.9,7],[108,1.2,108*0.8,7],            
    [72,0,72*0.8,0],[108,0,108*0.8,0]          
                ]
mandatory = [
            [72,0.6,7],[72,0.9,7],[72,1.2,7],
            [108,0.6,7],[108,0.9,7],[108,1.2,7],
            [72,1.2,0],[108,1.2,0]
             ]

check_list = {'1':discretionary,'2':mandatory}
name_list = {'1':'discretionary','2':'mandatory'}
exp_correct = False
participant_idx = input('请输入实验者序号: ')
folder_name = str(participant_idx)
# print(os.path.dirname(os.path.realpath(__file__)))
path = 'c:/Users/pc/code_project/lc_exp_data'
data_record_dir = create_participant_folder_with_prompt(path, folder_name)
# print('data_record_dir',data_record_dir)

while not exp_correct:
    exp_idx = input('请选择换道实验类别，1：自由换道实验，2：强制换道实验: ')
    if exp_idx in ['1','2']:
        exp_correct = True
        intput_correct = False
        while not intput_correct:
            for idx,para in enumerate(check_list[exp_idx]):
                print('参数组',idx,": ", para)
            para_idx= int(input('请选择换道实验的参数组序号: '))
            try: 
                para_choosed = check_list[exp_idx][para_idx]
                intput_correct = True
            except Exception as e:
                print('序号错误，请输入正确的参数组序号')
    else:
        print("序号错误，请输入正确的实验序号")



# traj_data_folder_name = str(participant_idx)

data_file_name = name_list[exp_idx] + '_' + str(para_choosed)
traj_data_record_dir = create_folder_with_prompt(data_record_dir, data_file_name)
exp_lc_info = {'para':para_choosed,'traj_data_record_dir':traj_data_record_dir,'data_file_name':data_file_name,'type':name_list[exp_idx]}
with open('exp_lc_info.json', "w") as f:
    json.dump(exp_lc_info, f)


carla_command = ['C:/CarlaDReyeVR/carla/Build/UE4Carla/0.9.13-dirty exp/0.9.13-dirty/WindowsNoEditor/CarlaUE4.exe','-vr'] 
carla_cwd = 'C:/CarlaDReyeVR/carla/Build/UE4Carla/0.9.13-dirty exp/0.9.13-dirty/WindowsNoEditor'


opencda_command = ['python','c:/Users/pc/code_project/OpenCDA/opencda.py', '-t', 'platoon_joining_3lanevr{}_cosim'.format(name_list[exp_idx]), '-v', '0.9.12'] 
opencda_cwd = 'c:/Users/pc/code_project/OpenCDA/'
sche_command = ['python','c:/CarlaDReyeVR/carla/Build/UE4Carla/0.9.13-dirty exp/0.9.13-dirty/WindowsNoEditor/PythonAPI/examples/schematic_mode_lc.py'] 
sche_cwd = 'c:/CarlaDReyeVR/carla/Build/UE4Carla/0.9.13-dirty exp/0.9.13-dirty/WindowsNoEditor/PythonAPI/examples/'
data_log_command =  ['python','c:/CarlaDReyeVR/carla/Build/UE4Carla/0.9.13-dirty exp/0.9.13-dirty/WindowsNoEditor/PythonAPI/examples/start_recording.py','-n','0','-f', 'C:/Users/pc/code_project/lc_exp_data/{}/{}/{}.log'.format(folder_name,data_file_name,data_file_name)] 
# data_log_command =  ['python','c:/CarlaDReyeVR/carla/Build/UE4Carla/0.9.13-dirty/WindowsNoEditor/PythonAPI/examples/start_recording.py','-n','0','-f', '{}.log'.format(data_file_name)] 
data_log_cwd = 'c:/CarlaDReyeVR/carla/Build/UE4Carla/0.9.13-dirty exp/0.9.13-dirty/WindowsNoEditor/PythonAPI/examples/'


processes = [start_process(carla_command, carla_cwd)]


time.sleep(10)

# 启动第一个进程
processes.append(start_process(opencda_command, opencda_cwd))
# 获取特定窗口
win = gw.getWindowsWithTitle('CarlaUE4')[0]
win.activate()
# 移动窗口到新的位置
# win.moveTo(2700,0)  # 这里的2000, 100是新位置的坐标，你可以根据需要调整
# 等待10秒
time.sleep(10)

# 然后启动其他进程
processes.append(start_process(sche_command, sche_cwd))
time.sleep(15)
processes.append(start_process(data_log_command, data_log_cwd))
print('启动了所有程序，按ctrl c退出')

monitor_thread = threading.Thread(target=monitor_processes, args=(processes,))
monitor_thread.start()

# 主线程继续其它任务或进入等待状态
monitor_thread.join()
print("所有脚本已执行完毕，程序结束")

