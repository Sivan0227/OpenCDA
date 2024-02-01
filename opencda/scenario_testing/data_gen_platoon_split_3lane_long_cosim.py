# -*- coding: utf-8 -*-
"""
Scenario testing:platoon split when encountering emergency in the
customized 3-lane freeway simplified map sorely with co-sim
"""


import os
import time
import sys
import numpy as np
import carla
import copy
import json
import xml.etree.ElementTree as ET 
from collections import defaultdict
import numpy as np

import opencda.scenario_testing.utils.cosim_api as sim_api
import opencda.scenario_testing.utils.customized_map_api as map_api
from opencda.core.common.cav_world import CavWorld
from opencda.scenario_testing.evaluations.evaluate_manager import \
    EvaluationManager
from opencda.scenario_testing.utils.yaml_utils import add_current_time
from opencda.core.application.platooning.fsm import FSM
import cv2
import numpy as np
from ctypes import windll
import win32gui, win32print,win32api,win32con
import win32ui
import pyautogui

 
 
def capture_win_alt(hwnd=None, bmpFileName='hwnd.bmp', jpgFileName='hwnd.png', delete=False,
                    program_windowTitle='Swapface', program_className='Chrome_WidgetWin_1'):
    # Adapted from https://stackoverflow.com/questions/19695214/screenshot-of-inactive-window-printwindow-win32gui
    windll.user32.SetProcessDPIAware()
    if not hwnd:
        hwnd = win32gui.FindWindow(None, program_windowTitle)
        # hwnd = win32gui.FindWindowEx(0, 0, program_className, program_windowTitle)q
    if not hwnd:
        return None
    # print(win32gui.GetClientRect(hwnd))
    left, top, right, bottom = win32gui.GetClientRect(hwnd)
    w = right - left
    h = bottom - top
    hwnd_dc = win32gui.GetWindowDC(hwnd)
    mfc_dc = win32ui.CreateDCFromHandle(hwnd_dc)
    save_dc = mfc_dc.CreateCompatibleDC()
    bitmap = win32ui.CreateBitmap()
    bitmap.CreateCompatibleBitmap(mfc_dc, w, h)
    save_dc.SelectObject(bitmap)
    
    # If Special K is running, this number is 3. If not, 1
    result = windll.user32.PrintWindow(hwnd, save_dc.GetSafeHdc(), 3)
    bmpinfo = bitmap.GetInfo()
    bmpstr = bitmap.GetBitmapBits(True)
    img = np.frombuffer(bmpstr, dtype=np.uint8).reshape((bmpinfo["bmHeight"], bmpinfo["bmWidth"], 4))
    img = np.ascontiguousarray(img)[..., :-1]  # make image C_CONTIGUOUS and drop alpha channel
    if not result:  # result should be 1
        win32gui.DeleteObject(bitmap.GetHandle())
        save_dc.DeleteDC()
        mfc_dc.DeleteDC()
        win32gui.ReleaseDC(hwnd, hwnd_dc)
        raise RuntimeError(f"Unable to acquire screenshot! Result: {result}")
    cv2.imwrite(jpgFileName, img[:900,760:840])
    return img
 
 
def main(jpgFileName):
    pyautogui.FAILSAFE = False
    WINDOW_NAME = "CarlaUE4  "
    # while cv2.waitKey(1) != ord('q'):
    screenshot = capture_win_alt(program_windowTitle=WINDOW_NAME,jpgFileName=jpgFileName)
    # print(screenshot.shape)
    # cv2.imwrite(screenshot,'')
    # cv2.imshow('demo', screenshot)
    # cv2.waitKey()
    # if screenshot is not None:
    #     print(screenshot.shape)


def window_capture():
    hwnd = win32gui.FindWindow(None, "CarlaUE4  ")
    # hwnd = 0 # 窗口的编号，0号表示当前活跃窗口
    # 根据窗口句柄获取窗口的设备上下文DC（Divice Context）
    hwndDC = win32gui.GetWindowDC(hwnd)
    # 根据窗口的DC获取mfcDC
    mfcDC = win32ui.CreateDCFromHandle(hwndDC)
    # mfcDC创建可兼容的DC
    saveDC = mfcDC.CreateCompatibleDC()
    # 创建bigmap准备保存图片
    saveBitMap = win32ui.CreateBitmap()
    # 获取监控器信息
    MoniterDev = win32api.EnumDisplayMonitors(None, None)
    w,h=get_real_resolution()
    # print w,h　　　#图片大小
    # 为bitmap开辟空间
    saveBitMap.CreateCompatibleBitmap(mfcDC, w, h)
    # 高度saveDC，将截图保存到saveBitmap中
    saveDC.SelectObject(saveBitMap)
    # 截取从左上角（0，0）长宽为（w，h）的图片
    saveDC.BitBlt((0, 0), (w, h), mfcDC, (0, 0), win32con.SRCCOPY)
    try:
        saveBitMap.SaveBitmapFile(saveDC,"tempcap.bmp")
    except Exception as e:
        print("错误")
        pass
    win32gui.DeleteObject(saveBitMap.GetHandle())
    saveDC.DeleteDC()
    mfcDC.DeleteDC()
    win32gui.ReleaseDC(win32gui.GetDesktopWindow(), hwndDC)
def get_real_resolution():
    """获取真实的分辨率"""
    hDC = win32gui.GetDC(0)
    # 横向分辨率
    w = win32print.GetDeviceCaps(hDC, win32con.DESKTOPHORZRES)
    # 纵向分辨率
    h = win32print.GetDeviceCaps(hDC, win32con.DESKTOPVERTRES)
    proportion = round(w/h, 2)
    return w, h

def show_up_info(label):
    max_speed = round(label[0]/3.6,2)
    departPos = round(200-4.1*max_speed,2)
    return max_speed,departPos


def run_scenario(opt, scenario_params):
    # front_veh_speed_candidate = [ i for i in range (0,85,5)]
    # TTC_candidate = list(map(float, np.arange(0.5,5.5,0.5)))
    # flow1_candidate = [i for i in range (200,2200,200)]
    # flow2_candidate = [i for i in range (200,2200,200)]
    # platoon_length_candidate = [i for i in range (3,7,1)]
    # cftb_acc_candidate = list(map(float, np.arange(1,9.5,0.5)))
    # lane_change_time_candidate = [i for i in range (2,5,1)]
    # training_data_label = []
    # for flow2 in flow2_candidate:
    #     for flow1 in flow1_candidate:
    #         for vc in front_veh_speed_candidate:
    #             for ttc in TTC_candidate:         
    #                 for pl in platoon_length_candidate:
    #                     for cftb in cftb_acc_candidate:
    #                         for lct in lane_change_time_candidate:
    #                             training_data_label.append(tuple([vc,ttc,cftb,flow1,flow2,pl,lct]))

    
    # # supported = '.json'
    # # current_path = os.path.dirname(os.path.realpath(__file__))
    # # data_save_path = os.path.join(
    # #     current_path, '../../raw_data_multi_param'
    # #     )    

    # for traning_idx,label_tpl in enumerate(training_data_label):
    with open('C:\\Users\\pc\\code_project\\OpenCDA\\data_collect_info.json', 'r') as json_file:
        info = json.load(json_file)
    traning_idx = info['current_idx']
    label_tpl = info['label_name']
    supported = '.json'
    current_path = os.path.dirname(os.path.realpath(__file__))

    data_save_path = os.path.abspath(
        os.path.join(current_path, '../../../opencda_data/raw_data_multi_param')
    )
    # data_files = []
    # for i in os.listdir(data_save_path):
    #     if os.path.splitext(i)[-1] == supported:
    #         data_file = os.path.join(data_save_path, i)
    #         data_files.append(data_file)
    data_files = [os.path.join(data_save_path, i) for i in os.listdir(data_save_path)
            if os.path.splitext(i)[-1] == supported]
    # data_save_path = '../../raw_data_multi_param'   
    
    data_save_path = os.path.join(data_save_path,str(label_tpl)[1:-1]) + supported

    if data_save_path in data_files:
        sys.exit(0)
        # continue

    data_pic_save_path =  os.path.join(
        current_path, '../../../opencda_data/raw_data_pic',str(label_tpl)[1:-1]
        )
    # data_pic_save_path =  os.path.join(
    #     '../../raw_data_pic',str(label_tpl)
    #     )
    if not os.path.exists(data_pic_save_path):
        os.mkdir(data_pic_save_path)

    sumo_cfg_name = os.path.join(
        current_path,"../assets/data_gen_3lane_free_long/data_gen_3lane_free_long.rou.xml"
        )
    doc = ET.parse(sumo_cfg_name)
    root = doc.getroot()
    vType_dece = root.find('.//vType[@id = "dece_type"]')
    vType_stop = root.find('.//vType[@id = "stop_type"]')
    vehicle_dece = root.find('.//vehicle[@id = "dece_v"]')
    vehicle_stop = root.find('.//vehicle[@id = "stop_v"]')
    max_speed,departPos = show_up_info(label_tpl)

    if label_tpl[0] != 0:
        vehicle_stop.set('departSpeed', str(0))
        vehicle_stop.set('departPos', str(-1000))
        vType_stop.set('maxspeed', str(0))

        vType_dece.set('maxSpeed', str(max_speed))
        vehicle_dece.set('depart', str(15))
        vehicle_dece.set('departSpeed', str(max_speed))
        vehicle_dece.set('departPos', str(departPos))
    else:
        vehicle_stop.set('departSpeed', str(20))
        vehicle_stop.set('departPos', str(-170))
        vType_stop.set('maxspeed', str(20))

        vehicle_dece.set('departPos', str(2000))
    
    flow_0 = root.find('.//flow[@id = "flow_0"]')
    flow_2 = root.find('.//flow[@id = "flow_2"]')
    flow_0.set('vehsPerHour', str(label_tpl[3]))
    flow_2.set('vehsPerHour', str(label_tpl[4]))

    scenario_params = add_current_time(scenario_params)

    scenario_params['scenario']['platoon_list'][0]['members'] = scenario_params['scenario']['platoon_list'][0]['members'][:label_tpl[5]]
    scenario_params['vehicle_base']['safety_manager']['emergency_detector']['ttc_thresh'] = label_tpl[1]
    scenario_params['platoon_base']['ttc_threshold'] = label_tpl[1]
    scenario_params['platoon_base']['accept_dece'] = label_tpl[2]
    scenario_params['platoon_base']['emgc_lc_time'] = label_tpl[6]
    # 将更改后的 XML 数据写回到文件
    doc.write(sumo_cfg_name)


    try:
        # scenario_params = add_current_time(scenario_params)

        # create CAV world
        cav_world = CavWorld(opt.apply_ml)

        # sumo conifg file path
        # current_path = os.path.dirname(os.path.realpath(__file__))
        xodr_path = os.path.join(
            current_path,"../assets/data_gen_3lane_free_long/data_gen_3lane_free_long.xodr"
            )
        sumo_cfg = os.path.join(current_path,
                                '../assets/data_gen_3lane_free_long')

        # create co-simulation scenario manager
        scenario_manager = \
            sim_api.CoScenarioManager(scenario_params,
                                    opt.apply_ml,
                                    opt.version,
                                    xodr_path=xodr_path,
                                    cav_world=cav_world,
                                    sumo_file_parent_path=sumo_cfg)

        # create platoon members
        platoon_list = \
            scenario_manager.create_platoon_manager(
                map_helper=map_api.spawn_helper_2lanefree,
                data_dump=False)

        single_cav_list = \
            scenario_manager.create_vehicle_manager(application=['platooning'],
                                                    map_helper=map_api.
                                                    spawn_helper_2lanefree)

        # create evaluation manager
        eval_manager = \
            EvaluationManager(scenario_manager.cav_world,
                            script_name='split_3lane_long_cosim',
                            current_time=scenario_params['current_time'])

        spectator = scenario_manager.world.get_spectator()
        pt_num = len(platoon_list[0].vehicle_manager_list)
        spt_idx = int(np.median([i for i in range(pt_num)]))
        spectator_vehicle = platoon_list[0].vehicle_manager_list[spt_idx].vehicle

        all_vm =  copy.copy(platoon_list[0].vehicle_manager_list)

        all_info = [defaultdict(list) for i in range(len(all_vm))]
        count = 0
        count1 = 0
        dt = scenario_params["world"]["fixed_delta_seconds"]
        max_dec = scenario_params["platoon_base"]["max_dece"]
        trigger = False
        his_info_dict = {'vehs_info':{},'platoon_num':[],'collision':[]}
        for idx, vm in enumerate(all_vm):
            his_info_dict['vehs_info'].setdefault(idx,{'x':[],'y':[],'spd':[],'state':[],'lane':[],'left_block':[],'right_block':[],'lc_state':[],'block_x':[],'block_v':[],'collision':[]})
        end_flag = False
        while True:
            pt_num = len(platoon_list[0].vehicle_manager_list)
            if pt_num == 0:
                spectator_vehicle = single_cav_list[0].vehicle
            else:
                
                spt_idx = int(np.median([i for i in range(pt_num)]))

                spectator_vehicle = platoon_list[0].vehicle_manager_list[spt_idx].vehicle
            # simulation tick
            scenario_manager.tick()

            transform = spectator_vehicle.get_transform()
            spectator.set_transform(carla.Transform(transform.location +
                                                    carla.Location(z=170),
                                                    carla.Rotation(pitch=-90)))
            for platoon in platoon_list:
                if platoon.vehicle_manager_list:
                    platoon.update_information()
                    control_list = platoon.run_step()
                    # if control_list[0] == -1000:
                    #     end_flag = True
            # if end_flag:
            #     break
            for i, single_cav in enumerate(single_cav_list):
                if single_cav.v2x_manager.in_platoon():
                    single_cav_list.pop(i)
                single_cav.update_info()
                control = single_cav.run_step()
                # if control == -1000:
                #     end_flag = True
                #     break
                single_cav.vehicle.apply_control(control)
            # if end_flag:
            #     break
            for platoon in platoon_list:
                if platoon.split_vehicle_manager_list:
                    # print(platoon.split_vehicle_manager_list)
                    # print(platoon.vehicle_manager_list)
                    for i in sorted(platoon.split_vehicle_manager_list,key = (lambda x: x[0]),reverse = True):
                        # print(i[1],i[0])
                        single_cav_list.append(i[1])
                        platoon.del_member(i[1],i[0])
                        i[1].v2x_manager.set_platoon_status(FSM.SINGLE)
                    platoon.split_vehicle_manager_list = []
            #     for i in platoon.vehicle_manager_list:
            #         print("platoon",i.v2x_manager.platooning_plugin.status)
            #     for i in single_cav_list:
            #         print("single",i.v2x_manager.platooning_plugin.status)
            # print("--->end")
            if not trigger:
                for idx, vm in enumerate(all_vm):
                    if idx == 0 and vm.collect_label:
                        trigger = True
            if trigger:
                pic_name = data_pic_save_path+'/'+str(count1)+'.png'
                # main(pic_name)
                count1 += 1
                first = True
                collision = False
                for idx, vm in enumerate(all_vm):
                    # update his info
                    # update reward info
                    his_info_dict['vehs_info'][idx]['x'].append(vm.agent._ego_pos.location.x)
                    his_info_dict['vehs_info'][idx]['y'].append(vm.agent._ego_pos.location.y)
                    his_info_dict['vehs_info'][idx]['spd'].append(round(vm.agent._ego_speed/3.6,2))
                    his_info_dict['vehs_info'][idx]['state'].append(vm.v2x_manager.platooning_plugin.status.name)
                    lane_id = scenario_manager.carla_map.get_waypoint(vm.agent._ego_pos.location).lane_id
                    his_info_dict['vehs_info'][idx]['lane'].append(lane_id)
                    his_info_dict['vehs_info'][idx]['left_block'].append(vm.left_block)
                    his_info_dict['vehs_info'][idx]['right_block'].append(vm.right_block)
                    if first and vm.v2x_manager.platooning_plugin.status not in [FSM.EMERGENCY_LANE_CHANGING, FSM.LEADER_LANE_CHANGING, FSM.SINGLE]:
                        have_harzerd_veh, obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box = vm.agent.check_stopping_vehicle()
                        if have_harzerd_veh:
                            his_info_dict['vehs_info'][idx]['block_x'].append(obstacle_veh_loc.x)
                            his_info_dict['vehs_info'][idx]['block_v'].append(round(obstacle_veh_spd/3.6,2))
                        else:
                            his_info_dict['vehs_info'][idx]['block_x'].append(vm.agent._ego_pos.location.x+500)
                            his_info_dict['vehs_info'][idx]['block_v'].append(round(vm.agent._ego_speed/3.6,2))
                    if vm.v2x_manager.platooning_plugin.status in [FSM.EMERGENCY_LANE_CHANGING, FSM.LEADER_LANE_CHANGING]:
                        his_info_dict['vehs_info'][idx]['lc_state'].append(1)
                    elif vm.v2x_manager.platooning_plugin.status in [FSM.SINGLE]:
                        his_info_dict['vehs_info'][idx]['lc_state'].append(2)
                    else:
                        his_info_dict['vehs_info'][idx]['lc_state'].append(0)
                    if vm.collision_flag:
                        his_info_dict['vehs_info'][idx]['collision'].append(1)
                        collision = True
                    else:
                        his_info_dict['vehs_info'][idx]['collision'].append(0)
                his_info_dict['platoon_num'].append(len(platoon.vehicle_manager_list))
                if collision:
                    his_info_dict['collision'].append(1)      
                else:
                    his_info_dict['collision'].append(0)
            count += 1
            if count*dt == 100:
                break
                    

    finally:
        scenario_manager.close()

        for platoon in platoon_list:
            platoon.destroy()

        for v in single_cav_list:
            v.destroy()

        with open(data_save_path, "w") as f:
            json.dump(his_info_dict, f)
        # print(scenario_manager.client.get_client_version())
        # time.sleep(1000)
        # scenario_manager.client.apply_batch([carla.command.DestroyActor(x) for x in scenario_manager.client.get_world().get_actors()])
        # scenario_manager.client = None
        # scenario_manager.client.reload_world()

# print('结束程序')
# time.sleep(1000)
# sys.exit(0)
        

