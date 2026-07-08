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
# --- Screenshot utilities (disabled) ---
# import cv2
# import numpy as np
# from ctypes import windll
# import win32gui, win32print, win32api, win32con
# import win32ui
# import pyautogui
#
#
# def capture_win_alt(hwnd=None, bmpFileName='hwnd.bmp', jpgFileName='hwnd.png', delete=False,
#                     program_windowTitle='Swapface', program_className='Chrome_WidgetWin_1'):
#     windll.user32.SetProcessDPIAware()
#     if not hwnd:
#         hwnd = win32gui.FindWindow(None, program_windowTitle)
#     if not hwnd:
#         return None
#     left, top, right, bottom = win32gui.GetClientRect(hwnd)
#     w = right - left
#     h = bottom - top
#     hwnd_dc = win32gui.GetWindowDC(hwnd)
#     mfc_dc = win32ui.CreateDCFromHandle(hwnd_dc)
#     save_dc = mfc_dc.CreateCompatibleDC()
#     bitmap = win32ui.CreateBitmap()
#     bitmap.CreateCompatibleBitmap(mfc_dc, w, h)
#     save_dc.SelectObject(bitmap)
#     result = windll.user32.PrintWindow(hwnd, save_dc.GetSafeHdc(), 3)
#     bmpinfo = bitmap.GetInfo()
#     bmpstr = bitmap.GetBitmapBits(True)
#     img = np.frombuffer(bmpstr, dtype=np.uint8).reshape((bmpinfo["bmHeight"], bmpinfo["bmWidth"], 4))
#     img = np.ascontiguousarray(img)[..., :-1]
#     if not result:
#         win32gui.DeleteObject(bitmap.GetHandle())
#         save_dc.DeleteDC()
#         mfc_dc.DeleteDC()
#         win32gui.ReleaseDC(hwnd, hwnd_dc)
#         raise RuntimeError(f"Unable to acquire screenshot! Result: {result}")
#     cv2.imwrite(jpgFileName, img[:900, 760:840])
#     return img
#
#
# def main(jpgFileName):
#     pyautogui.FAILSAFE = False
#     WINDOW_NAME = "CarlaUE4  "
#     screenshot = capture_win_alt(program_windowTitle=WINDOW_NAME, jpgFileName=jpgFileName)
#
#
# def window_capture():
#     hwnd = win32gui.FindWindow(None, "CarlaUE4  ")
#     hwndDC = win32gui.GetWindowDC(hwnd)
#     mfcDC = win32ui.CreateDCFromHandle(hwndDC)
#     saveDC = mfcDC.CreateCompatibleDC()
#     saveBitMap = win32ui.CreateBitmap()
#     MoniterDev = win32api.EnumDisplayMonitors(None, None)
#     w, h = get_real_resolution()
#     saveBitMap.CreateCompatibleBitmap(mfcDC, w, h)
#     saveDC.SelectObject(saveBitMap)
#     saveDC.BitBlt((0, 0), (w, h), mfcDC, (0, 0), win32con.SRCCOPY)
#     try:
#         saveBitMap.SaveBitmapFile(saveDC, "tempcap.bmp")
#     except Exception:
#         pass
#     win32gui.DeleteObject(saveBitMap.GetHandle())
#     saveDC.DeleteDC()
#     mfcDC.DeleteDC()
#     win32gui.ReleaseDC(win32gui.GetDesktopWindow(), hwndDC)
#
#
# def get_real_resolution():
#     hDC = win32gui.GetDC(0)
#     w = win32print.GetDeviceCaps(hDC, win32con.DESKTOPHORZRES)
#     h = win32print.GetDeviceCaps(hDC, win32con.DESKTOPVERTRES)
#     return w, h
# --- End screenshot utilities ---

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
    current_path = os.path.dirname(os.path.realpath(__file__))
    info_path = os.path.abspath(
        os.path.join(current_path, '../../data_collect_info.json'))
    with open(info_path, 'r') as json_file:
        info = json.load(json_file)
    traning_idx = info['current_idx']
    label_tpl = info['label_name']
    gfs_params = info.get('gfs_params', {}) or {}
    output_tag = info.get('output_tag') or str(label_tpl)[1:-1]
    supported = '.json'

    data_save_path = os.path.abspath(
        os.path.join(current_path, '../../../opencda_data/raw_data_multi_param')
    )
    os.makedirs(data_save_path, exist_ok=True)
    # data_files = []
    # for i in os.listdir(data_save_path):
    #     if os.path.splitext(i)[-1] == supported:
    #         data_file = os.path.join(data_save_path, i)
    #         data_files.append(data_file)
    data_files = [os.path.join(data_save_path, i) for i in os.listdir(data_save_path)
            if os.path.splitext(i)[-1] == supported]
    # data_save_path = '../../raw_data_multi_param'   
    
    data_save_path = os.path.join(data_save_path, output_tag) + supported

    if data_save_path in data_files:
        sys.exit(0)
        # continue

    data_pic_save_path =  os.path.join(
        current_path, '../../../opencda_data/raw_data_pic', output_tag
        )
    # data_pic_save_path =  os.path.join(
    #     '../../raw_data_pic',str(label_tpl)
    #     )
    if not os.path.exists(data_pic_save_path):
        os.makedirs(data_pic_save_path, exist_ok=True)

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
    scenario_params['sim_duration'] = info.get(
        'sim_duration', scenario_params.get('sim_duration', 30))
    scenario_params['sumo']['gui'] = bool(info.get('force_sumo_gui', False))
    strategy_overrides = info.get('strategy_overrides', {}) or {}
    for key in [
            'accept_dece',
            'dec_algo',
            'gfs_enabled',
            'force_no_lane_change',
            'force_full_dissolution',
            'gfs_output_min',
            'gfs_output_max',
            'gfs_event_duration',
            'gfs_gap_eta',
            'gfs_dynamic_rolling_enabled',
            'gfs_roll_period',
            'gfs_initial_threshold_override',
            'fsm_dynamic_switch_enabled',
            'fsm_dynamic_switch_cooldown',
            'fsm_dynamic_decel_hysteresis',
            'fsm_dynamic_abort_lane_change_enabled',
            'fsm_lane_change_abort_offset',
            'fsm_lane_change_commit_offset',
            'fsm_waiting_direction_confirm_time',
            'fsm_waiting_direction_switch_margin',
            'fsm_committed_lc_replan_enabled',
            'fsm_committed_lc_min_time',
            'fsm_committed_lc_time_step',
            'cacc_emergency_dece',
            'centralized_collision_avoidance',
    ]:
        if key in strategy_overrides:
            scenario_params['platoon_base'][key] = strategy_overrides[key]
    if gfs_params:
        policy_params = gfs_params.get('gfs_policy', gfs_params)
        scenario_params['platoon_base']['gfs_policy'] = policy_params
        if 'gfs_gap_eta' in gfs_params:
            scenario_params['platoon_base']['gfs_gap_eta'] = \
                gfs_params['gfs_gap_eta']
        elif 'eta' in policy_params:
            scenario_params['platoon_base']['gfs_gap_eta'] = \
                policy_params['eta']
        output_range = gfs_params.get(
            'output_range', policy_params.get('output_range', {}))
        if 'minimum' in output_range:
            scenario_params['platoon_base']['gfs_output_min'] = \
                output_range['minimum']
        if 'maximum' in output_range:
            scenario_params['platoon_base']['gfs_output_max'] = \
                output_range['maximum']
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
            his_info_dict['vehs_info'].setdefault(
                idx,
                {'time': [], 'x': [], 'y': [], 'spd': [], 'tgt_spd': [],
                 'brake': [], 'state': [], 'lane': [], 'left_block': [],
                 'right_block': [], 'lc_state': [], 'block_x': [],
                 'block_v': [], 'collision': []})
        end_flag = False

        # [OPT#6] Incremental write setup:
        # Every FLUSH_INTERVAL triggered steps we flush the in-memory per-step frame to a
        # temporary .ndjson file (one JSON line per step).  On a crash the .tmp file still
        # holds all previously flushed frames.  In the finally block we merge everything into
        # the canonical .json target.  This prevents total data loss on simulation crashes.
        FLUSH_INTERVAL = 50          # flush every 50 triggered steps (~5 s at 10 Hz)
        tmp_path = data_save_path + '.tmp'
        _tmp_file = open(tmp_path, 'w', encoding='utf-8')
        _step_buffer = []            # holds per-step dicts until flush

        def _flush_buffer():
            """Write buffered step frames to the .tmp file and clear the buffer."""
            for frame in _step_buffer:
                _tmp_file.write(json.dumps(frame) + '\n')
            _tmp_file.flush()
            _step_buffer.clear()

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

                # [OPT#6] Build a per-step frame dict instead of appending directly to
                # his_info_dict.  Frames are buffered and flushed to disk periodically.
                step_frame = {
                    'vehs_info': {},
                    'platoon_num': len(platoon.vehicle_manager_list),
                    'collision': 0,
                }

                for idx, vm in enumerate(all_vm):
                    veh_frame = {}
                    veh_frame['time'] = round(count * dt, 3)
                    veh_frame['x']   = vm.agent._ego_pos.location.x
                    veh_frame['y']   = vm.agent._ego_pos.location.y
                    veh_frame['spd'] = round(vm.agent._ego_speed / 3.6, 2)
                    veh_frame['tgt_spd'] = round(vm.target_speed / 3.6, 2)
                    veh_frame['brake'] = round(vm.last_brake, 4)
                    veh_frame['state'] = vm.v2x_manager.platooning_plugin.status.name
                    # [OPT#5] Reuse lane_id cached in left_block/right_block step; the FSM
                    # already calls get_waypoint() internally.  Here we still need it for
                    # logging, so one call per vehicle per triggered step (unchanged from
                    # original), but it is no longer duplicated inside check_stopping_vehicle.
                    lane_id = scenario_manager.carla_map.get_waypoint(vm.agent._ego_pos.location).lane_id
                    veh_frame['lane']        = lane_id
                    veh_frame['left_block']  = vm.left_block
                    veh_frame['right_block'] = vm.right_block
                    veh_frame['gfs_event_id'] = vm.debug_gfs_event_id
                    veh_frame['gfs_active'] = vm.debug_gfs_event_active
                    veh_frame['gfs_threshold'] = vm.debug_gfs_threshold
                    veh_frame['gfs_output'] = vm.debug_gfs_normalized_output
                    veh_frame['gfs_trigger_ttc'] = vm.debug_gfs_trigger_ttc
                    veh_frame['gfs_r_lon'] = vm.debug_gfs_r_lon
                    veh_frame['gfs_h_risk'] = vm.debug_gfs_h_risk
                    veh_frame['gfs_c_lon'] = vm.debug_gfs_c_lon
                    veh_frame['gfs_c_space'] = vm.debug_gfs_c_space
                    veh_frame['gfs_g_cap'] = vm.debug_gfs_g_cap
                    veh_frame['gfs_rule_set_id'] = vm.debug_gfs_rule_set_id
                    veh_frame['gfs_rule_activations_json'] = \
                        vm.debug_gfs_rule_activations_json
                    veh_frame['gfs_rule_contributions_json'] = \
                        vm.debug_gfs_rule_contributions_json
                    veh_frame['gfs_cost_active'] = vm.debug_gfs_cost_active

                    if first and vm.v2x_manager.platooning_plugin.status not in [
                            FSM.EMERGENCY_LANE_CHANGING, FSM.LEADER_LANE_CHANGING, FSM.SINGLE]:
                        have_harzerd_veh, obstacle_veh_loc, obstacle_veh_spd, _ = \
                            vm.agent.check_stopping_vehicle()
                        if have_harzerd_veh:
                            veh_frame['block_x'] = obstacle_veh_loc.x
                            veh_frame['block_v'] = round(obstacle_veh_spd / 3.6, 2)
                        else:
                            veh_frame['block_x'] = vm.agent._ego_pos.location.x + 500
                            veh_frame['block_v'] = round(vm.agent._ego_speed / 3.6, 2)
                    else:
                        veh_frame['block_x'] = None
                        veh_frame['block_v'] = None

                    if vm.v2x_manager.platooning_plugin.status in [FSM.EMERGENCY_LANE_CHANGING, FSM.LEADER_LANE_CHANGING]:
                        veh_frame['lc_state'] = 1
                    elif vm.v2x_manager.platooning_plugin.status in [FSM.SINGLE]:
                        veh_frame['lc_state'] = 2
                    else:
                        veh_frame['lc_state'] = 0

                    if vm.collision_flag:
                        veh_frame['collision'] = 1
                        collision = True
                    else:
                        veh_frame['collision'] = 0

                    step_frame['vehs_info'][idx] = veh_frame

                if collision:
                    step_frame['collision'] = 1

                _step_buffer.append(step_frame)

                # Periodic flush to .tmp file
                if len(_step_buffer) >= FLUSH_INTERVAL:
                    _flush_buffer()

            count += 1
            sim_duration = scenario_params.get("sim_duration", 30)
            if sim_duration > 0 and count * dt >= sim_duration:
                break

    finally:
        scenario_manager.close()

        for platoon in platoon_list:
            platoon.destroy()

        for v in single_cav_list:
            v.destroy()

        # [OPT#6] Flush any remaining buffered frames, then merge all .tmp frames back
        # into the column-oriented his_info_dict and write the canonical .json.
        # This approach guarantees data survives a mid-run crash (the .tmp file is
        # always up-to-date within FLUSH_INTERVAL steps).
        _flush_buffer()
        _tmp_file.close()

        # Rebuild his_info_dict from the .tmp ndjson file
        vm_count = len(all_vm)
        his_info_dict = {'vehs_info': {}, 'platoon_num': [], 'collision': []}
        for idx in range(vm_count):
            his_info_dict['vehs_info'][idx] = {
                'time': [], 'x': [], 'y': [], 'spd': [], 'tgt_spd': [],
                'brake': [], 'state': [], 'lane': [], 'left_block': [],
                'right_block': [], 'lc_state': [], 'block_x': [],
                'block_v': [], 'collision': [], 'gfs_event_id': [],
                'gfs_active': [], 'gfs_threshold': [], 'gfs_output': [],
                'gfs_trigger_ttc': [], 'gfs_r_lon': [], 'gfs_h_risk': [],
                'gfs_c_space': [], 'gfs_g_cap': [],
                'gfs_rule_set_id': [], 'gfs_rule_activations_json': [],
                'gfs_rule_contributions_json': [], 'gfs_cost_active': []
            }
        with open(tmp_path, 'r', encoding='utf-8') as tmp_f:
            for line in tmp_f:
                line = line.strip()
                if not line:
                    continue
                frame = json.loads(line)
                his_info_dict['platoon_num'].append(frame['platoon_num'])
                his_info_dict['collision'].append(frame['collision'])
                for idx in range(vm_count):
                    vf = frame['vehs_info'].get(str(idx)) or frame['vehs_info'].get(idx, {})
                    for key in ('time', 'x', 'y', 'spd', 'tgt_spd',
                                'brake', 'state', 'lane',
                                'left_block', 'right_block', 'lc_state',
                                'block_x', 'block_v', 'collision',
                                'gfs_event_id', 'gfs_active',
                                'gfs_threshold', 'gfs_output',
                                'gfs_trigger_ttc', 'gfs_r_lon',
                                'gfs_h_risk', 'gfs_c_space',
                                'gfs_g_cap', 'gfs_rule_set_id',
                                'gfs_rule_activations_json',
                                'gfs_rule_contributions_json',
                                'gfs_cost_active'):
                        his_info_dict['vehs_info'][idx][key].append(vf.get(key))

        with open(data_save_path, 'w', encoding='utf-8') as f:
            json.dump(his_info_dict, f)

        # Remove temp file after successful write
        try:
            os.remove(tmp_path)
        except OSError:
            pass
        # print(scenario_manager.client.get_client_version())
        # time.sleep(1000)
        # scenario_manager.client.apply_batch([carla.command.DestroyActor(x) for x in scenario_manager.client.get_world().get_actors()])
        # scenario_manager.client = None
        # scenario_manager.client.reload_world()

# print('结束程序')
# time.sleep(1000)
# sys.exit(0)
        

