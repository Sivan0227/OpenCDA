# -*- coding: utf-8 -*-
"""
vr仿真
"""


import os

import carla
import copy
import json
import xml.etree.ElementTree as ET 
from collections import defaultdict
import sys

import opencda.scenario_testing.utils.cosim_api as sim_api
import opencda.scenario_testing.utils.customized_map_api as map_api
from opencda.core.common.cav_world import CavWorld
from opencda.scenario_testing.evaluations.evaluate_manager import \
    EvaluationManager
from opencda.scenario_testing.utils.yaml_utils import add_current_time
from opencda.scenario_testing.evaluations.data_record_manager import \
    DataRecordManager
import time


x_vr_vehicle = 100

def run_scenario(opt, scenario_params):

    with open('c:/Users/pc/code_project/OpenCDA/opencda/scenario_testing/exp_lc_info.json', 'r') as json_file:
        info = json.load(json_file)
    data_file_name = info['data_file_name']
    traj_data_record_dir = info['traj_data_record_dir']
    print('traj_data_record_dir',traj_data_record_dir)
    para_list = info['para']
    current_path = os.path.dirname(os.path.realpath(__file__))
    sumo_cfg_name = os.path.join(
        current_path,"../assets/3lane_freeway_vr/3lane_freeway_vr.rou.xml"
        )
    doc = ET.parse(sumo_cfg_name)
    root = doc.getroot()

    have_cav = True # 用于判断车队中是有车
    if para_list[3] == 0:
        have_cav = False

    # 设置前车的最大速度和到达速度
    vType1 = root.find('.//vType[@id = "DEFAULT_VEHTYPE"]')
    front_car = root.find('.//vehicle[@id = "front_car"]')
    front_car.set('departSpeed', str(round(para_list[2]/3.6,1)))
    vType1.set('maxSpeed', str(round(para_list[2]/3.6,1)))
    v_diff = para_list[0] - para_list[2]
    x_diff = v_diff/3.6*25
    x_fv_vehicle = x_vr_vehicle + x_diff
    # x_fv_vehicle = x_vr_vehicle + 50
    front_car.set('departPos', str(round(x_fv_vehicle,1)))


    # 设置cav车队后的两辆HDV的最大速度和到达速度
    vType2 = root.find('.//vType[@id = "discretionary_hdv_flow"]')
    vType2.set('maxSpeed', str(round(para_list[0]/3.6*2,1)))
    discretionary_hdv1 = root.find('.//vehicle[@id = "discretionary_hdv1"]')
    discretionary_hdv1.set('departSpeed', str(round(para_list[0]/3.6*0.7,1)))
    discretionary_hdv2 = root.find('.//vehicle[@id = "discretionary_hdv2"]')
    discretionary_hdv2.set('departSpeed', str(round(para_list[0]/3.6*0.7,1)))
    

    # 设置HDV车队的最大速度和到达速度
    vType3 = root.find('.//vType[@id = "discretionary_only_hdv_flow"]')
    vType3.set('maxSpeed', str(round(para_list[0]/3.6,1)))
    discretionary_only_hdv1 = root.find('.//vehicle[@id = "discretionary_only_hdv1"]')
    discretionary_only_hdv1.set('departSpeed', str(round(para_list[0]/3.6/2,1)))
    discretionary_only_hdv2 = root.find('.//vehicle[@id = "discretionary_only_hdv2"]')
    discretionary_only_hdv2.set('departSpeed', str(round(para_list[0]/3.6/2,1)))
    discretionary_only_hdv3 = root.find('.//vehicle[@id = "discretionary_only_hdv3"]')
    discretionary_only_hdv3.set('departSpeed', str(round(para_list[0]/3.6/2,1)))
    discretionary_only_hdv4 = root.find('.//vehicle[@id = "discretionary_only_hdv4"]')
    discretionary_only_hdv4.set('departSpeed', str(round(para_list[0]/3.6/2,1)))
    discretionary_only_hdv5 = root.find('.//vehicle[@id = "discretionary_only_hdv5"]')
    discretionary_only_hdv5.set('departSpeed', str(round(para_list[0]/3.6/2,1)))
    discretionary_only_hdv6 = root.find('.//vehicle[@id = "discretionary_only_hdv6"]')
    discretionary_only_hdv6.set('departSpeed', str(round(para_list[0]/3.6/2,1)))
    discretionary_only_hdv7 = root.find('.//vehicle[@id = "discretionary_only_hdv7"]')
    discretionary_only_hdv7.set('departSpeed', str(round(para_list[0]/3.6/2,1)))  

    if have_cav:
        discretionary_only_hdv1.set('route', 'route4')
        discretionary_only_hdv2.set('route', 'route4')
        discretionary_only_hdv3.set('route', 'route4')
        discretionary_only_hdv4.set('route', 'route4')
        discretionary_only_hdv5.set('route', 'route4')
        discretionary_only_hdv6.set('route', 'route4')
        discretionary_only_hdv7.set('route', 'route4')
        discretionary_hdv1.set('departPos', str(15))
    else:
        discretionary_only_hdv1.set('route', 'route2')
        discretionary_only_hdv2.set('route', 'route2')
        discretionary_only_hdv3.set('route', 'route2')
        discretionary_only_hdv4.set('route', 'route2')
        discretionary_only_hdv5.set('route', 'route2')
        discretionary_only_hdv6.set('route', 'route2')
        discretionary_only_hdv7.set('route', 'route2')

        discretionary_hdv1.set('departPos', str(20))

    #设置车流量，改变车流方向
    # f_0 = root.find('.//flow[@id = "f_0"]')
    # f_1 = root.find('.//flow[@id = "f_1"]')
    # f_2 = root.find('.//flow[@id = "f_2"]')
    # f_0.set('vehsPerHour', str(para_list[4]))
    # f_1.set('vehsPerHour', str(para_list[5]))
    # f_2.set('vehsPerHour', str(para_list[6]))
    # for flow in [f_0,f_1,f_2]:  # 11,6,7
    #     flow.set('from', str(-3))
    #     flow.set('to', str(-5))
    #     flow.set('via', str(-4))


    scenario_params = add_current_time(scenario_params)
    #更改车队长度，车队最大速度，间距
    scenario_params['scenario']['platoon_list'][0]['members'] = scenario_params['scenario']['platoon_list'][0]['members'][:para_list[3]]
    scenario_params['vehicle_base']['behavior']['max_speed'] = para_list[0] + 6 # 此处加6是为了弥补opencda中速度的误差问题
    scenario_params['vehicle_base']['behavior']['tailgate_speed'] = para_list[0]*1.2 + 6 # 此处加6是为了弥补opencda中速度的误差问题
    scenario_params['platoon_base']['inter_gap'] = para_list[1]

    # 将更改后的 XML 数据写回到文件
    doc.write(sumo_cfg_name)



    try:

        # create CAV world
        cav_world = CavWorld(opt.apply_ml)

        # sumo conifg file path
        
        sumo_cfg = os.path.join(current_path,
                                '../assets/3lane_freeway_vr')
        town = "vr_wider"
        # create co-simulation scenario manager
        scenario_manager = \
            sim_api.CoScenarioManager(scenario_params,
                                      opt.apply_ml,
                                      opt.version,
                                      town=town,
                                      cav_world=cav_world,
                                      sumo_file_parent_path=sumo_cfg)
        time.sleep(5)
        # create platoon members
        platoon_list = \
            scenario_manager.create_platoon_manager(
                map_helper=map_api.spawn_helper_2lanefree,
                data_dump=False)

        # create evaluation manager
        data_record_manager = \
            DataRecordManager(scenario_manager,
                              script_name=data_file_name,
                            #   current_time=scenario_params['current_time'],
                              data_loc = traj_data_record_dir)

        time_count = 0
        count = 0
        dt = scenario_params["world"]["fixed_delta_seconds"]
        # vr_vehicle = sim_api.find_ego_vehicle(scenario_manager.world)

        if have_cav:
            while True:
                # simulation tick
                scenario_manager.tick()
                vr_vehicle = sim_api.find_ego_vehicle(scenario_manager.world)

                for platoon in platoon_list:
                    platoon.update_information()
                    platoon.run_step(vr_vehicle)
                    platoon

                trigger = True  # 后续可加入触发机制，以免无用预热数据也保存
                if trigger:
                    data_record_manager.tick(count,platoon_list,vr_vehicle)
                time_count += 1*dt
                count += 1
        else:
            while True:
                # simulation tick
                scenario_manager.tick()
                vr_vehicle = sim_api.find_ego_vehicle(scenario_manager.world)

                trigger = True  # 后续可加入触发机制，以免无用预热数据也保存
                if trigger:
                    data_record_manager.tick(count,platoon_list,vr_vehicle)
                time_count += 1*dt
                count += 1            




    finally:
        # eval_manager.evaluate()
        scenario_manager.close()
        data_record_manager.output()

        for platoon in platoon_list:
            platoon.destroy()
        


