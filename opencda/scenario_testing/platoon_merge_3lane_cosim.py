# -*- coding: utf-8 -*-
"""
Scenario testing:platoon split when encountering emergency in the
customized 3-lane freeway simplified map sorely with co-sim
"""


import os
import numpy as np
import carla
import csv
import copy
import pandas as pd
from collections import defaultdict

import opencda.scenario_testing.utils.cosim_api as sim_api
import opencda.scenario_testing.utils.customized_map_api as map_api
from opencda.core.common.cav_world import CavWorld
from opencda.scenario_testing.evaluations.evaluate_manager import \
    EvaluationManager
from opencda.scenario_testing.utils.yaml_utils import add_current_time
from opencda.core.application.platooning.fsm import FSM


def run_scenario(opt, scenario_params):
    try:
        scenario_params = add_current_time(scenario_params)
        # scenario_params['scenario']['platoon_list'][0]['members'] = scenario_params['scenario']['platoon_list'][0]['members'][:3]
        # create CAV world
        cav_world = CavWorld(opt.apply_ml)

        # sumo conifg file path
        current_path = os.path.dirname(os.path.realpath(__file__))
        # xodr_path = os.path.join(current_path,
        #                          '../assets/3lane_freeway_complete/'
        #                          '3lane_freeway_complete.xodr')
        # town = None
        # xodr_path = None
        town = "3lane_freeway_long_modified"
        # town = "3lane_freeway_no_tree"
        sumo_cfg = os.path.join(current_path,
                                '../assets/3lane_freeway_complete')

        # create co-simulation scenario manager
        scenario_manager = \
            sim_api.CoScenarioManager(scenario_params,
                                      opt.apply_ml,
                                      opt.version,
                                    #   xodr_path=xodr_path,
                                      cav_world=cav_world,
                                      town = town,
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
        print("------------------=======================",pt_num)
        spt_idx = int(np.median([i for i in range(pt_num)]))
        spectator_vehicle = platoon_list[0].vehicle_manager_list[spt_idx].vehicle

        all_vm =  copy.copy(platoon_list[0].vehicle_manager_list)

        all_info = [defaultdict(list) for i in range(len(all_vm))]
        count = 0
        dt = scenario_params["world"]["fixed_delta_seconds"]
        max_dec = scenario_params["platoon_base"]["max_dece"]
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
                                                    carla.Location(z=200),
                                                    carla.Rotation(pitch=-90)))

            for platoon in platoon_list:
                if platoon.vehicle_manager_list:
                    platoon.update_information()
                    platoon.run_step()

            for i, single_cav in enumerate(single_cav_list):
                if single_cav.v2x_manager.in_platoon():
                    single_cav_list.pop(i)
                single_cav.update_info()
                control = single_cav.run_step()
                single_cav.vehicle.apply_control(control)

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
                for i in platoon.vehicle_manager_list:
                    print("platoon",i.v2x_manager.platooning_plugin.status)
                for i in single_cav_list:
                    print("single",i.v2x_manager.platooning_plugin.status)
            print("--->end")
            # if 30 >count >= 22: # 29 32.5
            #     # print(all_vm)
            #     for idx, vm in enumerate(all_vm):
            #         all_info[idx]["x"].append(vm.agent._ego_pos.location.x)
            #         all_info[idx]["y"].append(vm.agent._ego_pos.location.y)
            #         all_info[idx]["spd"].append(vm.agent._ego_speed/3.6)
            #         all_info[idx]["tgt_spd"].append(vm.target_speed/3.6)
            #         all_info[idx]["status"].append(vm.v2x_manager.platooning_plugin.status)
            #         # print(vm.collision_flag)
            count += 1*dt
            # if count == 29:
            #     df = pd.DataFrame(all_info)
            #     df.to_csv("veh_info_{}.csv".format(max_dec),index=False)
            #     break
                    

    finally:
        eval_manager.evaluate(veh_info=all_info)
        scenario_manager.close()

        for platoon in platoon_list:
            platoon.destroy()

        for v in single_cav_list:
            v.destroy()
