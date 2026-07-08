# -*- coding: utf-8 -*-
"""
Scenario testing:platoon split when encountering emergency in the
customized 3-lane freeway simplified map sorely with co-sim
"""


import os
import math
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
        xodr_path = os.path.join(current_path,
                                 '../assets/3lane_freeway_long/'
                                 '3lane_freeway_long.xodr')
        sumo_cfg = os.path.join(current_path,
                                '../assets/3lane_freeway_long')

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
        dt = scenario_params["world"]["fixed_delta_seconds"]
        max_dec = scenario_params["platoon_base"]["max_dece"]
        sim_duration = scenario_params.get("sim_duration", 30)
        carla_map = scenario_manager.carla_map
        while True:
            pt_num = len(platoon_list[0].vehicle_manager_list)
            # if pt_num == 0:
            #     spectator_vehicle = single_cav_list[0].vehicle
            # else:
                
            #     spt_idx = int(np.median([i for i in range(pt_num)]))

            #     spectator_vehicle = platoon_list[0].vehicle_manager_list[spt_idx].vehicle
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
            if sim_duration > 0 and count >= sim_duration:
                print(f"[Scenario] Reached sim_duration={sim_duration}s, stopping.")
                break

            if count >= 0:
                for idx, vm in enumerate(all_vm):
                    loc = vm.agent._ego_pos.location
                    wpt = carla_map.get_waypoint(loc)
                    in_platoon = vm.v2x_manager.in_platoon()
                    platoon_manager, platoon_index = \
                        vm.v2x_manager.get_platoon_manager() \
                        if in_platoon else (None, None)
                    front_vm, _ = vm.v2x_manager.get_platoon_front_rear()
                    vel = vm.vehicle.get_velocity()
                    actual_speed = math.hypot(vel.x, vel.y)
                    current_control = vm.vehicle.get_control()

                    all_info[idx]["carla_actor_id"].append(vm.vehicle.id)
                    all_info[idx]["platoon_id"].append(
                        platoon_manager.pmid if platoon_manager else '')
                    all_info[idx]["platoon_index"].append(
                        platoon_index if platoon_index is not None else '')
                    all_info[idx]["front_actor_id"].append(
                        front_vm.vehicle.id if front_vm else '')
                    all_info[idx]["front_status"].append(
                        front_vm.v2x_manager.get_platoon_status().name
                        if front_vm else '')
                    all_info[idx]["x"].append(loc.x)
                    all_info[idx]["y"].append(loc.y)
                    all_info[idx]["time"].append(round(count, 3))
                    all_info[idx]["lane_id"].append(wpt.lane_id)
                    all_info[idx]["road_id"].append(wpt.road_id)
                    all_info[idx]["spd"].append(actual_speed)
                    all_info[idx]["tgt_spd"].append(vm.target_speed / 3.6)
                    all_info[idx]["brake"].append(current_control.brake)
                    all_info[idx]["fsm"].append(
                        vm.v2x_manager.platooning_plugin.status.name)
                    all_info[idx]["status"].append(
                        vm.v2x_manager.platooning_plugin.status)
                    all_info[idx]["lane_choice"].append(vm.lane_choice)
                    all_info[idx]["used_lane_id"].append(vm.used_lane_id)
                    all_info[idx]["left_block"].append(vm.left_block)
                    all_info[idx]["right_block"].append(vm.right_block)
                    all_info[idx]["informed"].append(vm.informed)
                    all_info[idx]["debug_reason"].append(vm.debug_reason)
                    all_info[idx]["debug_dece_needed"].append(
                        vm.debug_dece_needed)
                    all_info[idx]["debug_status_before"].append(
                        vm.debug_status_before)
                    all_info[idx]["debug_status_after"].append(
                        vm.debug_status_after)
                    all_info[idx]["debug_front_actor_id"].append(
                        vm.debug_front_actor_id)
                    all_info[idx]["debug_front_status"].append(
                        vm.debug_front_status)
                    all_info[idx]["debug_selected_lane_id"].append(
                        vm.debug_selected_lane_id)
                    all_info[idx]["debug_finish_ref_lane"].append(
                        vm.debug_finish_ref_lane)
                    all_info[idx]["debug_ego_lane_id"].append(
                        vm.debug_ego_lane_id)
                    all_info[idx]["debug_ego_yaw"].append(vm.debug_ego_yaw)
                    all_info[idx]["debug_lane_change_time"].append(
                        vm.debug_lane_change_time)
                    all_info[idx]["debug_waiting_order_hold"].append(
                        vm.debug_waiting_order_hold)
                    all_info[idx]["debug_selected_front_actor_id"].append(
                        vm.debug_selected_front_actor_id)
                    all_info[idx]["debug_selected_front_speed"].append(
                        vm.debug_selected_front_speed)
                    all_info[idx]["debug_selected_front_gap"].append(
                        vm.debug_selected_front_gap)
                    all_info[idx]["debug_selected_front_lane_id"].append(
                        vm.debug_selected_front_lane_id)
                    all_info[idx]["debug_selected_front_is_platoon"].append(
                        vm.debug_selected_front_is_platoon)
                    all_info[idx]["debug_selected_front_source"].append(
                        vm.debug_selected_front_source)
                    all_info[idx]["debug_selected_front_exclude_platoon"].append(
                        vm.debug_selected_front_exclude_platoon)
                    all_info[idx]["debug_hazard_actor_id"].append(
                        vm.debug_hazard_actor_id)
                    all_info[idx]["debug_hazard_speed"].append(
                        vm.debug_hazard_speed)
                    all_info[idx]["debug_hazard_gap"].append(
                        vm.debug_hazard_gap)
                    all_info[idx]["debug_hazard_lane_id"].append(
                        vm.debug_hazard_lane_id)
                    all_info[idx]["debug_hazard_is_platoon"].append(
                        vm.debug_hazard_is_platoon)
                    all_info[idx]["debug_hazard_source"].append(
                        vm.debug_hazard_source)
                    all_info[idx]["debug_emergency_branch"].append(
                        vm.debug_emergency_branch)
                    all_info[idx]["debug_emergency_obstacle_x"].append(
                        vm.debug_emergency_obstacle_x)
                    all_info[idx]["debug_emergency_obstacle_y"].append(
                        vm.debug_emergency_obstacle_y)
                    all_info[idx]["debug_emergency_obstacle_speed"].append(
                        vm.debug_emergency_obstacle_speed)
                    all_info[idx]["debug_emergency_expected_dis"].append(
                        vm.debug_emergency_expected_dis)
                    all_info[idx]["debug_emergency_acc_raw"].append(
                        vm.debug_emergency_acc_raw)
                    all_info[idx]["debug_emergency_acc_final"].append(
                        vm.debug_emergency_acc_final)
                    all_info[idx]["debug_emergency_next_speed"].append(
                        vm.debug_emergency_next_speed)
                    all_info[idx]["debug_dynamic_hazard_source"].append(
                        vm.debug_dynamic_hazard_source)
                    all_info[idx]["debug_dynamic_hazard_x"].append(
                        vm.debug_dynamic_hazard_x)
                    all_info[idx]["debug_dynamic_hazard_gap"].append(
                        vm.debug_dynamic_hazard_gap)
                    all_info[idx]["debug_dynamic_dece_needed"].append(
                        vm.debug_dynamic_dece_needed)
                    all_info[idx]["debug_gfs_event_id"].append(
                        vm.debug_gfs_event_id)
                    all_info[idx]["debug_gfs_event_active"].append(
                        vm.debug_gfs_event_active)
                    all_info[idx]["debug_gfs_threshold"].append(
                        vm.debug_gfs_threshold)
                    all_info[idx]["debug_gfs_normalized_output"].append(
                        vm.debug_gfs_normalized_output)
                    all_info[idx]["debug_gfs_trigger_ttc"].append(
                        vm.debug_gfs_trigger_ttc)
                    all_info[idx]["debug_gfs_event_source"].append(
                        vm.debug_gfs_event_source)
                    all_info[idx]["debug_gfs_r_lon"].append(
                        vm.debug_gfs_r_lon)
                    all_info[idx]["debug_gfs_h_risk"].append(
                        vm.debug_gfs_h_risk)
                    all_info[idx]["debug_gfs_c_lon"].append(
                        vm.debug_gfs_c_lon)
                    all_info[idx]["debug_gfs_c_space"].append(
                        vm.debug_gfs_c_space)
                    all_info[idx]["debug_gfs_g_cap"].append(
                        vm.debug_gfs_g_cap)
                    all_info[idx]["debug_gfs_rule_set_id"].append(
                        vm.debug_gfs_rule_set_id)
                    all_info[idx]["debug_gfs_rule_activations_json"].append(
                        vm.debug_gfs_rule_activations_json)
                    all_info[idx]["debug_gfs_rule_contributions_json"].append(
                        vm.debug_gfs_rule_contributions_json)
                    all_info[idx]["debug_gfs_cost_active"].append(
                        vm.debug_gfs_cost_active)
                    all_info[idx]["debug_gfs_single_start_time"].append(
                        vm.debug_gfs_single_start_time)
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
