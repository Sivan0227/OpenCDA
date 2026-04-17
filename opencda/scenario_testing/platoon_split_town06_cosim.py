# -*- coding: utf-8 -*-
"""
Scenario testing: platoon split when encountering emergency in
CARLA Town06 with co-simulation.
"""

import os
import numpy as np
import carla
import copy
from collections import defaultdict

import opencda.scenario_testing.utils.cosim_api as sim_api
from opencda.core.common.cav_world import CavWorld
from opencda.scenario_testing.evaluations.evaluate_manager import \
    EvaluationManager
from opencda.scenario_testing.utils.yaml_utils import add_current_time
from opencda.core.application.platooning.fsm import FSM
from opencda.scenario_testing.utils.lidar_hud import LidarHUD


def run_scenario(opt, scenario_params):
    try:
        scenario_params = add_current_time(scenario_params)
        cav_world = CavWorld(opt.apply_ml)

        current_path = os.path.dirname(os.path.realpath(__file__))

        # Town06 is a built-in CARLA map; load by name, no xodr needed.
        town = "Town06"
        sumo_cfg = os.path.join(current_path,
                                '../assets/Town06_split')

        scenario_manager = \
            sim_api.CoScenarioManager(scenario_params,
                                      opt.apply_ml,
                                      opt.version,
                                      cav_world=cav_world,
                                      town=town,
                                      sumo_file_parent_path=sumo_cfg)

        # Spawn positions are defined explicitly in yaml; no map_helper needed.
        platoon_list = \
            scenario_manager.create_platoon_manager(
                map_helper=None,
                data_dump=False)

        single_cav_list = \
            scenario_manager.create_vehicle_manager(application=['platooning'],
                                                    map_helper=None)

        eval_manager = \
            EvaluationManager(scenario_manager.cav_world,
                              script_name='platoon_split_town06_cosim',
                              current_time=scenario_params['current_time'])

        spectator = scenario_manager.world.get_spectator()
        pt_num = len(platoon_list[0].vehicle_manager_list)
        spt_idx = int(np.median([i for i in range(pt_num)]))
        spectator_vehicle = platoon_list[0].vehicle_manager_list[spt_idx].vehicle

        all_vm = copy.copy(platoon_list[0].vehicle_manager_list)
        all_info = [defaultdict(list) for _ in range(len(all_vm))]
        count = 0
        dt = scenario_params["world"]["fixed_delta_seconds"]
        max_dec = scenario_params["platoon_base"]["max_dece"]

        # Camera mode: 'top' = overhead view, 'follow' = 3rd person behind last vehicle
        camera_mode = scenario_params.get("camera_mode", "top")

        # Lock follow-cam to the tail vehicle at startup so platoon splits
        # never cause the camera to jump to a different vehicle.
        follow_vehicle = platoon_list[0].vehicle_manager_list[-1].vehicle
        # Smoothed yaw for follow-cam (exponential moving average).
        # Alpha controls how quickly the camera turns: lower = smoother.
        # At ~0.02 the camera ignores brief lane-change steering and only
        # follows the road's long-term curvature.
        CAM_YAW_ALPHA = 0.02
        _cam_yaw_smooth = follow_vehicle.get_transform().rotation.yaw

        # Lidar HUD overlay (toggle via yaml: lidar_hud: true/false)
        lidar_hud = None
        if scenario_params.get("lidar_hud", False):
            lidar_hud = LidarHUD(
                scenario_manager.world,
                platoon_list[0].vehicle_manager_list
            )

        while True:
            pt_num = len(platoon_list[0].vehicle_manager_list)
            if pt_num > 0:
                spt_idx = int(np.median([i for i in range(pt_num)]))
                spectator_vehicle = \
                    platoon_list[0].vehicle_manager_list[spt_idx].vehicle
            # follow_vehicle is intentionally NOT updated here —
            # it stays locked to the original tail vehicle.

            scenario_manager.tick()

            transform = spectator_vehicle.get_transform()
            if camera_mode == "follow":
                last_transform = follow_vehicle.get_transform()
                raw_yaw = last_transform.rotation.yaw

                # Shortest-path angular difference to avoid wrap-around jumps
                diff = (raw_yaw - _cam_yaw_smooth + 180) % 360 - 180
                _cam_yaw_smooth += CAM_YAW_ALPHA * diff

                yaw_rad = np.deg2rad(_cam_yaw_smooth)
                offset_back = 20.0
                offset_up   = 20.0
                cam_x = last_transform.location.x - offset_back * np.cos(yaw_rad)
                cam_y = last_transform.location.y - offset_back * np.sin(yaw_rad)
                cam_z = last_transform.location.z + offset_up
                spectator.set_transform(carla.Transform(
                    carla.Location(x=cam_x, y=cam_y, z=cam_z),
                    carla.Rotation(pitch=-23, yaw=_cam_yaw_smooth)))
            else:
                spectator.set_transform(carla.Transform(
                    transform.location + carla.Location(z=200),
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
                    for i in sorted(platoon.split_vehicle_manager_list,
                                    key=lambda x: x[0], reverse=True):
                        single_cav_list.append(i[1])
                        platoon.del_member(i[1], i[0])
                        i[1].v2x_manager.set_platoon_status(FSM.SINGLE)
                    platoon.split_vehicle_manager_list = []

            if lidar_hud is not None:
                active_set = {
                    vm.vehicle
                    for vm in platoon_list[0].vehicle_manager_list
                }
                lidar_hud.render(active_set)

            if 30 > count >= 22:
                for idx, vm in enumerate(all_vm):
                    all_info[idx]["x"].append(vm.agent._ego_pos.location.x)
                    all_info[idx]["y"].append(vm.agent._ego_pos.location.y)
                    all_info[idx]["spd"].append(vm.agent._ego_speed / 3.6)
                    all_info[idx]["tgt_spd"].append(vm.target_speed / 3.6)
                    all_info[idx]["status"].append(
                        vm.v2x_manager.platooning_plugin.status)

            count += 1 * dt

    finally:
        if lidar_hud is not None:
            lidar_hud.destroy()
        eval_manager.evaluate(veh_info=all_info)
        scenario_manager.close()

        for platoon in platoon_list:
            platoon.destroy()

        for v in single_cav_list:
            v.destroy()
