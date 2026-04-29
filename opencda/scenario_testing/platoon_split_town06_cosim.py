# -*- coding: utf-8 -*-
"""
Scenario testing: platoon split when encountering emergency in
CARLA Town06 with co-simulation.
"""

import os
import math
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


def _snap_small_value(value, epsilon):
    return 0.0 if abs(value) <= epsilon else value


def run_scenario(opt, scenario_params):
    lidar_hud = None
    eval_manager = None
    scenario_manager = None
    platoon_list = []
    single_cav_list = []
    all_info = None
    sumo_info = None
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

        # all_vm 收集所有需要记录的车辆（编队成员 + 初始单车）
        # 注意：运行时分裂出去的车会出现在 single_cav_list，
        # 但它们本身就是 platoon_list[0].vehicle_manager_list 的成员，
        # 所以这里只需要合并 platoon 初始成员 + 初始 single_cav_list 即可。
        all_vm = copy.copy(platoon_list[0].vehicle_manager_list) + copy.copy(single_cav_list)
        all_info = [defaultdict(list) for _ in range(len(all_vm))]

        # SUMO 车辆数据存储：key = carla_actor_id（整数），value = defaultdict(list)
        # 与 CAV 使用相同坐标系（CARLA world frame），car_actor_id 与 CARLA 中完全一致。
        sumo_info = {}  # {carla_actor_id: defaultdict(list)}

        # CARLA map，用于 get_waypoint 查询车道信息（CAV 和 SUMO 共用同一张地图）
        carla_map = scenario_manager.world.get_map()
        count = 0
        dt = scenario_params["world"]["fixed_delta_seconds"]
        sim_duration = scenario_params.get("sim_duration", 30)  # 默认30s后自动停止
        stop_speed_epsilon_ms = 0.25 / 3.6
        brake_epsilon = 1e-6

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
                platoon_list[0].vehicle_manager_list,
                left_side_only=scenario_params.get("lidar_hud_left_side_only", False),
                show_topdown=scenario_params.get("topdown_scene", False),
                topdown_range=scenario_params.get("topdown_range", 120.0),
            )

        while True:
            if sim_duration > 0 and count >= sim_duration:
                print(f"[Scenario] Reached sim_duration={sim_duration}s, stopping.")
                break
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

            # 实时打印所有CAV的FSM状态（每帧一次）
            status_parts = []
            for idx, vm in enumerate(platoon_list[0].vehicle_manager_list):
                s = vm.v2x_manager.platooning_plugin.status
                status_parts.append(f"  CAV{idx}(platoon): {s.name}")
            for idx, vm in enumerate(single_cav_list):
                s = vm.v2x_manager.platooning_plugin.status
                status_parts.append(f"  CAV{idx}(single): {s.name}")
            print(f"[FSM t={count:.2f}s]\n" + "\n".join(status_parts))

            if 30 > count >= 19:
                # --- CAV 车辆数据（编队成员 + 单车）---
                for idx, vm in enumerate(all_vm):
                    loc = vm.agent._ego_pos.location
                    wpt = carla_map.get_waypoint(loc)
                    in_platoon = vm.v2x_manager.in_platoon()
                    platoon_manager, platoon_index = \
                        vm.v2x_manager.get_platoon_manager() \
                        if in_platoon else (None, None)
                    front_vm, _ = vm.v2x_manager.get_platoon_front_rear()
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
                    vel = vm.vehicle.get_velocity()
                    actual_speed = math.hypot(vel.x, vel.y)
                    planner_target_speed = _snap_small_value(
                        vm.target_speed / 3.6, stop_speed_epsilon_ms)
                    all_info[idx]["spd"].append(
                        _snap_small_value(actual_speed, stop_speed_epsilon_ms))
                    all_info[idx]["spd_x"].append(vel.x)
                    all_info[idx]["spd_y"].append(vel.y)
                    all_info[idx]["tgt_spd"].append(planner_target_speed)
                    current_control = vm.vehicle.get_control()
                    all_info[idx]["brake"].append(
                        _snap_small_value(current_control.brake, brake_epsilon))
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

                # --- SUMO 车辆数据（通过 sumo2carla_ids 拿到 CARLA actor）---
                # sumo2carla_ids: {sumo_id(str): carla_actor_id(int)}
                # carla_actor_id 与 CARLA world 中完全一致，坐标系统一。
                for sumo_id, carla_actor_id in scenario_manager.sumo2carla_ids.items():
                    actor = scenario_manager.world.get_actor(carla_actor_id)
                    if actor is None:
                        continue
                    if carla_actor_id not in sumo_info:
                        sumo_info[carla_actor_id] = defaultdict(list)
                    loc = actor.get_location()
                    wpt = carla_map.get_waypoint(loc)
                    sumo_info[carla_actor_id]["sumo_id"].append(sumo_id)
                    sumo_info[carla_actor_id]["x"].append(loc.x)
                    sumo_info[carla_actor_id]["y"].append(loc.y)
                    sumo_info[carla_actor_id]["time"].append(round(count, 3))
                    sumo_info[carla_actor_id]["lane_id"].append(wpt.lane_id)
                    sumo_info[carla_actor_id]["road_id"].append(wpt.road_id)

            count += 1 * dt

    finally:
        if lidar_hud is not None:
            lidar_hud.destroy()
        if eval_manager is not None:
            eval_manager.evaluate(veh_info=all_info, sumo_veh_info=sumo_info)
        if scenario_manager is not None:
            scenario_manager.close()

        for platoon in platoon_list:
            platoon.destroy()

        for v in single_cav_list:
            v.destroy()
