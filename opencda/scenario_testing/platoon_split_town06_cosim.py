# -*- coding: utf-8 -*-
"""
Scenario testing: platoon split when encountering emergency in
CARLA Town06 with co-simulation.
"""

import os
import math
import json
import csv
import time
import random
import shutil
import hashlib
import xml.etree.ElementTree as ET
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

RUNTIME_DEBUG = os.environ.get(
    "OPENCDA_RUNTIME_DEBUG", "").lower() in {"1", "true", "yes", "on"}
FLOW_0_L2_BASE_DEPART_POS = 20.0
FLOW_0_L2_DEPART_POS_JITTER = 10.0
TOWN06_SUMO_BASENAME = "Town06_split"
TOWN06_BASE_SUMO_SPEED_MS = 13.89

def _snap_small_value(value, epsilon):
    return 0.0 if abs(value) <= epsilon else value


def _finalize_sumo_waypoints(sumo_info, carla_map):
    if not sumo_info:
        return
    for info in sumo_info.values():
        pending_locations = info.pop("_waypoint_locations", None)
        if not pending_locations:
            continue
        lane_ids = info["lane_id"]
        road_ids = info["road_id"]
        for x, y, z in pending_locations:
            wpt = carla_map.get_waypoint(carla.Location(x=x, y=y, z=z))
            lane_ids.append(wpt.lane_id)
            road_ids.append(wpt.road_id)


def _active_sumo_vehicle_ids():
    try:
        import traci
        return list(traci.vehicle.getIDList())
    except Exception:
        return []


def _disable_training_visualization(scenario_params):
    _disable_hud_visualization(scenario_params)
    scenario_params["camera_mode"] = "top"
    _disable_debug_sensor_visualization(scenario_params)


def _disable_hud_visualization(scenario_params):
    scenario_params["lidar_hud"] = False
    scenario_params["topdown_scene"] = False


def _disable_debug_sensor_visualization(scenario_params):
    platoon_list = scenario_params.get("scenario", {}).get(
        "platoon_list", [])
    for platoon in platoon_list:
        for member in platoon.get("members", []):
            perception = member.get("perception", {})
            camera = perception.get("camera")
            if camera is not None:
                camera["visualize"] = 0
                camera["num"] = 0
                camera["positions"] = []
            lidar = perception.get("lidar")
            if lidar is not None:
                lidar["visualize"] = False


def _flow_0_l2_depart_pos(info):
    """Return deterministic case-level perturbation around the 20 m base."""

    values = [str(info.get(field, "")) for field in (
        "case_id", "sample_id", "current_idx", "seed")]
    if not any(values):
        return FLOW_0_L2_BASE_DEPART_POS
    key = "|".join(values)
    rng = random.Random(key)
    offset = rng.uniform(
        -FLOW_0_L2_DEPART_POS_JITTER,
        FLOW_0_L2_DEPART_POS_JITTER)
    return FLOW_0_L2_BASE_DEPART_POS + offset


def _set_or_disable_flow(root, flow_id, vehs_per_hour):
    flow = root.find(f'.//flow[@id = "{flow_id}"]')
    if flow is None:
        return None
    if float(vehs_per_hour) <= 0.0:
        # SUMO rejects zero repetition rates for <flow>. Use an empty
        # zero-length interval at t=0 so later explicit vehicles such as
        # stop_v(depart=0) are still loaded in departure-time order.
        flow.set("begin", "0.00")
        flow.set("end", "0.00")
        flow.set("vehsPerHour", "1.00")
        return flow
    flow.set("vehsPerHour", str(vehs_per_hour))
    return flow


def _apply_background_flow_speed(root, info):
    speed_kmh = info.get("speed_kmh", None)
    if speed_kmh in (None, ""):
        return
    try:
        speed_ms = float(speed_kmh) / 3.6
    except (TypeError, ValueError):
        return
    if speed_ms <= 0.0:
        return

    speed_text = f"{speed_ms:.2f}"
    speed_factor = speed_ms / TOWN06_BASE_SUMO_SPEED_MS
    for type_id in ("DEFAULT_VEHTYPE", "vType_0"):
        vehicle_type = root.find(f'.//vType[@id = "{type_id}"]')
        if vehicle_type is None:
            continue
        vehicle_type.set("maxSpeed", speed_text)
        vehicle_type.set("speedFactor", f"normc({speed_factor:.3f},0.00)")

    for flow in root.findall(".//flow"):
        flow.set("departSpeed", speed_text)


def _apply_stop_until_override(root, info):
    stop_elem = root.find('.//vehicle[@id = "stop_v"]/stop')
    if stop_elem is None:
        return
    stop_until = info.get("obstacle_stop_until", None)
    extra_time = info.get("obstacle_stop_extra_time", 0.0)
    try:
        if stop_until is not None:
            stop_elem.set("until", f"{float(stop_until):.2f}")
        elif extra_time:
            base_until = float(stop_elem.get("until", "0"))
            stop_elem.set("until", f"{base_until + float(extra_time):.2f}")
    except (TypeError, ValueError):
        return


def _safe_path_token(value, fallback="case"):
    value = str(value or fallback)
    safe = [
        char if char.isalnum() or char in ("_", "-") else "_"
        for char in value
    ]
    token = "".join(safe).strip("_")
    return token or fallback


def _short_sumo_case_base(output_tag):
    token = _safe_path_token(output_tag)
    digest = hashlib.sha1(token.encode("utf-8")).hexdigest()[:10]
    prefix = token[:48].strip("_") or "case"
    return f"{TOWN06_SUMO_BASENAME}_{prefix}_{digest}"


def _write_case_sumo_cfg(sumo_dir, base_name, route_name):
    cfg_path = os.path.join(sumo_dir, base_name + ".sumocfg")
    cfg_text = (
        "<?xml version='1.0' encoding='UTF-8'?>\n"
        "<configuration>\n"
        "  <input>\n"
        f"    <net-file value=\"{TOWN06_SUMO_BASENAME}.net.xml\"/>\n"
        f"    <route-files value=\"{route_name}\"/>\n"
        "  </input>\n"
        "  <num-clients value=\"1\"/>\n"
        "</configuration>\n"
    )
    with open(cfg_path, "w", encoding="utf-8") as cfg_file:
        cfg_file.write(cfg_text)
    return cfg_path


def _apply_town06_flow_override(current_path, label_tpl, info):
    asset_dir = os.path.abspath(
        os.path.join(current_path, "../assets/Town06_split"))
    main_flow = float(label_tpl[3])
    ramp_flow = float(label_tpl[4])
    route_template = "Town06_split_zero_flow.rou.xml" \
        if max(main_flow, ramp_flow) <= 0.0 \
        else "Town06_split_nonzero_flow.rou.xml"
    route_template_path = os.path.join(asset_dir, route_template)
    doc = ET.parse(route_template_path)
    root = doc.getroot()
    _apply_stop_until_override(root, info)
    _apply_background_flow_speed(root, info)

    if max(main_flow, ramp_flow) > 0.0:
        main_flow_ids = [
            "flow_0_l2",
            "flow_0_l3",
            "flow_0_l4",
            "flow_0_l5",
            "flow_0_l6",
        ]
        for flow_id in main_flow_ids:
            flow = _set_or_disable_flow(root, flow_id, main_flow)
            if flow is not None and flow_id == "flow_0_l2":
                flow.set(
                    "departPos", f"{_flow_0_l2_depart_pos(info):.2f}")
        _set_or_disable_flow(root, "flow_1", ramp_flow)

    repo_root = os.path.abspath(os.path.join(current_path, "../.."))
    output_tag = info.get("output_tag") or info.get("current_idx") or \
        info.get("case_id") or "case"
    case_base = _short_sumo_case_base(output_tag)
    sumo_dir = os.path.join(repo_root, "data_outputs", "gfs",
                            "sumo_cases", case_base)
    os.makedirs(sumo_dir, exist_ok=True)

    net_src = os.path.join(asset_dir, TOWN06_SUMO_BASENAME + ".net.xml")
    net_dst = os.path.join(sumo_dir, TOWN06_SUMO_BASENAME + ".net.xml")
    if not os.path.isfile(net_dst):
        shutil.copyfile(net_src, net_dst)

    route_name = case_base + ".rou.xml"
    route_path = os.path.join(sumo_dir, route_name)
    doc.write(route_path, encoding="UTF-8", xml_declaration=True)
    _write_case_sumo_cfg(sumo_dir, case_base, route_name)
    return sumo_dir


def _apply_gfs_training_overrides(scenario_params, current_path):
    info_path = os.environ.get("OPENCDA_DATA_COLLECT_INFO_PATH", "").strip()
    if info_path:
        info_path = os.path.abspath(info_path)
    else:
        info_path = os.path.abspath(
            os.path.join(current_path, "../../data_collect_info.json"))
    if not os.path.exists(info_path):
        return None
    with open(info_path, "r", encoding="utf-8-sig") as json_file:
        info = json.load(json_file)
    if info.get("scenario") != "platoon_split_town06_cosim":
        return None

    label_tpl = info.get("label_name", [])
    if label_tpl:
        scenario_params["scenario"]["platoon_list"][0]["members"] = \
            scenario_params["scenario"]["platoon_list"][0]["members"][
                :label_tpl[5]]
        scenario_params["vehicle_base"]["safety_manager"][
            "emergency_detector"]["ttc_thresh"] = label_tpl[1]
        scenario_params["platoon_base"]["ttc_threshold"] = label_tpl[1]
        scenario_params["platoon_base"]["accept_dece"] = label_tpl[2]
        scenario_params["platoon_base"]["emgc_lc_time"] = label_tpl[6]
        sumo_dir = _apply_town06_flow_override(
            current_path, label_tpl, info)
    else:
        sumo_dir = None

    speed_kmh = info.get("speed_kmh", None)
    if speed_kmh not in (None, ""):
        speed_kmh = float(speed_kmh)
        scenario_params["vehicle_base"]["behavior"]["max_speed"] = speed_kmh
        scenario_params["vehicle_base"]["behavior"]["speed_lim_dist"] = 0.0
        scenario_params["vehicle_base"]["behavior"]["tailgate_speed"] = \
            speed_kmh + 10.0
        scenario_params["platoon_base"]["target_speed_kmh"] = speed_kmh

    if info.get("seed", None) not in (None, ""):
        scenario_params["sumo"]["seed"] = int(info["seed"])

    scenario_params["current_time"] = info.get(
        "output_tag", scenario_params.get("current_time"))
    scenario_params["sim_duration"] = max(float(info.get(
        "sim_duration", scenario_params.get("sim_duration", 40))), 40.0)
    scenario_params["data_collection_start_time"] = float(info.get(
        "data_collection_start_time",
        scenario_params.get("data_collection_start_time", 17.0)))
    scenario_params["data_collection_end_time"] = float(info.get(
        "data_collection_end_time",
        scenario_params.get("data_collection_end_time", 35.0)))
    scenario_params["sumo"]["gui"] = bool(info.get("force_sumo_gui", False))
    disable_hud = info.get("disable_hud", False) or \
        info.get("disable_lidar_hud", False) or \
        os.environ.get("OPENCDA_DISABLE_HUD", "").lower() in \
        {"1", "true", "yes", "on"}
    if disable_hud:
        _disable_hud_visualization(scenario_params)
    if info.get("disable_debug_sensors", False) or \
            os.environ.get(
            "OPENCDA_DISABLE_DEBUG_SENSORS", "").lower() in \
            {"1", "true", "yes", "on"}:
        _disable_debug_sensor_visualization(scenario_params)

    strategy_name = info.get("comparison_strategy", None)
    if strategy_name:
        scenario_params["platoon_base"]["comparison_strategy"] = strategy_name
    strategy_overrides = info.get("strategy_overrides", {}) or {}
    for key in [
            "accept_dece",
            "dec_algo",
            "gfs_enabled",
            "force_no_lane_change",
            "force_full_dissolution",
            "gfs_output_min",
            "gfs_output_max",
            "gfs_event_duration",
            "gfs_gap_eta",
            "gfs_dynamic_rolling_enabled",
            "gfs_roll_period",
            "gfs_initial_threshold_override",
            "fsm_dynamic_switch_enabled",
            "fsm_dynamic_switch_cooldown",
            "fsm_dynamic_decel_hysteresis",
            "fsm_dynamic_abort_lane_change_enabled",
            "fsm_lane_change_abort_offset",
            "fsm_lane_change_commit_offset",
            "fsm_waiting_direction_confirm_time",
            "fsm_waiting_direction_switch_margin",
            "fsm_committed_lc_replan_enabled",
            "fsm_committed_lc_min_time",
            "fsm_committed_lc_time_step",
            "cacc_emergency_dece",
            "centralized_collision_avoidance",
    ]:
        if key in strategy_overrides:
            scenario_params["platoon_base"][key] = strategy_overrides[key]

    gfs_params = info.get("gfs_params", {}) or {}
    if gfs_params:
        policy_params = gfs_params.get("gfs_policy", gfs_params)
        scenario_params["platoon_base"]["gfs_policy"] = policy_params
        if "gfs_gap_eta" in gfs_params:
            scenario_params["platoon_base"]["gfs_gap_eta"] = \
                gfs_params["gfs_gap_eta"]
        elif "eta" in policy_params:
            scenario_params["platoon_base"]["gfs_gap_eta"] = \
                policy_params["eta"]
        output_range = gfs_params.get(
            "output_range", policy_params.get("output_range", {}))
        if "minimum" in output_range:
            scenario_params["platoon_base"]["gfs_output_min"] = \
                output_range["minimum"]
        if "maximum" in output_range:
            scenario_params["platoon_base"]["gfs_output_max"] = \
                output_range["maximum"]
    return {
        "info": info,
        "sumo_dir": sumo_dir,
    }


def run_scenario(opt, scenario_params):
    lidar_hud = None
    eval_manager = None
    scenario_manager = None
    platoon_list = []
    single_cav_list = []
    all_info = None
    sumo_info = None
    training_context = None
    trace_path = os.environ.get("OPENCDA_TICK_TRACE_PATH", "").strip()
    trace_rows = [] if trace_path else None
    trace_fieldnames = [
        "tick_index",
        "sim_time_sec",
        "wall_ms",
        "cosim_ms",
        "cosim_sumo_tick_ms",
        "cosim_sumo_to_carla_ms",
        "cosim_sumo_to_carla_spawn_ms",
        "cosim_sumo_to_carla_destroy_ms",
        "cosim_sumo_to_carla_update_ms",
        "cosim_sumo_to_carla_spawn_count",
        "cosim_sumo_to_carla_destroy_count",
        "cosim_sumo_to_carla_update_count",
        "cosim_carla_world_tick_ms",
        "cosim_actor_scan_ms",
        "cosim_carla_to_sumo_ms",
        "cosim_traffic_light_ms",
        "cosim_cav_world_update_ms",
        "camera_ms",
        "platoon_ms",
        "single_cav_ms",
        "split_ms",
        "hud_ms",
        "data_collection_ms",
        "data_collection_snapshot_ms",
        "data_collection_cav_ms",
        "data_collection_sumo_ms",
        "unattributed_ms",
        "platoon_vm_count",
        "single_cav_count",
        "sumo_actor_count",
        "gfs_active_count",
        "status_names",
        "vm_update_localize_ms",
        "vm_update_localizer_read_ms",
        "vm_update_perception_ms",
        "vm_update_perception_sub_actor_snapshot_ms",
        "vm_update_perception_sub_range_filter_ms",
        "vm_update_perception_sub_data_dump_filter_ms",
        "vm_update_perception_sub_lidar_precompute_ms",
        "vm_update_perception_sub_obstacle_build_ms",
        "vm_update_perception_sub_camera_visualize_ms",
        "vm_update_perception_sub_lidar_visualize_ms",
        "vm_update_perception_sub_traffic_light_ms",
        "vm_update_perception_sub_traffic_waypoint_ms",
        "vm_update_perception_sub_traffic_info_snapshot_ms",
        "vm_update_perception_sub_traffic_active_lookup_ms",
        "vm_update_perception_sub_traffic_state_wrap_ms",
        "vm_update_map_update_ms",
        "vm_update_safety_input_ms",
        "vm_update_safety_ms",
        "vm_update_v2x_ms",
        "vm_update_agent_update_ms",
        "vm_update_controller_update_ms",
        "vm_run_map_step_ms",
        "vm_run_agent_run_ms",
        "vm_run_agent_sub_prepare_ms",
        "vm_run_agent_sub_gfs_sync_ms",
        "vm_run_agent_sub_gfs_event_ms",
        "vm_run_agent_sub_gfs_snapshot_ms",
        "vm_run_agent_sub_emergency_fsm_ms",
        "vm_run_agent_sub_front_select_ms",
        "vm_run_agent_sub_front_scan_ms",
        "vm_run_agent_sub_lane_cache_ms",
        "vm_run_agent_sub_lane_feasible_ms",
        "vm_run_agent_sub_emergency_decel_ms",
        "vm_run_agent_sub_branch_emergency_changing_ms",
        "vm_run_agent_sub_emergency_changing_behavior_set_destination_ms",
        "vm_run_agent_sub_emergency_changing_behavior_collision_manager_ms",
        "vm_run_agent_sub_emergency_changing_behavior_lane_change_mgmt_ms",
        "vm_run_agent_sub_emergency_changing_behavior_intersection_ms",
        "vm_run_agent_sub_emergency_changing_behavior_lane_permission_ms",
        "vm_run_agent_sub_emergency_changing_behavior_traffic_light_ms",
        "vm_run_agent_sub_emergency_changing_behavior_generate_path_ms",
        "vm_run_agent_sub_emergency_changing_local_path_buffer_filter_ms",
        "vm_run_agent_sub_emergency_changing_local_path_setup_ms",
        "vm_run_agent_sub_emergency_changing_local_path_history_nodes_ms",
        "vm_run_agent_sub_emergency_changing_local_path_waypoint_nodes_ms",
        "vm_run_agent_sub_emergency_changing_local_path_spline_init_ms",
        "vm_run_agent_sub_emergency_changing_local_path_spline_calc_ms",
        "vm_run_agent_sub_emergency_changing_local_path_mask_tolist_ms",
        "vm_run_agent_sub_emergency_changing_behavior_primary_collision_ms",
        "vm_run_agent_sub_emergency_changing_behavior_overtake_ms",
        "vm_run_agent_sub_emergency_changing_behavior_local_planner_ms",
        "vm_run_agent_sub_branch_emergency_decelerating_ms",
        "vm_run_agent_sub_branch_leading_super_ms",
        "vm_run_agent_sub_branch_maintaining_ms",
        "vm_run_agent_sub_branch_open_gap_ms",
        "vm_run_agent_sub_branch_single_ms",
        "vm_run_agent_sub_single_super_run_step_ms",
        "vm_run_agent_sub_single_behavior_set_destination_ms",
        "vm_run_agent_sub_single_behavior_collision_manager_ms",
        "vm_run_agent_sub_single_behavior_lane_change_mgmt_ms",
        "vm_run_agent_sub_single_behavior_intersection_ms",
        "vm_run_agent_sub_single_behavior_lane_permission_ms",
        "vm_run_agent_sub_single_behavior_traffic_light_ms",
        "vm_run_agent_sub_single_behavior_generate_path_ms",
        "vm_run_agent_sub_single_local_path_buffer_filter_ms",
        "vm_run_agent_sub_single_local_path_setup_ms",
        "vm_run_agent_sub_single_local_path_history_nodes_ms",
        "vm_run_agent_sub_single_local_path_waypoint_nodes_ms",
        "vm_run_agent_sub_single_local_path_spline_init_ms",
        "vm_run_agent_sub_single_local_path_spline_calc_ms",
        "vm_run_agent_sub_single_local_path_mask_tolist_ms",
        "vm_run_agent_sub_single_behavior_primary_collision_ms",
        "vm_run_agent_sub_single_behavior_overtake_ms",
        "vm_run_agent_sub_single_behavior_local_planner_ms",
        "vm_run_agent_sub_idm_deceleration_ms",
        "vm_run_agent_sub_idm_front_context_ms",
        "vm_run_agent_sub_idm_find_front_ms",
        "vm_run_agent_sub_idm_stopped_find_front_ms",
        "vm_run_agent_sub_idm_stopped_gap_ms",
        "vm_run_agent_sub_idm_stopped_hold_ms",
        "vm_run_agent_sub_idm_single_front_calc_ms",
        "vm_run_agent_sub_idm_follow_front_calc_ms",
        "vm_run_agent_sub_idm_follow_maintaining_ms",
        "vm_run_agent_sub_idm_super_run_step_ms",
        "vm_run_agent_sub_idm_trajectory_build_ms",
        "vm_run_agent_sub_idm_trajectory_planner_ms",
        "vm_run_agent_sub_behavior_set_destination_ms",
        "vm_run_agent_sub_behavior_collision_manager_ms",
        "vm_run_agent_sub_behavior_lane_change_mgmt_ms",
        "vm_run_agent_sub_behavior_intersection_ms",
        "vm_run_agent_sub_behavior_lane_permission_ms",
        "vm_run_agent_sub_behavior_traffic_light_ms",
        "vm_run_agent_sub_behavior_generate_path_ms",
        "vm_run_agent_sub_local_path_buffer_filter_ms",
        "vm_run_agent_sub_local_path_setup_ms",
        "vm_run_agent_sub_local_path_history_nodes_ms",
        "vm_run_agent_sub_local_path_waypoint_nodes_ms",
        "vm_run_agent_sub_local_path_spline_init_ms",
        "vm_run_agent_sub_local_path_spline_calc_ms",
        "vm_run_agent_sub_local_path_mask_tolist_ms",
        "vm_run_agent_sub_behavior_primary_collision_ms",
        "vm_run_agent_sub_behavior_overtake_ms",
        "vm_run_agent_sub_behavior_local_planner_ms",
        "vm_run_block_check_ms",
        "vm_run_collision_check_ms",
        "vm_run_controller_run_ms",
        "vm_run_data_dump_ms",
        "vm_component_total_ms",
    ]
    try:
        cav_world = CavWorld(opt.apply_ml)

        current_path = os.path.dirname(os.path.realpath(__file__))
        scenario_params = add_current_time(scenario_params)
        training_context = _apply_gfs_training_overrides(
            scenario_params, current_path)

        # Town06 is a built-in CARLA map; load by name, no xodr needed.
        town = "Town06"
        sumo_cfg = None
        if training_context:
            sumo_cfg = training_context.get("sumo_dir")
        if not sumo_cfg:
            sumo_cfg = os.path.join(current_path, '../assets/Town06_split')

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
        data_collection_start_time = scenario_params.get(
            "data_collection_start_time", 17.0)
        data_collection_end_time = scenario_params.get(
            "data_collection_end_time", 35.0)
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
            trace_enabled = trace_rows is not None
            tick_wall_start = time.perf_counter() if trace_enabled else 0.0
            cosim_ms = 0.0
            camera_ms = 0.0
            platoon_ms = 0.0
            single_cav_ms = 0.0
            split_ms = 0.0
            hud_ms = 0.0
            data_collection_ms = 0.0
            data_collection_snapshot_ms = 0.0
            data_collection_cav_ms = 0.0
            data_collection_sumo_ms = 0.0
            pt_num = len(platoon_list[0].vehicle_manager_list)
            if pt_num > 0:
                spt_idx = int(np.median([i for i in range(pt_num)]))
                spectator_vehicle = \
                    platoon_list[0].vehicle_manager_list[spt_idx].vehicle
            # follow_vehicle is intentionally NOT updated here —
            # it stays locked to the original tail vehicle.

            stage_start = time.perf_counter() if trace_enabled else 0.0
            scenario_manager.tick()
            if trace_enabled:
                cosim_ms = (time.perf_counter() - stage_start) * 1000.0

            stage_start = time.perf_counter() if trace_enabled else 0.0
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
            if trace_enabled:
                camera_ms = (time.perf_counter() - stage_start) * 1000.0

            stage_start = time.perf_counter() if trace_enabled else 0.0
            for platoon in platoon_list:
                if platoon.vehicle_manager_list:
                    platoon.update_information()
                    platoon.run_step()
            if trace_enabled:
                platoon_ms = (time.perf_counter() - stage_start) * 1000.0

            stage_start = time.perf_counter() if trace_enabled else 0.0
            for i, single_cav in enumerate(single_cav_list):
                if single_cav.v2x_manager.in_platoon():
                    single_cav_list.pop(i)
                single_cav.update_info()
                control = single_cav.run_step()
                single_cav.vehicle.apply_control(control)
            if trace_enabled:
                single_cav_ms = (time.perf_counter() - stage_start) * 1000.0

            stage_start = time.perf_counter() if trace_enabled else 0.0
            for platoon in platoon_list:
                if platoon.split_vehicle_manager_list:
                    for i in sorted(platoon.split_vehicle_manager_list,
                                    key=lambda x: x[0], reverse=True):
                        single_cav_list.append(i[1])
                        platoon.del_member(i[1], i[0])
                        i[1].v2x_manager.set_platoon_status(FSM.SINGLE)
                    platoon.split_vehicle_manager_list = []
            if trace_enabled:
                split_ms = (time.perf_counter() - stage_start) * 1000.0

            if lidar_hud is not None:
                stage_start = time.perf_counter() if trace_enabled else 0.0
                active_set = {
                    vm.vehicle
                    for vm in platoon_list[0].vehicle_manager_list
                }
                lidar_hud.render(active_set)
                if trace_enabled:
                    hud_ms = (time.perf_counter() - stage_start) * 1000.0

            if RUNTIME_DEBUG:
                status_parts = []
                for idx, vm in enumerate(platoon_list[0].vehicle_manager_list):
                    s = vm.v2x_manager.platooning_plugin.status
                    status_parts.append(f"  CAV{idx}(platoon): {s.name}")
                for idx, vm in enumerate(single_cav_list):
                    s = vm.v2x_manager.platooning_plugin.status
                    status_parts.append(f"  CAV{idx}(single): {s.name}")
                print(f"[FSM t={count:.2f}s]\n" + "\n".join(status_parts))

            stage_start = time.perf_counter() if trace_enabled else 0.0
            if data_collection_end_time > count >= data_collection_start_time:
                data_stage_start = time.perf_counter() if trace_enabled else 0.0
                # --- CAV 车辆数据（编队成员 + 单车）---
                for idx, vm in enumerate(all_vm):
                    loc = vm.agent._ego_pos.location
                    wpt = vm.agent.get_cached_waypoint(loc)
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
                    if hasattr(vm.localizer, "get_ego_velocity"):
                        vel = vm.localizer.get_ego_velocity()
                    else:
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
                if trace_enabled:
                    data_collection_cav_ms = (
                        time.perf_counter() - data_stage_start) * 1000.0

                # --- SUMO 车辆数据（通过 sumo2carla_ids 拿到 CARLA actor）---
                # sumo2carla_ids: {sumo_id(str): carla_actor_id(int)}
                # carla_actor_id 与 CARLA world 中完全一致，坐标系统一。
                data_stage_start = time.perf_counter() if trace_enabled else 0.0
                for sumo_id, carla_actor_id in scenario_manager.sumo2carla_ids.items():
                    actor = scenario_manager._carla_actor_cache.get(
                        carla_actor_id)
                    if actor is None:
                        actor = scenario_manager.world.get_actor(
                            carla_actor_id)
                    if actor is None:
                        continue
                    if carla_actor_id not in sumo_info:
                        sumo_info[carla_actor_id] = defaultdict(list)
                    loc = actor.get_location()
                    yaw = actor.get_transform().rotation.yaw
                    sumo_info[carla_actor_id]["sumo_id"].append(sumo_id)
                    sumo_info[carla_actor_id]["x"].append(loc.x)
                    sumo_info[carla_actor_id]["y"].append(loc.y)
                    sumo_info[carla_actor_id]["time"].append(round(count, 3))
                    sumo_info[carla_actor_id]["yaw"].append(yaw)
                    sumo_info[carla_actor_id]["_waypoint_locations"].append(
                        (loc.x, loc.y, loc.z))
                mapped_sumo_ids = set(scenario_manager.sumo2carla_ids)
                cav_sumo_ids = set(scenario_manager.carla2sumo_ids.values())
                for sumo_id in _active_sumo_vehicle_ids():
                    if sumo_id in mapped_sumo_ids or sumo_id in cav_sumo_ids:
                        continue
                    try:
                        scenario_manager.sumo.subscribe(sumo_id)
                        sumo_actor = scenario_manager.sumo.get_actor(sumo_id)
                    except Exception:
                        continue
                    transform = sim_api.BridgeHelper.get_carla_transform(
                        sumo_actor.transform, sumo_actor.extent)
                    loc = transform.location
                    info_key = f"sumo:{sumo_id}"
                    if info_key not in sumo_info:
                        sumo_info[info_key] = defaultdict(list)
                    sumo_info[info_key]["sumo_id"].append(sumo_id)
                    sumo_info[info_key]["x"].append(loc.x)
                    sumo_info[info_key]["y"].append(loc.y)
                    sumo_info[info_key]["time"].append(round(count, 3))
                    sumo_info[info_key]["yaw"].append(transform.rotation.yaw)
                    sumo_info[info_key]["_waypoint_locations"].append(
                        (loc.x, loc.y, loc.z))
                if trace_enabled:
                    data_collection_sumo_ms = (
                        time.perf_counter() - data_stage_start) * 1000.0
            if trace_enabled:
                data_collection_ms = (
                    time.perf_counter() - stage_start) * 1000.0
                wall_ms = (time.perf_counter() - tick_wall_start) * 1000.0
                known_ms = (
                    cosim_ms + camera_ms + platoon_ms + single_cav_ms +
                    split_ms + hud_ms + data_collection_ms)
                status_names = [
                    vm.v2x_manager.platooning_plugin.status.name
                    for vm in all_vm
                ]
                vm_component = defaultdict(float)
                for vm in all_vm:
                    for key, value in getattr(
                            vm, "perf_last_update", {}).items():
                        vm_component[f"vm_update_{key}"] += float(value)
                    for key, value in getattr(
                            vm, "perf_last_run", {}).items():
                        vm_component[f"vm_run_{key}"] += float(value)
                vm_component_total_ms = sum(
                    value for key, value in vm_component.items()
                    if not key.startswith("vm_run_agent_sub_")
                    and not key.startswith(
                        "vm_update_perception_sub_"))
                cosim_component = getattr(
                    scenario_manager, "perf_last_tick", {})
                trace_row = {
                    "tick_index": len(trace_rows),
                    "sim_time_sec": round(count, 3),
                    "wall_ms": wall_ms,
                    "cosim_ms": cosim_ms,
                    "cosim_sumo_tick_ms": cosim_component.get(
                        "sumo_tick_ms", 0.0),
                    "cosim_sumo_to_carla_ms": cosim_component.get(
                        "sumo_to_carla_ms", 0.0),
                    "cosim_sumo_to_carla_spawn_ms": cosim_component.get(
                        "sumo_to_carla_spawn_ms", 0.0),
                    "cosim_sumo_to_carla_destroy_ms": cosim_component.get(
                        "sumo_to_carla_destroy_ms", 0.0),
                    "cosim_sumo_to_carla_update_ms": cosim_component.get(
                        "sumo_to_carla_update_ms", 0.0),
                    "cosim_sumo_to_carla_spawn_count": cosim_component.get(
                        "sumo_to_carla_spawn_count", 0),
                    "cosim_sumo_to_carla_destroy_count": cosim_component.get(
                        "sumo_to_carla_destroy_count", 0),
                    "cosim_sumo_to_carla_update_count": cosim_component.get(
                        "sumo_to_carla_update_count", 0),
                    "cosim_carla_world_tick_ms": cosim_component.get(
                        "carla_world_tick_ms", 0.0),
                    "cosim_actor_scan_ms": cosim_component.get(
                        "actor_scan_ms", 0.0),
                    "cosim_carla_to_sumo_ms": cosim_component.get(
                        "carla_to_sumo_ms", 0.0),
                    "cosim_traffic_light_ms": cosim_component.get(
                        "traffic_light_ms", 0.0),
                    "cosim_cav_world_update_ms": cosim_component.get(
                        "cav_world_update_ms", 0.0),
                    "camera_ms": camera_ms,
                    "platoon_ms": platoon_ms,
                    "single_cav_ms": single_cav_ms,
                    "split_ms": split_ms,
                    "hud_ms": hud_ms,
                    "data_collection_ms": data_collection_ms,
                    "data_collection_snapshot_ms":
                        data_collection_snapshot_ms,
                    "data_collection_cav_ms": data_collection_cav_ms,
                    "data_collection_sumo_ms": data_collection_sumo_ms,
                    "unattributed_ms": max(wall_ms - known_ms, 0.0),
                    "platoon_vm_count": len(
                        platoon_list[0].vehicle_manager_list),
                    "single_cav_count": len(single_cav_list),
                    "sumo_actor_count": len(scenario_manager.sumo2carla_ids),
                    "gfs_active_count": sum(
                        1 for vm in all_vm
                        if getattr(vm, "debug_gfs_event_active", False)),
                    "status_names": ";".join(status_names),
                    "vm_component_total_ms": vm_component_total_ms,
                }
                for fieldname in trace_fieldnames:
                    if fieldname.startswith("vm_update_") or \
                            fieldname.startswith("vm_run_"):
                        trace_row[fieldname] = vm_component.get(fieldname, 0.0)
                trace_rows.append(trace_row)

            count += 1 * dt

    finally:
        if trace_rows is not None and trace_path:
            trace_path = os.path.abspath(trace_path)
            trace_dir = os.path.dirname(trace_path)
            if trace_dir:
                os.makedirs(trace_dir, exist_ok=True)
            with open(trace_path, "w", encoding="utf-8",
                      newline="") as trace_file:
                writer = csv.DictWriter(
                    trace_file, fieldnames=trace_fieldnames)
                writer.writeheader()
                writer.writerows(trace_rows)
        if lidar_hud is not None:
            lidar_hud.destroy()
        if eval_manager is not None:
            _finalize_sumo_waypoints(sumo_info, carla_map)
            eval_manager.evaluate(veh_info=all_info, sumo_veh_info=sumo_info)
        if scenario_manager is not None:
            scenario_manager.close()

        for platoon in platoon_list:
            platoon.destroy()

        for v in single_cav_list:
            v.destroy()
