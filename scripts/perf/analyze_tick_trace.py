#!/usr/bin/env python3
"""Summarize OpenCDA per-tick stage traces."""

import argparse
import csv
import json
import statistics
from pathlib import Path


STAGES = [
    "wall_ms",
    "nonhud_ms",
    "cosim_ms",
    "cosim_sumo_tick_ms",
    "cosim_sumo_to_carla_ms",
    "cosim_sumo_to_carla_spawn_ms",
    "cosim_sumo_to_carla_destroy_ms",
    "cosim_sumo_to_carla_update_ms",
    "cosim_carla_world_tick_ms",
    "cosim_actor_scan_ms",
    "cosim_carla_to_sumo_ms",
    "cosim_traffic_light_ms",
    "cosim_cav_world_update_ms",
    "camera_ms",
    "platoon_ms",
    "single_cav_ms",
    "split_ms",
    "data_collection_ms",
    "unattributed_ms",
    "hud_ms",
    "vm_component_total_ms",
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
]

COMPONENT_STAGES = [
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
]


INT_FIELDS = {
    "tick_index",
    "platoon_vm_count",
    "single_cav_count",
    "sumo_actor_count",
    "gfs_active_count",
    "cosim_sumo_to_carla_spawn_count",
    "cosim_sumo_to_carla_destroy_count",
    "cosim_sumo_to_carla_update_count",
}


def _percentile(values, fraction):
    if not values:
        return 0.0
    ordered = sorted(values)
    idx = (len(ordered) - 1) * fraction
    low = int(idx)
    high = min(low + 1, len(ordered) - 1)
    weight = idx - low
    return ordered[low] * (1.0 - weight) + ordered[high] * weight


def _load_trace(path):
    rows = []
    with path.open(newline="", encoding="utf-8") as trace_file:
        for raw in csv.DictReader(trace_file):
            row = {}
            for key, value in raw.items():
                if key == "status_names":
                    row[key] = value
                elif key in INT_FIELDS:
                    row[key] = int(float(value)) if value else 0
                else:
                    row[key] = float(value) if value else 0.0
            row["nonhud_ms"] = max(row.get("wall_ms", 0.0) -
                                   row.get("hud_ms", 0.0), 0.0)
            rows.append(row)
    return rows


def _summarize_window(name, rows):
    summary = {
        "window": name,
        "ticks": len(rows),
        "sim_start": rows[0]["sim_time_sec"] if rows else None,
        "sim_end": rows[-1]["sim_time_sec"] if rows else None,
    }
    for stage in STAGES:
        values = [row.get(stage, 0.0) for row in rows]
        summary[stage] = {
            "mean": statistics.mean(values) if values else 0.0,
            "median": statistics.median(values) if values else 0.0,
            "p95": _percentile(values, 0.95),
            "max": max(values) if values else 0.0,
            "sum": sum(values),
        }
    summary["avg_gfs_active_count"] = (
        statistics.mean([row["gfs_active_count"] for row in rows])
        if rows else 0.0)
    summary["avg_sumo_actor_count"] = (
        statistics.mean([row["sumo_actor_count"] for row in rows])
        if rows else 0.0)
    return summary


def analyze(trace_csv, target_fps):
    trace_csv = Path(trace_csv)
    rows = _load_trace(trace_csv)
    active_times = [
        row["sim_time_sec"] for row in rows
        if row.get("gfs_active_count", 0) > 0
    ]
    first_active = min(active_times) if active_times else None
    last_active = max(active_times) if active_times else None

    pre_rows = [
        row for row in rows
        if first_active is None or row["sim_time_sec"] < first_active
    ]
    active_rows = [
        row for row in rows
        if row.get("gfs_active_count", 0) > 0
    ]
    post_rows = [
        row for row in rows
        if last_active is not None and row["sim_time_sec"] > last_active
    ]
    windows = [
        _summarize_window("pre_gfs", pre_rows),
        _summarize_window("gfs_active", active_rows),
        _summarize_window("post_gfs", post_rows),
        _summarize_window("all_ticks", rows),
    ]
    return {
        "trace_csv": str(trace_csv),
        "tick_count": len(rows),
        "target_fps": target_fps,
        "frame_budget_ms": 1000.0 / target_fps if target_fps else 0.0,
        "first_gfs_active_sec": first_active,
        "last_gfs_active_sec": last_active,
        "windows": windows,
    }


def _write_markdown(path, summary):
    lines = [
        "# Tick Trace Window Summary",
        "",
        "HUD is recorded only for accounting; non-HUD columns exclude "
        "`hud_ms`.",
        "",
        f"- trace rows: `{summary['tick_count']}`",
        f"- target FPS: `{summary['target_fps']}`",
        f"- frame budget: `{summary['frame_budget_ms']:.2f}ms`",
        "- GFS active window by trace: "
        f"`{summary['first_gfs_active_sec']}` to "
        f"`{summary['last_gfs_active_sec']}` sec",
        "",
        "| window | ticks | sim range | non-HUD mean | non-HUD p95 | "
        "wall mean | cosim mean | platoon mean | data collection mean | "
        "avg SUMO actors |",
        "|---|---:|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for window in summary["windows"]:
        sim_range = ""
        if window["sim_start"] is not None:
            sim_range = f"{window['sim_start']} - {window['sim_end']}"
        lines.append(
            f"| {window['window']} | {window['ticks']} | {sim_range} | "
            f"{window['nonhud_ms']['mean']:.2f} | "
            f"{window['nonhud_ms']['p95']:.2f} | "
            f"{window['wall_ms']['mean']:.2f} | "
            f"{window['cosim_ms']['mean']:.2f} | "
            f"{window['platoon_ms']['mean']:.2f} | "
            f"{window['data_collection_ms']['mean']:.2f} | "
            f"{window['avg_sumo_actor_count']:.1f} |")
    lines.extend([
        "",
        "## Stage Totals Excluding HUD",
        "",
        "| stage | total ms | mean ms/tick |",
        "|---|---:|---:|",
    ])
    all_ticks = summary["windows"][-1]
    for stage in [
            "cosim_ms",
            "camera_ms",
            "platoon_ms",
            "single_cav_ms",
            "split_ms",
            "data_collection_ms",
            "unattributed_ms",
    ]:
        lines.append(
            f"| {stage} | {all_ticks[stage]['sum']:.2f} | "
            f"{all_ticks[stage]['mean']:.2f} |")
    if any(all_ticks.get(stage, {}).get("sum", 0.0) > 0.0
           for stage in COMPONENT_STAGES):
        lines.extend([
            "",
            "## VehicleManager Component Totals",
            "",
            "| component | total ms | mean ms/tick |",
            "|---|---:|---:|",
        ])
        for stage in sorted(
                COMPONENT_STAGES,
                key=lambda item: all_ticks[item]["sum"],
                reverse=True):
            lines.append(
                f"| {stage} | {all_ticks[stage]['sum']:.2f} | "
                f"{all_ticks[stage]['mean']:.2f} |")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(
        description="Summarize OpenCDA per-tick stage traces.")
    parser.add_argument("trace_csv", help="Path to tick_trace.csv")
    parser.add_argument("--target-fps", type=float, default=20.0)
    parser.add_argument("--output-dir", default="",
                        help="Output directory. Defaults to trace CSV parent.")
    args = parser.parse_args()

    trace_csv = Path(args.trace_csv)
    output_dir = Path(args.output_dir) if args.output_dir else trace_csv.parent
    output_dir.mkdir(parents=True, exist_ok=True)

    summary = analyze(trace_csv, args.target_fps)
    json_path = output_dir / "tick_trace_summary.json"
    markdown_path = output_dir / "tick_trace_summary.md"
    json_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    _write_markdown(markdown_path, summary)

    print(json.dumps({
        "json": str(json_path),
        "markdown": str(markdown_path),
        "tick_count": summary["tick_count"],
        "first_gfs_active_sec": summary["first_gfs_active_sec"],
        "last_gfs_active_sec": summary["last_gfs_active_sec"],
    }, indent=2))


if __name__ == "__main__":
    main()
