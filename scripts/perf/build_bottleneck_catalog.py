"""Build a non-HUD bottleneck catalog from existing profile artifacts.

The catalog is intentionally evidence-oriented: every row points back to the
profile/trace/synthetic files that justify the priority. It does not run CARLA.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional


DEFAULT_PROFILE_DIR = Path(
    "data_outputs/perf_profiles/"
    "carla_visual_platoon_split_town06_gfs_ttc2p5_nodebug_20fps_20260630_144254"
)
DEFAULT_TRACE_DIR = Path(
    "data_outputs/perf_profiles/"
    "carla_visual_platoon_split_town06_gfs_ttc2p5_componenttrace_20fps_20260630_152255"
)
DEFAULT_BASELINE_DIR = Path("data_outputs/perf_baseline/local_baseline_20fps")


def read_csv(path: Path) -> List[Dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def as_float(value: Any, default: float = 0.0) -> float:
    try:
        if value in (None, ""):
            return default
        return float(value)
    except (TypeError, ValueError):
        return default


def find_row(
        rows: Iterable[Dict[str, str]],
        *,
        file_contains: Optional[str] = None,
        line: Optional[str] = None,
        function: Optional[str] = None,
        category: Optional[str] = None,
) -> Optional[Dict[str, str]]:
    file_contains = file_contains.lower() if file_contains else None
    for row in rows:
        if category and row.get("category") != category:
            continue
        if function and row.get("function") != function:
            continue
        if line and row.get("line") != str(line):
            continue
        if file_contains:
            row_file = row.get("file", "").replace("/", "\\").lower()
            if file_contains.replace("/", "\\").lower() not in row_file:
                continue
        return row
    return None


def category_metric(rows: Iterable[Dict[str, str]], category: str) -> Dict[str, Any]:
    row = next((r for r in rows if r.get("category") == category), None)
    if not row:
        return {}
    return {
        "self_time_sec": as_float(row.get("self_time_sec")),
        "self_ms_per_tick": as_float(row.get("self_ms_per_tick")),
        "primitive_calls": int(as_float(row.get("primitive_calls"))),
    }


def synthetic_metric(rows: Iterable[Dict[str, Any]], name: str) -> Dict[str, Any]:
    row = next((r for r in rows if r.get("name") == name), None)
    if not row:
        return {}
    return {
        "mean_per_call_ms": as_float(row.get("mean_per_call_ms")),
        "median_per_call_ms": as_float(row.get("median_per_call_ms")),
        "unit": row.get("unit", ""),
        "notes": row.get("notes", ""),
    }


def external_metric(
        rows: Iterable[Dict[str, str]],
        file_contains: str,
        line: str,
        function: str,
) -> Dict[str, Any]:
    row = find_row(
        rows,
        file_contains=file_contains,
        line=line,
        function=function,
    )
    if not row:
        return {}
    sources: List[Dict[str, Any]] = []
    try:
        sources = json.loads(row.get("top_external_sources", "[]"))
    except json.JSONDecodeError:
        sources = []
    return {
        "external_self_time_sec": as_float(row.get("external_self_time_sec")),
        "top_external_sources": sources[:5],
    }


def function_metric(
        rows: Iterable[Dict[str, str]],
        file_contains: str,
        line: str,
        function: str,
) -> Dict[str, Any]:
    row = find_row(
        rows,
        file_contains=file_contains,
        line=line,
        function=function,
    )
    if not row:
        return {}
    return {
        "self_time_sec": as_float(row.get("self_time_sec")),
        "cumulative_time_sec": as_float(row.get("cumulative_time_sec")),
        "primitive_calls": int(as_float(row.get("primitive_calls"))),
        "total_calls": int(as_float(row.get("total_calls"))),
        "self_ms_per_call": as_float(row.get("self_ms_per_call")),
        "cum_ms_per_call": as_float(row.get("cum_ms_per_call")),
        "stage": row.get("stage", ""),
        "category": row.get("category", ""),
    }


def window_by_name(trace_summary: Dict[str, Any], name: str) -> Dict[str, Any]:
    return next(w for w in trace_summary["windows"] if w["window"] == name)


def fmt_ms(value: Any) -> str:
    if value in (None, ""):
        return ""
    return f"{as_float(value):.2f}"


def build_catalog(
        profile_dir: Path,
        trace_dir: Path,
        baseline_dir: Path,
) -> List[Dict[str, Any]]:
    category_rows = read_csv(profile_dir / "bottleneck_category_self_time.csv")
    function_rows = read_csv(profile_dir / "bottleneck_function_inventory.csv")
    external_rows = read_csv(profile_dir / "bottleneck_external_attribution.csv")
    trace_summary = read_json(trace_dir / "tick_trace_summary.json")
    synthetic_rows = read_json(baseline_dir / "baseline_results.json")["results"]

    all_ticks = window_by_name(trace_summary, "all_ticks")
    pre_gfs = window_by_name(trace_summary, "pre_gfs")
    gfs_active = window_by_name(trace_summary, "gfs_active")
    frame_budget_ms = as_float(trace_summary["frame_budget_ms"])
    tick_count = as_float(trace_summary.get("tick_count"), 1.0)

    def row(
            catalog_id: str,
            priority: str,
            scope: str,
            module: str,
            hotspot: str,
            current_metric: str,
            ms_per_tick: Optional[float],
            evidence: str,
            scaling_driver: str,
            source_refs: str,
            validation_gate: str,
            notes: str,
    ) -> Dict[str, Any]:
        gap = "" if ms_per_tick is None else max(0.0, ms_per_tick - frame_budget_ms)
        share = "" if ms_per_tick is None else (
            ms_per_tick / as_float(all_ticks["nonhud_ms"]["mean"]) * 100.0
        )
        return {
            "id": catalog_id,
            "priority": priority,
            "scope": scope,
            "module": module,
            "hotspot": hotspot,
            "current_metric": current_metric,
            "mean_ms_per_tick": "" if ms_per_tick is None else round(ms_per_tick, 3),
            "gap_vs_50ms_budget": "" if gap == "" else round(gap, 3),
            "share_of_nonhud_pct": "" if share == "" else round(share, 2),
            "scaling_driver": scaling_driver,
            "source_refs": source_refs,
            "evidence_artifacts": evidence,
            "validation_gate": validation_gate,
            "notes": notes,
        }

    collision_fn = function_metric(
        function_rows, "opencda\\core\\plan\\collision_check.py", "179",
        "collision_circle_check")
    collision_ext = external_metric(
        external_rows, "opencda\\core\\plan\\collision_check.py", "179",
        "collision_circle_check")
    generate_path = function_metric(
        function_rows, "opencda\\core\\plan\\local_planner_behavior.py", "218",
        "generate_path")
    perception = function_metric(
        function_rows, "opencda\\core\\sensing\\perception\\perception_manager.py",
        "569", "deactivate_mode")
    obstacle_vehicle = function_metric(
        function_rows, "opencda\\core\\sensing\\perception\\obstacle_vehicle.py",
        "171", "set_vehicle")
    cosim_tick = function_metric(
        function_rows, "opencda\\scenario_testing\\utils\\cosim_api.py", "154",
        "tick")
    sumo_speed_ext = external_metric(
        external_rows, "opencda\\core\\common\\misc.py", "236", "get_speed_sumo")
    sumo_speed_ms_per_tick = (
        sumo_speed_ext.get("external_self_time_sec", 0.0) * 1000.0 / tick_count
    )
    map_route = category_metric(category_rows, "map_route")
    gfs_runtime = category_metric(category_rows, "gfs_runtime")
    evaluation_storage = category_metric(category_rows, "evaluation_storage")

    catalog = [
        row(
            "baseline-gap-all",
            "P0",
            "online",
            "whole non-HUD runtime",
            "Non-HUD frame budget gap",
            (
                f"all_ticks non-HUD mean {all_ticks['nonhud_ms']['mean']:.2f}ms, "
                f"p95 {all_ticks['nonhud_ms']['p95']:.2f}ms"
            ),
            as_float(all_ticks["nonhud_ms"]["mean"]),
            "tick_trace_summary.json",
            "all runtime work",
            "component trace",
            "nonhud_ms.mean and p95 must approach 50ms budget",
            (
                f"Needs {all_ticks['nonhud_ms']['mean'] - frame_budget_ms:.2f}ms "
                "mean reduction before HUD is considered."
            ),
        ),
        row(
            "baseline-gap-pre-gfs",
            "P0",
            "online",
            "whole non-HUD runtime",
            "Pre-GFS frame budget gap",
            (
                f"pre_gfs non-HUD mean {pre_gfs['nonhud_ms']['mean']:.2f}ms, "
                f"GFS active count {pre_gfs['avg_gfs_active_count']:.1f}"
            ),
            as_float(pre_gfs["nonhud_ms"]["mean"]),
            "tick_trace_summary.json",
            "baseline OpenCDA tick path before split/GFS",
            "component trace",
            "pre_gfs nonhud_ms.mean must fall toward 50ms",
            "Proves the slowdown exists before GFS/split activates.",
        ),
        row(
            "agent-run",
            "P0",
            "online",
            "VehicleManager / BehaviorAgent",
            "Agent run decision path",
            (
                f"all mean {all_ticks['vm_run_agent_run_ms']['mean']:.2f}ms; "
                f"gfs_active mean {gfs_active['vm_run_agent_run_ms']['mean']:.2f}ms"
            ),
            as_float(all_ticks["vm_run_agent_run_ms"]["mean"]),
            "tick_trace_summary.json; platooning_agent_run_step_calltree.md",
            "CAV count, replanning frequency, lane-change/emergency branches",
            (
                "opencda/core/common/vehicle_manager.py:373; "
                "opencda/core/plan/behavior_agent.py:797"
            ),
            "agent_run_ms and calltree cumulative time must decrease",
            "This is an aggregate path; validate child reductions too.",
        ),
        row(
            "perception-wrapper",
            "P0",
            "online",
            "PerceptionManager / ObstacleVehicle",
            "Server-side actor snapshot and obstacle wrapper rebuild",
            (
                f"perception mean {all_ticks['vm_update_perception_ms']['mean']:.2f}ms; "
                f"ObstacleVehicle.set_vehicle {obstacle_vehicle.get('primitive_calls', 0)} calls"
            ),
            as_float(all_ticks["vm_update_perception_ms"]["mean"]),
            "tick_trace_summary.json; bottleneck_function_inventory.csv",
            "CAV count multiplied by visible actor count",
            (
                "opencda/core/sensing/perception/perception_manager.py:569; "
                "opencda/core/sensing/perception/obstacle_vehicle.py:171"
            ),
            "vm_update_perception_ms and ObstacleVehicle calls/time must decrease",
            (
                f"deactivate_mode cum {perception.get('cumulative_time_sec', 0):.3f}s; "
                "current pattern rebuilds obstacles per CAV."
            ),
        ),
        row(
            "collision-circle",
            "P0",
            "online",
            "collision/conflict",
            "collision_circle_check path-point x obstacle scan",
            (
                f"collision_circle_check cum {collision_fn.get('cumulative_time_sec', 0):.3f}s; "
                f"{collision_fn.get('primitive_calls', 0)} calls"
            ),
            as_float(all_ticks["vm_run_collision_check_ms"]["mean"]),
            "bottleneck_function_inventory.csv; bottleneck_external_attribution.csv; synthetic baseline",
            "obstacle count multiplied by path sample count",
            "opencda/core/plan/collision_check.py:179",
            "collision synthetic benchmarks and cProfile cumulative time must decrease",
            (
                f"External self {collision_ext.get('external_self_time_sec', 0):.3f}s; "
                "main sources are numpy.array and scipy.cdist."
            ),
        ),
        row(
            "cosim-traci",
            "P0",
            "online",
            "co-sim / TraCI",
            "SUMO/CARLA synchronization and socket waits",
            (
                f"cosim mean {all_ticks['cosim_ms']['mean']:.2f}ms; "
                f"cosim_api.tick cum {cosim_tick.get('cumulative_time_sec', 0):.3f}s"
            ),
            as_float(all_ticks["cosim_ms"]["mean"]),
            "tick_trace_summary.json; bottleneck_function_inventory.csv",
            "SUMO actor count and TraCI round trips",
            (
                "opencda/scenario_testing/utils/cosim_api.py:154; "
                "opencda/co_simulation/sumo_integration/sumo_simulation.py:499"
            ),
            "cosim_ms, socket_wait, and TraCI external attribution must decrease",
            "Includes simulationStep, actor sync, subscriptions, and world tick.",
        ),
        row(
            "sumo-speed-query",
            "P0",
            "online",
            "TraCI speed retrieval",
            "get_speed_sumo per-obstacle socket query",
            (
                f"external self {sumo_speed_ext.get('external_self_time_sec', 0):.3f}s "
                "from get_speed_sumo"
            ),
            sumo_speed_ms_per_tick,
            "bottleneck_external_attribution.csv",
            "SUMO-controlled visible actor count multiplied by CAV perception passes",
            "opencda/core/common/misc.py:236",
            "get_speed_sumo external self and socket recv/send time must decrease",
            "The function scans sumo2carla_ids then calls traci.vehicle.getSpeed.",
        ),
        row(
            "spline-generate-path",
            "P1",
            "online",
            "trajectory planning",
            "LocalPlanner.generate_path and Spline2D dense ds=0.1 sampling",
            (
                f"generate_path cum {generate_path.get('cumulative_time_sec', 0):.3f}s; "
                f"synth 300m {synthetic_metric(synthetic_rows, 'spline_course_300m_ds0p1').get('mean_per_call_ms', 0):.2f}ms"
            ),
            None,
            "platooning_agent_run_step_calltree.md; synthetic baseline",
            "path length / ds multiplied by replanning frequency",
            "opencda/core/plan/local_planner_behavior.py:218; opencda/core/plan/spline.py",
            "generate_path cumulative time and spline microbenchmarks must decrease",
            "Likely to become P0 after collision is reduced.",
        ),
        row(
            "map-route",
            "P1",
            "mixed",
            "map / route",
            "Lane/cross info and repeated map utilities",
            (
                f"map_route self {map_route.get('self_time_sec', 0):.3f}s; "
                f"{map_route.get('self_ms_per_tick', 0):.2f} self ms/tick in cProfile"
            ),
            as_float(map_route.get("self_ms_per_tick")),
            "bottleneck_category_self_time.csv; bottleneck_function_inventory.csv",
            "lane topology size, map query count, number of managers",
            "opencda/core/map/map_manager.py:267; opencda/core/map/map_utils.py:20",
            "map_route category and startup map functions must decrease",
            "Separate startup precompute cost from per-tick map query cost.",
        ),
        row(
            "block-check",
            "P1",
            "online",
            "VehicleManager / PlatooningBehaviorAgent",
            "left/right block checks",
            f"block_check mean {all_ticks['vm_run_block_check_ms']['mean']:.2f}ms",
            as_float(all_ticks["vm_run_block_check_ms"]["mean"]),
            "tick_trace_summary.json; platooning_agent_run_step_calltree.md",
            "obstacle count and lane-change branch frequency",
            "opencda/core/common/vehicle_manager.py:383; platoon_behavior_agent.py:3183",
            "vm_run_block_check_ms must decrease",
            "Some lane-cache work exists, but current trace still shows material cost.",
        ),
        row(
            "evaluation-storage",
            "P1",
            "offline",
            "evaluation / CSV",
            "Full-width trajectory.csv write",
            (
                f"evaluation_storage self {evaluation_storage.get('self_time_sec', 0):.3f}s; "
                f"synth full write {synthetic_metric(synthetic_rows, 'evaluate_manager_csv_write_full').get('mean_per_call_ms', 0):.2f}ms"
            ),
            None,
            "synthetic baseline; bottleneck_category_self_time.csv",
            "row count multiplied by wide debug/GFS fields",
            "opencda/scenario_testing/evaluations/evaluate_manager.py:63",
            "full CSV write benchmark and post-run wall time must decrease",
            "Keep full CSV write off the critical visual tick path.",
        ),
        row(
            "cost-parse",
            "P1",
            "offline",
            "evaluation / GFS training",
            "Full trajectory.csv parse before cost computation",
            (
                f"synth full parse {synthetic_metric(synthetic_rows, 'parse_case_artifact_full_csv').get('mean_per_call_ms', 0):.2f}ms; "
                f"in-memory cost {synthetic_metric(synthetic_rows, 'compute_episode_cost_cav_rows').get('mean_per_call_ms', 0):.2f}ms"
            ),
            None,
            "synthetic baseline",
            "CSV row count and CAV/HDV output volume",
            (
                "opencda/scenario_testing/evaluations/evaluate_manager.py:420; "
                "opencda/core/application/platooning/gfs/training/fitness.py:139"
            ),
            "full parse benchmark must decrease; in-memory cost should stay small",
            "The load/parse dominates over pure episode-cost arithmetic.",
        ),
        row(
            "gfs-runtime",
            "P2",
            "online",
            "GFS",
            "GFS feature/policy runtime",
            (
                f"gfs_runtime {gfs_runtime.get('self_ms_per_tick', 0):.3f} self ms/tick; "
                f"synth feature+policy {synthetic_metric(synthetic_rows, 'gfs_feature_policy_6veh').get('mean_per_call_ms', 0):.3f}ms"
            ),
            as_float(gfs_runtime.get("self_ms_per_tick")),
            "bottleneck_category_self_time.csv; synthetic baseline",
            "future model complexity and invocation frequency",
            "opencda/core/application/platooning/platoon_behavior_agent.py:365",
            "keep guard; rerun if GFS implementation changes",
            "Not the current bottleneck, but guard future inference changes.",
        ),
        row(
            "runtime-debug-stdout",
            "P2",
            "online",
            "logging",
            "Runtime debug stdout",
            "TTC=2.5 nodebug counts are all zero",
            None,
            "ttc2p5_baseline_summary.json",
            "debug line count and terminal IO",
            (
                "opencda/core/actuation/pid_controller.py; "
                "opencda/core/common/vehicle_manager.py"
            ),
            "stdout debug counts must stay zero in visual baselines",
            "A TTC=1.5 debug run showed thousands of debug lines, so keep it gated.",
        ),
    ]

    return catalog


def write_outputs(catalog: List[Dict[str, Any]], output_dir: Path) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    json_path = output_dir / "bottleneck_catalog_nonhud.json"
    csv_path = output_dir / "bottleneck_catalog_nonhud.csv"
    md_path = output_dir / "bottleneck_catalog_nonhud.md"

    json_path.write_text(
        json.dumps(catalog, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )

    fieldnames = list(catalog[0].keys())
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(catalog)

    lines = [
        "# Non-HUD Bottleneck Catalog",
        "",
        "Generated from existing TTC=2.5 visual CARLA artifacts. HUD/topdown ",
        "rendering is excluded from prioritization.",
        "",
        "| priority | id | scope | hotspot | metric | scaling driver |",
        "|---|---|---|---|---|---|",
    ]
    for item in catalog:
        lines.append(
            "| {priority} | `{id}` | {scope} | {hotspot} | {metric} | {driver} |".format(
                priority=item["priority"],
                id=item["id"],
                scope=item["scope"],
                hotspot=str(item["hotspot"]).replace("|", "/"),
                metric=str(item["current_metric"]).replace("|", "/"),
                driver=str(item["scaling_driver"]).replace("|", "/"),
            )
        )
    lines.extend([
        "",
        "## Validation Gates",
        "",
        "| id | validation gate | evidence artifacts |",
        "|---|---|---|",
    ])
    for item in catalog:
        lines.append(
            "| `{id}` | {gate} | {artifacts} |".format(
                id=item["id"],
                gate=str(item["validation_gate"]).replace("|", "/"),
                artifacts=str(item["evidence_artifacts"]).replace("|", "/"),
            )
        )
    md_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--profile-dir", type=Path, default=DEFAULT_PROFILE_DIR)
    parser.add_argument("--trace-dir", type=Path, default=DEFAULT_TRACE_DIR)
    parser.add_argument("--baseline-dir", type=Path, default=DEFAULT_BASELINE_DIR)
    parser.add_argument("--output-dir", type=Path, default=None)
    args = parser.parse_args()

    output_dir = args.output_dir or args.profile_dir
    catalog = build_catalog(args.profile_dir, args.trace_dir, args.baseline_dir)
    write_outputs(catalog, output_dir)
    print(f"Wrote {len(catalog)} non-HUD bottleneck catalog rows to {output_dir}")


if __name__ == "__main__":
    main()
