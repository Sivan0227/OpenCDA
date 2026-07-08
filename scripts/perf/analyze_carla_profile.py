"""Analyze a CARLA/OpenCDA profile directory into bottleneck reports.

The profiler wrapper records raw cProfile data, stdout/stderr, and the
trajectory CSV path emitted by EvaluationManager.  This script turns those
artifacts into a repeatable inventory of per-tick, startup, evaluation, and
external runtime bottlenecks.
"""

import argparse
import csv
import json
import math
import pstats
import re
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]


CATEGORIES = [
    ("visual_hud", ["lidar_hud", "pygame"]),
    ("cosim_traci", ["cosim_api", "sumo_simulation", "traci"]),
    ("collision_conflict", ["collision_check", "collision_manager",
                            "check_collision"]),
    ("trajectory_spline", ["local_planner", "spline.py", "trace_route",
                            "global_route_planner"]),
    ("perception_sensing", ["perception_manager", "obstacle_vehicle",
                             "static_obstacle", "localization"]),
    ("map_route", ["map_manager", "map_utils", "dao.py", "get_topology"]),
    ("gfs_runtime", ["gfs", "_sync_gfs_state", "_build_gfs_snapshot",
                     "_start_gfs_event_if_needed"]),
    ("evaluation_storage", ["evaluate_manager", "savefig", "print_png",
                            "save_trajectory_csv", "matplotlib"]),
    ("control_actuation", ["pid_controller", "control_manager",
                            "vehicle_manager.py"]),
    ("scenario_loop", ["platoon_split_town06_cosim", "run_scenario",
                       "opencda.py"]),
    ("imports_startup", ["importlib", "_bootstrap", "<module>"]),
    ("socket_wait", ["socket", "_recvexact", "_sendexact", "_sendcmd",
                     "recv", "send"]),
]


PER_TICK_HINTS = [
    "run_step",
    "update_info",
    "tick",
    "render",
    "collision",
    "detect",
    "generate_path",
    "synchronize_vehicle",
    "retrieve_traffic_lights",
    "deactivate_mode",
]


STARTUP_HINTS = [
    "__init__",
    "<module>",
    "create_platoon_manager",
    "generate_lane_cross_info",
    "get_topology",
]


POST_RUN_HINTS = [
    "evaluate",
    "savefig",
    "save_trajectory_csv",
    "plot_cav_profiles",
    "localization_eval",
    "kinematics_eval",
    "platooning_eval",
    "print_png",
]


def _safe_read(path):
    if not path or not path.exists():
        return ""
    return path.read_text(encoding="utf-8", errors="replace")


def _safe_read_first(profile_dir, names):
    for name in names:
        text = _safe_read(profile_dir / name)
        if text:
            return text
    return ""


def _resolve_path(text):
    if not text:
        return None
    path = Path(text)
    if path.is_absolute():
        return path
    return REPO_ROOT / path


def _classify(filename, function):
    probe = (filename + " " + function).lower().replace("\\", "/")
    for category, needles in CATEGORIES:
        if any(needle.lower() in probe for needle in needles):
            return category
    if str(REPO_ROOT).lower().replace("\\", "/") in probe:
        return "other_repo"
    return "other_external"


def _stage(function, category, calls):
    probe = (function + " " + category).lower()
    if any(needle in probe for needle in POST_RUN_HINTS):
        return "post_run_eval_storage"
    if calls >= 100 or any(needle in probe for needle in PER_TICK_HINTS):
        return "per_tick_runtime"
    if calls <= 10 and any(needle in probe for needle in STARTUP_HINTS):
        return "startup_setup"
    return "other_runtime"


def _repo_relative(filename):
    try:
        path = Path(filename).resolve()
    except (OSError, RuntimeError):
        return filename
    try:
        return str(path.relative_to(REPO_ROOT))
    except ValueError:
        return str(path)


def _is_repo_file(filename):
    if filename.startswith("<") and filename.endswith(">"):
        return False
    try:
        Path(filename).resolve().relative_to(REPO_ROOT)
        return True
    except (OSError, RuntimeError, ValueError):
        return False


def _caller_weight(call_data):
    if isinstance(call_data, tuple):
        if len(call_data) >= 3:
            return float(call_data[2])
        if call_data:
            return float(call_data[0])
    try:
        return float(call_data)
    except (TypeError, ValueError):
        return 0.0


def _stats_rows(stats):
    rows = []
    for key, value in stats.stats.items():
        filename, line, function = key
        primitive_calls, total_calls, self_time, cumulative_time, _ = value
        if filename.startswith("<") and filename.endswith(">"):
            rel_file = filename
        else:
            rel_file = _repo_relative(filename)
        category = _classify(rel_file, function)
        stage = _stage(function, category, primitive_calls)
        rows.append({
            "file": rel_file,
            "line": line,
            "function": function,
            "primitive_calls": primitive_calls,
            "total_calls": total_calls,
            "self_time_sec": self_time,
            "cumulative_time_sec": cumulative_time,
            "self_ms_per_call": (
                self_time / primitive_calls * 1000.0
                if primitive_calls else 0.0),
            "cum_ms_per_call": (
                cumulative_time / primitive_calls * 1000.0
                if primitive_calls else 0.0),
            "category": category,
            "stage": stage,
        })
    return rows


def _attribute_external_self_time(stats, limit):
    attributions = {}
    source_cache = {}

    def add_attribution(repo_key, external_key, amount):
        filename, line, function = repo_key
        ext_filename, ext_line, ext_function = external_key
        rel_file = _repo_relative(filename)
        key = (rel_file, line, function)
        item = attributions.setdefault(key, {
            "file": rel_file,
            "line": line,
            "function": function,
            "category": _classify(rel_file, function),
            "external_self_time_sec": 0.0,
            "external_callers": {},
        })
        item["external_self_time_sec"] += amount
        ext_name = f"{_repo_relative(ext_filename)}:{ext_line}:{ext_function}"
        item["external_callers"][ext_name] = (
            item["external_callers"].get(ext_name, 0.0) + amount)

    def repo_sources(current_key, depth, seen):
        cache_key = (current_key, depth)
        if cache_key in source_cache:
            return source_cache[cache_key]
        if depth <= 0 or current_key in seen:
            return {}
        filename, _, _ = current_key
        if _is_repo_file(filename):
            return {current_key: 1.0}
        seen = seen | {current_key}
        callers = stats.stats.get(current_key, (0, 0, 0, 0, {}))[4]
        if not callers:
            source_cache[cache_key] = {}
            return {}
        weighted_callers = []
        total_weight = 0.0
        for caller_key, call_data in callers.items():
            weight = _caller_weight(call_data)
            if weight <= 0.0:
                weight = 1.0
            weighted_callers.append((caller_key, weight))
            total_weight += weight
        if total_weight <= 0.0:
            source_cache[cache_key] = {}
            return {}

        sources = {}
        for caller_key, weight in weighted_callers:
            share = weight / total_weight
            for repo_key, fraction in repo_sources(
                    caller_key, depth - 1, seen).items():
                sources[repo_key] = sources.get(repo_key, 0.0) + \
                    share * fraction
        source_cache[cache_key] = sources
        return sources

    external_candidates = []
    for key, value in stats.stats.items():
        filename, _, _ = key
        if _is_repo_file(filename):
            continue
        self_time = float(value[2])
        if self_time <= 0.0:
            continue
        external_candidates.append((self_time, key))
    external_candidates.sort(reverse=True)
    max_candidates = max(limit * 20, 500)
    for self_time, key in external_candidates[:max_candidates]:
        if self_time < 0.001:
            continue
        for repo_key, fraction in repo_sources(key, 8, set()).items():
            add_attribution(repo_key, key, self_time * fraction)

    rows = []
    for item in attributions.values():
        callers = sorted(
            item["external_callers"].items(),
            key=lambda value: value[1],
            reverse=True)
        rows.append({
            "file": item["file"],
            "line": item["line"],
            "function": item["function"],
            "category": item["category"],
            "external_self_time_sec": item["external_self_time_sec"],
            "top_external_sources": [
                {"source": source, "self_time_sec": value}
                for source, value in callers[:8]
            ],
        })
    rows.sort(key=lambda row: row["external_self_time_sec"], reverse=True)
    return rows[:limit]


def _sum_rows(rows, key, ticks):
    totals = {}
    for row in rows:
        bucket = row[key]
        item = totals.setdefault(bucket, {
            key: bucket,
            "self_time_sec": 0.0,
            "cumulative_time_sec": 0.0,
            "primitive_calls": 0,
            "function_count": 0,
        })
        item["self_time_sec"] += row["self_time_sec"]
        item["cumulative_time_sec"] += row["cumulative_time_sec"]
        item["primitive_calls"] += row["primitive_calls"]
        item["function_count"] += 1
    out = []
    for item in totals.values():
        item["self_ms_per_tick"] = (
            item["self_time_sec"] / ticks * 1000.0 if ticks else 0.0)
        out.append(item)
    out.sort(key=lambda value: value["self_time_sec"], reverse=True)
    return out


def _parse_stdout(stdout):
    payload = {
        "debug_line_counts": {
            "pid": len(re.findall(r"^\[PID\]", stdout, flags=re.MULTILINE)),
            "vehicle_manager": len(re.findall(
                r"^\[VM id=", stdout, flags=re.MULTILINE)),
            "apply": len(re.findall(
                r"^\[APPLY id=", stdout, flags=re.MULTILINE)),
            "fsm": len(re.findall(
                r"^\[FSM t=", stdout, flags=re.MULTILINE)),
            "lane_change_not_allowed": len(re.findall(
                r"lane change not allowed", stdout)),
        },
        "sumo_step_times": [
            float(value) for value in re.findall(
                r"^Step #([0-9.]+)", stdout, flags=re.MULTILINE)
        ],
        "trajectory_csv": "",
        "sim_duration_sec": None,
    }
    sim_match = re.search(r"\[Scenario\] Reached sim_duration=([0-9.]+)s",
                          stdout)
    if sim_match:
        payload["sim_duration_sec"] = float(sim_match.group(1))
    traj_match = re.search(
        r"\[EvalManager\] Trajectory CSV saved .+?\s([^\s]+trajectory\.csv)",
        stdout)
    if traj_match:
        payload["trajectory_csv"] = traj_match.group(1)
    return payload


def _parse_stderr(stderr):
    return {
        "sumo_emergency_braking": len(re.findall(
            r"performs emergency braking", stderr)),
        "sumo_teleport": len(re.findall(
            r"Teleporting vehicle|ends teleporting", stderr)),
        "sensor_scope": len(re.findall(
            r"sensor object went out of the scope", stderr)),
        "projection_warning": len(re.findall(
            r"Failed to create transformation|vgridshift", stderr)),
    }


def _parse_trajectory(path):
    resolved = _resolve_path(path)
    result = {
        "path": str(resolved) if resolved else "",
        "exists": bool(resolved and resolved.exists()),
        "rows": 0,
        "gfs_active_range_sec": None,
        "gfs_active_counts": {},
        "status_counts": {},
        "gfs_threshold_min_max": None,
        "gfs_normalized_output_min_max": None,
    }
    if not resolved or not resolved.exists():
        return result

    with resolved.open("r", encoding="utf-8", errors="replace",
                       newline="") as csv_file:
        rows = list(csv.DictReader(csv_file))
    active_times = []
    thresholds = []
    outputs = []
    for row in rows:
        active = row.get("debug_gfs_event_active", "")
        result["gfs_active_counts"][active] = (
            result["gfs_active_counts"].get(active, 0) + 1)
        status = row.get("status", "") or row.get("fsm", "")
        if status:
            result["status_counts"][status] = (
                result["status_counts"].get(status, 0) + 1)
        if str(active).lower() == "true":
            try:
                active_times.append(float(row.get("time") or 0.0))
            except ValueError:
                pass
            for key, target in [
                    ("debug_gfs_threshold", thresholds),
                    ("debug_gfs_normalized_output", outputs)]:
                try:
                    value = float(row.get(key) or "nan")
                except ValueError:
                    value = float("nan")
                if math.isfinite(value):
                    target.append(value)

    result["rows"] = len(rows)
    if active_times:
        result["gfs_active_range_sec"] = [min(active_times),
                                          max(active_times)]
    if thresholds:
        result["gfs_threshold_min_max"] = [min(thresholds), max(thresholds)]
    if outputs:
        result["gfs_normalized_output_min_max"] = [min(outputs),
                                                   max(outputs)]
    return result


def _write_csv(path, rows, fieldnames):
    with path.open("w", encoding="utf-8", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def analyze(profile_dir, fixed_dt, target_fps, limit):
    profile_dir = Path(profile_dir)
    if not profile_dir.is_absolute():
        profile_dir = REPO_ROOT / profile_dir
    stats_path = profile_dir / "profile.pstats"
    if not stats_path.exists():
        raise SystemExit(f"profile.pstats not found: {stats_path}")

    stats = pstats.Stats(str(stats_path))
    stdout = _safe_read_first(
        profile_dir, ["profile_stdout.log", "process.stdout.txt"])
    stderr = _safe_read_first(
        profile_dir, ["profile_stderr.log", "process.stderr.txt"])
    wrapper_summary = {}
    if (profile_dir / "profile_summary.json").exists():
        wrapper_summary = json.loads(
            (profile_dir / "profile_summary.json").read_text(
                encoding="utf-8"))

    stdout_info = _parse_stdout(stdout)
    stderr_info = _parse_stderr(stderr)
    sim_duration = stdout_info["sim_duration_sec"] or 0.0
    if not sim_duration:
        step_times = stdout_info["sumo_step_times"]
        if step_times:
            sim_duration = max(step_times)
    if not sim_duration:
        sim_duration = 40.0
    tick_count = int(round(sim_duration / fixed_dt)) if fixed_dt else 0
    elapsed = float(wrapper_summary.get("elapsed_sec", 0.0) or 0.0)

    rows = _stats_rows(stats)
    category_rows = _sum_rows(rows, "category", tick_count)
    stage_rows = _sum_rows(rows, "stage", tick_count)
    top_self = sorted(rows, key=lambda row: row["self_time_sec"],
                      reverse=True)[:limit]
    top_cumulative = sorted(rows, key=lambda row: row["cumulative_time_sec"],
                            reverse=True)[:limit]
    per_tick_rows = [row for row in rows if row["stage"] == "per_tick_runtime"]
    per_tick_top = sorted(per_tick_rows, key=lambda row: row["self_time_sec"],
                          reverse=True)[:limit]
    external_attribution = _attribute_external_self_time(stats, limit)

    trajectory = _parse_trajectory(stdout_info["trajectory_csv"])
    frame_budget_ms = 1000.0 / target_fps if target_fps else 0.0
    wall_ms_per_tick = elapsed / tick_count * 1000.0 if tick_count else 0.0
    payload = {
        "profile_dir": str(profile_dir),
        "stats_path": str(stats_path),
        "elapsed_sec": elapsed,
        "sim_duration_sec": sim_duration,
        "fixed_dt_sec": fixed_dt,
        "tick_count": tick_count,
        "target_fps": target_fps,
        "frame_budget_ms": frame_budget_ms,
        "effective_tick_fps": tick_count / elapsed if elapsed else 0.0,
        "wall_ms_per_tick": wall_ms_per_tick,
        "budget_gap_factor": (
            wall_ms_per_tick / frame_budget_ms
            if frame_budget_ms else 0.0),
        "stdout": stdout_info,
        "stderr_warning_counts": stderr_info,
        "trajectory": trajectory,
        "category_self_time": category_rows,
        "stage_self_time": stage_rows,
        "top_self_time": top_self,
        "top_cumulative_time": top_cumulative,
        "top_per_tick_self_time": per_tick_top,
        "external_self_time_attributed_to_repo_callers":
            external_attribution,
    }
    return payload


def write_outputs(profile_dir, payload):
    profile_dir = Path(profile_dir)
    if not profile_dir.is_absolute():
        profile_dir = REPO_ROOT / profile_dir
    json_path = profile_dir / "bottleneck_inventory.json"
    md_path = profile_dir / "bottleneck_inventory.md"
    category_csv = profile_dir / "bottleneck_category_self_time.csv"
    stage_csv = profile_dir / "bottleneck_stage_self_time.csv"
    function_csv = profile_dir / "bottleneck_function_inventory.csv"
    external_attr_csv = (
        profile_dir / "bottleneck_external_attribution.csv")

    json_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    _write_csv(category_csv, payload["category_self_time"],
               ["category", "self_time_sec", "cumulative_time_sec",
                "primitive_calls", "function_count", "self_ms_per_tick"])
    _write_csv(stage_csv, payload["stage_self_time"],
               ["stage", "self_time_sec", "cumulative_time_sec",
                "primitive_calls", "function_count", "self_ms_per_tick"])
    function_fields = [
        "category", "stage", "file", "line", "function", "primitive_calls",
        "total_calls", "self_time_sec", "cumulative_time_sec",
        "self_ms_per_call", "cum_ms_per_call",
    ]
    _write_csv(function_csv, payload["top_self_time"], function_fields)
    attribution_rows = []
    for row in payload["external_self_time_attributed_to_repo_callers"]:
        attribution_rows.append({
            "category": row["category"],
            "file": row["file"],
            "line": row["line"],
            "function": row["function"],
            "external_self_time_sec": row["external_self_time_sec"],
            "top_external_sources": json.dumps(
                row["top_external_sources"], ensure_ascii=False),
        })
    _write_csv(external_attr_csv, attribution_rows,
               ["category", "file", "line", "function",
                "external_self_time_sec", "top_external_sources"])

    lines = [
        "# CARLA Visual Profile Bottleneck Inventory",
        "",
        f"- profile_dir: `{payload['profile_dir']}`",
        f"- elapsed: {payload['elapsed_sec']:.3f}s",
        f"- simulation: {payload['sim_duration_sec']:.1f}s",
        f"- tick_count: {payload['tick_count']}",
        f"- effective tick FPS: {payload['effective_tick_fps']:.3f}",
        f"- wall ms/tick: {payload['wall_ms_per_tick']:.3f}",
        f"- 20 FPS budget: {payload['frame_budget_ms']:.3f} ms/tick",
        f"- budget gap factor: {payload['budget_gap_factor']:.2f}x",
        f"- GFS active range: "
        f"{payload['trajectory'].get('gfs_active_range_sec')}",
        f"- debug stdout lines: {payload['stdout']['debug_line_counts']}",
        "",
        "## Stage Self Time",
        "",
    ]
    for row in payload["stage_self_time"]:
        lines.append(
            f"- {row['stage']}: {row['self_time_sec']:.3f}s self, "
            f"{row['self_ms_per_tick']:.3f} ms/tick")

    lines.extend(["", "## Category Self Time", ""])
    for row in payload["category_self_time"]:
        lines.append(
            f"- {row['category']}: {row['self_time_sec']:.3f}s self, "
            f"{row['self_ms_per_tick']:.3f} ms/tick, "
            f"{row['primitive_calls']} calls")

    lines.extend(["", "## Top Per-Tick Self Time", ""])
    for index, row in enumerate(payload["top_per_tick_self_time"][:30], 1):
        lines.append(
            f"{index}. {row['self_time_sec']:.3f}s self, "
            f"{row['cumulative_time_sec']:.3f}s cum, "
            f"{row['primitive_calls']} calls, "
            f"`{row['file']}:{row['line']}:{row['function']}` "
            f"[{row['category']}]")

    lines.extend(["", "## External Self Time Attributed To Repo Callers", ""])
    for index, row in enumerate(
            payload["external_self_time_attributed_to_repo_callers"][:30], 1):
        sources = ", ".join(
            f"{source['source']}={source['self_time_sec']:.3f}s"
            for source in row["top_external_sources"][:3])
        lines.append(
            f"{index}. {row['external_self_time_sec']:.3f}s external self, "
            f"`{row['file']}:{row['line']}:{row['function']}` "
            f"[{row['category']}]; {sources}")

    lines.extend(["", "## Top Cumulative Time", ""])
    for index, row in enumerate(payload["top_cumulative_time"][:30], 1):
        lines.append(
            f"{index}. {row['cumulative_time_sec']:.3f}s cum, "
            f"{row['self_time_sec']:.3f}s self, "
            f"{row['primitive_calls']} calls, "
            f"`{row['file']}:{row['line']}:{row['function']}` "
            f"[{row['category']}]")

    lines.extend([
        "",
        "## Evidence Files",
        "",
        f"- `{json_path}`",
        f"- `{category_csv}`",
        f"- `{stage_csv}`",
        f"- `{function_csv}`",
        f"- `{external_attr_csv}`",
    ])
    md_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return {
        "json": json_path,
        "markdown": md_path,
        "category_csv": category_csv,
        "stage_csv": stage_csv,
        "function_csv": function_csv,
        "external_attribution_csv": external_attr_csv,
    }


def build_parser():
    parser = argparse.ArgumentParser(
        description="Analyze CARLA/OpenCDA profile artifacts.")
    parser.add_argument("profile_dir")
    parser.add_argument("--fixed-dt", type=float, default=0.1)
    parser.add_argument("--target-fps", type=float, default=20.0)
    parser.add_argument("--limit", type=int, default=120)
    return parser


def main():
    args = build_parser().parse_args()
    payload = analyze(args.profile_dir, args.fixed_dt, args.target_fps,
                      args.limit)
    outputs = write_outputs(args.profile_dir, payload)
    print(json.dumps({key: str(value) for key, value in outputs.items()},
                     indent=2))


if __name__ == "__main__":
    main()
