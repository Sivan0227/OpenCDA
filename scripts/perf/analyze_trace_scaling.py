#!/usr/bin/env python3
"""Analyze non-HUD trace scaling against actor count.

This script consumes an existing tick_trace.csv. It does not run CARLA.
The analysis is intentionally conservative: correlations are reported as
scaling risk evidence, not as causal proof.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from pathlib import Path
from typing import Any, Dict, Iterable, List, Sequence


DEFAULT_TRACE_CSV = Path(
    "data_outputs/perf_profiles/"
    "carla_visual_platoon_split_town06_gfs_ttc2p5_componenttrace_20fps_20260630_152255/"
    "tick_trace.csv"
)
DEFAULT_OUTPUT_DIR = Path(
    "data_outputs/perf_profiles/"
    "carla_visual_platoon_split_town06_gfs_ttc2p5_nodebug_20fps_20260630_144254"
)

INT_FIELDS = {
    "tick_index",
    "platoon_vm_count",
    "single_cav_count",
    "sumo_actor_count",
    "gfs_active_count",
}

SCALING_STAGES = [
    "nonhud_ms",
    "cosim_ms",
    "platoon_ms",
    "single_cav_ms",
    "data_collection_ms",
    "vm_component_total_ms",
    "vm_update_perception_ms",
    "vm_update_agent_update_ms",
    "vm_run_agent_run_ms",
    "vm_run_block_check_ms",
    "vm_run_collision_check_ms",
    "vm_run_controller_run_ms",
]

BIN_STAGES = [
    "nonhud_ms",
    "cosim_ms",
    "vm_update_perception_ms",
    "vm_run_agent_run_ms",
    "vm_run_collision_check_ms",
    "data_collection_ms",
]

SELECTED_SCALING_STAGES = [
    "nonhud_ms",
    "cosim_ms",
    "vm_update_perception_ms",
    "vm_run_agent_run_ms",
    "vm_run_collision_check_ms",
    "data_collection_ms",
]


def _to_number(key: str, value: str) -> Any:
    if key == "status_names":
        return value
    if value in (None, ""):
        return 0 if key in INT_FIELDS else 0.0
    if key in INT_FIELDS:
        return int(float(value))
    return float(value)


def load_trace(path: Path) -> List[Dict[str, Any]]:
    rows: List[Dict[str, Any]] = []
    with path.open(newline="", encoding="utf-8") as handle:
        for raw in csv.DictReader(handle):
            row = {key: _to_number(key, value) for key, value in raw.items()}
            row["nonhud_ms"] = max(
                float(row.get("wall_ms", 0.0)) - float(row.get("hud_ms", 0.0)),
                0.0,
            )
            rows.append(row)
    return rows


def pearson(xs: Sequence[float], ys: Sequence[float]) -> float:
    if len(xs) < 2 or len(ys) < 2:
        return 0.0
    mean_x = statistics.mean(xs)
    mean_y = statistics.mean(ys)
    dx = [x - mean_x for x in xs]
    dy = [y - mean_y for y in ys]
    denom = math.sqrt(sum(x * x for x in dx) * sum(y * y for y in dy))
    if denom == 0:
        return 0.0
    return sum(x * y for x, y in zip(dx, dy)) / denom


def slope(xs: Sequence[float], ys: Sequence[float]) -> float:
    if len(xs) < 2 or len(ys) < 2:
        return 0.0
    mean_x = statistics.mean(xs)
    mean_y = statistics.mean(ys)
    denom = sum((x - mean_x) ** 2 for x in xs)
    if denom == 0:
        return 0.0
    return sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys)) / denom


def percentile(values: Sequence[float], fraction: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    idx = (len(ordered) - 1) * fraction
    low = int(idx)
    high = min(low + 1, len(ordered) - 1)
    weight = idx - low
    return ordered[low] * (1.0 - weight) + ordered[high] * weight


def mean(values: Iterable[float]) -> float:
    values = list(values)
    return statistics.mean(values) if values else 0.0


def split_windows(rows: List[Dict[str, Any]]) -> Dict[str, List[Dict[str, Any]]]:
    active_times = [
        row["sim_time_sec"] for row in rows
        if row.get("gfs_active_count", 0) > 0
    ]
    first_active = min(active_times) if active_times else None
    last_active = max(active_times) if active_times else None
    windows = {
        "all_ticks": rows,
        "non_gfs": [
            row for row in rows if row.get("gfs_active_count", 0) == 0
        ],
        "gfs_active": [
            row for row in rows if row.get("gfs_active_count", 0) > 0
        ],
    }
    windows["pre_gfs"] = [
        row for row in rows
        if first_active is None or row["sim_time_sec"] < first_active
    ]
    windows["post_gfs"] = [
        row for row in rows
        if last_active is not None and row["sim_time_sec"] > last_active
    ]
    return windows


def analyze_stage(
        rows: List[Dict[str, Any]],
        window: str,
        stage: str,
) -> Dict[str, Any]:
    xs = [float(row.get("sumo_actor_count", 0.0)) for row in rows]
    ys = [float(row.get(stage, 0.0)) for row in rows]
    corr = pearson(xs, ys)
    stage_slope = slope(xs, ys)
    return {
        "window": window,
        "stage": stage,
        "ticks": len(rows),
        "actor_min": min(xs) if xs else 0.0,
        "actor_mean": mean(xs),
        "actor_max": max(xs) if xs else 0.0,
        "stage_mean_ms": mean(ys),
        "stage_p95_ms": percentile(ys, 0.95),
        "pearson_r": corr,
        "r_squared": corr * corr,
        "slope_ms_per_actor": stage_slope,
        "estimated_delta_ms_per_10_actors": stage_slope * 10.0,
    }


def bin_label(actor_count: float) -> str:
    if actor_count <= 20:
        return "006-020"
    if actor_count <= 40:
        return "021-040"
    if actor_count <= 60:
        return "041-060"
    if actor_count <= 80:
        return "061-080"
    return "081-plus"


def actor_bins(rows: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    grouped: Dict[str, List[Dict[str, Any]]] = {}
    for row in rows:
        grouped.setdefault(bin_label(float(row["sumo_actor_count"])), []).append(row)
    out: List[Dict[str, Any]] = []
    for label in sorted(grouped):
        bin_rows = grouped[label]
        record: Dict[str, Any] = {
            "actor_bin": label,
            "ticks": len(bin_rows),
            "actor_mean": mean(float(r["sumo_actor_count"]) for r in bin_rows),
            "gfs_active_mean": mean(float(r["gfs_active_count"]) for r in bin_rows),
        }
        for stage in BIN_STAGES:
            record[f"{stage}_mean"] = mean(float(r.get(stage, 0.0))
                                           for r in bin_rows)
            record[f"{stage}_p95"] = percentile(
                [float(r.get(stage, 0.0)) for r in bin_rows], 0.95)
        out.append(record)
    return out


def risk_rank(scaling_rows: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    all_rows = [
        row for row in scaling_rows
        if row["window"] == "all_ticks" and row["stage"] != "nonhud_ms"
    ]
    ranked = sorted(
        all_rows,
        key=lambda row: (
            max(0.0, row["estimated_delta_ms_per_10_actors"]),
            row["stage_mean_ms"],
        ),
        reverse=True,
    )
    return ranked


def analyze(trace_csv: Path) -> Dict[str, Any]:
    rows = load_trace(trace_csv)
    windows = split_windows(rows)
    scaling_rows = [
        analyze_stage(window_rows, window_name, stage)
        for window_name, window_rows in windows.items()
        for stage in SCALING_STAGES
        if window_rows
    ]
    return {
        "trace_csv": str(trace_csv),
        "tick_count": len(rows),
        "actor_count_min": min(row["sumo_actor_count"] for row in rows),
        "actor_count_mean": mean(row["sumo_actor_count"] for row in rows),
        "actor_count_max": max(row["sumo_actor_count"] for row in rows),
        "note": (
            "HUD/topdown is excluded. Correlation and slope describe observed "
            "scaling risk in this run; they are not causal proof because actor "
            "count, scenario phase, and GFS state change together."
        ),
        "scaling": scaling_rows,
        "actor_bins": actor_bins(rows),
        "risk_rank_all_ticks": risk_rank(scaling_rows),
    }


def write_csv(path: Path, rows: List[Dict[str, Any]]) -> None:
    if not rows:
        return
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def write_markdown(path: Path, result: Dict[str, Any]) -> None:
    lines = [
        "# Non-HUD Actor Scaling Risk",
        "",
        "This report uses the existing TTC=2.5 visual component trace. "
        "HUD/topdown is excluded; `nonhud_ms` is wall time after subtracting "
        "HUD accounting.",
        "",
        f"- trace rows: `{result['tick_count']}`",
        "- actor count range: "
        f"`{result['actor_count_min']}` to `{result['actor_count_max']}` "
        f"(mean `{result['actor_count_mean']:.1f}`)",
        "",
        "Correlation and slope are scaling-risk indicators, not causal proof, "
        "because actor count, scenario phase, and GFS activity change together.",
        "",
        "## Highest Positive Slopes",
        "",
        "| stage | mean ms | slope ms/actor | est. +10 actors | r | r^2 |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for row in result["risk_rank_all_ticks"][:10]:
        lines.append(
            f"| `{row['stage']}` | {row['stage_mean_ms']:.2f} | "
            f"{row['slope_ms_per_actor']:.3f} | "
            f"{row['estimated_delta_ms_per_10_actors']:.2f} | "
            f"{row['pearson_r']:.3f} | {row['r_squared']:.3f} |")

    lines.extend([
        "",
        "## Selected Window Slopes",
        "",
        "These rows isolate the pre-GFS and non-GFS windows so the baseline "
        "OpenCDA path can be compared with all ticks.",
        "",
        "| window | stage | mean ms | slope ms/actor | est. +10 actors | r |",
        "|---|---|---:|---:|---:|---:|",
    ])
    selected = [
        row for row in result["scaling"]
        if row["window"] in ("pre_gfs", "non_gfs", "all_ticks")
        and row["stage"] in SELECTED_SCALING_STAGES
    ]
    order = {stage: idx for idx, stage in enumerate(SELECTED_SCALING_STAGES)}
    for row in sorted(selected, key=lambda r: (r["window"], order[r["stage"]])):
        lines.append(
            f"| `{row['window']}` | `{row['stage']}` | "
            f"{row['stage_mean_ms']:.2f} | "
            f"{row['slope_ms_per_actor']:.3f} | "
            f"{row['estimated_delta_ms_per_10_actors']:.2f} | "
            f"{row['pearson_r']:.3f} |")

    lines.extend([
        "",
        "## Actor Count Bins",
        "",
        "| actor bin | ticks | actor mean | GFS active mean | non-HUD mean | "
        "cosim mean | perception mean | agent_run mean | collision mean |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ])
    for row in result["actor_bins"]:
        lines.append(
            f"| `{row['actor_bin']}` | {row['ticks']} | "
            f"{row['actor_mean']:.1f} | {row['gfs_active_mean']:.1f} | "
            f"{row['nonhud_ms_mean']:.2f} | "
            f"{row['cosim_ms_mean']:.2f} | "
            f"{row['vm_update_perception_ms_mean']:.2f} | "
            f"{row['vm_run_agent_run_ms_mean']:.2f} | "
            f"{row['vm_run_collision_check_ms_mean']:.2f} |")

    lines.extend([
        "",
        "## Interpretation For Human-Driver Scaling",
        "",
        "- `cosim_ms` and `vm_update_perception_ms` are the most direct actor-count "
        "risk paths, because SUMO/CARLA sync and server-side obstacle rebuilding "
        "both grow with visible actors.",
        "- `vm_run_agent_run_ms` is phase-sensitive: it spikes in the GFS-active "
        "window because emergency/lane-change behavior re-enters BehaviorAgent "
        "paths. Treat its slope as scenario-risk evidence, not pure actor cost.",
        "- `single_cav_ms` is also phase-sensitive: it appears after the split "
        "path is active, while actor count is already higher. It is a real "
        "runtime cost but not a clean per-actor slope.",
        "- `vm_run_collision_check_ms` has lower all-run slope here, but the "
        "source-level and synthetic evidence still make it P0 because its "
        "algorithmic shape is obstacle count times path sample count.",
    ])
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace-csv", type=Path, default=DEFAULT_TRACE_CSV)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    args = parser.parse_args()

    result = analyze(args.trace_csv)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    json_path = args.output_dir / "trace_scaling_nonhud.json"
    csv_path = args.output_dir / "trace_scaling_nonhud.csv"
    bins_csv_path = args.output_dir / "trace_scaling_actor_bins_nonhud.csv"
    md_path = args.output_dir / "trace_scaling_nonhud.md"

    json_path.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    write_csv(csv_path, result["scaling"])
    write_csv(bins_csv_path, result["actor_bins"])
    write_markdown(md_path, result)
    print(f"Wrote non-HUD scaling analysis to {args.output_dir}")


if __name__ == "__main__":
    main()
