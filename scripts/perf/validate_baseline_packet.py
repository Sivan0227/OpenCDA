#!/usr/bin/env python3
"""Validate the non-HUD baseline review packet.

The validator checks artifact presence, JSON parseability, catalog coverage,
and key metric consistency across the manifest, tick trace, and synthetic
baseline. It does not run CARLA.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Dict, List


DEFAULT_PROFILE_DIR = Path(
    "data_outputs/perf_profiles/"
    "carla_visual_platoon_split_town06_gfs_ttc2p5_nodebug_20fps_20260630_144254"
)

REQUIRED_CATALOG_IDS = {
    "baseline-gap-all",
    "baseline-gap-pre-gfs",
    "agent-run",
    "perception-wrapper",
    "collision-circle",
    "cosim-traci",
    "sumo-speed-query",
    "spline-generate-path",
    "map-route",
    "block-check",
    "evaluation-storage",
    "cost-parse",
    "gfs-runtime",
    "runtime-debug-stdout",
}

REQUIRED_PROFILE_FILES = [
    "baseline_review_entrypoint_nonhud.md",
    "baseline_artifact_manifest_nonhud.json",
    "baseline_completion_audit_nonhud.md",
    "baseline_completion_audit_nonhud.json",
    "baseline_packet_validation_nonhud.md",
    "baseline_packet_validation_nonhud.json",
    "baseline_reproduction_runbook_nonhud.md",
    "performance_bottleneck_audit_ttc2p5_nonhud.md",
    "nonhud_baseline_index_and_coverage.md",
    "nonhud_hotspot_source_deep_dive.md",
    "bottleneck_catalog_nonhud.json",
    "bottleneck_catalog_nonhud.csv",
    "bottleneck_catalog_nonhud.md",
    "trace_scaling_nonhud.json",
    "trace_scaling_nonhud.csv",
    "trace_scaling_nonhud.md",
    "trace_scaling_actor_bins_nonhud.csv",
    "profile.pstats",
    "ttc2p5_baseline_summary.json",
    "platooning_agent_run_step_calltree.md",
    "behavior_agent_run_step_calltree.md",
]

REQUIRED_TRACE_FILES = [
    "tick_trace.csv",
    "tick_trace_summary.json",
    "tick_trace_summary.md",
]

REQUIRED_BASELINE_FILES = [
    "baseline_results.json",
    "baseline_results.csv",
    "baseline_report.md",
]

REQUIRED_SCRIPTS = [
    "scripts/perf/profile_python_entry.py",
    "scripts/perf/analyze_carla_profile.py",
    "scripts/perf/analyze_tick_trace.py",
    "scripts/perf/analyze_pstats_calltree.py",
    "scripts/perf/opencda_perf_baseline.py",
    "scripts/perf/build_bottleneck_catalog.py",
    "scripts/perf/analyze_trace_scaling.py",
    "scripts/perf/validate_baseline_packet.py",
]


def load_json(path: Path, checks: List[Dict[str, Any]]) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:  # pragma: no cover - diagnostic path
        checks.append({
            "check": f"parse_json:{path}",
            "status": "fail",
            "detail": str(exc),
        })
        return None


def add_check(
        checks: List[Dict[str, Any]],
        name: str,
        ok: bool,
        detail: str,
        *,
        warn: bool = False,
) -> None:
    status = "pass" if ok else ("warn" if warn else "fail")
    checks.append({"check": name, "status": status, "detail": detail})


def close_enough(actual: float, expected: float, tolerance: float = 0.05) -> bool:
    return abs(actual - expected) <= tolerance


def window(summary: Dict[str, Any], name: str) -> Dict[str, Any]:
    return next(w for w in summary.get("windows", []) if w.get("window") == name)


def validate(profile_dir: Path, workspace: Path) -> Dict[str, Any]:
    checks: List[Dict[str, Any]] = []
    add_check(
        checks,
        "profile_dir_exists",
        profile_dir.exists(),
        str(profile_dir),
    )

    manifest_path = profile_dir / "baseline_artifact_manifest_nonhud.json"
    manifest = load_json(manifest_path, checks)
    if not manifest:
        return {"checks": checks}

    trace_dir = workspace / manifest["component_trace_dir"]
    baseline_dir = workspace / manifest["synthetic_baseline_dir"]

    for rel_path in REQUIRED_PROFILE_FILES:
        path = profile_dir / rel_path
        add_check(checks, f"profile_file:{rel_path}", path.exists(), str(path))

    for rel_path in REQUIRED_TRACE_FILES:
        path = trace_dir / rel_path
        add_check(checks, f"trace_file:{rel_path}", path.exists(), str(path))

    for rel_path in REQUIRED_BASELINE_FILES:
        path = baseline_dir / rel_path
        add_check(checks, f"baseline_file:{rel_path}", path.exists(), str(path))

    for rel_path in REQUIRED_SCRIPTS:
        path = workspace / rel_path
        add_check(checks, f"script_file:{rel_path}", path.exists(), str(path))

    completion = load_json(profile_dir / "baseline_completion_audit_nonhud.json",
                           checks)
    catalog = load_json(profile_dir / "bottleneck_catalog_nonhud.json", checks)
    scaling = load_json(profile_dir / "trace_scaling_nonhud.json", checks)
    trace_summary = load_json(trace_dir / "tick_trace_summary.json", checks)
    synthetic = load_json(baseline_dir / "baseline_results.json", checks)

    add_check(
        checks,
        "manifest_review_entrypoint_first",
        manifest.get("review_order", [""])[0] ==
        "baseline_review_entrypoint_nonhud.md",
        str(manifest.get("review_order", [])[:2]),
    )

    if isinstance(catalog, list):
        catalog_ids = {row.get("id") for row in catalog}
        missing_ids = sorted(REQUIRED_CATALOG_IDS - catalog_ids)
        extra_ids = sorted(catalog_ids - REQUIRED_CATALOG_IDS)
        add_check(
            checks,
            "catalog_required_ids",
            not missing_ids,
            f"missing={missing_ids}; extra={extra_ids}",
        )
        priority_counts = {}
        for row in catalog:
            priority_counts[row.get("priority", "")] = (
                priority_counts.get(row.get("priority", ""), 0) + 1
            )
        add_check(
            checks,
            "catalog_priority_counts",
            priority_counts == {"P0": 7, "P1": 5, "P2": 2},
            str(priority_counts),
        )
        catalog_text = json.dumps(catalog, ensure_ascii=False).lower()
        add_check(
            checks,
            "catalog_excludes_visual_hud",
            "visual_hud" not in catalog_text,
            "visual_hud string absent from bottleneck catalog",
        )
    else:
        add_check(checks, "catalog_type", False, type(catalog).__name__)

    if isinstance(trace_summary, dict):
        all_ticks = window(trace_summary, "all_ticks")
        pre_gfs = window(trace_summary, "pre_gfs")
        metrics = manifest.get("authoritative_metrics", {})
        add_check(
            checks,
            "trace_target_fps",
            close_enough(float(trace_summary.get("target_fps", 0.0)), 20.0),
            str(trace_summary.get("target_fps")),
        )
        add_check(
            checks,
            "trace_all_nonhud_matches_manifest",
            close_enough(
                float(all_ticks["nonhud_ms"]["mean"]),
                float(metrics.get("all_ticks_nonhud_mean_ms", 0.0)),
            ),
            (
                f"trace={all_ticks['nonhud_ms']['mean']:.3f}; "
                f"manifest={metrics.get('all_ticks_nonhud_mean_ms')}"
            ),
        )
        add_check(
            checks,
            "trace_pre_gfs_no_gfs_active",
            float(pre_gfs.get("avg_gfs_active_count", -1.0)) == 0.0,
            str(pre_gfs.get("avg_gfs_active_count")),
        )
        add_check(
            checks,
            "trace_pre_gfs_over_budget",
            float(pre_gfs["nonhud_ms"]["mean"]) > 50.0,
            f"{pre_gfs['nonhud_ms']['mean']:.3f}ms",
        )

    if isinstance(synthetic, dict):
        names = {row.get("name") for row in synthetic.get("results", [])}
        required_synth = {
            "gfs_feature_policy_6veh",
            "spline_course_300m_ds0p1",
            "collision_circle_1200pt_50_obstacles",
            "evaluate_manager_csv_write_full",
            "parse_case_artifact_full_csv",
            "compute_episode_cost_cav_rows",
        }
        add_check(
            checks,
            "synthetic_required_benchmarks",
            required_synth.issubset(names),
            f"missing={sorted(required_synth - names)}",
        )

    if isinstance(scaling, dict):
        pre_gfs_scaling = [
            row for row in scaling.get("scaling", [])
            if row.get("window") == "pre_gfs" and row.get("stage") == "nonhud_ms"
        ]
        ok = bool(pre_gfs_scaling) and (
            float(pre_gfs_scaling[0]["estimated_delta_ms_per_10_actors"]) > 0.0
        )
        detail = (
            str(pre_gfs_scaling[0]["estimated_delta_ms_per_10_actors"])
            if pre_gfs_scaling else "missing"
        )
        add_check(checks, "scaling_pre_gfs_nonhud_positive", ok, detail)

    if isinstance(completion, dict):
        add_check(
            checks,
            "completion_not_claiming_20fps",
            any("20 FPS" in item or "20fps" in item.lower()
                for item in completion.get("not_claimed", [])),
            str(completion.get("not_claimed", [])),
        )
        add_check(
            checks,
            "completion_status",
            completion.get("status") == "baseline_covered_with_limitations",
            str(completion.get("status")),
        )

    failures = [row for row in checks if row["status"] == "fail"]
    warnings = [row for row in checks if row["status"] == "warn"]
    return {
        "profile_dir": str(profile_dir),
        "component_trace_dir": str(trace_dir),
        "synthetic_baseline_dir": str(baseline_dir),
        "status": "pass" if not failures else "fail",
        "failure_count": len(failures),
        "warning_count": len(warnings),
        "check_count": len(checks),
        "checks": checks,
    }


def write_markdown(path: Path, result: Dict[str, Any]) -> None:
    lines = [
        "# Non-HUD Baseline Packet Validation",
        "",
        f"- status: `{result['status']}`",
        f"- checks: `{result['check_count']}`",
        f"- failures: `{result['failure_count']}`",
        f"- warnings: `{result['warning_count']}`",
        "",
        "| status | check | detail |",
        "|---|---|---|",
    ]
    for check in result["checks"]:
        detail = str(check["detail"]).replace("|", "/")
        lines.append(
            f"| {check['status']} | `{check['check']}` | {detail} |"
        )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--profile-dir", type=Path, default=DEFAULT_PROFILE_DIR)
    parser.add_argument("--workspace", type=Path, default=Path("."))
    parser.add_argument("--output-dir", type=Path, default=None)
    args = parser.parse_args()

    workspace = args.workspace.resolve()
    profile_dir = (workspace / args.profile_dir).resolve()
    output_dir = args.output_dir or profile_dir
    result = validate(profile_dir, workspace)
    output_dir.mkdir(parents=True, exist_ok=True)
    json_path = output_dir / "baseline_packet_validation_nonhud.json"
    md_path = output_dir / "baseline_packet_validation_nonhud.md"
    json_path.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    write_markdown(md_path, result)
    print(
        f"Validation {result['status']}: "
        f"{result['failure_count']} failures, "
        f"{result['warning_count']} warnings, "
        f"{result['check_count']} checks"
    )
    return 0 if result["status"] == "pass" else 1


if __name__ == "__main__":
    sys.exit(main())
