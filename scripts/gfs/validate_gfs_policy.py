"""Validate a trained GFS policy against the hand-written baseline.

The script has two modes:

1. Extract a policy comparison from an existing training run.
2. Run fresh validation cases through OpenCDA/CARLA/SUMO.

The extraction mode is the default because the staged training run already
contains a baseline evaluation stage and a final validation stage.
"""

import argparse
import csv
import json
import sys
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from opencda.core.application.platooning.gfs.training import (  # noqa: E402
    build_default_cases,
    decode_genes,
    default_genes,
)
from opencda.core.application.platooning.gfs.training.plan import (  # noqa: E402
    DEFAULT_LANE_CHANGE_TIME,
)
from opencda.core.application.platooning.gfs.training.fitness import (  # noqa: E402
    compute_fitness,
)
from opencda.core.application.platooning.gfs.training.parameter_codec import (  # noqa: E402
    encode_policy_params,
)
from opencda.core.application.platooning.gfs.training.results import (  # noqa: E402
    GFS_POLICY_RESULT_FIELDS,
    GFS_RULE_DIAGNOSTIC_FIELDS,
    parse_case_artifact,
)
from opencda.core.application.platooning.gfs.training.scheduler import (  # noqa: E402
    GFSScenarioRunner,
)


VALIDATION_CASE_FIELDS = [
    "policy",
    "source_stage",
    "phase",
    "generation",
    "individual_id",
    "case_id",
    "sample_id",
    "odd_split",
    "flow",
    "ttc_threshold",
    "speed_kmh",
    "lane_change_time",
    "seed",
    "status",
    "retry_count",
    "runtime_sec",
    "J_lon",
    "J_wait",
    "J_lat_comfort",
    "total_cost",
    "F_safe",
    "J_B",
    "J_L",
    "J_man",
    "safety_fail_reasons",
    "fitness",
    "avg_gfs_threshold",
    "avg_gfs_output",
    *GFS_POLICY_RESULT_FIELDS,
    *GFS_RULE_DIAGNOSTIC_FIELDS,
    "genes_json",
    "output_tag",
    "trajectory_path",
    "raw_json_path",
    "error",
]

VALIDATION_SUMMARY_FIELDS = [
    "policy",
    "case_count",
    "mean_total_cost",
    "mean_J_lon",
    "mean_J_wait",
    "mean_J_lat_comfort",
    "mean_fitness",
    "mean_gfs_threshold",
    "mean_gfs_output",
    "improvement_vs_baseline_pct",
]


def _read_csv(path):
    with open(path, "r", newline="", encoding="utf-8") as csv_file:
        return list(csv.DictReader(csv_file))


def _write_csv(path, fieldnames, rows):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key, "") for key in fieldnames})


def _to_float(value, default=None):
    if value in ("", None):
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _policy_fields(genes):
    decoded = decode_genes(genes)
    policy = decoded.get("gfs_policy", decoded)
    outputs = policy.get("rule_outputs", {})
    weights = policy.get("rule_weights", {})
    fields = {
        "rule_set_id": policy.get("rule_set_id", ""),
        "parameter_schema": policy.get("parameter_schema", ""),
        "rule_low": outputs.get("low", ""),
        "rule_medium_low": outputs.get("medium_low", ""),
        "rule_medium": outputs.get("medium", ""),
        "rule_medium_high": outputs.get("medium_high", ""),
        "rule_high": outputs.get("high", ""),
        "eta": policy.get("eta", decoded.get("gfs_gap_eta", "")),
        "genes_json": json.dumps(list(genes)),
    }
    for index in range(1, 11):
        fields["rule_weight_R{}".format(index)] = weights.get(
            "R{}".format(index), "")
    return fields


def _surrogate_metrics(case, genes):
    """Match the dry-run surrogate used by the training scheduler."""

    fields = _policy_fields(genes)
    flow_pressure = min(max(float(case.flow) / 2400.0, 0.0), 1.0)
    urgency = min(max((4.0 - float(case.ttc_threshold)) / 2.0, 0.0), 1.0)
    speed_pressure = min(max(
        (float(case.speed_kmh) - 80.0) / 20.0, 0.0), 1.0)
    target_low = 0.12 + 0.08 * urgency
    target_medium = 0.45 + 0.12 * flow_pressure + 0.04 * speed_pressure
    target_high = 0.82 - 0.10 * flow_pressure + \
        0.05 * urgency + 0.04 * speed_pressure
    target_eta = 0.60 + 0.12 * flow_pressure + 0.04 * speed_pressure
    cost = 0.25 + \
        (float(fields["rule_low"]) - target_low) ** 2 * 1.2 + \
        (float(fields["rule_medium"]) - target_medium) ** 2 * 1.5 + \
        (float(fields["rule_high"]) - target_high) ** 2 * 1.2
    if fields["rule_set_id"] == "weighted_10rule_v1":
        target_medium_low = (target_low + target_medium) / 2.0
        target_medium_high = (target_medium + target_high) / 2.0
        cost += (
            (float(fields["rule_medium_low"]) -
             target_medium_low) ** 2 * 0.8 +
            (float(fields["rule_medium_high"]) -
             target_medium_high) ** 2 * 0.8)
        output_values = [
            float(fields["rule_low"]),
            float(fields["rule_medium_low"]),
            float(fields["rule_medium"]),
            float(fields["rule_medium_high"]),
            float(fields["rule_high"]),
        ]
    else:
        cost += (float(fields["eta"]) - target_eta) ** 2 * 0.15
        output_values = [
            float(fields["rule_low"]),
            float(fields["rule_medium"]),
            float(fields["rule_high"]),
        ]
    avg_output = sum(output_values) / len(output_values)
    return {
        "F_safe": 1,
        "safety_fail_reasons": "",
        "J_B": cost * 0.70,
        "J_L": cost * 0.30,
        "J_man": cost,
        "J_lon": cost * 0.70,
        "J_wait": 0.0,
        "J_lat_comfort": cost * 0.30,
        "total_cost": cost,
        "fitness": compute_fitness(cost),
        "avg_gfs_threshold": 1.0 + avg_output * 8.0,
        "avg_gfs_output": avg_output,
    }


def _load_trained_genes(run_dir, explicit_params_path=""):
    params_path = Path(explicit_params_path) if explicit_params_path else \
        Path(run_dir) / "final_gfs_params.json"
    payload = json.loads(params_path.read_text(encoding="utf-8"))
    return encode_policy_params(payload)


def _default_output_dir(repo_root, validation_id):
    run_id = validation_id or datetime.now().strftime("%Y%m%d_%H%M%S")
    return Path(repo_root) / "data_outputs" / "gfs" / \
        "validation_runs" / run_id


def _normalize_training_row(row, policy, source_stage):
    normalized = {key: row.get(key, "") for key in VALIDATION_CASE_FIELDS}
    normalized["policy"] = policy
    normalized["source_stage"] = source_stage
    return normalized


def extract_from_training_run(training_run_dir):
    """Extract de-duplicated baseline/final rows from a training run."""

    case_csv = Path(training_run_dir) / "case_results.csv"
    rows = _read_csv(case_csv)
    stage_policy = {
        "baseline": "baseline",
        "final_validation": "trained_gfs",
    }
    latest = {}
    for row in rows:
        stage = row.get("stage", "")
        if stage not in stage_policy:
            continue
        if row.get("status") not in ("ok", "cached", "dry_run"):
            continue
        policy = stage_policy[stage]
        key = (policy, row.get("case_id", ""))
        latest[key] = _normalize_training_row(row, policy, stage)

    ordered = sorted(
        latest.values(),
        key=lambda row: (
            row.get("policy", ""),
            int(float(row.get("flow", 0) or 0)),
            float(row.get("ttc_threshold", 0) or 0),
            row.get("case_id", ""),
        ))
    return ordered


def summarize_validation(case_rows):
    grouped = {}
    for row in case_rows:
        grouped.setdefault(row["policy"], []).append(row)

    summaries = []
    baseline_mean = None
    for policy in sorted(grouped):
        rows = grouped[policy]

        def mean(key):
            values = [_to_float(row.get(key)) for row in rows]
            values = [value for value in values if value is not None]
            return sum(values) / len(values) if values else ""

        total = mean("total_cost")
        if policy == "baseline":
            baseline_mean = total
        summaries.append({
            "policy": policy,
            "case_count": len(rows),
            "mean_total_cost": total,
            "mean_J_lon": mean("J_lon"),
            "mean_J_wait": mean("J_wait"),
            "mean_J_lat_comfort": mean("J_lat_comfort"),
            "mean_fitness": mean("fitness"),
            "mean_gfs_threshold": mean("avg_gfs_threshold"),
            "mean_gfs_output": mean("avg_gfs_output"),
            "improvement_vs_baseline_pct": "",
        })

    if baseline_mean not in ("", None, 0):
        for row in summaries:
            total = _to_float(row.get("mean_total_cost"))
            if row["policy"] != "baseline" and total is not None:
                row["improvement_vs_baseline_pct"] = \
                    (baseline_mean - total) / baseline_mean * 100.0
            elif row["policy"] == "baseline":
                row["improvement_vs_baseline_pct"] = 0.0
    return summaries


def run_fresh_validation(args, output_dir):
    cases = build_default_cases(
        current_flow=args.current_flow,
        sim_duration=args.sim_duration,
        startup_buffer_sec=args.startup_buffer_sec,
        shutdown_buffer_sec=args.shutdown_buffer_sec,
        timeout_sec=args.timeout_sec,
        seed=args.seed,
        scenario=args.scenario,
        lane_change_time=args.lane_change_time,
        sample_count=args.sample_count,
        seed_count=args.seed_count,
        lhs_seed=args.lhs_seed,
        odd_split=args.odd_split,
        train_fraction=args.train_fraction,
    )
    policies = [
        ("baseline", default_genes()),
        ("trained_gfs", _load_trained_genes(
            args.training_run_dir, args.trained_params)),
    ]
    runner = GFSScenarioRunner(
        repo_root=args.repo_root,
        version=args.version,
        dry_run=args.dry_run,
        cleanup_sumo_processes=not args.no_cleanup_sumo,
    )
    rows = []
    for policy_name, genes in policies:
        fields = _policy_fields(genes)
        for case in cases:
            run_result = runner.run_case(
                case=case,
                genes=genes,
                individual_id=policy_name,
                stage_name=f"policy_validation_{policy_name}",
                generation=0,
            )
            if run_result["status"] in ("ok", "cached"):
                metrics = parse_case_artifact(
                    trajectory_path=run_result.get("trajectory_path"),
                    raw_json_path=run_result.get("raw_json_path"),
                )
            elif run_result["status"] == "dry_run":
                metrics = _surrogate_metrics(case, genes)
            else:
                metrics = {
                    "F_safe": 0,
                    "safety_fail_reasons": "runner_failed",
                    "J_B": 999.0,
                    "J_L": 999.0,
                    "J_man": 9999.0,
                    "J_lon": 999.0,
                    "J_wait": 0.0,
                    "J_lat_comfort": 999.0,
                    "total_cost": 9999.0,
                    "fitness": compute_fitness(9999.0),
                    "avg_gfs_threshold": "",
                    "avg_gfs_output": "",
                }
            rows.append({
                "policy": policy_name,
                "source_stage": "fresh_validation",
                "phase": "validation",
                "generation": 0,
                "individual_id": policy_name,
                "case_id": case.case_id,
                "sample_id": case.sample_id,
                "odd_split": case.odd_split,
                "flow": case.flow,
                "ttc_threshold": case.ttc_threshold,
                "speed_kmh": case.speed_kmh,
                "lane_change_time": case.lane_change_time,
                "seed": case.seed,
                **run_result,
                **metrics,
                **fields,
            })
    return rows


def write_validation_outputs(output_dir, rows, args):
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    summaries = summarize_validation(rows)
    trained_policy = {}
    try:
        trained_policy = decode_genes(_load_trained_genes(
            args.training_run_dir, args.trained_params))
    except Exception:
        trained_policy = {}
    policy_config = trained_policy.get("gfs_policy", trained_policy)
    _write_csv(output_dir / "validation_cases.csv",
               VALIDATION_CASE_FIELDS, rows)
    _write_csv(output_dir / "validation_summary.csv",
               VALIDATION_SUMMARY_FIELDS, summaries)
    manifest = {
        "training_run_dir": str(args.training_run_dir),
        "trained_params": str(args.trained_params or ""),
        "scenario": args.scenario,
        "sim_duration": args.sim_duration,
        "data_collection_window": [17.0, 35.0],
        "mode": "fresh" if args.force_run else "training_log_extract",
        "dry_run": args.dry_run,
        "rule_set_id": policy_config.get("rule_set_id", ""),
        "parameter_schema": policy_config.get("parameter_schema", ""),
        "sample_count": args.sample_count,
        "seed_count": args.seed_count,
        "lhs_seed": args.lhs_seed,
        "odd_split": args.odd_split,
        "validation_cases_csv": str(output_dir / "validation_cases.csv"),
        "validation_summary_csv": str(output_dir / "validation_summary.csv"),
    }
    (output_dir / "validation_manifest.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf-8")
    return {
        "validation_dir": str(output_dir),
        "validation_cases": str(output_dir / "validation_cases.csv"),
        "validation_summary": str(output_dir / "validation_summary.csv"),
    }


def build_parser():
    parser = argparse.ArgumentParser(
        description="Compare trained GFS policy against baseline.")
    parser.add_argument(
        "--repo-root",
        default=str(REPO_ROOT),
        help="Repository root used to locate opencda.py.")
    parser.add_argument(
        "--training-run-dir",
        default=str(REPO_ROOT / "data_outputs" / "gfs" /
                    "training_runs" / "gfs_full_001"),
        help="Existing training run with case_results.csv and final params.")
    parser.add_argument(
        "--trained-params",
        default="",
        help="Optional explicit final_gfs_params.json path.")
    parser.add_argument(
        "--validation-id",
        default="",
        help="Name of the validation output folder.")
    parser.add_argument(
        "--output-dir",
        default="",
        help="Optional exact validation output folder.")
    parser.add_argument(
        "--force-run",
        action="store_true",
        help="Run fresh scenario validation instead of extracting logs.")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--scenario", default="platoon_split_town06_cosim")
    parser.add_argument("--version", default="0.9.12")
    parser.add_argument("--current-flow", type=int, default=1200)
    parser.add_argument("--lane-change-time", type=float,
                        default=DEFAULT_LANE_CHANGE_TIME)
    parser.add_argument("--sample-count", type=int, default=0)
    parser.add_argument("--seed-count", type=int, default=1)
    parser.add_argument("--lhs-seed", type=int, default=7)
    parser.add_argument("--odd-split", choices=["all", "train", "test"],
                        default="test")
    parser.add_argument("--train-fraction", type=float, default=0.7)
    parser.add_argument("--sim-duration", type=float, default=40.0)
    parser.add_argument("--startup-buffer-sec", type=float, default=10.0)
    parser.add_argument("--shutdown-buffer-sec", type=float, default=8.0)
    parser.add_argument("--timeout-sec", type=float, default=240.0)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--no-cleanup-sumo", action="store_true")
    return parser


def main():
    args = build_parser().parse_args()
    output_dir = Path(args.output_dir) if args.output_dir else \
        _default_output_dir(args.repo_root, args.validation_id)

    if args.force_run:
        rows = run_fresh_validation(args, output_dir)
    else:
        rows = extract_from_training_run(args.training_run_dir)
    result = write_validation_outputs(output_dir, rows, args)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
