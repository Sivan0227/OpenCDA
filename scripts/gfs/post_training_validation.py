"""Post-training validation experiments for fixed GFS-FSM policies."""

import argparse
import csv
import json
import sys
from collections import OrderedDict
from datetime import datetime
from pathlib import Path
from statistics import median

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from opencda.core.application.platooning.gfs.training import (  # noqa: E402
    decode_genes,
    default_genes,
)
from opencda.core.application.platooning.gfs.training.fitness import (  # noqa: E402
    compute_fitness,
)
from opencda.core.application.platooning.gfs.training.plan import (  # noqa: E402
    DEFAULT_LANE_CHANGE_TIME,
)
from opencda.core.application.platooning.gfs.training.results import (  # noqa: E402
    parse_case_artifact,
)
from scripts.gfs.compare_gfs_strategies import (  # noqa: E402
    _append_csv,
    _build_cases,
    _case_row,
    _default_python_exe,
    _ensure_carla,
    _load_trained_genes,
    _run_case,
    _safe_token,
    _to_float,
    _write_csv,
    summarize_strategy_rows,
)
from scripts.gfs.validate_gfs_policy import (  # noqa: E402
    VALIDATION_CASE_FIELDS,
    VALIDATION_SUMMARY_FIELDS,
)


GFS_POLICY_NAME = "gfs_fsm_combined"
ACTION_BASELINE_POLICY = "full_longitudinal_contraction"

GFS_ABLATION_ORACLE_FIELDS = [
    "case_id",
    "sample_id",
    "odd_split",
    "flow",
    "ttc_threshold",
    "speed_kmh",
    "lane_change_time",
    "seed",
    "gfs_policy",
    "global_fixed_best_policy",
    "global_fixed_best_threshold",
    "oracle_policy",
    "oracle_threshold",
    "gfs_threshold",
    "output_distance",
    "oracle_cost",
    "gfs_cost",
    "global_fixed_best_cost",
    "gfs_feasible",
    "oracle_feasible",
    "global_fixed_best_feasible",
    "feasible_fixed_count",
    "cost_regret",
    "relative_regret",
    "denominator_cost_gap",
    "fixed_policy_costs_json",
    "fixed_feasible_costs_json",
]

GFS_ABLATION_SUMMARY_FIELDS = [
    "case_count",
    "oracle_feasible_case_count",
    "gfs_feasible_count",
    "mean_feasible_fixed_count",
    "fixed_threshold_count",
    "global_fixed_best_policy",
    "global_fixed_best_threshold",
    "global_fixed_best_mean_cost",
    "mean_gfs_cost",
    "mean_oracle_cost",
    "mean_global_fixed_best_cost",
    "mean_output_distance",
    "mean_cost_regret",
    "mean_relative_regret",
    "median_relative_regret",
    "relative_regret_defined_count",
    "fixed_thresholds_json",
]


def _clamp(value, lower, upper):
    return max(lower, min(upper, value))


def _mean(values):
    clean = [value for value in values if value not in ("", None)]
    return sum(clean) / len(clean) if clean else ""


def _threshold_name(value):
    return "fixed_b" + _safe_token(f"{float(value):.1f}".replace(".", "p"))


def fixed_threshold_values(start=1.0, stop=9.0, step=0.5):
    """Return the inclusive fixed-threshold grid used for GFS ablation."""

    if step <= 0:
        raise ValueError("step must be positive")
    values = []
    current = float(start)
    stop = float(stop)
    while current <= stop + step * 1e-6:
        values.append(round(current, 6))
        current += step
    return values


def _common_overrides(decel_algo):
    return {
        "accept_dece": 9.0,
        "gfs_enabled": True,
        "force_no_lane_change": False,
        "force_full_dissolution": False,
        "dec_algo": decel_algo,
    }


def build_action_mechanism_strategies(trained_genes, decel_algo="idm"):
    """Build the three action-mechanism policies for experiment 1."""

    trained_genes = list(trained_genes)
    strategies = OrderedDict()
    strategies["full_longitudinal_contraction"] = {
        "label_en": "Longitudinal contraction only",
        "label_zh": "仅纵向收缩",
        "genes": trained_genes,
        "overrides": {
            **_common_overrides(decel_algo),
            "force_no_lane_change": True,
        },
    }
    strategies["full_dissolution"] = {
        "label_en": "Dissolution priority",
        "label_zh": "邻道可用则优先解体",
        "genes": trained_genes,
        "overrides": {
            **_common_overrides(decel_algo),
            "force_full_dissolution": True,
        },
    }
    strategies[GFS_POLICY_NAME] = {
        "label_en": "Adaptive GFS-FSM contraction/dissolution",
        "label_zh": "GFS-FSM 自适应收缩-解体",
        "genes": trained_genes,
        "overrides": _common_overrides(decel_algo),
    }
    return strategies


def build_gfs_ablation_strategies(
        trained_genes, decel_algo="idm", thresholds=None):
    """Build GFS-FSM plus fixed-threshold FSM policies for experiment 2."""

    trained_genes = list(trained_genes)
    thresholds = list(thresholds or fixed_threshold_values())
    strategies = OrderedDict()
    strategies[GFS_POLICY_NAME] = {
        "label_en": "Adaptive GFS-FSM",
        "label_zh": "GFS 自适应阈值",
        "genes": trained_genes,
        "overrides": _common_overrides(decel_algo),
    }
    for threshold in thresholds:
        name = _threshold_name(threshold)
        strategies[name] = {
            "label_en": f"Fixed FSM b={threshold:.1f}",
            "label_zh": f"固定阈值 FSM b={threshold:.1f}",
            "genes": default_genes(),
            "overrides": {
                **_common_overrides(decel_algo),
                "accept_dece": float(threshold),
                "gfs_enabled": False,
            },
        }
    return strategies


def _case_pressures(case):
    flow_pressure = _clamp(float(case.flow) / 2400.0, 0.0, 1.0)
    urgency = _clamp((4.0 - float(case.ttc_threshold)) / 2.0, 0.0, 1.0)
    speed_pressure = _clamp((float(case.speed_kmh) - 80.0) / 20.0, 0.0, 1.0)
    return flow_pressure, urgency, speed_pressure


def _dry_ideal_threshold(case):
    flow_pressure, urgency, speed_pressure = _case_pressures(case)
    return _clamp(
        2.0 + 3.2 * urgency + 1.2 * flow_pressure + 1.1 * speed_pressure,
        1.0,
        9.0)


def _dry_gfs_threshold(case):
    flow_pressure, urgency, speed_pressure = _case_pressures(case)
    ideal = _dry_ideal_threshold(case)
    return _clamp(
        ideal + 0.15 * flow_pressure - 0.10 * speed_pressure +
        0.05 * urgency,
        1.0,
        9.0)


def _dry_run_metrics(case, strategy_name, strategy, genes):
    """Deterministic surrogate used only for CLI smoke tests."""

    flow_pressure, urgency, speed_pressure = _case_pressures(case)
    base = 0.055 + 0.015 * flow_pressure + 0.012 * urgency + \
        0.010 * speed_pressure
    overrides = strategy["overrides"]
    if strategy_name == "full_longitudinal_contraction":
        cost = base + 0.020 * urgency + 0.010 * speed_pressure
        threshold = _dry_gfs_threshold(case)
        avg_output = (threshold - 1.0) / 8.0
    elif strategy_name == "full_dissolution":
        cost = base + 0.018 * flow_pressure + 0.010 * speed_pressure
        threshold = _dry_gfs_threshold(case)
        avg_output = (threshold - 1.0) / 8.0
    elif strategy_name == GFS_POLICY_NAME:
        threshold = _dry_gfs_threshold(case)
        ideal = _dry_ideal_threshold(case)
        cost = base + 0.0015 * (threshold - ideal) ** 2
        avg_output = (threshold - 1.0) / 8.0
    else:
        threshold = float(overrides["accept_dece"])
        ideal = _dry_ideal_threshold(case)
        cost = base + 0.0040 * (threshold - ideal) ** 2
        avg_output = ""

    del genes
    return {
        "F_safe": 1,
        "safety_fail_reasons": "",
        "J_B": cost * 0.65,
        "J_L": cost * 0.35,
        "J_man": cost,
        "J_lon": cost * 0.65,
        "J_wait": 0.0,
        "J_lat_comfort": cost * 0.35,
        "total_cost": cost,
        "fitness": compute_fitness(cost),
        "avg_gfs_threshold": threshold,
        "avg_gfs_output": avg_output,
    }


def _failure_metrics():
    cost = 9999.0
    return {
        "F_safe": 0,
        "safety_fail_reasons": "runner_failed",
        "J_B": 999.0,
        "J_L": 999.0,
        "J_man": cost,
        "J_lon": 999.0,
        "J_wait": 0.0,
        "J_lat_comfort": 999.0,
        "total_cost": cost,
        "fitness": compute_fitness(cost),
        "avg_gfs_threshold": "",
        "avg_gfs_output": "",
    }


def _complete_threshold_metrics(metrics, strategy):
    if metrics.get("avg_gfs_threshold") in ("", None) and \
            not strategy["overrides"].get("gfs_enabled", False):
        metrics["avg_gfs_threshold"] = \
            strategy["overrides"].get("accept_dece", "")
    return metrics


def _read_csv(path):
    with open(path, "r", newline="", encoding="utf-8") as csv_file:
        return list(csv.DictReader(csv_file))


def _run_strategy_matrix(args, run_dir, experiment_name, strategies, cases):
    cases_csv = run_dir / f"{experiment_name}_cases.csv"
    if cases_csv.exists() and args.rerun:
        cases_csv.unlink()

    rows = []
    for strategy_name, strategy in strategies.items():
        genes = strategy["genes"]
        for case in cases:
            run_result = _run_case(
                args, case, strategy_name, strategy, genes)
            if run_result["status"] in ("ok", "cached"):
                metrics = parse_case_artifact(
                    trajectory_path=run_result.get("trajectory_path"),
                    raw_json_path="")
            elif run_result["status"] == "dry_run":
                metrics = _dry_run_metrics(
                    case, strategy_name, strategy, genes)
            else:
                metrics = _failure_metrics()

            metrics = _complete_threshold_metrics(metrics, strategy)
            row = _case_row(
                args, strategy_name, strategy, case, run_result, metrics,
                genes)
            row["source_stage"] = experiment_name
            row["phase"] = "post_training_validation"
            _append_csv(cases_csv, VALIDATION_CASE_FIELDS, row)
            rows.append(row)
    return rows, cases_csv


def _write_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")


def run_action_mechanism_experiment(args, base_dir, trained_genes, cases):
    run_dir = base_dir / "action_mechanism"
    run_dir.mkdir(parents=True, exist_ok=True)
    strategies = build_action_mechanism_strategies(
        trained_genes, decel_algo=args.decel_algo)
    rows, cases_csv = _run_strategy_matrix(
        args, run_dir, "action_mechanism", strategies, cases)
    summary = summarize_strategy_rows(
        rows, baseline_policy=ACTION_BASELINE_POLICY)
    summary_csv = run_dir / "action_mechanism_summary.csv"
    _write_csv(summary_csv, VALIDATION_SUMMARY_FIELDS, summary)
    manifest = {
        "experiment": "action_mechanism",
        "purpose": "Compare contraction-only, dissolution-priority, and "
                   "adaptive GFS-FSM combined action policies.",
        "case_count": len(cases),
        "policy_count": len(strategies),
        "decel_algo": args.decel_algo,
        "strategies": {
            name: {
                "label_en": strategy["label_en"],
                "label_zh": strategy["label_zh"],
                "overrides": strategy["overrides"],
            }
            for name, strategy in strategies.items()
        },
        "cases_csv": str(cases_csv),
        "summary_csv": str(summary_csv),
    }
    _write_json(run_dir / "action_mechanism_manifest.json", manifest)
    return manifest


def _policy_mean_cost(rows):
    grouped = {}
    for row in rows:
        grouped.setdefault(row["policy"], []).append(row)
    means = {}
    for policy, policy_rows in grouped.items():
        costs = [
            _row_objective_cost(row)
            for row in policy_rows
        ]
        costs = [cost for cost in costs if cost is not None]
        if costs:
            means[policy] = sum(costs) / len(costs)
    return means


def _row_threshold(row):
    return _to_float(row.get("avg_gfs_threshold"))


def _row_is_safe(row):
    value = row.get("F_safe")
    if value in ("", None):
        return True
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return float(value) > 0.5
    text = str(value).strip().lower()
    return text not in {"0", "0.0", "false", "no", "unsafe", "fail", "failed"}


def _row_maneuver_cost(row):
    value = _to_float(row.get("J_man"))
    if value is not None:
        return value
    return _to_float(row.get("total_cost"))


def _row_objective_cost(row):
    if _row_is_safe(row):
        return _row_maneuver_cost(row)
    value = _to_float(row.get("total_cost"))
    if value is not None:
        return value
    return _row_maneuver_cost(row)


def summarize_gfs_ablation(
        rows, fixed_policy_names, gfs_policy_name=GFS_POLICY_NAME):
    """Compute safety-gated per-event b_tol oracle and regret metrics."""

    fixed_policy_names = list(fixed_policy_names)
    mean_costs = _policy_mean_cost(rows)
    fixed_mean_costs = {
        policy: cost for policy, cost in mean_costs.items()
        if policy in fixed_policy_names
    }
    if not fixed_mean_costs:
        return [], []
    global_fixed_best_policy = min(
        fixed_mean_costs, key=fixed_mean_costs.get)
    global_fixed_best_threshold = ""
    threshold_by_policy = {}
    for row in rows:
        policy = row.get("policy", "")
        if policy in fixed_policy_names and policy not in threshold_by_policy:
            threshold_by_policy[policy] = _row_threshold(row)

    rows_by_case = {}
    for row in rows:
        rows_by_case.setdefault(row["case_id"], {})[row["policy"]] = row

    oracle_rows = []
    for case_id, case_rows in sorted(rows_by_case.items()):
        gfs_row = case_rows.get(gfs_policy_name)
        fixed_rows = [
            case_rows.get(policy) for policy in fixed_policy_names
            if case_rows.get(policy) is not None
        ]
        if gfs_row is None or not fixed_rows:
            continue
        feasible_fixed_rows = [
            row for row in fixed_rows
            if _row_is_safe(row) and _row_maneuver_cost(row) is not None
        ]
        fixed_best_row = case_rows.get(global_fixed_best_policy)
        if fixed_best_row is None:
            continue

        gfs_feasible = 1 if _row_is_safe(gfs_row) else 0
        fixed_best_feasible = 1 if _row_is_safe(fixed_best_row) else 0
        j_gfs = _row_maneuver_cost(gfs_row) if gfs_feasible else \
            _row_objective_cost(gfs_row)
        j_fixed_best = _row_maneuver_cost(fixed_best_row) \
            if fixed_best_feasible else _row_objective_cost(fixed_best_row)
        b_gfs = _row_threshold(gfs_row)
        b_fixed_best = _row_threshold(fixed_best_row)
        if global_fixed_best_threshold in ("", None):
            global_fixed_best_threshold = b_fixed_best

        oracle_row = None
        j_oracle = ""
        b_oracle = ""
        oracle_policy = ""
        oracle_feasible = 0
        if feasible_fixed_rows:
            oracle_row = min(
                feasible_fixed_rows,
                key=lambda row: _row_maneuver_cost(row))
            j_oracle = _row_maneuver_cost(oracle_row)
            b_oracle = _row_threshold(oracle_row)
            oracle_policy = oracle_row["policy"]
            oracle_feasible = 1

        cost_regret = ""
        relative_regret = ""
        denominator = ""
        if j_gfs is not None and j_oracle not in ("", None):
            cost_regret = j_gfs - j_oracle
        if j_fixed_best is not None and j_oracle not in ("", None):
            denominator = j_fixed_best - j_oracle
            if abs(denominator) > 1e-9 and cost_regret not in ("", None):
                relative_regret = cost_regret / denominator
        output_distance = ""
        if b_gfs not in ("", None) and b_oracle not in ("", None):
            output_distance = abs(b_gfs - b_oracle)

        fixed_costs = {
            row["policy"]: _row_objective_cost(row)
            for row in fixed_rows
            if _row_objective_cost(row) is not None
        }
        feasible_fixed_costs = {
            row["policy"]: _row_maneuver_cost(row)
            for row in feasible_fixed_rows
        }
        oracle_rows.append({
            "case_id": case_id,
            "sample_id": gfs_row.get("sample_id", ""),
            "odd_split": gfs_row.get("odd_split", ""),
            "flow": gfs_row.get("flow", ""),
            "ttc_threshold": gfs_row.get("ttc_threshold", ""),
            "speed_kmh": gfs_row.get("speed_kmh", ""),
            "lane_change_time": gfs_row.get("lane_change_time", ""),
            "seed": gfs_row.get("seed", ""),
            "gfs_policy": gfs_policy_name,
            "global_fixed_best_policy": global_fixed_best_policy,
            "global_fixed_best_threshold": b_fixed_best,
            "oracle_policy": oracle_policy,
            "oracle_threshold": b_oracle,
            "gfs_threshold": b_gfs,
            "output_distance": output_distance,
            "oracle_cost": j_oracle,
            "gfs_cost": j_gfs,
            "global_fixed_best_cost": j_fixed_best,
            "gfs_feasible": gfs_feasible,
            "oracle_feasible": oracle_feasible,
            "global_fixed_best_feasible": fixed_best_feasible,
            "feasible_fixed_count": len(feasible_fixed_rows),
            "cost_regret": cost_regret,
            "relative_regret": relative_regret,
            "denominator_cost_gap": denominator,
            "fixed_policy_costs_json": json.dumps(
                fixed_costs, sort_keys=True),
            "fixed_feasible_costs_json": json.dumps(
                feasible_fixed_costs, sort_keys=True),
        })

    relative_values = [
        _to_float(row.get("relative_regret")) for row in oracle_rows
    ]
    relative_values = [value for value in relative_values if value is not None]
    oracle_feasible_rows = [
        row for row in oracle_rows if row.get("oracle_feasible") == 1
    ]
    summary = [{
        "case_count": len(oracle_rows),
        "oracle_feasible_case_count": len(oracle_feasible_rows),
        "gfs_feasible_count": sum(
            1 for row in oracle_rows if row.get("gfs_feasible") == 1),
        "mean_feasible_fixed_count": _mean([
            _to_float(row.get("feasible_fixed_count"))
            for row in oracle_rows
        ]),
        "fixed_threshold_count": len(fixed_policy_names),
        "global_fixed_best_policy": global_fixed_best_policy,
        "global_fixed_best_threshold": global_fixed_best_threshold,
        "global_fixed_best_mean_cost": fixed_mean_costs[
            global_fixed_best_policy],
        "mean_gfs_cost": _mean([
            _to_float(row.get("gfs_cost")) for row in oracle_rows
        ]),
        "mean_oracle_cost": _mean([
            _to_float(row.get("oracle_cost")) for row in oracle_rows
        ]),
        "mean_global_fixed_best_cost": _mean([
            _to_float(row.get("global_fixed_best_cost"))
            for row in oracle_rows
        ]),
        "mean_output_distance": _mean([
            _to_float(row.get("output_distance")) for row in oracle_rows
        ]),
        "mean_cost_regret": _mean([
            _to_float(row.get("cost_regret")) for row in oracle_rows
        ]),
        "mean_relative_regret": _mean(relative_values),
        "median_relative_regret": median(relative_values)
        if relative_values else "",
        "relative_regret_defined_count": len(relative_values),
        "fixed_thresholds_json": json.dumps([
            threshold_by_policy.get(policy, "")
            for policy in fixed_policy_names
        ]),
    }]
    return oracle_rows, summary


def run_gfs_ablation_experiment(args, base_dir, trained_genes, cases):
    run_dir = base_dir / "gfs_ablation"
    run_dir.mkdir(parents=True, exist_ok=True)
    thresholds = fixed_threshold_values(
        args.fixed_threshold_start,
        args.fixed_threshold_stop,
        args.fixed_threshold_step)
    strategies = build_gfs_ablation_strategies(
        trained_genes, decel_algo=args.decel_algo, thresholds=thresholds)
    rows, cases_csv = _run_strategy_matrix(
        args, run_dir, "gfs_ablation", strategies, cases)
    fixed_policy_names = [
        name for name in strategies
        if name != GFS_POLICY_NAME
    ]
    oracle_rows, oracle_summary = summarize_gfs_ablation(
        rows, fixed_policy_names, gfs_policy_name=GFS_POLICY_NAME)
    oracle_csv = run_dir / "gfs_ablation_oracle.csv"
    summary_csv = run_dir / "gfs_ablation_summary.csv"
    _write_csv(oracle_csv, GFS_ABLATION_ORACLE_FIELDS, oracle_rows)
    _write_csv(summary_csv, GFS_ABLATION_SUMMARY_FIELDS, oracle_summary)
    manifest = {
        "experiment": "gfs_ablation",
        "purpose": "Compare adaptive GFS-FSM with a fixed b_tol grid. "
                   "For each case, the oracle is the feasible fixed "
                   "threshold with the lowest maneuver cost.",
        "case_count": len(cases),
        "policy_count": len(strategies),
        "decel_algo": args.decel_algo,
        "fixed_thresholds": thresholds,
        "fixed_threshold_note": (
            f"The inclusive range {thresholds[0]}..{thresholds[-1]} at "
            f"step {args.fixed_threshold_step} contains {len(thresholds)} "
            "fixed policies."),
        "strategies": {
            name: {
                "label_en": strategy["label_en"],
                "label_zh": strategy["label_zh"],
                "overrides": strategy["overrides"],
            }
            for name, strategy in strategies.items()
        },
        "cases_csv": str(cases_csv),
        "oracle_csv": str(oracle_csv),
        "summary_csv": str(summary_csv),
    }
    _write_json(run_dir / "gfs_ablation_manifest.json", manifest)
    return manifest


def run_post_training_validation(args):
    if not args.run_id:
        args.run_id = datetime.now().strftime("postval_%Y%m%d_%H%M%S")
    base_dir = Path(args.output_dir) if args.output_dir else \
        Path(args.repo_root) / "data_outputs" / "gfs" / \
        "post_training_validation" / args.run_id
    base_dir.mkdir(parents=True, exist_ok=True)

    cases = _build_cases(args)
    trained_genes = _load_trained_genes(
        args.training_run_dir, args.trained_params)
    trained_policy = decode_genes(trained_genes)
    policy_config = trained_policy.get("gfs_policy", trained_policy)
    _ensure_carla(args)

    experiments = []
    if args.experiment in ("action_mechanism", "all"):
        experiments.append("action_mechanism")
    if args.experiment in ("gfs_ablation", "all"):
        experiments.append("gfs_ablation")

    manifest = {
        "run_id": args.run_id,
        "scenario": args.scenario,
        "dry_run": args.dry_run,
        "case_count": len(cases),
        "sample_count": args.sample_count,
        "seed_count": args.seed_count,
        "odd_split": args.odd_split,
        "decel_algo": args.decel_algo,
        "rule_set_id": policy_config.get("rule_set_id", ""),
        "parameter_schema": policy_config.get("parameter_schema", ""),
        "trained_policy": trained_policy,
        "experiments": {},
    }
    if "action_mechanism" in experiments:
        manifest["experiments"]["action_mechanism"] = \
            run_action_mechanism_experiment(
                args, base_dir, trained_genes, cases)
    if "gfs_ablation" in experiments:
        manifest["experiments"]["gfs_ablation"] = \
            run_gfs_ablation_experiment(args, base_dir, trained_genes, cases)

    _write_json(base_dir / "post_training_validation_manifest.json", manifest)
    return manifest


def build_parser():
    parser = argparse.ArgumentParser(
        description="Run layered post-training GFS-FSM validation experiments.")
    parser.add_argument(
        "--experiment",
        choices=["action_mechanism", "gfs_ablation", "all"],
        default="all")
    parser.add_argument("--repo-root", default=str(REPO_ROOT))
    parser.add_argument("--scenario", default="platoon_split_town06_cosim")
    parser.add_argument("--version", default="0.9.12")
    parser.add_argument("--python-exe", default=_default_python_exe())
    parser.add_argument("--training-run-dir", default=str(
        REPO_ROOT / "data_outputs" / "gfs" / "training_runs" /
        "gfs_full_001"))
    parser.add_argument("--trained-params", default="")
    parser.add_argument("--run-id", default="")
    parser.add_argument("--output-dir", default="")
    parser.add_argument(
        "--decel-algo",
        default="idm",
        help="Shared emergency longitudinal planner for all policies.")
    parser.add_argument("--current-flow", type=int, default=1200)
    parser.add_argument("--lane-change-time", type=float,
                        default=DEFAULT_LANE_CHANGE_TIME)
    parser.add_argument("--sample-count", type=int, default=0)
    parser.add_argument("--seed-count", type=int, default=1)
    parser.add_argument("--lhs-seed", type=int, default=7)
    parser.add_argument("--odd-split", choices=["all", "train", "test"],
                        default="all")
    parser.add_argument("--train-fraction", type=float, default=0.7)
    parser.add_argument("--flows", default="")
    parser.add_argument("--ttcs", default="")
    parser.add_argument("--speeds", default="")
    parser.add_argument("--max-cases", type=int, default=0)
    parser.add_argument("--sim-duration", type=float, default=40.0)
    parser.add_argument("--startup-buffer-sec", type=float, default=10.0)
    parser.add_argument("--shutdown-buffer-sec", type=float, default=8.0)
    parser.add_argument("--timeout-sec", type=float, default=240.0)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--rerun", action="store_true")
    parser.add_argument(
        "--disable-visualization",
        action="store_true",
        help="Deprecated no-op; CARLA rendering stays enabled.")
    parser.add_argument(
        "--disable-hud",
        dest="disable_hud",
        action="store_true",
        help="Disable lidar HUD and top-down overlays during validation.")
    parser.add_argument(
        "--enable-hud",
        dest="disable_hud",
        action="store_false",
        help="Show lidar HUD and top-down overlays during validation.")
    parser.add_argument(
        "--disable-debug-sensors",
        dest="disable_debug_sensors",
        action="store_true",
        help="Disable CAV camera/lidar debug visualization sensors.")
    parser.add_argument(
        "--enable-debug-sensors",
        dest="disable_debug_sensors",
        action="store_false",
        help="Enable CAV camera/lidar debug visualization sensors.")
    parser.set_defaults(disable_hud=True, disable_debug_sensors=True)
    parser.add_argument("--no-cleanup-sumo", action="store_true")
    parser.add_argument("--no-auto-launch-carla", action="store_true")
    parser.add_argument(
        "--carla-exe",
        default=r"C:\Users\pc\CARLA_0.9.12\WindowsNoEditor\CarlaUE4.exe")
    parser.add_argument("--carla-pythonapi", default="")
    parser.add_argument("--carla-startup-sec", type=float, default=25.0)
    parser.add_argument("--fixed-threshold-start", type=float, default=1.0)
    parser.add_argument("--fixed-threshold-stop", type=float, default=9.0)
    parser.add_argument("--fixed-threshold-step", type=float, default=0.5)
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    manifest = run_post_training_validation(args)
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
