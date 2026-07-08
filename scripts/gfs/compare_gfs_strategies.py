"""Run and plot multi-strategy GFS/FSM comparison experiments."""

import argparse
import csv
import json
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

DEFAULT_OPEN_CDA_PYTHON = Path(
    r"C:\Users\pc\anaconda3\envs\opencda\python.exe")


def _default_python_exe():
    """Prefer the CARLA-compatible OpenCDA env when it exists."""

    if DEFAULT_OPEN_CDA_PYTHON.exists():
        return str(DEFAULT_OPEN_CDA_PYTHON)
    return sys.executable

from opencda.core.application.platooning.gfs.training import (  # noqa: E402
    build_default_cases,
    decode_genes,
    default_genes,
)
from opencda.core.application.platooning.gfs.training.plan import (  # noqa: E402
    DEFAULT_LANE_CHANGE_TIME,
    DEFAULT_SAMPLE_COUNT,
    DEFAULT_SEED_COUNT,
)
from opencda.core.application.platooning.gfs.training.fitness import (  # noqa: E402
    compute_fitness,
)
from opencda.core.application.platooning.gfs.training.parameter_codec import (  # noqa: E402
    encode_policy_params,
)
from opencda.core.application.platooning.gfs.training.results import (  # noqa: E402
    parse_case_artifact,
)
from scripts.gfs.comparison_plotting import plot_comparison_artifacts  # noqa: E402
from scripts.gfs.validate_gfs_policy import (  # noqa: E402
    VALIDATION_CASE_FIELDS,
    VALIDATION_SUMMARY_FIELDS,
)


STRATEGIES = {
    "fixed_fsm_3p6": {
        "label_en": "Fixed FSM decel=3.6",
        "label_zh": "固定阈值 FSM 3.6",
        "genes": default_genes(),
        "overrides": {
            "accept_dece": 3.6,
            "gfs_enabled": False,
            "force_no_lane_change": False,
            "dec_algo": "idm",
        },
    },
    "trained_gfs": {
        "label_en": "Trained GFS",
        "label_zh": "训练后 GFS",
        "genes": None,
        "overrides": {
            "accept_dece": 9.0,
            "gfs_enabled": True,
            "force_no_lane_change": False,
            "dec_algo": "idm",
        },
    },
    "brake_only_decel6": {
        "label_en": "Brake-only decel=6",
        "label_zh": "纯减速 6 且禁止换道",
        "genes": default_genes(),
        "overrides": {
            "accept_dece": 6.0,
            "gfs_enabled": False,
            "force_no_lane_change": True,
            "dec_algo": "hard_code",
        },
    },
    "ordinary_idm_no_compression": {
        "label_en": "Ordinary IDM no compression",
        "label_zh": "普通 IDM 无压缩",
        "genes": default_genes(),
        "overrides": {
            "accept_dece": 9.0,
            "gfs_enabled": False,
            "force_no_lane_change": False,
            "dec_algo": "non-ah-idm",
        },
    },
    "full_dissolution_decel0p5": {
        "label_en": "Dissolution FSM decel=0.5",
        "label_zh": "全解散 FSM 0.5",
        "genes": default_genes(),
        "overrides": {
            "accept_dece": 0.5,
            "gfs_enabled": False,
            "force_no_lane_change": False,
            "dec_algo": "idm",
        },
    },
}


def _safe_token(value):
    return "".join(
        char if char.isalnum() or char in ("-", "_", ".") else "_"
        for char in str(value)
    ).strip("_")


def _write_csv(path, fieldnames, rows):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key, "") for key in fieldnames})


def _append_csv(path, fieldnames, row):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    write_header = not path.exists()
    with open(path, "a", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        if write_header:
            writer.writeheader()
        writer.writerow({key: row.get(key, "") for key in fieldnames})


def _load_trained_genes(training_run_dir, trained_params):
    params_path = Path(trained_params) if trained_params else \
        Path(training_run_dir) / "final_gfs_params.json"
    payload = json.loads(params_path.read_text(encoding="utf-8"))
    return encode_policy_params(payload)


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


def _dry_run_metrics(case, strategy_name, genes):
    """Deterministic surrogate used only for CLI smoke tests."""

    base = {
        "fixed_fsm_3p6": 0.105,
        "trained_gfs": 0.058,
        "brake_only_decel6": 0.130,
        "ordinary_idm_no_compression": 0.118,
    }.get(strategy_name, 0.1)
    flow_pressure = min(max(float(case.flow) / 2400.0, 0.0), 1.0)
    urgency = min(max((4.0 - float(case.ttc_threshold)) / 2.0, 0.0), 1.0)
    speed_pressure = min(max(
        (float(case.speed_kmh) - 80.0) / 20.0, 0.0), 1.0)
    cost = base + 0.020 * flow_pressure + \
        0.015 * urgency + 0.010 * speed_pressure
    if strategy_name == "trained_gfs":
        fields = _policy_fields(genes)
        output_values = [
            _to_float(fields.get("rule_low")),
            _to_float(fields.get("rule_medium_low")),
            _to_float(fields.get("rule_medium")),
            _to_float(fields.get("rule_medium_high")),
            _to_float(fields.get("rule_high")),
        ]
        output_values = [
            value for value in output_values
            if value is not None
        ]
        avg_output = sum(output_values) / len(output_values)
        threshold = 1.0 + avg_output * 8.0
    else:
        threshold = STRATEGIES[strategy_name]["overrides"]["accept_dece"]
        avg_output = ""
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


def _cleanup_sumo(enabled):
    if not enabled or os.name != "nt":
        return
    for image_name in ("sumo-gui.exe", "sumo.exe"):
        subprocess.run(
            ["taskkill", "/F", "/T", "/IM", image_name],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False)


def _process_running(image_names):
    if os.name != "nt":
        return True
    result = subprocess.run(
        ["tasklist"],
        capture_output=True,
        text=True,
        check=False)
    output = result.stdout.lower()
    return any(name.lower() in output for name in image_names)


def _ensure_carla(args):
    if args.dry_run or args.no_auto_launch_carla:
        return
    if _process_running(["CarlaUE4.exe", "CarlaUE4-Win64-Shipping.exe"]):
        return
    carla_exe = Path(args.carla_exe)
    if not carla_exe.exists():
        raise FileNotFoundError(carla_exe)
    subprocess.Popen(
        [str(carla_exe)],
        cwd=str(carla_exe.parent),
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL)
    time.sleep(args.carla_startup_sec)


def _carla_python_paths(args):
    if args.carla_pythonapi:
        root = Path(args.carla_pythonapi)
    else:
        root = Path(args.carla_exe).parent / "PythonAPI" / "carla"
    dist = root / "dist"
    eggs = sorted(dist.glob("carla-*.egg")) if dist.exists() else []
    paths = [str(root)]
    paths.extend(str(path) for path in eggs)
    return [path for path in paths if Path(path).exists()]


def _child_env(args):
    env = os.environ.copy()
    python_paths = [str(args.repo_root)]
    python_paths.extend(_carla_python_paths(args))
    existing = env.get("PYTHONPATH", "")
    if existing:
        python_paths.append(existing)
    env["PYTHONPATH"] = os.pathsep.join(python_paths)
    carla_root = Path(args.carla_exe).parent
    path_entries = [
        str(carla_root),
        str(carla_root / "PythonAPI" / "carla" / "dist"),
        env.get("PATH", env.get("Path", "")),
    ]
    env["PATH"] = os.pathsep.join([entry for entry in path_entries if entry])
    return env


def _trajectory_path(repo_root, scenario, output_tag):
    return Path(repo_root) / "evaluation_outputs" / \
        f"{scenario}_{output_tag}" / "trajectory.csv"


def _write_case_info(args, case, strategy_name, strategy, genes, output_tag):
    payload = {
        "current_idx": output_tag,
        "label_name": list(case.label_tuple()),
        "case_id": case.case_id,
        "scenario": case.scenario,
        "seed": case.seed,
        "sample_id": case.sample_id,
        "odd_split": case.odd_split,
        "flow": case.flow,
        "ttc_threshold": case.ttc_threshold,
        "speed_kmh": case.speed_kmh,
        "lane_change_time": case.lane_change_time,
        "sim_duration": case.sim_duration,
        "data_collection_start_time": 17.0,
        "data_collection_end_time": 35.0,
        "force_sumo_gui": False,
        "disable_visualization": False,
        "disable_hud": bool(getattr(args, "disable_hud", True)),
        "disable_debug_sensors": bool(
            getattr(args, "disable_debug_sensors", True)),
        "output_tag": output_tag,
        "run_key": output_tag,
        "comparison_strategy": strategy_name,
        "strategy_overrides": strategy["overrides"],
        "gfs_params": decode_genes(genes),
    }
    info_path = Path(args.repo_root) / "data_collect_info.json"
    info_path.write_text(json.dumps(payload), encoding="utf-8")


def _run_case(args, case, strategy_name, strategy, genes, generation=0):
    output_tag = _safe_token(
        f"{args.run_id}_{strategy_name}_{case.case_id}")
    trajectory_path = _trajectory_path(
        args.repo_root, case.scenario, output_tag)
    _write_case_info(args, case, strategy_name, strategy, genes, output_tag)
    if trajectory_path.exists() and not args.rerun:
        return {
            "status": "cached",
            "retry_count": 0,
            "runtime_sec": 0.0,
            "output_tag": output_tag,
            "trajectory_path": str(trajectory_path),
            "raw_json_path": "",
            "error": "",
        }
    if args.dry_run:
        return {
            "status": "dry_run",
            "retry_count": 0,
            "runtime_sec": 0.0,
            "output_tag": output_tag,
            "trajectory_path": "",
            "raw_json_path": "",
            "error": "",
        }

    command = [
        args.python_exe,
        str(Path(args.repo_root) / "opencda.py"),
        "-t",
        case.scenario,
        "-v",
        args.version,
    ]
    start = time.time()
    last_error = ""
    for attempt in range(case.retry_count + 1):
        try:
            _cleanup_sumo(not args.no_cleanup_sumo)
            time.sleep(case.startup_buffer_sec)
            subprocess.run(
                command,
                cwd=str(args.repo_root),
                env=_child_env(args),
                timeout=case.timeout_sec,
                check=True)
            time.sleep(case.shutdown_buffer_sec)
            if not trajectory_path.exists():
                raise FileNotFoundError(trajectory_path)
            _cleanup_sumo(not args.no_cleanup_sumo)
            return {
                "status": "ok",
                "retry_count": attempt,
                "runtime_sec": round(time.time() - start, 3),
                "output_tag": output_tag,
                "trajectory_path": str(trajectory_path),
                "raw_json_path": "",
                "error": "",
            }
        except Exception as exc:
            last_error = str(exc)
            time.sleep(case.shutdown_buffer_sec)
            _cleanup_sumo(not args.no_cleanup_sumo)

    return {
        "status": "failed",
        "retry_count": case.retry_count,
        "runtime_sec": round(time.time() - start, 3),
        "output_tag": output_tag,
        "trajectory_path": "",
        "raw_json_path": "",
        "error": last_error,
    }


def _build_strategies(args):
    strategies = {
        name: {
            **strategy,
            "genes": list(strategy["genes"])
            if strategy["genes"] is not None else None,
        }
        for name, strategy in STRATEGIES.items()
    }
    strategies["trained_gfs"]["genes"] = _load_trained_genes(
        args.training_run_dir, args.trained_params)
    selected = {}
    for name in args.strategies.split(","):
        name = name.strip()
        if not name:
            continue
        if name not in strategies:
            raise ValueError(f"Unknown strategy: {name}")
        selected[name] = strategies[name]
    return selected


def _build_cases(args):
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
    if args.flows:
        allowed_flows = {
            int(item.strip()) for item in args.flows.split(",")
            if item.strip()
        }
        cases = [case for case in cases if int(case.flow) in allowed_flows]
    if args.ttcs:
        allowed_ttcs = {
            float(item.strip()) for item in args.ttcs.split(",")
            if item.strip()
        }
        cases = [
            case for case in cases
            if float(case.ttc_threshold) in allowed_ttcs
        ]
    if args.speeds:
        allowed_speeds = {
            float(item.strip()) for item in args.speeds.split(",")
            if item.strip()
        }
        cases = [
            case for case in cases
            if float(case.speed_kmh) in allowed_speeds
        ]
    if args.max_cases:
        cases = cases[:args.max_cases]
    return cases


def _case_row(args, strategy_name, strategy, case, run_result, metrics, genes):
    return {
        "policy": strategy_name,
        "source_stage": "strategy_comparison",
        "phase": "comparison",
        "generation": 0,
        "individual_id": strategy_name,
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
        **_policy_fields(genes),
    }


def _to_float(value, default=None):
    if value in ("", None):
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def summarize_strategy_rows(rows, baseline_policy="fixed_fsm_3p6"):
    grouped = {}
    for row in rows:
        grouped.setdefault(row["policy"], []).append(row)

    def mean(policy_rows, key):
        values = [_to_float(row.get(key)) for row in policy_rows]
        values = [value for value in values if value is not None]
        return sum(values) / len(values) if values else ""

    summaries = []
    baseline_mean = None
    for policy in sorted(grouped):
        policy_rows = grouped[policy]
        total = mean(policy_rows, "total_cost")
        if policy == baseline_policy:
            baseline_mean = total
        summaries.append({
            "policy": policy,
            "case_count": len(policy_rows),
            "mean_total_cost": total,
            "mean_J_lon": mean(policy_rows, "J_lon"),
            "mean_J_wait": mean(policy_rows, "J_wait"),
            "mean_J_lat_comfort": mean(policy_rows, "J_lat_comfort"),
            "mean_fitness": mean(policy_rows, "fitness"),
            "mean_gfs_threshold": mean(policy_rows, "avg_gfs_threshold"),
            "mean_gfs_output": mean(policy_rows, "avg_gfs_output"),
            "improvement_vs_baseline_pct": "",
        })

    if baseline_mean not in ("", None, 0):
        for row in summaries:
            total = _to_float(row.get("mean_total_cost"))
            if row["policy"] == baseline_policy:
                row["improvement_vs_baseline_pct"] = 0.0
            elif total is not None:
                row["improvement_vs_baseline_pct"] = \
                    (baseline_mean - total) / baseline_mean * 100.0
    return summaries


def run_comparison(args):
    _ensure_carla(args)
    run_dir = Path(args.output_dir) if args.output_dir else \
        Path(args.repo_root) / "data_outputs" / "gfs" / \
        "strategy_comparisons" / args.run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    cases_csv = run_dir / "comparison_cases.csv"
    summary_csv = run_dir / "comparison_summary.csv"
    if cases_csv.exists() and args.rerun:
        cases_csv.unlink()
    strategies = _build_strategies(args)
    trained_policy = {}
    if "trained_gfs" in strategies:
        trained_policy = decode_genes(strategies["trained_gfs"]["genes"])
    policy_config = trained_policy.get("gfs_policy", trained_policy)
    cases = _build_cases(args)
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
                metrics = _dry_run_metrics(case, strategy_name, genes)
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
            row = _case_row(
                args, strategy_name, strategy, case, run_result, metrics,
                genes)
            _append_csv(cases_csv, VALIDATION_CASE_FIELDS, row)
            rows.append(row)

    summary = summarize_strategy_rows(rows)
    _write_csv(summary_csv, VALIDATION_SUMMARY_FIELDS, summary)
    figure_dir = run_dir / "figures"
    figure_paths = plot_comparison_artifacts(cases_csv, figure_dir)
    manifest = {
        "run_id": args.run_id,
        "scenario": args.scenario,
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
        "figures_dir": str(figure_dir),
        "figures": figure_paths,
        "dry_run": args.dry_run,
        "python_exe": args.python_exe,
        "rule_set_id": policy_config.get("rule_set_id", ""),
        "parameter_schema": policy_config.get("parameter_schema", ""),
        "sample_count": args.sample_count,
        "seed_count": args.seed_count,
        "lhs_seed": args.lhs_seed,
        "odd_split": args.odd_split,
    }
    (run_dir / "comparison_manifest.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf-8")
    return manifest


def build_parser():
    parser = argparse.ArgumentParser(
        description="Run GFS/FSM/IDM strategy comparison experiments.")
    parser.add_argument("--repo-root", default=str(REPO_ROOT))
    parser.add_argument("--scenario", default="platoon_split_town06_cosim")
    parser.add_argument("--version", default="0.9.12")
    parser.add_argument(
        "--python-exe",
        default=_default_python_exe(),
        help="Python executable used for child OpenCDA scenario runs.")
    parser.add_argument("--training-run-dir", default=str(
        REPO_ROOT / "data_outputs" / "gfs" / "training_runs" /
        "gfs_full_001"))
    parser.add_argument("--trained-params", default="")
    parser.add_argument("--run-id", default="")
    parser.add_argument("--output-dir", default="")
    parser.add_argument(
        "--strategies",
        default="fixed_fsm_3p6,trained_gfs,brake_only_decel6,"
                "ordinary_idm_no_compression")
    parser.add_argument("--current-flow", type=int, default=1200)
    parser.add_argument("--lane-change-time", type=float,
                        default=DEFAULT_LANE_CHANGE_TIME)
    parser.add_argument("--sample-count", type=int,
                        default=DEFAULT_SAMPLE_COUNT)
    parser.add_argument("--seed-count", type=int, default=DEFAULT_SEED_COUNT)
    parser.add_argument("--lhs-seed", type=int, default=7)
    parser.add_argument("--odd-split", choices=["all", "train", "test"],
                        default="test")
    parser.add_argument("--train-fraction", type=float, default=0.7)
    parser.add_argument(
        "--flows",
        default="",
        help="Optional comma-separated flow subset, e.g. 0,1200.")
    parser.add_argument(
        "--ttcs",
        default="",
        help="Optional comma-separated TTC subset, e.g. 2.0,3.5.")
    parser.add_argument(
        "--speeds",
        default="",
        help="Optional comma-separated speed subset in km/h, e.g. 80,100.")
    parser.add_argument(
        "--max-cases",
        type=int,
        default=0,
        help="Optional cap after flow/TTC filtering for smoke runs.")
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
        help="Disable lidar HUD and top-down overlays during comparison runs.")
    parser.add_argument(
        "--enable-hud",
        dest="disable_hud",
        action="store_false",
        help="Show lidar HUD and top-down overlays during comparison runs.")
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
    parser.add_argument(
        "--carla-pythonapi",
        default="",
        help="Optional CARLA PythonAPI/carla folder; defaults next to CARLA exe.")
    parser.add_argument("--carla-startup-sec", type=float, default=25.0)
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    if not args.run_id:
        args.run_id = datetime.now().strftime("strategy_%Y%m%d_%H%M%S")
    manifest = run_comparison(args)
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
