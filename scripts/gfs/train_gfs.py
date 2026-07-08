"""Entry point for running the standalone GFS training loop."""

import argparse
import json
import subprocess
import sys
from dataclasses import replace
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

from opencda.core.application.platooning.gfs.training import (
    GFSGATrainer,
    GFSTrainingScheduler,
    LEGACY_RULE_SET_ID,
    build_default_cases,
    build_default_training_plan,
    decode_genes,
    known_rule_set_ids,
    parameter_bounds,
    parameter_schema,
)
from opencda.core.application.platooning.gfs.training.plan import (
    DEFAULT_LANE_CHANGE_TIME,
)
from opencda.core.application.platooning.gfs.training.plotting import \
    plot_training_curves


def build_parser():
    parser = argparse.ArgumentParser(
        description="Run GFS scenario collection or staged GA training.")
    parser.add_argument(
        "--mode",
        choices=["collect", "emit-grid", "emit-plan", "train", "plot"],
        default="emit-grid",
        help="Select collection, plan inspection, training, or plotting.")
    parser.add_argument(
        "--scenario",
        default="platoon_split_town06_cosim",
        help="Scenario name passed to opencda.py during collection.")
    parser.add_argument(
        "--version",
        default="0.9.12",
        help="CARLA version argument forwarded to opencda.py.")
    parser.add_argument(
        "--python-exe",
        default=_default_python_exe(),
        help="Python executable used for child OpenCDA scenario runs.")
    parser.add_argument(
        "--current-flow",
        type=int,
        default=1200,
        help="The current/default surrounding flow level.")
    parser.add_argument(
        "--lane-change-time",
        type=float,
        default=DEFAULT_LANE_CHANGE_TIME,
        help="Default emergency lane-change horizon passed to the collector.")
    parser.add_argument(
        "--platoon-length",
        type=int,
        default=6,
        help="Default platoon length for the training collection labels.")
    parser.add_argument(
        "--accept-dece",
        type=float,
        default=9.0,
        help="Fallback event threshold passed into the legacy data collector.")
    parser.add_argument(
        "--sim-duration",
        type=float,
        default=40.0,
        help="Simulation seconds run per training case.")
    parser.add_argument(
        "--startup-buffer-sec",
        type=float,
        default=10.0,
        help="Pre-run buffer before launching each scenario.")
    parser.add_argument(
        "--shutdown-buffer-sec",
        type=float,
        default=8.0,
        help="Post-run buffer after each scenario attempt.")
    parser.add_argument(
        "--timeout-sec",
        type=float,
        default=240.0,
        help="Timeout for one scenario attempt.")
    parser.add_argument(
        "--repo-root",
        default=str(Path(__file__).resolve().parents[2]),
        help="Repository root used to locate opencda.py.")
    parser.add_argument(
        "--output-root",
        default="",
        help="Directory where training run folders are created.")
    parser.add_argument(
        "--run-id",
        default="",
        help="Optional deterministic id for the training run folder.")
    parser.add_argument(
        "--run-dir",
        default="",
        help="Existing run directory used by --mode plot.")
    parser.add_argument("--dry-run", action="store_true",
                        help="Use a deterministic surrogate instead of CARLA.")
    parser.add_argument(
        "--rule-set-id",
        choices=known_rule_set_ids(),
        default=LEGACY_RULE_SET_ID,
        help="GFS policy variant and GA parameter schema to train.")
    parser.add_argument("--resume", action="store_true",
                        help="Continue from progress.json/checkpoint.json in the run directory.")
    parser.add_argument(
        "--stage",
        default="",
        help="Start from this named stage instead of the first stage.")
    parser.add_argument(
        "--only-stage",
        action="store_true",
        help="Run only --stage instead of continuing through later stages.")
    parser.add_argument("--population-size", type=int, default=40)
    parser.add_argument("--elite-count", type=int, default=2)
    parser.add_argument("--crossover-rate", type=float, default=0.8)
    parser.add_argument("--mutation-rate", type=float, default=0.1)
    parser.add_argument("--patience", type=int, default=8)
    parser.add_argument("--rng-seed", type=int, default=7)
    parser.add_argument(
        "--sample-count",
        type=int,
        default=0,
        help="LHS ODD samples before seed expansion; 0 emits the full grid.")
    parser.add_argument(
        "--seed-count",
        type=int,
        default=1,
        help="Random seeds expanded for each sampled ODD scenario.")
    parser.add_argument(
        "--lhs-seed",
        type=int,
        default=7,
        help="Seed for the Latin hypercube ODD sampler.")
    parser.add_argument(
        "--odd-split",
        choices=["all", "train", "test"],
        default="train",
        help="ODD split used by the sampler.")
    parser.add_argument(
        "--train-fraction",
        type=float,
        default=0.7,
        help="Fraction of discrete ODD combinations reserved for train split.")
    parser.add_argument(
        "--max-generations",
        type=int,
        default=0,
        help="Override GA generations per GA stage; 0 keeps the plan default.")
    parser.add_argument(
        "--skip-generation-validation",
        action="store_true",
        help="Do not re-evaluate the best individual on all stage cases each generation.")
    parser.add_argument(
        "--batch-episodes",
        action="store_true",
        help="Evaluate each GA generation through the batch episode runner.")
    parser.add_argument(
        "--batch-timeout-sec",
        type=float,
        default=0.0,
        help="Wall-clock timeout for one batch runner process; 0 disables it.")
    parser.add_argument(
        "--disable-visualization",
        action="store_true",
        help="Deprecated no-op; CARLA rendering stays enabled.")
    parser.add_argument(
        "--disable-hud",
        dest="disable_hud",
        action="store_true",
        help="Disable lidar HUD and top-down overlays during training.")
    parser.add_argument(
        "--enable-hud",
        dest="disable_hud",
        action="store_false",
        help="Show lidar HUD and top-down overlays during training.")
    parser.add_argument(
        "--disable-debug-sensors",
        dest="disable_debug_sensors",
        action="store_true",
        help="Disable CAV camera/lidar debug visualization sensors during training.")
    parser.add_argument(
        "--enable-debug-sensors",
        dest="disable_debug_sensors",
        action="store_false",
        help="Enable CAV camera/lidar debug visualization sensors during training.")
    parser.set_defaults(disable_hud=True, disable_debug_sensors=True)
    parser.add_argument(
        "--no-cleanup-sumo",
        action="store_true",
        help="Do not kill leftover SUMO/SUMO-GUI processes after each scenario.")
    return parser


def build_training_grid(current_flow, lane_change_time, platoon_length,
                        accept_dece, sample_count=0, seed_count=1,
                        lhs_seed=7, odd_split="all", train_fraction=0.7):
    """Return full-grid or LHS-sampled cases for the current paper setting."""

    cases = build_default_cases(
        current_flow=current_flow,
        lane_change_time=lane_change_time,
        sample_count=sample_count,
        seed_count=seed_count,
        lhs_seed=lhs_seed,
        odd_split=odd_split,
        train_fraction=train_fraction)
    return [
        replace(
            case,
            accept_dece=accept_dece,
            platoon_length=platoon_length,
            lane_change_time=lane_change_time)
        for case in cases
    ]


def emit_grid(cases):
    """Print the grid in JSON format."""

    payload = []
    for case in cases:
        label = case.label_tuple()
        row = case.to_dict()
        row.update({
            "front_speed": label[0],
            "accept_dece": label[2],
            "flow_0": label[3],
            "flow_2": label[4],
            "platoon_length": label[5],
        })
        payload.append(row)
    print(json.dumps(payload, indent=2))


def run_collection_loop(repo_root, scenario, version, cases, python_exe):
    """Drive the legacy scenario collector across the requested label grid."""

    repo_root = Path(repo_root)
    info_path = repo_root / "data_collect_info.json"
    opencda_entry = repo_root / "opencda.py"
    for index, case in enumerate(cases):
        payload = {
            "current_idx": index,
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
        }
        info_path.write_text(json.dumps(payload), encoding="utf-8")
        command = [
            python_exe,
            str(opencda_entry),
            "-t", scenario,
            "-v", version,
        ]
        subprocess.run(command, cwd=str(repo_root), check=True)


def _build_plan_from_args(args):
    stages = build_default_training_plan(
        current_flow=args.current_flow,
        sim_duration=args.sim_duration,
        startup_buffer_sec=args.startup_buffer_sec,
        shutdown_buffer_sec=args.shutdown_buffer_sec,
        timeout_sec=args.timeout_sec,
        scenario=args.scenario,
        lane_change_time=args.lane_change_time,
        sample_count=args.sample_count,
        seed_count=args.seed_count,
        lhs_seed=args.lhs_seed,
        odd_split=args.odd_split,
        train_fraction=args.train_fraction,
    )
    updated = []
    for stage in stages:
        next_stage = stage
        if args.max_generations and stage.stage_type == "ga":
            next_stage = replace(next_stage, generations=args.max_generations)
        if args.skip_generation_validation:
            next_stage = replace(next_stage, full_eval_elites=False)
        updated.append(next_stage)
    return updated


def _default_run_dir(args):
    repo_root = Path(args.repo_root)
    output_root = Path(args.output_root) if args.output_root else \
        repo_root / "data_outputs" / "gfs" / "training_runs"
    run_id = args.run_id or datetime.now().strftime("%Y%m%d_%H%M%S")
    return output_root / run_id


def _make_ga_factory(args):
    bounds = parameter_bounds(args.rule_set_id)

    def factory(evaluator, max_generations, seed_individual=None,
                output_dir=None, on_generation=None, batch_evaluator=None):
        return GFSGATrainer(
            parameter_bounds=bounds,
            evaluator=evaluator,
            population_size=args.population_size,
            max_generations=max_generations,
            elite_count=args.elite_count,
            crossover_rate=args.crossover_rate,
            mutation_rate=args.mutation_rate,
            patience=args.patience,
            rng_seed=args.rng_seed,
            output_dir=output_dir,
            seed_individual=seed_individual,
            on_generation=on_generation,
            batch_evaluator=batch_evaluator)

    return factory


def emit_plan(args):
    stages = _build_plan_from_args(args)
    if args.stage:
        stage_names = [stage.name for stage in stages]
        if args.stage not in stage_names:
            raise ValueError(f"Unknown GFS training stage: {args.stage}")
        start = stage_names.index(args.stage)
        end = start + 1 if args.only_stage else len(stages)
        stages = stages[start:end]
    payload = [stage.to_dict() for stage in stages]
    print(json.dumps(payload, indent=2))


def run_training(args):
    run_dir = _default_run_dir(args)
    scheduler = GFSTrainingScheduler(
        repo_root=args.repo_root,
        run_dir=run_dir,
        stages=_build_plan_from_args(args),
        ga_trainer_factory=_make_ga_factory(args),
        version=args.version,
        dry_run=args.dry_run,
        rng_seed=args.rng_seed,
        resume=args.resume,
        start_stage=args.stage or None,
        only_stage=args.only_stage,
        batch_episodes=args.batch_episodes,
        batch_timeout_sec=args.batch_timeout_sec,
        cleanup_sumo_processes=not args.no_cleanup_sumo,
        python_exe=args.python_exe,
        rule_set_id=args.rule_set_id,
        disable_visualization=args.disable_visualization,
        disable_hud=args.disable_hud,
        disable_debug_sensors=args.disable_debug_sensors)
    result = scheduler.run()
    plot_dir = run_dir / "plots"
    plot_training_curves(
        summary_csv=result["summary_csv"],
        case_csv=result["case_csv"],
        output_dir=plot_dir)

    if result.get("best"):
        final_params = decode_genes(result["best"]["genes"], args.rule_set_id)
        final_policy = final_params.get("gfs_policy", final_params)
        (run_dir / "final_gfs_policy.json").write_text(
            json.dumps(final_policy, indent=2), encoding="utf-8")
        (run_dir / "final_gfs_params.json").write_text(
            json.dumps(final_params, indent=2), encoding="utf-8")

    print(json.dumps({
        "run_dir": str(run_dir),
        "case_csv": result["case_csv"],
        "summary_csv": result["summary_csv"],
        "plots": str(plot_dir),
        "final_policy": str(run_dir / "final_gfs_policy.json"),
        "final_params": str(run_dir / "final_gfs_params.json"),
        "rule_set_id": args.rule_set_id,
        "parameter_schema": parameter_schema(args.rule_set_id),
    }, indent=2))


def plot_existing_run(args):
    if not args.run_dir:
        raise ValueError("--run-dir is required for --mode plot")
    run_dir = Path(args.run_dir)
    plot_dir = run_dir / "plots"
    plot_training_curves(
        summary_csv=run_dir / "generation_summary.csv",
        case_csv=run_dir / "case_results.csv",
        output_dir=plot_dir)
    print(json.dumps({"plots": str(plot_dir)}, indent=2))


def main():
    parser = build_parser()
    args = parser.parse_args()
    cases = build_training_grid(
        current_flow=args.current_flow,
        lane_change_time=args.lane_change_time,
        platoon_length=args.platoon_length,
        accept_dece=args.accept_dece,
        sample_count=args.sample_count,
        seed_count=args.seed_count,
        lhs_seed=args.lhs_seed,
        odd_split=args.odd_split,
        train_fraction=args.train_fraction)

    if args.mode == "emit-grid":
        emit_grid(cases)
        return
    if args.mode == "emit-plan":
        emit_plan(args)
        return
    if args.mode == "plot":
        plot_existing_run(args)
        return
    if args.mode == "train":
        run_training(args)
        return

    run_collection_loop(
        repo_root=args.repo_root,
        scenario=args.scenario,
        version=args.version,
        cases=cases,
        python_exe=args.python_exe)


if __name__ == "__main__":
    main()
