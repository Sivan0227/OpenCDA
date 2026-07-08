"""Build a 20-case batch request for dynamic GFS/FSM validation.

The generated request is intended for ``scripts/gfs/batch_episode_runner.py``.
It enables both rolling GFS and dynamic FSM switching through
``strategy_overrides`` while keeping the default configuration disabled.
"""

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from opencda.core.application.platooning.gfs.training.plan import (  # noqa: E402
    DEFAULT_LANE_CHANGE_TIME,
    GFSScenarioCase,
)


DYNAMIC_VALIDATION_ODD = (
    (0, 4.0, 80.0, 8101),
    (600, 4.0, 90.0, 8102),
    (2400, 4.0, 100.0, 8103),
    (0, 3.5, 100.0, 8104),
    (1200, 3.5, 80.0, 8105),
    (1800, 3.5, 90.0, 8106),
    (2400, 3.5, 100.0, 8107),
    (0, 3.0, 90.0, 8108),
    (600, 3.0, 100.0, 8109),
    (1200, 3.0, 80.0, 8110),
    (1800, 3.0, 90.0, 8111),
    (2400, 3.0, 100.0, 8112),
    (0, 2.5, 80.0, 8113),
    (600, 2.5, 90.0, 8114),
    (1200, 2.5, 100.0, 8115),
    (1800, 2.5, 90.0, 8116),
    (2400, 2.5, 100.0, 8117),
    (0, 2.0, 100.0, 8118),
    (1800, 2.0, 100.0, 8119),
    (2400, 2.0, 100.0, 8120),
)


def _safe_token(value):
    text = str(value).replace(".", "p").replace("-", "m")
    return "".join(
        char for char in text if char.isalnum() or char in ("_", "-"))


def _load_json(path):
    if not path:
        return None
    return json.loads(Path(path).read_text(encoding="utf-8"))


def _dynamic_overrides(args, initial_threshold_override=None):
    overrides = {
        "accept_dece": args.accept_dece,
        "dec_algo": args.decel_algo,
        "gfs_enabled": True,
        "force_no_lane_change": False,
        "force_full_dissolution": False,
        "gfs_dynamic_rolling_enabled": True,
        "gfs_roll_period": args.gfs_roll_period,
        "fsm_dynamic_switch_enabled": True,
        "fsm_dynamic_switch_cooldown": args.fsm_switch_cooldown,
        "fsm_dynamic_decel_hysteresis": args.fsm_decel_hysteresis,
        "fsm_dynamic_abort_lane_change_enabled": True,
        "fsm_lane_change_abort_offset": args.lane_change_abort_offset,
        "fsm_lane_change_commit_offset": args.lane_change_commit_offset,
        "fsm_waiting_direction_confirm_time":
            args.waiting_direction_confirm_time,
        "fsm_waiting_direction_switch_margin":
            args.waiting_direction_switch_margin,
        "fsm_committed_lc_replan_enabled": True,
        "fsm_committed_lc_min_time": args.committed_lc_min_time,
        "fsm_committed_lc_time_step": args.committed_lc_time_step,
    }
    if initial_threshold_override is not None:
        overrides["gfs_initial_threshold_override"] = \
            float(initial_threshold_override)
    return overrides


def _build_case(index, flow, ttc, speed, seed, args):
    case_id = (
        f"dynamic_fsm_{index:02d}_"
        f"f{int(flow)}_t{_safe_token(ttc)}_"
        f"v{_safe_token(speed)}_s{seed}")
    return GFSScenarioCase(
        case_id=case_id,
        sample_id=f"dynamic_fsm_{index:02d}",
        flow=int(flow),
        ttc_threshold=float(ttc),
        speed_kmh=float(speed),
        seed=int(seed),
        scenario=args.scenario,
        sim_duration=args.sim_duration,
        lane_change_time=args.lane_change_time,
        accept_dece=args.accept_dece,
        platoon_length=args.platoon_length,
        odd_split="dynamic_fsm_validation",
    )


def build_request(args):
    gfs_params = _load_json(args.trained_params)
    initial_thresholds = list(args.initial_gfs_threshold_overrides or [])
    base_overrides = _dynamic_overrides(args)
    tasks = []
    for zero_index, (flow, ttc, speed, seed) in enumerate(
            DYNAMIC_VALIDATION_ODD, start=1):
        index = zero_index
        initial_threshold = None
        if initial_thresholds:
            initial_threshold = initial_thresholds[
                (index - 1) % len(initial_thresholds)]
        overrides = _dynamic_overrides(args, initial_threshold)
        case = _build_case(index, flow, ttc, speed, seed, args)
        output_tag = case.case_id
        if initial_threshold is not None:
            output_tag = (
                f"{output_tag}_initb{_safe_token(initial_threshold)}")
        case_info = {
            "current_idx": output_tag,
            "label_name": list(case.label_tuple()),
            "case_id": case.case_id,
            "scenario": args.scenario,
            "seed": case.seed,
            "sample_id": case.sample_id,
            "odd_split": case.odd_split,
            "flow": case.flow,
            "ttc_threshold": case.ttc_threshold,
            "speed_kmh": case.speed_kmh,
            "lane_change_time": case.lane_change_time,
            "sim_duration": case.sim_duration,
            "data_collection_start_time": args.collection_start_time,
            "data_collection_end_time": args.collection_end_time,
            "disable_visualization": False,
            "disable_hud": args.disable_hud,
            "disable_debug_sensors": args.disable_debug_sensors,
            "force_sumo_gui": args.force_sumo_gui,
            "output_tag": output_tag,
            "run_key": output_tag,
            "comparison_strategy": "dynamic_gfs_fsm",
            "strategy_overrides": overrides,
        }
        if initial_threshold is not None:
            case_info["gfs_initial_threshold_override"] = initial_threshold
        if gfs_params:
            case_info["gfs_params"] = gfs_params
        tasks.append({
            "task_key": output_tag,
            "scenario": args.scenario,
            "output_tag": output_tag,
            "case_info": case_info,
        })

    return {
        "description": "20-case dynamic GFS/FSM closed-loop validation batch",
        "scenario": args.scenario,
        "task_count": len(tasks),
        "dynamic_overrides": base_overrides,
        "initial_gfs_threshold_overrides": initial_thresholds,
        "trained_params": str(Path(args.trained_params).resolve())
        if args.trained_params else "",
        "tasks": tasks,
    }


def build_parser():
    parser = argparse.ArgumentParser(
        description="Build dynamic GFS/FSM validation batch request.")
    parser.add_argument(
        "--output-dir",
        default=str(REPO_ROOT / "data_outputs" / "gfs" /
                    "dynamic_fsm_validation"))
    parser.add_argument("--request-json", default="")
    parser.add_argument("--scenario", default="platoon_split_town06_cosim")
    parser.add_argument("--trained-params", default="")
    parser.add_argument("--sim-duration", type=float, default=40.0)
    parser.add_argument("--collection-start-time", type=float, default=17.0)
    parser.add_argument("--collection-end-time", type=float, default=35.0)
    parser.add_argument(
        "--lane-change-time", type=float, default=DEFAULT_LANE_CHANGE_TIME)
    parser.add_argument("--platoon-length", type=int, default=6)
    parser.add_argument("--accept-dece", type=float, default=9.0)
    parser.add_argument("--decel-algo", default="idm")
    parser.add_argument("--gfs-roll-period", type=float, default=0.5)
    parser.add_argument(
        "--initial-gfs-threshold-overrides",
        type=float,
        nargs="*",
        default=[],
        help="Optional values cycled across cases to override only the "
             "first GFS event threshold; rolling refreshes still use GFS.")
    parser.add_argument("--fsm-switch-cooldown", type=float, default=0.3)
    parser.add_argument("--fsm-decel-hysteresis", type=float, default=0.2)
    parser.add_argument("--lane-change-abort-offset", type=float, default=0.7)
    parser.add_argument("--lane-change-commit-offset", type=float, default=1.3)
    parser.add_argument(
        "--waiting-direction-confirm-time", type=float, default=0.2)
    parser.add_argument(
        "--waiting-direction-switch-margin", type=float, default=0.5)
    parser.add_argument("--committed-lc-min-time", type=float, default=1.0)
    parser.add_argument("--committed-lc-time-step", type=float, default=0.1)
    parser.add_argument("--disable-visualization", action="store_true",
                        default=False,
                        help="Deprecated no-op; CARLA rendering stays enabled.")
    parser.add_argument("--enable-visualization",
                        dest="disable_visualization", action="store_false")
    parser.add_argument("--disable-hud", action="store_true", default=True)
    parser.add_argument("--enable-hud", dest="disable_hud",
                        action="store_false")
    parser.add_argument("--disable-debug-sensors", action="store_true",
                        default=True)
    parser.add_argument("--enable-debug-sensors",
                        dest="disable_debug_sensors", action="store_false")
    parser.add_argument("--force-sumo-gui", action="store_true")
    return parser


def main():
    args = build_parser().parse_args()
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    request_path = Path(args.request_json) if args.request_json else \
        output_dir / "dynamic_fsm_validation_request.json"
    request = build_request(args)
    request_path.write_text(
        json.dumps(request, indent=2), encoding="utf-8")

    result_path = output_dir / "dynamic_fsm_validation_result.json"
    progress_path = output_dir / "dynamic_fsm_validation_progress.json"
    info_dir = output_dir / "episode_info"
    command = [
        sys.executable,
        "scripts/gfs/batch_episode_runner.py",
        "--request-json", str(request_path),
        "--result-json", str(result_path),
        "--progress-json", str(progress_path),
        "--info-dir", str(info_dir),
        "--scenario", args.scenario,
    ]
    print(f"Wrote {len(request['tasks'])} tasks to {request_path}")
    print("Run with:")
    print(" ".join(command))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
