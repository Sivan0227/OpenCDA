"""Run multiple GFS training episodes inside one Python process.

This runner keeps the OpenCDA process warm while executing a batch of episode
requests.  Each episode still gets a fresh SUMO/co-simulation manager and fresh
OpenCDA vehicle objects, but the batch path avoids launching ``opencda.py`` for
every single case and can reuse an already loaded CARLA town when possible.
"""

import argparse
import importlib
import json
import os
import sys
import time
import traceback
from pathlib import Path
from types import SimpleNamespace

from omegaconf import OmegaConf

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


def _read_json(path, default=None):
    path = Path(path)
    if not path.exists():
        return default
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json_atomic(path, payload):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp_path = path.with_suffix(path.suffix + ".tmp")
    temp_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    temp_path.replace(path)


def _load_scenario_params(repo_root, scenario, reuse_loaded_world=True):
    default_yaml = repo_root / "opencda" / "scenario_testing" / \
        "config_yaml" / "default.yaml"
    scenario_yaml = repo_root / "opencda" / "scenario_testing" / \
        "config_yaml" / f"{scenario}.yaml"
    scene_dict = OmegaConf.merge(
        OmegaConf.load(default_yaml),
        OmegaConf.load(scenario_yaml))
    if reuse_loaded_world:
        scene_dict["world"]["reuse_loaded_world"] = True
    return scene_dict


def _trajectory_path(repo_root, scenario, output_tag):
    return repo_root / "evaluation_outputs" / \
        f"{scenario}_{output_tag}" / "trajectory.csv"


def _cleanup_world_actors(scenario_params):
    """Destroy leftover dynamic actors before starting a fresh episode."""

    import carla

    client = carla.Client(
        "localhost", scenario_params["world"]["client_port"])
    client.set_timeout(float(
        os.environ.get("OPENCDA_CARLA_TIMEOUT_SEC", "10.0")))
    world = client.get_world()
    actors = []
    for pattern in ("vehicle.*", "sensor.*", "walker.*"):
        actors.extend(list(world.get_actors().filter(pattern)))
    if not actors:
        return
    client.apply_batch_sync([
        carla.command.DestroyActor(actor) for actor in actors
    ], True)


def _task_key(task):
    return task.get("task_key") or task.get("output_tag") or \
        f"{task.get('stage_name', 'stage')}:{task.get('generation', 0)}:" \
        f"{task.get('individual_id', 'individual')}:" \
        f"{task.get('case_id', 'case')}"


def _write_episode_info(info_dir, task):
    info_dir.mkdir(parents=True, exist_ok=True)
    output_tag = task["output_tag"]
    info_path = info_dir / f"{output_tag}.json"
    info_path.write_text(json.dumps(task["case_info"]), encoding="utf-8")
    return info_path


def _run_one_episode(args, scenario_module, task):
    repo_root = Path(args.repo_root)
    scenario = task.get("scenario", args.scenario)
    output_tag = task["output_tag"]
    trajectory_path = _trajectory_path(repo_root, scenario, output_tag)
    if trajectory_path.exists() and not args.rerun:
        return {
            "task_key": _task_key(task),
            "output_tag": output_tag,
            "status": "cached",
            "runtime_sec": 0.0,
            "trajectory_path": str(trajectory_path),
            "raw_json_path": "",
            "error": "",
        }

    info_path = _write_episode_info(Path(args.info_dir), task)
    previous_info_path = os.environ.get("OPENCDA_DATA_COLLECT_INFO_PATH")
    os.environ["OPENCDA_DATA_COLLECT_INFO_PATH"] = str(info_path)
    start = time.time()
    try:
        scenario_params = _load_scenario_params(
            repo_root, scenario, reuse_loaded_world=not args.no_reuse_world)
        if not args.no_cleanup_world:
            _cleanup_world_actors(scenario_params)
        opt = SimpleNamespace(
            test_scenario=scenario,
            record=False,
            apply_ml=False,
            version=args.version)
        scenario_module.run_scenario(opt, scenario_params)
        status = "ok" if trajectory_path.exists() else "failed"
        error = "" if trajectory_path.exists() else \
            f"trajectory not found: {trajectory_path}"
        return {
            "task_key": _task_key(task),
            "output_tag": output_tag,
            "status": status,
            "runtime_sec": round(time.time() - start, 3),
            "trajectory_path": str(trajectory_path) if trajectory_path.exists()
            else "",
            "raw_json_path": "",
            "error": error,
        }
    except Exception:
        return {
            "task_key": _task_key(task),
            "output_tag": output_tag,
            "status": "failed",
            "runtime_sec": round(time.time() - start, 3),
            "trajectory_path": "",
            "raw_json_path": "",
            "error": traceback.format_exc(),
        }
    finally:
        if previous_info_path is None:
            os.environ.pop("OPENCDA_DATA_COLLECT_INFO_PATH", None)
        else:
            os.environ["OPENCDA_DATA_COLLECT_INFO_PATH"] = previous_info_path


def run_batch(args):
    request = _read_json(args.request_json, default={})
    tasks = list(request.get("tasks", []))
    progress = _read_json(args.progress_json, default={
        "completed": {},
        "failed": {},
        "started_at": round(time.time(), 3),
    })
    progress.setdefault("completed", {})
    progress.setdefault("failed", {})
    progress["request_json"] = str(Path(args.request_json).resolve())
    progress["updated_at"] = round(time.time(), 3)
    _write_json_atomic(args.progress_json, progress)

    scenario_module = importlib.import_module(
        f"opencda.scenario_testing.{args.scenario}")
    results = []

    for index, task in enumerate(tasks):
        key = _task_key(task)
        existing = progress["completed"].get(key)
        if existing and not args.rerun:
            results.append(existing)
            continue

        progress["current"] = {
            "index": index,
            "count": len(tasks),
            "task_key": key,
            "output_tag": task.get("output_tag", ""),
            "started_at": round(time.time(), 3),
        }
        progress["updated_at"] = round(time.time(), 3)
        _write_json_atomic(args.progress_json, progress)

        result = _run_one_episode(args, scenario_module, task)
        results.append(result)
        if result["status"] in ("ok", "cached"):
            progress["completed"][key] = result
            progress["failed"].pop(key, None)
        else:
            progress["failed"][key] = result
            if args.stop_on_failure:
                progress["current"] = None
                progress["updated_at"] = round(time.time(), 3)
                _write_json_atomic(args.progress_json, progress)
                break
        progress["current"] = None
        progress["updated_at"] = round(time.time(), 3)
        _write_json_atomic(args.progress_json, progress)

    output = {
        "request_json": str(Path(args.request_json).resolve()),
        "progress_json": str(Path(args.progress_json).resolve()),
        "task_count": len(tasks),
        "completed_count": sum(
            1 for item in results if item.get("status") in ("ok", "cached")),
        "failed_count": sum(
            1 for item in results if item.get("status") == "failed"),
        "results": results,
    }
    _write_json_atomic(args.result_json, output)
    return output


def build_parser():
    parser = argparse.ArgumentParser(
        description="Run a batch of GFS training episodes in one process.")
    parser.add_argument("--request-json", required=True)
    parser.add_argument("--result-json", required=True)
    parser.add_argument("--progress-json", required=True)
    parser.add_argument("--info-dir", required=True)
    parser.add_argument("--repo-root", default=str(REPO_ROOT))
    parser.add_argument("--scenario", default="platoon_split_town06_cosim")
    parser.add_argument("--version", default="0.9.12")
    parser.add_argument("--rerun", action="store_true")
    parser.add_argument("--stop-on-failure", action="store_true")
    parser.add_argument("--no-reuse-world", action="store_true")
    parser.add_argument("--no-cleanup-world", action="store_true")
    return parser


def main():
    args = build_parser().parse_args()
    output = run_batch(args)
    print(json.dumps(output, indent=2))
    return 1 if output["failed_count"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
