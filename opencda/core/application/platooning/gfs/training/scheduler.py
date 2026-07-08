"""Automated scenario scheduler for GFS optimization."""

import json
import hashlib
import os
import random
import subprocess
import sys
import time
from pathlib import Path

from .fitness import compute_fitness
from .parameter_codec import (
    LEGACY_RULE_SET_ID,
    WEIGHTED_10RULE_RULE_SET_ID,
    decode_genes,
    default_genes,
    parameter_schema,
)
from .results import (
    CASE_RESULT_FIELDS,
    GENERATION_SUMMARY_FIELDS,
    append_csv_row,
    parse_case_artifact,
    summarize_generation,
)


def _safe_token(value):
    """Convert an arbitrary id into a filesystem-safe filename token."""

    text = str(value)
    return "".join(
        char if char.isalnum() or char in ("-", "_", ".") else "_"
        for char in text
    ).strip("_")


def _default_python_exe():
    """Prefer the local OpenCDA conda env when available."""

    candidate = Path(r"C:\Users\pc\anaconda3\envs\opencda\python.exe")
    return str(candidate) if candidate.exists() else sys.executable


class GFSScenarioRunner:
    """Runs one scenario case with startup/shutdown buffers and retries."""

    def __init__(self, repo_root, version="0.9.12", dry_run=False,
                 cleanup_sumo_processes=True, python_exe=None,
                 rule_set_id=LEGACY_RULE_SET_ID,
                 disable_visualization=False, disable_hud=True,
                 disable_debug_sensors=True, output_tag_prefix=""):
        self.repo_root = Path(repo_root)
        self.version = version
        self.dry_run = dry_run
        self.cleanup_sumo_processes = cleanup_sumo_processes
        self.python_exe = python_exe or _default_python_exe()
        self.rule_set_id = rule_set_id or LEGACY_RULE_SET_ID
        self.disable_visualization = False
        self.disable_hud = bool(disable_hud)
        self.disable_debug_sensors = bool(disable_debug_sensors)
        self.output_tag_prefix = _safe_token(output_tag_prefix or "")
        self.info_path = self.repo_root / "data_collect_info.json"
        self.opencda_entry = self.repo_root / "opencda.py"
        self.batch_entry = self.repo_root / "scripts" / "gfs" / \
            "batch_episode_runner.py"

    @staticmethod
    def _genes_token(genes):
        payload = json.dumps(list(genes), separators=(",", ":"))
        return hashlib.sha1(payload.encode("utf-8")).hexdigest()[:10]

    @staticmethod
    def _hash_token(value, length=8):
        return hashlib.sha1(str(value).encode("utf-8")).hexdigest()[:length]

    @staticmethod
    def _stage_token(stage_name):
        aliases = {
            "baseline": "bl",
            "single_scene_warmup": "sw",
            "ttc_curriculum": "ttc",
            "flow_curriculum": "flow",
            "speed_curriculum": "spd",
            "mixed_all_scenarios": "mix",
            "final_validation": "val",
        }
        return aliases.get(stage_name, _safe_token(stage_name)[:8])

    @staticmethod
    def _case_token(case):
        sample = _safe_token(case.sample_id or case.case_id)[:16]
        ttc = _safe_token(str(case.ttc_threshold).replace(".", "p"))
        speed = _safe_token(str(case.speed_kmh).replace(".", "p"))
        return _safe_token(
            f"{sample}_f{int(case.flow)}_t{ttc}_v{speed}_s{int(case.seed)}")

    def _run_token(self):
        if not self.output_tag_prefix:
            return ""
        return "r" + self._hash_token(self.output_tag_prefix, 8)

    @staticmethod
    def _individual_token(individual_id):
        text = str(individual_id)
        if text.endswith("_best") or text == "best":
            return "ibest"
        return "i" + GFSScenarioRunner._hash_token(text, 6)

    def _output_tag(self, case, genes, individual_id, stage_name, generation):
        pieces = [
            self._run_token(),
            self._stage_token(stage_name),
            f"g{int(generation)}",
            self._individual_token(individual_id),
            self._case_token(case),
            "p" + self._genes_token(genes),
        ]
        return _safe_token("_".join(piece for piece in pieces if piece))

    def _case_info_payload(self, case, genes, individual_id, output_tag,
                           stage_name, generation):
        return {
            "current_idx": individual_id,
            "label_name": list(case.label_tuple()),
            "gfs_params": decode_genes(genes, self.rule_set_id),
            "rule_set_id": self.rule_set_id,
            "parameter_schema": parameter_schema(self.rule_set_id),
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
            "disable_hud": self.disable_hud,
            "disable_debug_sensors": self.disable_debug_sensors,
            "output_tag": output_tag,
            "run_key": output_tag,
            "stage": stage_name,
            "generation": generation,
        }

    def _write_case_info(self, case, genes, individual_id, output_tag,
                         stage_name, generation):
        payload = self._case_info_payload(
            case, genes, individual_id, output_tag, stage_name, generation)
        self.info_path.write_text(json.dumps(payload), encoding="utf-8")

    def _raw_json_path(self, output_tag):
        return self.repo_root.parent / "opencda_data" / \
            "raw_data_multi_param" / f"{output_tag}.json"

    def _trajectory_csv_path(self, case, output_tag):
        return self.repo_root / "evaluation_outputs" / \
            f"{case.scenario}_{output_tag}" / "trajectory.csv"

    def _artifact_paths(self, case, output_tag):
        if case.scenario == "platoon_split_town06_cosim":
            return "", str(self._trajectory_csv_path(case, output_tag))
        return str(self._raw_json_path(output_tag)), ""

    def _cleanup_sumo(self):
        if not self.cleanup_sumo_processes or os.name != "nt":
            return
        for image_name in ("sumo-gui.exe", "sumo.exe"):
            subprocess.run(
                ["taskkill", "/F", "/T", "/IM", image_name],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False)

    def run_case(self, case, genes, individual_id, stage_name, generation):
        """Run one case and return artifact metadata."""

        output_tag = self._output_tag(
            case, genes, individual_id, stage_name, generation)
        self._write_case_info(
            case, genes, individual_id, output_tag, stage_name, generation)
        raw_path, trajectory_path = self._artifact_paths(case, output_tag)
        if raw_path and Path(raw_path).exists():
            return {
                "status": "cached",
                "retry_count": 0,
                "runtime_sec": 0.0,
                "raw_json_path": raw_path,
                "trajectory_path": "",
                "output_tag": output_tag,
                "error": "",
            }
        if trajectory_path and Path(trajectory_path).exists():
            return {
                "status": "cached",
                "retry_count": 0,
                "runtime_sec": 0.0,
                "raw_json_path": "",
                "trajectory_path": trajectory_path,
                "output_tag": output_tag,
                "error": "",
            }
        if self.dry_run:
            return {
                "status": "dry_run",
                "retry_count": 0,
                "runtime_sec": 0.0,
                "raw_json_path": "",
                "trajectory_path": "",
                "output_tag": output_tag,
                "error": "",
            }

        attempt = 0
        last_error = ""
        start = time.time()
        while attempt <= case.retry_count:
            try:
                self._cleanup_sumo()
                time.sleep(case.startup_buffer_sec)
                command = [
                    self.python_exe,
                    str(self.opencda_entry),
                    "-t",
                    case.scenario,
                    "-v",
                    self.version,
                ]
                subprocess.run(
                    command,
                    cwd=str(self.repo_root),
                    check=True,
                    timeout=case.timeout_sec)
                time.sleep(case.shutdown_buffer_sec)
                raw_path, trajectory_path = self._artifact_paths(
                    case, output_tag)
                if raw_path and not Path(raw_path).exists():
                    raise FileNotFoundError(raw_path)
                if trajectory_path and not Path(trajectory_path).exists():
                    raise FileNotFoundError(trajectory_path)
                self._cleanup_sumo()
                return {
                    "status": "ok",
                    "retry_count": attempt,
                    "runtime_sec": round(time.time() - start, 3),
                    "raw_json_path": raw_path,
                    "trajectory_path": trajectory_path,
                    "output_tag": output_tag,
                    "error": "",
                }
            except Exception as exc:
                last_error = str(exc)
                attempt += 1
                time.sleep(case.shutdown_buffer_sec)
                self._cleanup_sumo()

        return {
            "status": "failed",
            "retry_count": max(0, attempt - 1),
            "runtime_sec": round(time.time() - start, 3),
            "raw_json_path": "",
            "trajectory_path": "",
            "output_tag": output_tag,
            "error": last_error,
        }

    def run_case_batch(self, tasks, stage_name, generation, batch_dir,
                       timeout_sec=0.0, batch_name=None):
        """Run multiple episode tasks through the batch episode runner."""

        batch_dir = Path(batch_dir)
        batch_dir.mkdir(parents=True, exist_ok=True)
        batch_token = _safe_token(batch_name or f"{stage_name}_g{generation}")
        request_path = batch_dir / f"{batch_token}.request.json"
        result_path = batch_dir / f"{batch_token}.result.json"
        progress_path = batch_dir / f"{batch_token}.progress.json"
        info_dir = batch_dir / "episode_info"

        request_tasks = []
        task_lookup = {}
        for task in tasks:
            case = task["case"]
            genes = task["genes"]
            individual_id = task["individual_id"]
            output_tag = self._output_tag(
                case, genes, individual_id, stage_name, generation)
            payload = {
                "task_key": output_tag,
                "output_tag": output_tag,
                "scenario": case.scenario,
                "stage_name": stage_name,
                "generation": generation,
                "individual_id": individual_id,
                "case_id": case.case_id,
                "case_info": self._case_info_payload(
                    case, genes, individual_id, output_tag,
                    stage_name, generation),
            }
            request_tasks.append(payload)
            task_lookup[payload["task_key"]] = (individual_id, case.case_id)

        request_path.write_text(json.dumps({
            "stage_name": stage_name,
            "generation": generation,
            "task_count": len(request_tasks),
            "tasks": request_tasks,
        }, indent=2), encoding="utf-8")
        if result_path.exists():
            result_path.unlink()

        command = [
            self.python_exe,
            str(self.batch_entry),
            "--request-json", str(request_path),
            "--result-json", str(result_path),
            "--progress-json", str(progress_path),
            "--info-dir", str(info_dir),
            "--repo-root", str(self.repo_root),
            "--scenario", tasks[0]["case"].scenario if tasks else
            "platoon_split_town06_cosim",
            "--version", self.version,
        ]
        try:
            completed = subprocess.run(
                command,
                cwd=str(self.repo_root),
                check=False,
                timeout=None if timeout_sec <= 0.0 else timeout_sec)
        except subprocess.TimeoutExpired as exc:
            self._cleanup_sumo()
            raise RuntimeError(
                f"Batch episode runner timed out after {timeout_sec}s. "
                f"Progress file can be reused on resume: {progress_path}"
            ) from exc
        if completed.returncode != 0 and not result_path.exists():
            raise RuntimeError(
                f"Batch episode runner failed with code "
                f"{completed.returncode}: {request_path}")
        if not result_path.exists():
            raise FileNotFoundError(result_path)

        result_payload = json.loads(result_path.read_text(encoding="utf-8"))
        results = {}
        for result in result_payload.get("results", []):
            key = result.get("task_key", "")
            if key in task_lookup:
                results[task_lookup[key]] = {
                    "status": result.get("status", "failed"),
                    "retry_count": 0,
                    "runtime_sec": result.get("runtime_sec", 0.0),
                    "raw_json_path": result.get("raw_json_path", ""),
                    "trajectory_path": result.get("trajectory_path", ""),
                    "output_tag": result.get("output_tag", ""),
                    "error": result.get("error", ""),
                }
        for key, lookup in task_lookup.items():
            if lookup not in results:
                results[lookup] = {
                    "status": "failed",
                    "retry_count": 0,
                    "runtime_sec": 0.0,
                    "raw_json_path": "",
                    "trajectory_path": "",
                    "output_tag": "",
                    "error": f"missing batch result for {key}",
                }
        return results


class GFSTrainingScheduler:
    """Coordinates staged GA training, logging, checkpointing, and plotting."""

    def __init__(self, repo_root, run_dir, stages, ga_trainer_factory,
                 version="0.9.12", dry_run=False, rng_seed=7,
                 case_weights=None, resume=False, start_stage=None,
                 only_stage=False, batch_episodes=False,
                 batch_timeout_sec=0.0, cleanup_sumo_processes=True,
                 python_exe=None, rule_set_id=LEGACY_RULE_SET_ID,
                 disable_visualization=False, disable_hud=True,
                 disable_debug_sensors=True):
        self.repo_root = Path(repo_root)
        self.run_dir = Path(run_dir)
        self.stages = stages
        self.ga_trainer_factory = ga_trainer_factory
        self.rule_set_id = rule_set_id or LEGACY_RULE_SET_ID
        self.runner = GFSScenarioRunner(
            repo_root=self.repo_root,
            version=version,
            dry_run=dry_run,
            cleanup_sumo_processes=cleanup_sumo_processes,
            python_exe=python_exe,
            rule_set_id=self.rule_set_id,
            disable_visualization=disable_visualization,
            disable_hud=disable_hud,
            disable_debug_sensors=disable_debug_sensors,
            output_tag_prefix=self.run_dir.name)
        self.random = random.Random(rng_seed)
        self.case_weights = case_weights
        self.case_csv = self.run_dir / "case_results.csv"
        self.summary_csv = self.run_dir / "generation_summary.csv"
        self.checkpoint_path = self.run_dir / "checkpoint.json"
        self.progress_path = self.run_dir / "progress.json"
        self.resume = resume
        self.start_stage = start_stage
        self.only_stage = only_stage
        self.batch_episodes = batch_episodes
        self.batch_timeout_sec = batch_timeout_sec
        self.disable_visualization = False
        self.disable_hud = bool(disable_hud)
        self.disable_debug_sensors = bool(disable_debug_sensors)

    def write_manifest(self):
        self.run_dir.mkdir(parents=True, exist_ok=True)
        payload = {
            "stages": [stage.to_dict() for stage in self.stages],
            "case_results_csv": str(self.case_csv),
            "generation_summary_csv": str(self.summary_csv),
            "resume": self.resume,
            "start_stage": self.start_stage,
            "only_stage": self.only_stage,
            "batch_episodes": self.batch_episodes,
            "batch_timeout_sec": self.batch_timeout_sec,
            "disable_visualization": self.disable_visualization,
            "disable_hud": self.disable_hud,
            "disable_debug_sensors": self.disable_debug_sensors,
            "output_tag_prefix": self.runner.output_tag_prefix,
            "python_exe": self.runner.python_exe,
            "rule_set_id": self.rule_set_id,
            "parameter_schema": parameter_schema(self.rule_set_id),
        }
        (self.run_dir / "run_manifest.json").write_text(
            json.dumps(payload, indent=2), encoding="utf-8")

    def _select_cases(self, stage):
        if stage.cases_per_individual >= len(stage.cases):
            return list(stage.cases)
        return self.random.sample(stage.cases, stage.cases_per_individual)

    @staticmethod
    def _rule_fields(decoded_params):
        policy = decoded_params.get("gfs_policy", decoded_params)
        outputs = policy.get("rule_outputs", {})
        weights = policy.get("rule_weights", {})
        fields = {
            "rule_set_id": policy.get(
                "rule_set_id", decoded_params.get("rule_set_id", "")),
            "parameter_schema": policy.get(
                "parameter_schema",
                decoded_params.get("parameter_schema", "")),
            "rule_low": outputs.get("low", ""),
            "rule_medium_low": outputs.get("medium_low", ""),
            "rule_medium": outputs.get("medium", ""),
            "rule_medium_high": outputs.get("medium_high", ""),
            "rule_high": outputs.get("high", ""),
            "eta": policy.get("eta", decoded_params.get("gfs_gap_eta", "")),
        }
        for index in range(1, 11):
            fields["rule_weight_R{}".format(index)] = weights.get(
                "R{}".format(index), "")
        return fields

    def _dry_run_metrics(self, case, genes):
        """Cheap deterministic surrogate used for smoke tests and CLI dry-runs."""

        decoded = decode_genes(genes, self.rule_set_id)
        rules = self._rule_fields(decoded)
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
            (float(rules["rule_low"]) - target_low) ** 2 * 1.2 + \
            (float(rules["rule_medium"]) - target_medium) ** 2 * 1.5 + \
            (float(rules["rule_high"]) - target_high) ** 2 * 1.2
        if rules["rule_set_id"] == WEIGHTED_10RULE_RULE_SET_ID:
            target_medium_low = (target_low + target_medium) / 2.0
            target_medium_high = (target_medium + target_high) / 2.0
            cost += (
                (float(rules["rule_medium_low"]) -
                 target_medium_low) ** 2 * 0.8 +
                (float(rules["rule_medium_high"]) -
                 target_medium_high) ** 2 * 0.8)
            cost += sum(
                (float(rules["rule_weight_R{}".format(index)]) - 1.0) ** 2
                for index in range(1, 11)
            ) * 0.02
            output_values = [
                float(rules["rule_low"]),
                float(rules["rule_medium_low"]),
                float(rules["rule_medium"]),
                float(rules["rule_medium_high"]),
                float(rules["rule_high"]),
            ]
        else:
            cost += (float(rules["eta"]) - target_eta) ** 2 * 0.15
            output_values = [
                float(rules["rule_low"]),
                float(rules["rule_medium"]),
                float(rules["rule_high"]),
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

    def _metrics_from_run_result(self, case, genes, run_result):
        if run_result["status"] in ("ok", "cached"):
            return parse_case_artifact(
                trajectory_path=run_result.get("trajectory_path"),
                raw_json_path=run_result.get("raw_json_path"),
                weights=self.case_weights)
        if run_result["status"] == "dry_run":
            return self._dry_run_metrics(case, genes)
        return {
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

    def _case_result_row(self, stage, generation, individual_id, genes, case,
                         run_result, metrics, rule_fields, phase):
        return {
            "stage": stage.name,
            "phase": phase,
            "generation": generation,
            "individual_id": individual_id,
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
            **rule_fields,
            "genes_json": json.dumps(list(genes)),
        }

    def _score_from_run_results(self, stage, generation, individual_id, genes,
                                selected_cases, run_results, phase="train"):
        decoded = decode_genes(genes, self.rule_set_id)
        rule_fields = self._rule_fields(decoded)
        case_rows = []
        for case in selected_cases:
            run_result = run_results[case.case_id]
            metrics = self._metrics_from_run_result(case, genes, run_result)
            row = self._case_result_row(
                stage, generation, individual_id, genes, case,
                run_result, metrics, rule_fields, phase)
            append_csv_row(self.case_csv, CASE_RESULT_FIELDS, row)
            case_rows.append(row)

        total_cost = sum(row["total_cost"] for row in case_rows) / \
            max(len(case_rows), 1)
        thresholds = [
            row["avg_gfs_threshold"] for row in case_rows
            if row["avg_gfs_threshold"] not in ("", None)
        ]
        outputs = [
            row["avg_gfs_output"] for row in case_rows
            if row["avg_gfs_output"] not in ("", None)
        ]
        return {
            "cost": total_cost,
            "fitness": compute_fitness(total_cost),
            "individual_id": individual_id,
            "metadata": {
                "decoded_params": decoded,
                "evaluated_case_ids": [
                    case.case_id for case in selected_cases
                ],
                "mean_gfs_threshold": sum(thresholds) / len(thresholds)
                if thresholds else "",
                "mean_gfs_output": sum(outputs) / len(outputs)
                if outputs else "",
            },
        }

    def _score_individual(self, stage, generation, individual_id, genes,
                          cases_override=None, phase="train"):
        selected_cases = cases_override if cases_override is not None else \
            self._select_cases(stage)
        run_results = {}
        for case in selected_cases:
            run_results[case.case_id] = self.runner.run_case(
                case, genes, individual_id, stage.name, generation)
        return self._score_from_run_results(
            stage, generation, individual_id, genes, selected_cases,
            run_results, phase=phase)

    def _score_selected_cases(self, stage, generation, individual_id, genes,
                              selected_cases, phase="train",
                              batch_name=None):
        if self.batch_episodes and not self.runner.dry_run:
            tasks = [
                {
                    "case": case,
                    "genes": genes,
                    "individual_id": individual_id,
                }
                for case in selected_cases
            ]
            batch_results = self.runner.run_case_batch(
                tasks,
                stage.name,
                generation,
                self.run_dir / "batch_episodes" / stage.name,
                timeout_sec=self.batch_timeout_sec,
                batch_name=batch_name)
            run_results = {
                case.case_id: batch_results[(individual_id, case.case_id)]
                for case in selected_cases
            }
            return self._score_from_run_results(
                stage, generation, individual_id, genes, selected_cases,
                run_results, phase=phase)
        return self._score_individual(
            stage,
            generation,
            individual_id,
            genes,
            cases_override=selected_cases,
            phase=phase)

    def _write_checkpoint(self, stage_index, stage_name, generation, best):
        payload = {
            "stage_index": stage_index,
            "stage": stage_name,
            "generation": generation,
            "best": best,
        }
        self.checkpoint_path.write_text(
            json.dumps(payload, indent=2), encoding="utf-8")

    def _write_progress(self, stage_index, stage_name, best_genes,
                        best_result):
        payload = {
            "completed_stage_index": stage_index,
            "completed_stage_name": stage_name,
            "best_genes": list(best_genes),
            "best_result": best_result,
            "updated_at": round(time.time(), 3),
        }
        self.progress_path.write_text(
            json.dumps(payload, indent=2), encoding="utf-8")

    def _stage_index_by_name(self, stage_name):
        for index, stage in enumerate(self.stages):
            if stage.name == stage_name:
                return index
        raise ValueError(f"Unknown GFS training stage: {stage_name}")

    def _load_resume_state(self):
        start_index = 0
        best_genes = default_genes(self.rule_set_id)
        best_result = None

        if self.start_stage:
            start_index = self._stage_index_by_name(self.start_stage)

        if not self.resume:
            return start_index, best_genes, best_result

        if self.progress_path.exists():
            progress = json.loads(
                self.progress_path.read_text(encoding="utf-8"))
            best_genes = progress.get("best_genes", best_genes)
            best_result = progress.get("best_result", best_result)
            if not self.start_stage:
                start_index = int(progress.get(
                    "completed_stage_index", -1)) + 1
            return start_index, best_genes, best_result

        if self.checkpoint_path.exists():
            checkpoint = json.loads(
                self.checkpoint_path.read_text(encoding="utf-8"))
            best_result = checkpoint.get("best", best_result)
            if best_result and best_result.get("genes"):
                best_genes = best_result["genes"]
            if not self.start_stage:
                # Without a completed-stage progress marker, the latest
                # checkpoint may be mid-stage. Resume conservatively by
                # rerunning that stage with the checkpoint best as seed.
                start_index = int(checkpoint.get("stage_index", 0))

        return start_index, best_genes, best_result

    def _record_evaluation_stage(self, stage_index, stage, genes):
        individual_id = f"{stage.name}_best"
        result = self._score_selected_cases(
            stage,
            0,
            individual_id,
            genes,
            stage.cases,
            phase=stage.stage_type,
            batch_name=f"{stage.name}_g0_{individual_id}_{stage.stage_type}")
        scored = [{
            "genes": list(genes),
            "cost": result["cost"],
            "fitness": result["fitness"],
            "individual_id": individual_id,
            "metadata": result["metadata"],
        }]
        summary = summarize_generation(stage.name, 0, scored)
        append_csv_row(self.summary_csv, GENERATION_SUMMARY_FIELDS, summary)
        self._write_checkpoint(stage_index, stage.name, 0, scored[0])
        return scored[0]

    def run(self):
        """Run all configured stages."""

        self.write_manifest()
        start_index, best_genes, best_result = self._load_resume_state()
        if start_index >= len(self.stages):
            return {
                "best": best_result,
                "case_csv": str(self.case_csv),
                "summary_csv": str(self.summary_csv),
            }
        end_index = start_index + 1 if self.only_stage else len(self.stages)

        for stage_index in range(start_index, end_index):
            stage = self.stages[stage_index]
            if stage.stage_type in ("evaluation", "validation"):
                best_result = self._record_evaluation_stage(
                    stage_index, stage, best_genes)
                best_genes = best_result["genes"]
                self._write_progress(
                    stage_index, stage.name, best_genes, best_result)
                continue

            individual_counter = 0
            generation_cases = {}

            def cases_for_generation(generation):
                if generation not in generation_cases:
                    generation_cases[generation] = self._select_cases(stage)
                return generation_cases[generation]

            def evaluator(genes, generation):
                nonlocal individual_counter
                individual_id = \
                    f"{stage.name}_g{generation}_i{individual_counter}"
                individual_counter += 1
                return self._score_individual(
                    stage,
                    generation,
                    individual_id,
                    genes,
                    cases_override=cases_for_generation(generation),
                    phase="train")

            def batch_evaluator(population, generation):
                nonlocal individual_counter
                selected_cases = cases_for_generation(generation)
                task_groups = []
                tasks = []
                for genes in population:
                    individual_id = \
                        f"{stage.name}_g{generation}_i{individual_counter}"
                    individual_counter += 1
                    task_groups.append((individual_id, genes))
                    for case in selected_cases:
                        tasks.append({
                            "case": case,
                            "genes": genes,
                            "individual_id": individual_id,
                        })
                batch_results = self.runner.run_case_batch(
                    tasks,
                    stage.name,
                    generation,
                    self.run_dir / "batch_episodes" / stage.name,
                    timeout_sec=self.batch_timeout_sec,
                    batch_name=f"{stage.name}_g{generation}_train")
                scored = []
                for individual_id, genes in task_groups:
                    run_results = {
                        case.case_id: batch_results[
                            (individual_id, case.case_id)]
                        for case in selected_cases
                    }
                    result = self._score_from_run_results(
                        stage,
                        generation,
                        individual_id,
                        genes,
                        selected_cases,
                        run_results,
                        phase="train")
                    scored.append({
                        "genes": list(genes),
                        "cost": result["cost"],
                        "fitness": result["fitness"],
                        "individual_id": individual_id,
                        "metadata": result["metadata"],
                    })
                return scored

            def on_generation(generation, scored_population, best_overall):
                summary = summarize_generation(
                    stage.name, generation, scored_population)
                if stage.full_eval_elites and \
                        stage.cases_per_individual < len(stage.cases):
                    best = scored_population[0]
                    best_id = best.get("individual_id", "best")
                    validation = self._score_selected_cases(
                        stage,
                        generation,
                        f"{best_id}_validation",
                        best["genes"],
                        stage.cases,
                        phase="generation_validation",
                        batch_name=f"{stage.name}_g{generation}_"
                        f"{best_id}_validation")
                    summary["best_validation_cost"] = validation["cost"]
                append_csv_row(
                    self.summary_csv,
                    GENERATION_SUMMARY_FIELDS,
                    summary)
                self._write_checkpoint(
                    stage_index, stage.name, generation, best_overall)

            trainer_kwargs = {
                "evaluator": evaluator,
                "max_generations": stage.generations,
                "seed_individual": best_genes,
                "output_dir": self.run_dir / "checkpoints" / stage.name,
                "on_generation": on_generation,
            }
            if self.batch_episodes and not self.runner.dry_run:
                trainer_kwargs["batch_evaluator"] = batch_evaluator
            trainer = self.ga_trainer_factory(**trainer_kwargs)
            stage_result = trainer.run()
            stage_best = stage_result["best"]
            if stage_best:
                best_genes = stage_best["genes"]
                best_result = stage_best
                self._write_progress(
                    stage_index, stage.name, best_genes, best_result)

        return {
            "best": best_result,
            "case_csv": str(self.case_csv),
            "summary_csv": str(self.summary_csv),
        }
