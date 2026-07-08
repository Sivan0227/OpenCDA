from pathlib import Path
from collections import defaultdict
import csv
import json
import os
from types import SimpleNamespace

from opencda.core.application.platooning.gfs.training import \
    GFSGATrainer, compute_episode_cost, compute_fitness
from opencda.core.application.platooning.gfs.training.fitness import \
    DEFAULT_FAIL_COST, compute_braking_intervention_cost, \
    compute_lateral_maneuver_cost, compute_longitudinal_cost, \
    compute_waiting_cost
from opencda.core.application.platooning.gfs.training.parameter_codec import \
    WEIGHTED_10RULE_RULE_SET_ID, decode_genes, default_genes, \
    encode_policy_params, parameter_bounds, parameter_schema
from opencda.core.application.platooning.gfs.training.plan import \
    GFSScenarioCase, GFSTrainingStage, build_default_cases, \
    build_default_training_plan
from opencda.core.application.platooning.gfs.training.scheduler import \
    GFSTrainingScheduler
import opencda.core.application.platooning.gfs.training.scheduler as \
    scheduler_module
from scripts.gfs.train_gfs import build_training_grid
from scripts.gfs import batch_episode_runner


def _sample_rows():
    return [
        {
            "vehicle_type": "CAV",
            "vehicle_id": "1",
            "time": "0.0",
            "spd": "10.0",
            "y": "0.0",
            "status": "MAINTINING",
            "debug_dece_needed": "0.0",
            "debug_gfs_cost_active": "True",
        },
        {
            "vehicle_type": "CAV",
            "vehicle_id": "1",
            "time": "1.0",
            "spd": "8.0",
            "y": "0.5",
            "status": "WAITING_LANE_CHANGING",
            "debug_dece_needed": "4.0",
            "debug_gfs_cost_active": "True",
        },
        {
            "vehicle_type": "CAV",
            "vehicle_id": "1",
            "time": "2.0",
            "spd": "8.0",
            "y": "1.0",
            "status": "EMERGENCY_LANE_CHANGING",
            "debug_dece_needed": "4.0",
            "debug_gfs_cost_active": "True",
        },
        {
            "vehicle_type": "CAV",
            "vehicle_id": "1",
            "time": "3.0",
            "spd": "8.0",
            "y": "1.5",
            "status": "SINGLE",
            "debug_dece_needed": "0.0",
            "debug_gfs_cost_active": "False",
        },
    ]


def test_compute_episode_cost_components():
    result = compute_episode_cost(_sample_rows(), a_max=9.0, lambda_r=1.0)

    assert result["F_safe"] == 1
    assert result["J_B"] > 0.0
    assert result["J_wait"] == 0.0
    assert result["J_L"] >= 0.0
    assert result["J_lon"] == result["J_B"]
    assert result["J_lat_comfort"] == result["J_L"]
    assert result["total_cost"] >= result["J_lon"]
    assert compute_fitness(result["total_cost"]) > 0.0


def test_cost_normalizes_by_collection_window_not_absolute_time():
    rows = [
        {
            "vehicle_type": "CAV",
            "vehicle_id": "1",
            "time": "17.0",
            "spd": "10.0",
            "y": "0.0",
            "status": "MAINTINING",
            "debug_dece_needed": "0.0",
            "debug_gfs_cost_active": "True",
        },
        {
            "vehicle_type": "CAV",
            "vehicle_id": "1",
            "time": "18.0",
            "spd": "8.0",
            "y": "0.0",
            "status": "EMERGENCY_DECELERATING",
            "debug_dece_needed": "0.0",
            "debug_gfs_cost_active": "True",
        },
        {
            "vehicle_type": "CAV",
            "vehicle_id": "1",
            "time": "19.0",
            "spd": "8.0",
            "y": "0.0",
            "status": "WAITING_LANE_CHANGING",
            "debug_dece_needed": "5.0",
            "debug_gfs_cost_active": "True",
        },
        {
            "vehicle_type": "CAV",
            "vehicle_id": "1",
            "time": "20.0",
            "spd": "8.0",
            "y": "0.0",
            "status": "MAINTINING",
            "debug_dece_needed": "0.0",
            "debug_gfs_cost_active": "True",
        },
    ]

    assert abs(compute_longitudinal_cost(rows, a_max=10.0) -
               compute_braking_intervention_cost(rows, b_ref=10.0)) < 1e-9
    assert abs(compute_waiting_cost(rows, a_max=10.0, lambda_r=1.0) -
               (1.25 / 18.0)) < 1e-9


def test_unsafe_episode_receives_fail_cost():
    rows = _sample_rows()
    rows[1]["debug_dece_needed"] = "12.0"

    result = compute_episode_cost(rows, a_max=9.0)

    assert result["F_safe"] == 0
    assert "required_deceleration_exceeds_physical_limit" in \
        result["safety_fail_reasons"]
    assert result["total_cost"] == DEFAULT_FAIL_COST


def test_lateral_maneuver_cost_default_has_no_fixed_lane_change_term():
    rows = [
        {
            "vehicle_type": "CAV",
            "vehicle_id": "1",
            "time": "0.0",
            "spd": "8.0",
            "y": "0.0",
            "status": "EMERGENCY_LANE_CHANGING",
            "debug_gfs_cost_active": "True",
        },
        {
            "vehicle_type": "CAV",
            "vehicle_id": "1",
            "time": "1.0",
            "spd": "8.0",
            "y": "0.0",
            "status": "EMERGENCY_LANE_CHANGING",
            "debug_gfs_cost_active": "True",
        },
        {
            "vehicle_type": "CAV",
            "vehicle_id": "1",
            "time": "2.0",
            "spd": "8.0",
            "y": "0.0",
            "status": "EMERGENCY_LANE_CHANGING",
            "debug_gfs_cost_active": "True",
        },
    ]

    assert compute_lateral_maneuver_cost(rows, ay_ref=3.0) == 0.0


def test_lateral_maneuver_cost_allows_explicit_fixed_lane_change_term():
    rows = _sample_rows()
    cost = compute_lateral_maneuver_cost(
        rows,
        lane_change_cost=0.20,
        ay_ref=3.0)

    assert cost > 0.0


def test_ga_trainer_runs_and_checkpoints(tmp_path):
    def evaluator(genes, generation):
        cost = sum(value * value for value in genes)
        return {"cost": cost, "fitness": 1.0 / (cost + 1e-6)}

    trainer = GFSGATrainer(
        parameter_bounds=[(-1.0, 1.0), (-1.0, 1.0), (-1.0, 1.0)],
        evaluator=evaluator,
        population_size=8,
        max_generations=5,
        elite_count=2,
        output_dir=tmp_path,
    )
    result = trainer.run()

    assert result["best"] is not None
    assert len(result["history"]) >= 1
    assert (tmp_path / "best_individual.json").exists()


def test_training_grid_matches_requested_odd_grid():
    cases = build_training_grid(
        current_flow=1200,
        lane_change_time=2.5,
        platoon_length=6,
        accept_dece=9.0,
    )
    labels = [case.label_tuple() for case in cases]

    assert len(cases) == 75
    assert (0.0, 2.0, 9.0, 0, 0, 6, 2.5) in labels
    assert (0.0, 3.5, 9.0, 1200, 1200, 6, 2.5) in labels
    assert (0.0, 4.0, 9.0, 2400, 2400, 6, 2.5) in labels
    assert {case.speed_kmh for case in cases} == {80.0, 90.0, 100.0}


def test_lhs_cases_expand_shared_random_seeds():
    cases = build_default_cases(
        current_flow=1200,
        sample_count=4,
        seed_count=3,
        lhs_seed=11,
        odd_split="train",
    )

    assert len(cases) == 12
    assert sorted({case.seed for case in cases}) == [0, 1, 2]
    assert len({case.sample_id for case in cases}) == 4
    assert {case.odd_split for case in cases} == {"train"}
    assert all(case.speed_kmh in {80.0, 90.0, 100.0} for case in cases)


def test_parameter_codec_sorts_rule_outputs():
    decoded = decode_genes([0.35, 0.25, 0.20, 0.6])
    outputs = decoded["gfs_policy"]["rule_outputs"]

    assert outputs["low"] <= outputs["medium"] <= outputs["high"]
    assert decoded["gfs_gap_eta"] == 0.6


def test_parameter_codec_gene_lengths_are_variant_specific():
    assert len(parameter_bounds()) == 4
    assert len(default_genes()) == 4
    assert len(parameter_bounds(WEIGHTED_10RULE_RULE_SET_ID)) == 15
    assert len(default_genes(WEIGHTED_10RULE_RULE_SET_ID)) == 15
    assert parameter_schema(WEIGHTED_10RULE_RULE_SET_ID) == \
        "5_outputs_10_rule_weights"


def test_weighted_parameter_codec_constraints_and_round_trip():
    decoded = decode_genes(
        [0.3, 0.2, 0.4, 0.35, 0.7] +
        [0.2, 2.0, 1.1, 1.0, 0.9, 1.2, 1.3, 1.4, 1.5, 0.5],
        rule_set_id=WEIGHTED_10RULE_RULE_SET_ID)
    policy = decoded["gfs_policy"]
    outputs = policy["rule_outputs"]
    weights = policy["rule_weights"]

    assert policy["rule_set_id"] == WEIGHTED_10RULE_RULE_SET_ID
    assert outputs["low"] <= outputs["medium_low"] <= \
        outputs["medium"] <= outputs["medium_high"] <= outputs["high"]
    assert weights["R1"] == 0.5
    assert weights["R2"] == 1.5
    assert len(encode_policy_params(decoded)) == 15


def test_legacy_policy_params_without_rule_set_id_still_encode():
    payload = {
        "gfs_policy": {
            "rule_outputs": {
                "low": 0.2,
                "medium": 0.55,
                "high": 0.9,
            },
            "eta": 0.7,
        },
        "gfs_gap_eta": 0.7,
    }

    genes = encode_policy_params(payload)
    decoded = decode_genes(genes)

    assert genes == [0.2, 0.55, 0.9, 0.7]
    assert decoded["gfs_policy"]["rule_set_id"] == "legacy_5rule_v1"


def test_default_training_plan_has_curriculum_and_validation():
    stages = build_default_training_plan(current_flow=1200)
    names = [stage.name for stage in stages]

    assert names[0] == "baseline"
    assert "speed_curriculum" in names
    assert "mixed_all_scenarios" in names
    assert names[-1] == "final_validation"
    assert len(stages[0].cases) == 52
    assert stages[0].cases[0].scenario == "platoon_split_town06_cosim"
    assert stages[0].cases[0].sim_duration == 40.0


def test_training_scheduler_dry_run_writes_logs(tmp_path):
    case = GFSScenarioCase(
        case_id="flow10_ttc3p5_seed0",
        flow=10,
        ttc_threshold=3.5,
        startup_buffer_sec=0.0,
        shutdown_buffer_sec=0.0,
        timeout_sec=1.0)
    stages = [
        GFSTrainingStage(
            name="baseline",
            cases=[case],
            generations=1,
            cases_per_individual=1,
            stage_type="evaluation",
            full_eval_elites=False),
        GFSTrainingStage(
            name="warmup",
            cases=[case],
            generations=1,
            cases_per_individual=1,
            full_eval_elites=False),
    ]

    def factory(evaluator, max_generations, seed_individual=None,
                output_dir=None, on_generation=None):
        return GFSGATrainer(
            parameter_bounds=parameter_bounds(),
            evaluator=evaluator,
            population_size=4,
            max_generations=max_generations,
            elite_count=1,
            output_dir=output_dir,
            seed_individual=seed_individual,
            on_generation=on_generation)

    scheduler = GFSTrainingScheduler(
        repo_root=Path.cwd(),
        run_dir=tmp_path,
        stages=stages,
        ga_trainer_factory=factory,
        dry_run=True)
    result = scheduler.run()

    assert Path(result["case_csv"]).exists()
    assert Path(result["summary_csv"]).exists()
    assert (tmp_path / "checkpoint.json").exists()
    assert (tmp_path / "progress.json").exists()


def test_training_scheduler_dry_run_supports_weighted_rule_set(tmp_path):
    case = GFSScenarioCase(
        case_id="weighted_flow10_ttc3p5_seed0",
        flow=10,
        ttc_threshold=3.5,
        startup_buffer_sec=0.0,
        shutdown_buffer_sec=0.0,
        timeout_sec=1.0)
    stages = [
        GFSTrainingStage(
            name="baseline",
            cases=[case],
            generations=1,
            cases_per_individual=1,
            stage_type="evaluation",
            full_eval_elites=False),
    ]

    def factory(evaluator, max_generations, seed_individual=None,
                output_dir=None, on_generation=None):
        return GFSGATrainer(
            parameter_bounds=parameter_bounds(WEIGHTED_10RULE_RULE_SET_ID),
            evaluator=evaluator,
            population_size=4,
            max_generations=max_generations,
            elite_count=1,
            output_dir=output_dir,
            seed_individual=seed_individual,
            on_generation=on_generation)

    scheduler = GFSTrainingScheduler(
        repo_root=Path.cwd(),
        run_dir=tmp_path,
        stages=stages,
        ga_trainer_factory=factory,
        dry_run=True,
        rule_set_id=WEIGHTED_10RULE_RULE_SET_ID)
    result = scheduler.run()

    with open(result["case_csv"], newline="", encoding="utf-8") as csv_file:
        rows = list(csv.DictReader(csv_file))
    manifest = json.loads(
        (tmp_path / "run_manifest.json").read_text(encoding="utf-8"))

    assert rows[0]["rule_set_id"] == WEIGHTED_10RULE_RULE_SET_ID
    assert rows[0]["parameter_schema"] == "5_outputs_10_rule_weights"
    assert rows[0]["rule_medium_low"] != ""
    assert rows[0]["rule_weight_R10"] != ""
    assert manifest["rule_set_id"] == WEIGHTED_10RULE_RULE_SET_ID


def test_training_scheduler_uses_generation_common_cases(tmp_path):
    cases = [
        GFSScenarioCase(
            case_id=f"mixed_case_{index}",
            flow=600 * (index % 5),
            ttc_threshold=2.0 + 0.5 * (index % 5),
            startup_buffer_sec=0.0,
            shutdown_buffer_sec=0.0,
            timeout_sec=1.0)
        for index in range(5)
    ]
    stages = [
        GFSTrainingStage(
            name="mixed_all_scenarios",
            cases=cases,
            generations=2,
            cases_per_individual=2,
            full_eval_elites=False),
    ]

    def factory(evaluator, max_generations, seed_individual=None,
                output_dir=None, on_generation=None):
        return GFSGATrainer(
            parameter_bounds=parameter_bounds(),
            evaluator=evaluator,
            population_size=4,
            max_generations=max_generations,
            elite_count=1,
            output_dir=output_dir,
            seed_individual=seed_individual,
            on_generation=on_generation)

    scheduler = GFSTrainingScheduler(
        repo_root=Path.cwd(),
        run_dir=tmp_path,
        stages=stages,
        ga_trainer_factory=factory,
        dry_run=True,
        rng_seed=13)
    calls = []

    def recording_run_case(case, genes, individual_id, stage_name, generation):
        del genes, stage_name
        calls.append((generation, individual_id, case.case_id))
        return {
            "status": "dry_run",
            "retry_count": 0,
            "runtime_sec": 0.0,
            "raw_json_path": "",
            "trajectory_path": "",
            "output_tag": f"{individual_id}_{case.case_id}",
            "error": "",
        }

    scheduler.runner.run_case = recording_run_case
    scheduler.run()

    by_generation = defaultdict(lambda: defaultdict(list))
    for generation, individual_id, case_id in calls:
        by_generation[generation][individual_id].append(case_id)

    assert set(by_generation) == {0, 1}
    for individuals in by_generation.values():
        case_sequences = {tuple(case_ids) for case_ids in individuals.values()}
        assert len(case_sequences) == 1
        assert len(next(iter(case_sequences))) == 2


def test_training_scheduler_batch_uses_generation_common_cases(tmp_path):
    cases = [
        GFSScenarioCase(
            case_id=f"batch_case_{index}",
            flow=600 * (index % 5),
            ttc_threshold=2.0 + 0.5 * (index % 5),
            startup_buffer_sec=0.0,
            shutdown_buffer_sec=0.0,
            timeout_sec=1.0)
        for index in range(5)
    ]
    stages = [
        GFSTrainingStage(
            name="mixed_all_scenarios",
            cases=cases,
            generations=1,
            cases_per_individual=2,
            full_eval_elites=False),
    ]

    def factory(evaluator, max_generations, seed_individual=None,
                output_dir=None, on_generation=None, batch_evaluator=None):
        return GFSGATrainer(
            parameter_bounds=parameter_bounds(),
            evaluator=evaluator,
            population_size=4,
            max_generations=max_generations,
            elite_count=1,
            output_dir=output_dir,
            seed_individual=seed_individual,
            on_generation=on_generation,
            batch_evaluator=batch_evaluator)

    scheduler = GFSTrainingScheduler(
        repo_root=Path.cwd(),
        run_dir=tmp_path,
        stages=stages,
        ga_trainer_factory=factory,
        dry_run=False,
        batch_episodes=True,
        rng_seed=17)
    submitted = []

    def recording_run_case_batch(tasks, stage_name, generation, batch_dir,
                                 timeout_sec=0.0, batch_name=None):
        del stage_name, batch_dir, timeout_sec, batch_name
        submitted.extend([
            (generation, task["individual_id"], task["case"].case_id)
            for task in tasks
        ])
        return {
            (task["individual_id"], task["case"].case_id): {
                "status": "dry_run",
                "retry_count": 0,
                "runtime_sec": 0.0,
                "raw_json_path": "",
                "trajectory_path": "",
                "output_tag": "",
                "error": "",
            }
            for task in tasks
        }

    scheduler.runner.run_case_batch = recording_run_case_batch
    scheduler.run()

    by_generation = defaultdict(lambda: defaultdict(list))
    for generation, individual_id, case_id in submitted:
        by_generation[generation][individual_id].append(case_id)

    assert set(by_generation) == {0}
    for individuals in by_generation.values():
        case_sequences = {tuple(case_ids) for case_ids in individuals.values()}
        assert len(case_sequences) == 1
        assert len(next(iter(case_sequences))) == 2


def test_training_output_tag_depends_on_genes(tmp_path):
    case = GFSScenarioCase(
        case_id="case_same",
        flow=1200,
        ttc_threshold=3.5)
    scheduler = GFSTrainingScheduler(
        repo_root=Path.cwd(),
        run_dir=tmp_path,
        stages=[],
        ga_trainer_factory=lambda **kwargs: None,
        dry_run=True)

    first = scheduler.runner._output_tag(
        case, [0.1, 0.4, 0.8, 0.6], "individual", "stage", 0)
    second = scheduler.runner._output_tag(
        case, [0.2, 0.4, 0.8, 0.6], "individual", "stage", 0)

    assert first != second
    assert "case_same" in first


def test_batch_episode_runner_resumes_completed_tasks(tmp_path):
    request_path = tmp_path / "request.json"
    result_path = tmp_path / "result.json"
    progress_path = tmp_path / "progress.json"
    info_dir = tmp_path / "episode_info"
    scenario = "fake_scenario"
    completed_result = {
        "task_key": "task_1",
        "output_tag": "tag_1",
        "status": "ok",
        "runtime_sec": 1.0,
        "trajectory_path": "already_done.csv",
        "raw_json_path": "",
        "error": "",
    }
    request = {
        "tasks": [
            {
                "task_key": "task_1",
                "output_tag": "tag_1",
                "scenario": scenario,
                "case_info": {"output_tag": "tag_1"},
            },
            {
                "task_key": "task_2",
                "output_tag": "tag_2",
                "scenario": scenario,
                "case_info": {"output_tag": "tag_2"},
            },
        ],
    }
    request_path.write_text(json.dumps(request), encoding="utf-8")
    progress_path.write_text(json.dumps({
        "completed": {"task_1": completed_result},
        "failed": {},
    }), encoding="utf-8")

    calls = []

    class FakeScenarioModule:
        @staticmethod
        def run_scenario(opt, scenario_params):
            del opt, scenario_params
            info_path = os.environ["OPENCDA_DATA_COLLECT_INFO_PATH"]
            info = json.loads(Path(info_path).read_text(encoding="utf-8"))
            output_tag = info["output_tag"]
            calls.append(output_tag)
            trajectory = tmp_path / "evaluation_outputs" / \
                f"{scenario}_{output_tag}" / "trajectory.csv"
            trajectory.parent.mkdir(parents=True, exist_ok=True)
            trajectory.write_text(
                "vehicle_type,vehicle_id,time,spd,y,status\n",
                encoding="utf-8")

    original_import_module = batch_episode_runner.importlib.import_module
    original_load_params = batch_episode_runner._load_scenario_params
    try:
        batch_episode_runner.importlib.import_module = \
            lambda name: FakeScenarioModule
        batch_episode_runner._load_scenario_params = \
            lambda *args, **kwargs: {"world": {"client_port": 2000}}
        output = batch_episode_runner.run_batch(SimpleNamespace(
            request_json=str(request_path),
            result_json=str(result_path),
            progress_json=str(progress_path),
            info_dir=str(info_dir),
            repo_root=str(tmp_path),
            scenario=scenario,
            version="0.9.12",
            rerun=False,
            stop_on_failure=False,
            no_reuse_world=True,
            no_cleanup_world=True))
    finally:
        batch_episode_runner.importlib.import_module = original_import_module
        batch_episode_runner._load_scenario_params = original_load_params

    progress = json.loads(progress_path.read_text(encoding="utf-8"))

    assert calls == ["tag_2"]
    assert output["completed_count"] == 2
    assert output["failed_count"] == 0
    assert set(progress["completed"]) == {"task_1", "task_2"}
    assert progress["completed"]["task_1"] == completed_result


def test_batch_runner_does_not_reuse_stale_result_file(tmp_path):
    case = GFSScenarioCase(
        case_id="stale_case",
        flow=1200,
        ttc_threshold=3.5)
    runner = scheduler_module.GFSScenarioRunner(
        repo_root=Path.cwd(),
        dry_run=False,
        python_exe="python")
    stale_result = tmp_path / "batch.result.json"
    stale_result.write_text(json.dumps({
        "results": [{
            "task_key": "stale",
            "status": "ok",
            "trajectory_path": "old.csv",
        }]
    }), encoding="utf-8")

    original_run = scheduler_module.subprocess.run
    try:
        scheduler_module.subprocess.run = \
            lambda *args, **kwargs: SimpleNamespace(returncode=1)
        try:
            runner.run_case_batch(
                [{
                    "case": case,
                    "genes": [0.1, 0.4, 0.8, 0.6],
                    "individual_id": "individual",
                }],
                "stage",
                0,
                tmp_path,
                batch_name="batch")
        except RuntimeError:
            pass
        else:
            raise AssertionError("Expected stale result run to fail")
    finally:
        scheduler_module.subprocess.run = original_run

    assert not stale_result.exists()


def test_training_scheduler_resume_skips_completed_stage(tmp_path):
    case = GFSScenarioCase(
        case_id="flow10_ttc3p5_seed0",
        flow=10,
        ttc_threshold=3.5,
        startup_buffer_sec=0.0,
        shutdown_buffer_sec=0.0,
        timeout_sec=1.0)
    stages = [
        GFSTrainingStage(
            name="baseline",
            cases=[case],
            generations=1,
            cases_per_individual=1,
            stage_type="evaluation",
            full_eval_elites=False),
        GFSTrainingStage(
            name="warmup",
            cases=[case],
            generations=1,
            cases_per_individual=1,
            full_eval_elites=False),
    ]

    def factory(evaluator, max_generations, seed_individual=None,
                output_dir=None, on_generation=None):
        return GFSGATrainer(
            parameter_bounds=parameter_bounds(),
            evaluator=evaluator,
            population_size=4,
            max_generations=max_generations,
            elite_count=1,
            output_dir=output_dir,
            seed_individual=seed_individual,
            on_generation=on_generation)

    first = GFSTrainingScheduler(
        repo_root=Path.cwd(),
        run_dir=tmp_path,
        stages=stages,
        ga_trainer_factory=factory,
        dry_run=True,
        start_stage="baseline",
        only_stage=True)
    first.run()
    progress = json.loads(
        (tmp_path / "progress.json").read_text(encoding="utf-8"))
    assert progress["completed_stage_name"] == "baseline"

    second = GFSTrainingScheduler(
        repo_root=Path.cwd(),
        run_dir=tmp_path,
        stages=stages,
        ga_trainer_factory=factory,
        dry_run=True,
        resume=True)
    second.run()
    progress = json.loads(
        (tmp_path / "progress.json").read_text(encoding="utf-8"))
    assert progress["completed_stage_name"] == "warmup"
