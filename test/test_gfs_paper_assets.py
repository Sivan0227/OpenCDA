import csv
import json
from types import SimpleNamespace

from scripts.gfs.generate_paper_assets import build_assets
from scripts.gfs.validate_gfs_policy import (
    extract_from_training_run,
    summarize_validation,
)


def _write_csv(path, fieldnames, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key, "") for key in fieldnames})


def _sample_training_run(tmp_path):
    run_dir = tmp_path / "training_run"
    case_fields = [
        "stage",
        "phase",
        "generation",
        "individual_id",
        "case_id",
        "flow",
        "ttc_threshold",
        "seed",
        "status",
        "retry_count",
        "runtime_sec",
        "J_lon",
        "J_wait",
        "J_lat_comfort",
        "total_cost",
        "fitness",
        "avg_gfs_threshold",
        "avg_gfs_output",
        "rule_low",
        "rule_medium",
        "rule_high",
        "eta",
        "genes_json",
        "output_tag",
        "trajectory_path",
        "raw_json_path",
        "error",
    ]
    case_rows = [
        {
            "stage": "baseline",
            "phase": "evaluation",
            "generation": 0,
            "individual_id": "baseline_best",
            "case_id": "flow10_ttc3p5_seed0",
            "flow": 10,
            "ttc_threshold": 3.5,
            "seed": 0,
            "status": "ok",
            "J_lon": 0.02,
            "J_wait": 0.03,
            "J_lat_comfort": 0.04,
            "total_cost": 0.09,
            "fitness": 11.1,
            "avg_gfs_threshold": 3.6,
            "avg_gfs_output": 0.325,
            "rule_low": 0.15,
            "rule_medium": 0.5,
            "rule_high": 0.85,
            "eta": 0.6,
        },
        {
            "stage": "baseline",
            "phase": "evaluation",
            "generation": 0,
            "individual_id": "baseline_best",
            "case_id": "flow10_ttc3p5_seed0",
            "flow": 10,
            "ttc_threshold": 3.5,
            "seed": 0,
            "status": "cached",
            "J_lon": 0.021,
            "J_wait": 0.029,
            "J_lat_comfort": 0.039,
            "total_cost": 0.089,
            "fitness": 11.2,
            "avg_gfs_threshold": 3.6,
            "avg_gfs_output": 0.325,
            "rule_low": 0.15,
            "rule_medium": 0.5,
            "rule_high": 0.85,
            "eta": 0.6,
        },
        {
            "stage": "final_validation",
            "phase": "validation",
            "generation": 0,
            "individual_id": "final_validation_best",
            "case_id": "flow10_ttc3p5_seed0",
            "flow": 10,
            "ttc_threshold": 3.5,
            "seed": 0,
            "status": "ok",
            "J_lon": 0.03,
            "J_wait": 0.01,
            "J_lat_comfort": 0.01,
            "total_cost": 0.05,
            "fitness": 20.0,
            "avg_gfs_threshold": 5.3,
            "avg_gfs_output": 0.54,
            "rule_low": 0.35,
            "rule_medium": 0.72,
            "rule_high": 0.9,
            "eta": 1.6,
        },
    ]
    _write_csv(run_dir / "case_results.csv", case_fields, case_rows)

    summary_fields = [
        "stage",
        "generation",
        "best_individual_id",
        "best_cost",
        "mean_cost",
        "best_fitness",
        "mean_fitness",
        "best_validation_cost",
        "mean_gfs_threshold",
        "mean_gfs_output",
        "best_rule_low",
        "best_rule_medium",
        "best_rule_high",
        "best_eta",
    ]
    summary_rows = [
        {
            "stage": "baseline",
            "generation": 0,
            "best_individual_id": "baseline_best",
            "best_cost": 0.089,
            "mean_cost": 0.089,
            "best_fitness": 11.2,
            "mean_fitness": 11.2,
            "mean_gfs_threshold": 3.6,
            "mean_gfs_output": 0.325,
            "best_rule_low": 0.15,
            "best_rule_medium": 0.5,
            "best_rule_high": 0.85,
            "best_eta": 0.6,
        },
        {
            "stage": "final_validation",
            "generation": 0,
            "best_individual_id": "final_validation_best",
            "best_cost": 0.05,
            "mean_cost": 0.05,
            "best_fitness": 20.0,
            "mean_fitness": 20.0,
            "mean_gfs_threshold": 5.3,
            "mean_gfs_output": 0.54,
            "best_rule_low": 0.35,
            "best_rule_medium": 0.72,
            "best_rule_high": 0.9,
            "best_eta": 1.6,
        },
    ]
    _write_csv(run_dir / "generation_summary.csv", summary_fields, summary_rows)
    (run_dir / "run_manifest.json").write_text(json.dumps({
        "stages": [{
            "name": "baseline",
            "cases": [{
                "case_id": "flow10_ttc3p5_seed0",
                "scenario": "platoon_split_town06_cosim",
                "flow": 10,
                "ttc_threshold": 3.5,
                "seed": 0,
                "sim_duration": 40.0,
                "accept_dece": 9.0,
            }],
        }]
    }), encoding="utf-8")
    (run_dir / "final_gfs_params.json").write_text(json.dumps({
        "gfs_policy": {
            "rule_outputs": {
                "low": 0.35,
                "medium": 0.72,
                "high": 0.9,
            },
            "eta": 1.6,
        },
        "gfs_gap_eta": 1.6,
    }), encoding="utf-8")
    return run_dir


def test_extract_validation_rows_from_training_run_deduplicates(tmp_path):
    run_dir = _sample_training_run(tmp_path)

    rows = extract_from_training_run(run_dir)
    summaries = summarize_validation(rows)

    assert len(rows) == 2
    baseline = next(row for row in rows if row["policy"] == "baseline")
    trained = next(row for row in rows if row["policy"] == "trained_gfs")
    trained_summary = next(
        row for row in summaries if row["policy"] == "trained_gfs")
    assert float(baseline["total_cost"]) == 0.089
    assert float(trained["total_cost"]) == 0.05
    assert float(trained_summary["improvement_vs_baseline_pct"]) > 0.0


def test_generate_paper_assets_writes_figures_tables_and_results(tmp_path):
    run_dir = _sample_training_run(tmp_path)
    output_root = tmp_path / "paper_assets"

    manifest = build_assets(SimpleNamespace(
        training_run_dir=str(run_dir),
        validation_dir="",
        output_root=str(output_root),
        paper_id="paper_smoke",
    ))

    asset_root = output_root / "paper_smoke"
    assert (asset_root / "figures" /
            "fig_01_training_cost_convergence.png").exists()
    assert (asset_root / "tables" /
            "table_04_policy_validation_summary.csv").exists()
    result_text = (asset_root / "result_chapter.md").read_text(
        encoding="utf-8-sig")
    assert "GFS" in result_text
    assert manifest["result_chapter"].endswith("result_chapter.md")
