"""Result parsing and CSV logging for GFS training runs."""

import csv
import json
from pathlib import Path

from .fitness import compute_episode_cost, compute_fitness


RULE_WEIGHT_FIELDS = [
    "rule_weight_R{}".format(index)
    for index in range(1, 11)
]

GFS_POLICY_RESULT_FIELDS = [
    "rule_set_id",
    "parameter_schema",
    "rule_low",
    "rule_medium_low",
    "rule_medium",
    "rule_medium_high",
    "rule_high",
    "eta",
] + RULE_WEIGHT_FIELDS

GFS_RULE_DIAGNOSTIC_FIELDS = [
    "debug_gfs_rule_set_id",
    "debug_gfs_rule_activations_json",
    "debug_gfs_rule_contributions_json",
]


CASE_RESULT_FIELDS = [
    "stage",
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

GENERATION_SUMMARY_FIELDS = [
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
    "rule_set_id",
    "parameter_schema",
    "best_rule_low",
    "best_rule_medium_low",
    "best_rule_medium",
    "best_rule_medium_high",
    "best_rule_high",
    "best_eta",
    *["best_{}".format(field) for field in RULE_WEIGHT_FIELDS],
]


def append_csv_row(csv_path, fieldnames, row):
    """Append one row to a CSV, writing the header on first use."""

    csv_path = Path(csv_path)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    write_header = not csv_path.exists()
    with open(csv_path, "a", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        if write_header:
            writer.writeheader()
        writer.writerow({key: row.get(key, "") for key in fieldnames})


def _load_trajectory_rows(path):
    with open(path, "r", newline="", encoding="utf-8") as csv_file:
        return list(csv.DictReader(csv_file))


def _raw_json_to_rows(path):
    """Convert raw data_gen JSON records into trajectory-like rows."""

    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    rows = []
    for vehicle_id, info in payload.get("vehs_info", {}).items():
        frame_count = len(info.get("time", []))
        for index in range(frame_count):
            rows.append({
                "vehicle_type": "CAV",
                "vehicle_id": vehicle_id,
                "time": info.get("time", [0.0])[index],
                "x": info.get("x", [0.0])[index],
                "y": info.get("y", [0.0])[index],
                "spd": info.get("spd", [0.0])[index],
                "status": info.get("state", [""])[index],
                "debug_dece_needed": "",
                "debug_gfs_cost_active": info.get(
                    "gfs_cost_active", [True] * frame_count)[index],
                "debug_gfs_threshold": info.get(
                    "gfs_threshold", [""] * frame_count)[index],
                "debug_gfs_normalized_output": info.get(
                    "gfs_output", [""] * frame_count)[index],
                "debug_gfs_rule_set_id": info.get(
                    "gfs_rule_set_id", [""] * frame_count)[index],
                "debug_gfs_rule_activations_json": info.get(
                    "gfs_rule_activations_json", [""] * frame_count)[index],
                "debug_gfs_rule_contributions_json": info.get(
                    "gfs_rule_contributions_json",
                    [""] * frame_count)[index],
            })
    return rows


def _first_non_empty(rows, key):
    for row in rows:
        value = row.get(key, "")
        if value not in ("", None):
            return value
    return ""


def parse_case_artifact(trajectory_path=None, raw_json_path=None,
                        weights=None):
    """Parse one case artifact and return cost plus GFS output statistics."""

    if trajectory_path and Path(trajectory_path).exists():
        rows = _load_trajectory_rows(trajectory_path)
    elif raw_json_path and Path(raw_json_path).exists():
        rows = _raw_json_to_rows(raw_json_path)
    else:
        raise FileNotFoundError("No trajectory CSV or raw JSON artifact found.")

    cost = compute_episode_cost(rows, weights=weights)
    thresholds = []
    outputs = []
    for row in rows:
        threshold = row.get("debug_gfs_threshold", "")
        output = row.get("debug_gfs_normalized_output", "")
        if threshold not in ("", None):
            thresholds.append(float(threshold))
        if output not in ("", None):
            outputs.append(float(output))

    avg_threshold = sum(thresholds) / len(thresholds) if thresholds else ""
    avg_output = sum(outputs) / len(outputs) if outputs else ""
    return {
        **cost,
        "fitness": compute_fitness(cost["total_cost"]),
        "avg_gfs_threshold": avg_threshold,
        "avg_gfs_output": avg_output,
        "debug_gfs_rule_set_id": _first_non_empty(
            rows, "debug_gfs_rule_set_id"),
        "debug_gfs_rule_activations_json": _first_non_empty(
            rows, "debug_gfs_rule_activations_json"),
        "debug_gfs_rule_contributions_json": _first_non_empty(
            rows, "debug_gfs_rule_contributions_json"),
    }


def summarize_generation(stage_name, generation, scored_individuals):
    """Aggregate individual scores into one generation summary row."""

    if not scored_individuals:
        return {
            "stage": stage_name,
            "generation": generation,
        }
    best = min(scored_individuals, key=lambda item: item["cost"])
    costs = [item["cost"] for item in scored_individuals]
    fitnesses = [item["fitness"] for item in scored_individuals]
    thresholds = [
        item["metadata"].get("mean_gfs_threshold")
        for item in scored_individuals
        if item.get("metadata", {}).get("mean_gfs_threshold") not in ("", None)
    ]
    outputs = [
        item["metadata"].get("mean_gfs_output")
        for item in scored_individuals
        if item.get("metadata", {}).get("mean_gfs_output") not in ("", None)
    ]
    best_params = best.get("metadata", {}).get("decoded_params", {})
    policy = best_params.get("gfs_policy", best_params)
    rule_outputs = policy.get("rule_outputs", {})
    rule_weights = policy.get("rule_weights", {})
    row = {
        "stage": stage_name,
        "generation": generation,
        "best_individual_id": best.get("individual_id", ""),
        "best_cost": min(costs),
        "mean_cost": sum(costs) / len(costs),
        "best_fitness": max(fitnesses),
        "mean_fitness": sum(fitnesses) / len(fitnesses),
        "best_validation_cost": best.get("metadata", {}).get(
            "validation_cost", ""),
        "mean_gfs_threshold": sum(thresholds) / len(thresholds)
        if thresholds else "",
        "mean_gfs_output": sum(outputs) / len(outputs) if outputs else "",
        "rule_set_id": policy.get("rule_set_id", ""),
        "parameter_schema": policy.get("parameter_schema", ""),
        "best_rule_low": rule_outputs.get("low", ""),
        "best_rule_medium_low": rule_outputs.get("medium_low", ""),
        "best_rule_medium": rule_outputs.get("medium", ""),
        "best_rule_medium_high": rule_outputs.get("medium_high", ""),
        "best_rule_high": rule_outputs.get("high", ""),
        "best_eta": policy.get("eta", best_params.get("gfs_gap_eta", "")),
    }
    for field in RULE_WEIGHT_FIELDS:
        weight_key = field.replace("rule_weight_", "")
        row["best_{}".format(field)] = rule_weights.get(weight_key, "")
    return row
