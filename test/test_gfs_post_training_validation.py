from scripts.gfs.post_training_validation import (
    GFS_POLICY_NAME,
    build_action_mechanism_strategies,
    build_gfs_ablation_strategies,
    fixed_threshold_values,
    summarize_gfs_ablation,
)


def _row(policy, case_id, cost, threshold, flow=1200, ttc=3.0,
         speed=90.0, safe=True, j_man=None):
    return {
        "policy": policy,
        "case_id": case_id,
        "sample_id": case_id,
        "odd_split": "all",
        "flow": flow,
        "ttc_threshold": ttc,
        "speed_kmh": speed,
        "lane_change_time": 2.5,
        "seed": 0,
        "total_cost": cost,
        "F_safe": 1 if safe else 0,
        "J_man": cost if j_man is None else j_man,
        "avg_gfs_threshold": threshold,
    }


def test_fixed_threshold_grid_includes_requested_endpoint():
    thresholds = fixed_threshold_values()

    assert thresholds[0] == 1.0
    assert thresholds[-1] == 9.0
    assert len(thresholds) == 17


def test_action_mechanism_strategies_only_change_action_gates():
    trained_genes = [0.35, 0.72, 0.90, 1.65]
    strategies = build_action_mechanism_strategies(
        trained_genes, decel_algo="idm")

    assert list(strategies) == [
        "full_longitudinal_contraction",
        "full_dissolution",
        GFS_POLICY_NAME,
    ]
    assert strategies["full_longitudinal_contraction"]["overrides"][
        "force_no_lane_change"] is True
    assert strategies["full_dissolution"]["overrides"][
        "force_full_dissolution"] is True
    assert strategies[GFS_POLICY_NAME]["overrides"][
        "force_no_lane_change"] is False
    assert {
        strategy["overrides"]["dec_algo"]
        for strategy in strategies.values()
    } == {"idm"}


def test_gfs_ablation_oracle_and_relative_regret():
    strategies = build_gfs_ablation_strategies(
        [0.35, 0.72, 0.90, 1.65],
        thresholds=[4.0, 5.0])
    fixed_policy_names = [
        name for name in strategies
        if name != GFS_POLICY_NAME
    ]

    rows = [
        _row(GFS_POLICY_NAME, "case_1", 0.11, 4.6),
        _row("fixed_b4p0", "case_1", 0.10, 4.0),
        _row("fixed_b5p0", "case_1", 0.12, 5.0),
        _row(GFS_POLICY_NAME, "case_2", 0.16, 5.2),
        _row("fixed_b4p0", "case_2", 0.20, 4.0),
        _row("fixed_b5p0", "case_2", 0.15, 5.0),
    ]
    oracle_rows, summary = summarize_gfs_ablation(
        rows, fixed_policy_names)

    case_1 = next(
        row for row in oracle_rows if row["case_id"] == "case_1")
    case_2 = next(
        row for row in oracle_rows if row["case_id"] == "case_2")

    assert case_1["oracle_policy"] == "fixed_b4p0"
    assert abs(case_1["output_distance"] - 0.6) < 1e-9
    assert abs(case_1["cost_regret"] - 0.01) < 1e-9
    assert abs(case_1["relative_regret"] - 0.5) < 1e-9
    assert case_2["oracle_policy"] == "fixed_b5p0"
    assert case_2["relative_regret"] == ""
    assert summary[0]["global_fixed_best_policy"] == "fixed_b5p0"
    assert summary[0]["case_count"] == 2
    assert summary[0]["oracle_feasible_case_count"] == 2
    assert summary[0]["gfs_feasible_count"] == 2
    assert summary[0]["relative_regret_defined_count"] == 1


def test_gfs_ablation_oracle_excludes_unsafe_thresholds():
    strategies = build_gfs_ablation_strategies(
        [0.35, 0.72, 0.90, 1.65],
        thresholds=[4.0, 5.0])
    fixed_policy_names = [
        name for name in strategies
        if name != GFS_POLICY_NAME
    ]

    rows = [
        _row(GFS_POLICY_NAME, "case_unsafe", 0.11, 4.6),
        _row("fixed_b4p0", "case_unsafe", 0.10, 4.0),
        _row(
            "fixed_b5p0",
            "case_unsafe",
            9999.0,
            5.0,
            safe=False,
            j_man=0.01),
    ]
    oracle_rows, summary = summarize_gfs_ablation(
        rows, fixed_policy_names)

    case_row = oracle_rows[0]

    assert case_row["oracle_policy"] == "fixed_b4p0"
    assert case_row["oracle_feasible"] == 1
    assert case_row["feasible_fixed_count"] == 1
    assert "fixed_b5p0" not in case_row["fixed_feasible_costs_json"]
    assert summary[0]["oracle_feasible_case_count"] == 1
