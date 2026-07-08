import math
import json

from opencda.core.application.platooning.gfs.config.constants import \
    GFSOutputRange
from opencda.core.application.platooning.gfs.feature_extraction import \
    GFSFeatureExtractor, GFSEventSnapshot
from opencda.core.application.platooning.gfs.policy import GFSRuntimePolicy
from opencda.core.application.platooning.gfs.policy import (
    LEGACY_RULE_SET_ID,
    WEIGHTED_10RULE_RULE_SET_ID,
)


def test_gfs_feature_extractor_metrics():
    extractor = GFSFeatureExtractor(a_max=9.0, emergency_safe_gap=3.0, eta=0.6)
    snapshot = GFSEventSnapshot(event_id="e1", trigger_tick=10)
    snapshot = extractor.set_snapshot_features(
        snapshot,
        required_decels=[9.0, 4.5, 0.0],
        compression_gaps=[6.0, 3.0],
        lane_feasibility_flags=[(True, False), (False, False), (True, True)],
    )

    assert abs(snapshot.features["R_lon"] - (1.0 - math.exp(-2.0))) < 1e-9
    assert 0.0 <= snapshot.features["H_risk"] <= 1.0
    assert "C_lon" in snapshot.features
    assert snapshot.features["C_lon"] == snapshot.features["C_space"]
    assert abs(snapshot.features["C_space"] - (3.0 / 9.000001)) < 1e-3
    assert 0.0 <= snapshot.features["G_cap"] <= 1.0
    assert snapshot.features["lane_feasibility_flags"][0]["left"] is True


def test_compression_benefit_uses_marginal_gain_not_total_margin():
    extractor = GFSFeatureExtractor(a_max=9.0, emergency_safe_gap=3.0, eta=0.6)

    low_benefit, low_profile = extractor.compute_compression_benefit(
        required_distances=[10.0, 10.0, 10.0],
        nominal_distances=[5.0, 5.0, 5.0],
        compressed_distances=[5.0, 6.0, 7.0],
    )
    high_benefit, high_profile = extractor.compute_compression_benefit(
        required_distances=[10.0, 10.0, 10.0],
        nominal_distances=[5.0, 5.0, 5.0],
        compressed_distances=[5.0, 9.0, 10.0],
    )

    assert high_benefit > low_benefit
    assert low_profile[1]["D_gain"] == 1.0
    assert high_profile[2]["C_lon_i"] > 0.999


def test_required_deceleration_uses_tau_and_safe_gap():
    value = GFSFeatureExtractor.required_deceleration(
        ego_speed=10.0,
        front_speed=0.0,
        center_distance=30.0,
        front_extent=2.0,
        ego_extent=2.0,
        safety_gap=3.0,
        tau=0.6,
    )

    expected = 100.0 / (2.0 * (30.0 - 2.0 - 2.0 - 3.0 - 6.0))
    assert abs(value - expected) < 1e-9


def test_gfs_runtime_policy_output_range():
    policy = GFSRuntimePolicy(GFSOutputRange(minimum=1.0, maximum=9.0))
    snapshot = GFSEventSnapshot(
        event_id="e2",
        trigger_tick=11,
        features={
            "R_lon": 0.9,
            "H_risk": 0.8,
            "C_lon": 0.1,
            "G_cap": 0.9,
        },
    )
    threshold = policy.compute_event_threshold(snapshot)

    assert 1.0 <= threshold <= 9.0
    assert 0.0 <= snapshot.features["gfs_normalized_output"] <= 1.0
    assert snapshot.features["debug_gfs_rule_set_id"] == LEGACY_RULE_SET_ID


def test_gfs_runtime_policy_defaults_to_legacy_rule_set():
    policy = GFSRuntimePolicy()
    payload = policy.to_dict()

    assert policy.rule_set_id == LEGACY_RULE_SET_ID
    assert payload["rule_set_id"] == LEGACY_RULE_SET_ID
    assert payload["parameter_schema"] == "legacy_5rule_4param"
    assert set(payload["rule_outputs"]) == {"low", "medium", "high"}


def test_legacy_rule_set_matches_previous_five_rule_formula():
    policy = GFSRuntimePolicy(GFSOutputRange(minimum=1.0, maximum=9.0))
    snapshot = GFSEventSnapshot(
        event_id="legacy_compare",
        trigger_tick=1,
        features={
            "R_lon": 0.8,
            "H_risk": 0.7,
            "C_lon": 0.2,
            "G_cap": 0.9,
        },
    )

    r_lon = policy._memberships(snapshot.features["R_lon"])
    h_risk = policy._memberships(snapshot.features["H_risk"])
    c_lon = policy._memberships(snapshot.features["C_lon"])
    g_cap = policy._memberships(snapshot.features["G_cap"])
    weighted_outputs = [
        (min(r_lon["low"], c_lon["high"]), policy.high_output),
        (min(h_risk["high"], g_cap["high"]), policy.low_output),
        (g_cap["low"], policy.high_output),
        (min(r_lon["high"], g_cap["high"]), policy.medium_output),
        (min(r_lon["high"], g_cap["low"]), policy.high_output),
    ]
    expected_output = policy._sugeno_output(weighted_outputs)
    expected_threshold = 1.0 + expected_output * 8.0

    threshold = policy.compute_event_threshold(snapshot)

    assert abs(threshold - expected_threshold) < 1e-12


def test_weighted_10rule_policy_serializes_and_records_diagnostics():
    policy = GFSRuntimePolicy(
        GFSOutputRange(minimum=1.0, maximum=9.0),
        rule_set_id=WEIGHTED_10RULE_RULE_SET_ID,
        rule_outputs={
            "low": 0.1,
            "medium_low": 0.3,
            "medium": 0.5,
            "medium_high": 0.7,
            "high": 0.9,
        },
        rule_weights={"R2": 1.5, "R7": 0.5},
        debug_rule_diagnostics=True)
    snapshot = GFSEventSnapshot(
        event_id="weighted",
        trigger_tick=2,
        features={
            "R_lon": 0.9,
            "H_risk": 0.8,
            "C_lon": 0.1,
            "G_cap": 0.9,
        },
    )

    threshold = policy.compute_event_threshold(snapshot)
    payload = policy.to_dict()
    activations = json.loads(
        snapshot.features["debug_gfs_rule_activations_json"])
    contributions = json.loads(
        snapshot.features["debug_gfs_rule_contributions_json"])

    assert 1.0 <= threshold <= 9.0
    assert payload["rule_set_id"] == WEIGHTED_10RULE_RULE_SET_ID
    assert payload["parameter_schema"] == "5_outputs_10_rule_weights"
    assert len(payload["rule_weights"]) == 10
    assert len(activations) == 10
    assert len(contributions) == 10
    assert next(item for item in activations
                if item["rule_id"] == "R2")["learned_weight"] == 1.5


def test_weighted_10rule_policy_respects_directional_anchors():
    policy = GFSRuntimePolicy(rule_set_id=WEIGHTED_10RULE_RULE_SET_ID)

    def threshold(c_lon, h_risk):
        snapshot = GFSEventSnapshot(
            event_id="anchor",
            trigger_tick=3,
            features={
                "R_lon": 0.9,
                "H_risk": h_risk,
                "C_lon": c_lon,
                "G_cap": 0.9,
            },
        )
        return policy.compute_event_threshold(snapshot)

    assert threshold(c_lon=0.9, h_risk=0.9) > \
        threshold(c_lon=0.1, h_risk=0.9)
    assert threshold(c_lon=0.1, h_risk=0.9) < \
        threshold(c_lon=0.1, h_risk=0.1)


def test_gfs_policy_prefers_higher_threshold_when_gap_capacity_low():
    policy = GFSRuntimePolicy(GFSOutputRange(minimum=1.0, maximum=9.0))
    low_gap_snapshot = GFSEventSnapshot(
        event_id="low_gap",
        trigger_tick=1,
        features={
            "R_lon": 0.9,
            "H_risk": 0.2,
            "C_lon": 0.2,
            "G_cap": 0.1,
        },
    )
    high_gap_snapshot = GFSEventSnapshot(
        event_id="high_gap",
        trigger_tick=2,
        features={
            "R_lon": 0.9,
            "H_risk": 0.2,
            "C_lon": 0.2,
            "G_cap": 0.9,
        },
    )

    low_gap_threshold = policy.compute_event_threshold(low_gap_snapshot)
    high_gap_threshold = policy.compute_event_threshold(high_gap_snapshot)

    assert low_gap_threshold > high_gap_threshold
