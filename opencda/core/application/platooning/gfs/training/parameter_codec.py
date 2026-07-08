"""Encode GA genes into runtime GFS policy parameters."""

from ..policy.rule_sets import (
    LEGACY_RULE_SET_ID,
    WEIGHTED_10RULE_RULE_SET_ID,
    get_rule_set_definition,
    known_rule_set_ids,
    normalize_rule_set_id,
)


DEFAULT_GFS_GAP_ETA = 0.60

LEGACY_PARAMETER_BOUNDS = [
    ("low_output", 0.0, 0.4, 0.15),
    ("medium_output", 0.25, 0.75, 0.50),
    ("high_output", 0.6, 1.0, 0.85),
    ("eta", 0.1, 2.0, DEFAULT_GFS_GAP_ETA),
]

WEIGHTED_10RULE_PARAMETER_BOUNDS = [
    ("low_output", 0.0, 0.35, 0.15),
    ("medium_low_output", 0.15, 0.55, 0.35),
    ("medium_output", 0.30, 0.75, 0.50),
    ("medium_high_output", 0.50, 0.90, 0.70),
    ("high_output", 0.65, 1.0, 0.85),
    ("rule_weight_R1", 0.5, 1.5, 1.0),
    ("rule_weight_R2", 0.5, 1.5, 1.0),
    ("rule_weight_R3", 0.5, 1.5, 1.0),
    ("rule_weight_R4", 0.5, 1.5, 1.0),
    ("rule_weight_R5", 0.5, 1.5, 1.0),
    ("rule_weight_R6", 0.5, 1.5, 1.0),
    ("rule_weight_R7", 0.5, 1.5, 1.0),
    ("rule_weight_R8", 0.5, 1.5, 1.0),
    ("rule_weight_R9", 0.5, 1.5, 1.0),
    ("rule_weight_R10", 0.5, 1.5, 1.0),
]

PARAMETER_BOUNDS_BY_RULE_SET = {
    LEGACY_RULE_SET_ID: LEGACY_PARAMETER_BOUNDS,
    WEIGHTED_10RULE_RULE_SET_ID: WEIGHTED_10RULE_PARAMETER_BOUNDS,
}


def _bounds_for_rule_set(rule_set_id=None):
    rule_set_id = normalize_rule_set_id(rule_set_id)
    if rule_set_id not in PARAMETER_BOUNDS_BY_RULE_SET:
        raise ValueError("Unknown GFS rule_set_id: {}".format(rule_set_id))
    return PARAMETER_BOUNDS_BY_RULE_SET[rule_set_id]


def infer_rule_set_id_from_gene_length(genes, rule_set_id=None):
    """Resolve the schema from an explicit id or an unambiguous gene length."""

    if rule_set_id:
        return normalize_rule_set_id(rule_set_id)
    if genes is not None:
        try:
            length = len(genes)
        except TypeError:
            length = len(list(genes))
        for candidate, bounds in PARAMETER_BOUNDS_BY_RULE_SET.items():
            if length == len(bounds):
                return candidate
    return LEGACY_RULE_SET_ID


def parameter_schema(rule_set_id=None):
    """Return the parameter schema id for a fixed rule set."""

    return get_rule_set_definition(rule_set_id).parameter_schema


def parameter_names(rule_set_id=None):
    """Return the ordered GA parameter names for a fixed rule set."""

    return [name for name, _, _, _ in _bounds_for_rule_set(rule_set_id)]


def parameter_bounds(rule_set_id=None):
    """Return GA bounds in the format expected by `GFSGATrainer`."""

    return [
        (lower, upper)
        for _, lower, upper, _ in _bounds_for_rule_set(rule_set_id)
    ]


def default_genes(rule_set_id=None):
    """Return the current hand-written GFS defaults as a gene vector."""

    return [
        default
        for _, _, _, default in _bounds_for_rule_set(rule_set_id)
    ]


def _clip_values(genes, bounds):
    genes = list(genes)
    if len(genes) != len(bounds):
        raise ValueError(
            "Expected {} GFS genes, got {}".format(len(bounds), len(genes)))
    values = {}
    for index, (name, lower, upper, _) in enumerate(bounds):
        raw_value = genes[index]
        values[name] = min(max(float(raw_value), lower), upper)
    return values


def _decode_legacy(values):
    low = values["low_output"]
    medium = max(values["medium_output"], low)
    high = max(values["high_output"], medium)
    eta = values["eta"]

    return {
        "gfs_policy": {
            "rule_set_id": LEGACY_RULE_SET_ID,
            "parameter_schema": parameter_schema(LEGACY_RULE_SET_ID),
            "rule_outputs": {
                "low": low,
                "medium": medium,
                "high": high,
            },
            "eta": eta,
        },
        "gfs_gap_eta": eta,
    }


def _decode_weighted_10rule(values):
    low = values["low_output"]
    medium_low = max(values["medium_low_output"], low)
    medium = max(values["medium_output"], medium_low)
    medium_high = max(values["medium_high_output"], medium)
    high = max(values["high_output"], medium_high)

    return {
        "gfs_policy": {
            "rule_set_id": WEIGHTED_10RULE_RULE_SET_ID,
            "parameter_schema": parameter_schema(
                WEIGHTED_10RULE_RULE_SET_ID),
            "rule_outputs": {
                "low": low,
                "medium_low": medium_low,
                "medium": medium,
                "medium_high": medium_high,
                "high": high,
            },
            "rule_weights": {
                "R{}".format(index): values["rule_weight_R{}".format(index)]
                for index in range(1, 11)
            },
        },
        "gfs_gap_eta": DEFAULT_GFS_GAP_ETA,
    }


def decode_genes(genes, rule_set_id=None):
    """Convert a GA individual into scenario parameters consumed by runtime."""

    genes = list(genes)
    rule_set_id = infer_rule_set_id_from_gene_length(genes, rule_set_id)
    values = _clip_values(genes, _bounds_for_rule_set(rule_set_id))
    if rule_set_id == LEGACY_RULE_SET_ID:
        return _decode_legacy(values)
    if rule_set_id == WEIGHTED_10RULE_RULE_SET_ID:
        return _decode_weighted_10rule(values)
    raise ValueError("Unknown GFS rule_set_id: {}".format(rule_set_id))


def _resolve_policy_rule_set_id(policy_params, rule_set_id=None):
    if rule_set_id:
        return normalize_rule_set_id(rule_set_id)
    policy = policy_params.get("gfs_policy", policy_params)
    return normalize_rule_set_id(
        policy.get("rule_set_id", policy_params.get("rule_set_id", None)))


def encode_policy_params(policy_params, rule_set_id=None):
    """Convert runtime parameters back into a compact gene vector."""

    rule_set_id = _resolve_policy_rule_set_id(policy_params, rule_set_id)
    policy = policy_params.get("gfs_policy", policy_params)
    outputs = policy.get("rule_outputs", {})

    if rule_set_id == LEGACY_RULE_SET_ID:
        return [
            outputs.get("low", 0.15),
            outputs.get("medium", 0.50),
            outputs.get("high", 0.85),
            policy.get("eta", policy_params.get(
                "gfs_gap_eta", DEFAULT_GFS_GAP_ETA)),
        ]

    if rule_set_id == WEIGHTED_10RULE_RULE_SET_ID:
        weights = policy.get("rule_weights", {})
        return [
            outputs.get("low", 0.15),
            outputs.get("medium_low", 0.35),
            outputs.get("medium", 0.50),
            outputs.get("medium_high", 0.70),
            outputs.get("high", 0.85),
        ] + [
            weights.get("R{}".format(index), 1.0)
            for index in range(1, 11)
        ]

    raise ValueError("Unknown GFS rule_set_id: {}".format(rule_set_id))


__all__ = [
    "DEFAULT_GFS_GAP_ETA",
    "LEGACY_RULE_SET_ID",
    "WEIGHTED_10RULE_RULE_SET_ID",
    "decode_genes",
    "default_genes",
    "encode_policy_params",
    "infer_rule_set_id_from_gene_length",
    "known_rule_set_ids",
    "parameter_bounds",
    "parameter_names",
    "parameter_schema",
]
