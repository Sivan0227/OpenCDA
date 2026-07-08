"""Fixed GFS rule-set definitions used by runtime and training code."""

from dataclasses import dataclass


LEGACY_RULE_SET_ID = "legacy_5rule_v1"
WEIGHTED_10RULE_RULE_SET_ID = "weighted_10rule_v1"

LEGACY_PARAMETER_SCHEMA = "legacy_5rule_4param"
WEIGHTED_10RULE_PARAMETER_SCHEMA = "5_outputs_10_rule_weights"


@dataclass(frozen=True)
class GFSRule:
    """One fixed expert rule in a GFS rule set."""

    rule_id: str
    antecedents: tuple
    output_label: str
    weight_key: str = ""


@dataclass(frozen=True)
class GFSRuleSetDefinition:
    """Runtime metadata for a fixed GFS policy variant."""

    rule_set_id: str
    parameter_schema: str
    output_labels: tuple
    rules: tuple
    default_outputs: dict
    default_rule_weights: dict


LEGACY_5RULE_DEFINITION = GFSRuleSetDefinition(
    rule_set_id=LEGACY_RULE_SET_ID,
    parameter_schema=LEGACY_PARAMETER_SCHEMA,
    output_labels=("low", "medium", "high"),
    rules=(
        GFSRule(
            "L1",
            (("R_lon", "low"), ("C_lon", "high")),
            "high"),
        GFSRule(
            "L2",
            (("H_risk", "high"), ("G_cap", "high")),
            "low"),
        GFSRule("L3", (("G_cap", "low"),), "high"),
        GFSRule(
            "L4",
            (("R_lon", "high"), ("G_cap", "high")),
            "medium"),
        GFSRule(
            "L5",
            (("R_lon", "high"), ("G_cap", "low")),
            "high"),
    ),
    default_outputs={
        "low": 0.15,
        "medium": 0.50,
        "high": 0.85,
    },
    default_rule_weights={},
)


WEIGHTED_10RULE_DEFINITION = GFSRuleSetDefinition(
    rule_set_id=WEIGHTED_10RULE_RULE_SET_ID,
    parameter_schema=WEIGHTED_10RULE_PARAMETER_SCHEMA,
    output_labels=("low", "medium_low", "medium", "medium_high", "high"),
    rules=(
        GFSRule("R1", (("G_cap", "low"),), "high", "R1"),
        GFSRule(
            "R2",
            (("R_lon", "high"), ("C_lon", "low"), ("G_cap", "high")),
            "low",
            "R2"),
        GFSRule(
            "R3",
            (("R_lon", "high"), ("C_lon", "high"), ("G_cap", "high")),
            "medium",
            "R3"),
        GFSRule(
            "R4",
            (("R_lon", "high"), ("C_lon", "high"), ("G_cap", "low")),
            "high",
            "R4"),
        GFSRule(
            "R5",
            (("R_lon", "low"), ("C_lon", "high")),
            "high",
            "R5"),
        GFSRule(
            "R6",
            (("R_lon", "low"), ("C_lon", "low"), ("G_cap", "high")),
            "medium_high",
            "R6"),
        GFSRule(
            "R7",
            (("H_risk", "high"), ("G_cap", "high"), ("C_lon", "low")),
            "low",
            "R7"),
        GFSRule(
            "R8",
            (("H_risk", "high"), ("C_lon", "high")),
            "medium",
            "R8"),
        GFSRule(
            "R9",
            (("R_lon", "high"), ("H_risk", "low"),
             ("C_lon", "low"), ("G_cap", "high")),
            "medium_low",
            "R9"),
        GFSRule(
            "R10",
            (("R_lon", "medium"), ("C_lon", "medium"),
             ("G_cap", "medium")),
            "medium",
            "R10"),
    ),
    default_outputs={
        "low": 0.15,
        "medium_low": 0.35,
        "medium": 0.50,
        "medium_high": 0.70,
        "high": 0.85,
    },
    default_rule_weights={
        "R1": 1.0,
        "R2": 1.0,
        "R3": 1.0,
        "R4": 1.0,
        "R5": 1.0,
        "R6": 1.0,
        "R7": 1.0,
        "R8": 1.0,
        "R9": 1.0,
        "R10": 1.0,
    },
)


RULE_SET_DEFINITIONS = {
    LEGACY_RULE_SET_ID: LEGACY_5RULE_DEFINITION,
    WEIGHTED_10RULE_RULE_SET_ID: WEIGHTED_10RULE_DEFINITION,
}


def normalize_rule_set_id(rule_set_id=None):
    """Return the configured rule-set id, preserving legacy as the default."""

    return rule_set_id or LEGACY_RULE_SET_ID


def get_rule_set_definition(rule_set_id=None):
    """Return a fixed rule-set definition or fail fast for unknown ids."""

    rule_set_id = normalize_rule_set_id(rule_set_id)
    if rule_set_id not in RULE_SET_DEFINITIONS:
        raise ValueError("Unknown GFS rule_set_id: {}".format(rule_set_id))
    return RULE_SET_DEFINITIONS[rule_set_id]


def known_rule_set_ids():
    """Return the available fixed rule-set ids."""

    return tuple(RULE_SET_DEFINITIONS)
