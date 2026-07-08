"""Inference and mapping logic for GFS."""

from .runtime import GFSRuntimePolicy
from .rule_sets import (
    LEGACY_RULE_SET_ID,
    WEIGHTED_10RULE_RULE_SET_ID,
    get_rule_set_definition,
    known_rule_set_ids,
)

__all__ = [
    "GFSRuntimePolicy",
    "LEGACY_RULE_SET_ID",
    "WEIGHTED_10RULE_RULE_SET_ID",
    "get_rule_set_definition",
    "known_rule_set_ids",
]
