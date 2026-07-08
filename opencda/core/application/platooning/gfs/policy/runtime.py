"""Runtime policy interface for event-level threshold allocation."""

import json
import os

from ..config.constants import GFSOutputRange
from .rule_sets import get_rule_set_definition


def _env_rule_diagnostics_enabled():
    value = os.environ.get("OPENCDA_GFS_RULE_DIAGNOSTICS", "")
    return value.lower() in {"1", "true", "yes", "on"}


class GFSRuntimePolicy:
    """Maps event features to an acceptable deceleration threshold."""

    def __init__(self, output_range=None, rule_outputs=None,
                 rule_set_id=None, rule_weights=None, eta=None,
                 parameter_schema=None, debug_rule_diagnostics=None):
        self.output_range = output_range or GFSOutputRange()
        self.definition = get_rule_set_definition(rule_set_id)
        self.rule_set_id = self.definition.rule_set_id
        self.parameter_schema = parameter_schema or \
            self.definition.parameter_schema
        self.eta = eta
        self.debug_rule_diagnostics = (
            _env_rule_diagnostics_enabled()
            if debug_rule_diagnostics is None
            else bool(debug_rule_diagnostics))

        rule_outputs = rule_outputs or {}
        self.output_values = {
            label: float(rule_outputs.get(
                label, self.definition.default_outputs[label]))
            for label in self.definition.output_labels
        }
        rule_weights = rule_weights or {}
        self.rule_weights = {
            key: float(rule_weights.get(key, value))
            for key, value in self.definition.default_rule_weights.items()
        }

        self.low_output = self.output_values.get("low", 0.15)
        self.medium_low_output = self.output_values.get(
            "medium_low", self.output_values.get("medium", 0.50))
        self.medium_output = self.output_values.get("medium", 0.50)
        self.medium_high_output = self.output_values.get(
            "medium_high", self.output_values.get("medium", 0.50))
        self.high_output = self.output_values.get("high", 0.85)

    @classmethod
    def from_config(cls, config, output_range=None):
        """Build a runtime policy from a `platoon_base.gfs_policy` mapping."""

        config = config or {}
        return cls(
            output_range=output_range,
            rule_set_id=config.get("rule_set_id"),
            parameter_schema=config.get("parameter_schema"),
            rule_outputs=config.get("rule_outputs", {}),
            rule_weights=config.get("rule_weights", {}),
            eta=config.get("eta"),
            debug_rule_diagnostics=config.get("debug_rule_diagnostics"))

    def to_dict(self):
        """Return a serializable policy description."""

        payload = {
            "rule_set_id": self.rule_set_id,
            "parameter_schema": self.parameter_schema,
            "output_range": {
                "minimum": self.output_range.minimum,
                "maximum": self.output_range.maximum,
            },
            "rule_outputs": {
                label: self.output_values[label]
                for label in self.definition.output_labels
            },
        }
        if self.rule_weights:
            payload["rule_weights"] = dict(self.rule_weights)
        if self.eta is not None:
            payload["eta"] = self.eta
        payload["debug_rule_diagnostics"] = self.debug_rule_diagnostics
        return payload

    @staticmethod
    def _triangle(x, left, center, right):
        if left == center and x <= center:
            return 1.0
        if center == right and x >= center:
            return 1.0
        if x <= left or x >= right:
            return 0.0
        if x == center:
            return 1.0
        if x < center:
            return (x - left) / max(center - left, 1e-6)
        return (right - x) / max(right - center, 1e-6)

    def _memberships(self, x):
        x = min(max(float(x), 0.0), 1.0)
        return {
            "low": self._triangle(x, 0.0, 0.0, 0.5),
            "medium": self._triangle(x, 0.0, 0.5, 1.0),
            "high": self._triangle(x, 0.5, 1.0, 1.0),
        }

    def _feature_memberships(self, features):
        return {
            "R_lon": self._memberships(features.get("R_lon", 0.0)),
            "H_risk": self._memberships(features.get("H_risk", 0.0)),
            "C_lon": self._memberships(
                features.get("C_lon", features.get("C_space", 0.0))),
            "G_cap": self._memberships(features.get("G_cap", 0.0)),
        }

    def _rule_activation(self, rule, feature_memberships):
        values = [
            feature_memberships[feature_name][label]
            for feature_name, label in rule.antecedents
        ]
        return min(values) if values else 0.0

    def _sugeno_output(self, weighted_outputs):
        weight_sum = sum(weight for weight, _ in weighted_outputs)
        if weight_sum <= 1e-6:
            return self.medium_output
        return sum(weight * output for weight, output in weighted_outputs) / \
            weight_sum

    def _evaluate_rules(self, features):
        feature_memberships = self._feature_memberships(features)
        weighted_outputs = []
        diagnostics = [] if self.debug_rule_diagnostics else None
        for rule in self.definition.rules:
            activation = self._rule_activation(rule, feature_memberships)
            learned_weight = self.rule_weights.get(rule.weight_key, 1.0) \
                if rule.weight_key else 1.0
            effective_activation = activation * learned_weight
            output_value = self.output_values[rule.output_label]
            weighted_outputs.append((effective_activation, output_value))
            if diagnostics is not None:
                contribution = effective_activation * output_value
                diagnostics.append({
                    "rule_id": rule.rule_id,
                    "activation": activation,
                    "learned_weight": learned_weight,
                    "effective_activation": effective_activation,
                    "output_label": rule.output_label,
                    "output_value": output_value,
                    "contribution": contribution,
                })
        return weighted_outputs, diagnostics

    @staticmethod
    def _write_diagnostics(features, rule_set_id, diagnostics):
        features["debug_gfs_rule_set_id"] = rule_set_id
        if diagnostics is None:
            features["debug_gfs_rule_activations_json"] = "[]"
            features["debug_gfs_rule_contributions_json"] = "[]"
            return
        features["debug_gfs_rule_activations_json"] = json.dumps(
            diagnostics, sort_keys=True)
        features["debug_gfs_rule_contributions_json"] = json.dumps(
            [
                {
                    "rule_id": item["rule_id"],
                    "effective_activation": item["effective_activation"],
                    "output_label": item["output_label"],
                    "output_value": item["output_value"],
                    "contribution": item["contribution"],
                }
                for item in diagnostics
            ],
            sort_keys=True)

    def compute_event_threshold(self, snapshot):
        """Return the event-level threshold `d_adt^e`."""

        weighted_outputs, diagnostics = self._evaluate_rules(
            snapshot.features)
        normalized_output = min(max(
            self._sugeno_output(weighted_outputs), 0.0), 1.0)
        event_threshold = self.output_range.minimum + normalized_output * (
            self.output_range.maximum - self.output_range.minimum)
        snapshot.output_threshold = event_threshold
        snapshot.features["gfs_normalized_output"] = normalized_output
        self._write_diagnostics(
            snapshot.features, self.rule_set_id, diagnostics)
        return event_threshold
