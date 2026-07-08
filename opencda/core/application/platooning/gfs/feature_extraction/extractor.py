"""Feature builders for GFS."""

import math

from .snapshot import GFSEventSnapshot


class GFSFeatureExtractor:
    """Builds the four event-level GFS inputs from platoon state."""

    def __init__(self, a_max=9.0, emergency_safe_gap=3.0, eta=0.6,
                 risk_softness=2.0, compression_quantile=None):
        self.a_max = max(float(a_max), 1e-6)
        self.emergency_safe_gap = max(float(emergency_safe_gap), 0.0)
        self.eta = max(float(eta), 1e-6)
        self.risk_softness = max(float(risk_softness), 1e-6)
        self.compression_quantile = None if compression_quantile is None else \
            min(max(float(compression_quantile), 0.0), 1.0)

    def build_snapshot(self, event_id, trigger_tick):
        """Create a minimal event snapshot placeholder."""

        return GFSEventSnapshot(event_id=event_id, trigger_tick=trigger_tick)

    def normalize_required_deceleration(self, required_decel):
        """Map per-vehicle required deceleration to a non-saturating risk."""

        if required_decel is None or not math.isfinite(required_decel):
            return 1.0
        if required_decel <= 0.0:
            return 0.0
        value = 1.0 - math.exp(
            -self.risk_softness * float(required_decel) / self.a_max)
        return min(max(value, 0.0), 1.0)

    @staticmethod
    def effective_available_distance(ego_speed, center_distance,
                                     front_extent, ego_extent, safety_gap,
                                     tau):
        """Return current usable longitudinal distance before safety margins."""

        return max(
            float(center_distance) -
            float(front_extent) -
            float(ego_extent) -
            float(safety_gap) -
            float(ego_speed) * float(tau),
            0.0)

    @staticmethod
    def required_distance(ego_speed, front_speed, decel):
        """Return closing distance needed under a given acceptable decel."""

        delta_v = max(float(ego_speed) - float(front_speed), 0.0)
        decel = max(float(decel), 1e-6)
        return (delta_v ** 2) / (2.0 * decel)

    @staticmethod
    def required_deceleration(ego_speed, front_speed, center_distance,
                              front_extent, ego_extent, safety_gap, tau):
        """Project required longitudinal deceleration from the paper formula."""

        delta_v = max(float(ego_speed) - float(front_speed), 0.0)
        effective_distance = GFSFeatureExtractor.effective_available_distance(
            ego_speed, center_distance, front_extent, ego_extent, safety_gap,
            tau)
        if effective_distance <= 0.0:
            return float('inf')
        return (delta_v ** 2) / (2.0 * effective_distance)

    def compute_risk_metrics(self, required_decels):
        """Return `R_lon`, `H_risk`, and the normalized member risks."""

        normalized = [
            self.normalize_required_deceleration(value)
            for value in required_decels
        ]
        if not normalized:
            return 0.0, 0.0, []

        r_lon = max(normalized)
        mean_value = sum(normalized) / len(normalized)
        variance = sum(
            (value - mean_value) ** 2 for value in normalized
        ) / len(normalized)
        h_risk = min(math.sqrt(max(variance, 0.0)) / 0.5, 1.0)
        return r_lon, h_risk, normalized

    def compute_compression_space(self, gaps):
        """Legacy fallback: compute slack ratio from bumper gaps."""

        if not gaps:
            return 0.0

        positive_slack = sum(
            max(gap - self.emergency_safe_gap, 0.0) for gap in gaps
        )
        denominator = sum(max(gap, 0.0) for gap in gaps) + 1e-6
        return min(max(positive_slack / denominator, 0.0), 1.0)

    @staticmethod
    def _lower_quantile(values, q):
        if not values:
            return 0.0
        ordered = sorted(values)
        if len(ordered) == 1:
            return ordered[0]
        position = min(max(q, 0.0), 1.0) * (len(ordered) - 1)
        lower = int(math.floor(position))
        upper = int(math.ceil(position))
        if lower == upper:
            return ordered[lower]
        fraction = position - lower
        return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction

    def compute_compression_benefit(
            self, required_distances, nominal_distances, compressed_distances):
        """Compute longitudinal compression substitutability `C_lon`.

        `C_lon` measures the marginal space released by virtual full
        compression relative to the nominal formation, divided by the
        longitudinal distance shortage it can cover.
        """

        profile = []
        for required, nominal, compressed in zip(
                required_distances, nominal_distances, compressed_distances):
            required = 0.0 if required is None else max(float(required), 0.0)
            nominal = 0.0 if nominal is None else max(float(nominal), 0.0)
            compressed = nominal if compressed is None else max(
                float(compressed), nominal)
            distance_gap = max(required - nominal, 0.0)
            compression_gain = max(compressed - nominal, 0.0)
            if distance_gap <= 1e-6:
                coverage = 1.0 if compression_gain > 1e-6 else 0.0
            else:
                coverage = min(max(
                    compression_gain / (distance_gap + 1e-6), 0.0), 1.0)
            profile.append({
                "D_req": required,
                "D_nom": nominal,
                "D_comp": compressed,
                "D_gap": distance_gap,
                "D_gain": compression_gain,
                "C_lon_i": coverage,
            })

        values = [item["C_lon_i"] for item in profile]
        if self.compression_quantile is None:
            c_lon = sum(values) / len(values) if values else 0.0
        else:
            c_lon = self._lower_quantile(values, self.compression_quantile)
        return min(max(c_lon, 0.0), 1.0), profile

    def compute_gap_capacity(self, lane_feasibility_flags):
        """Compute the weighted lateral accommodation capacity `G_cap`."""

        if not lane_feasibility_flags:
            return 0.0

        weights = [math.exp(-self.eta * index)
                   for index in range(len(lane_feasibility_flags))]
        weight_sum = sum(weights) or 1.0
        normalized_weights = [weight / weight_sum for weight in weights]

        return min(max(sum(
            normalized_weights[index] * (
                1.0 if (flags[0] or flags[1]) else 0.0
            )
            for index, flags in enumerate(lane_feasibility_flags)
        ), 0.0), 1.0)

    def set_snapshot_features(
            self, snapshot, required_decels, compression_gaps,
            lane_feasibility_flags, required_distances=None,
            nominal_distances=None, compressed_distances=None):
        """Populate the four GFS inputs on the provided snapshot."""

        r_lon, h_risk, member_risks = self.compute_risk_metrics(
            required_decels)
        compression_profile = []
        if required_distances is not None and nominal_distances is not None \
                and compressed_distances is not None:
            c_lon, compression_profile = self.compute_compression_benefit(
                required_distances, nominal_distances, compressed_distances)
        else:
            c_lon = self.compute_compression_space(compression_gaps)
        g_cap = self.compute_gap_capacity(lane_feasibility_flags)

        snapshot.features.update({
            "R_lon": r_lon,
            "H_risk": h_risk,
            "C_lon": c_lon,
            "C_space": c_lon,
            "G_cap": g_cap,
        })
        snapshot.features["member_risks"] = member_risks
        snapshot.features["required_decels"] = list(required_decels)
        snapshot.features["compression_gaps"] = list(compression_gaps)
        snapshot.features["compression_profile"] = compression_profile
        snapshot.features["lane_feasibility_flags"] = [
            {"left": bool(left_ok), "right": bool(right_ok)}
            for left_ok, right_ok in lane_feasibility_flags
        ]
        return snapshot
