"""Cost and fitness computation for GFS training."""

import csv
from collections import defaultdict


DEFAULT_COST_WINDOW_START = 17.0
DEFAULT_COST_WINDOW_END = 35.0
DEFAULT_FAIL_COST = 9999.0
DEFAULT_BRAKE_REF = 9.0
DEFAULT_LONGITUDINAL_JERK_REF = 10.0
DEFAULT_LATERAL_ACCEL_REF = 3.0
DEFAULT_LATERAL_JERK_REF = 10.0
DEFAULT_BRAKE_TIME_REF = 18.0
DEFAULT_LANE_CHANGE_TIME_REF = 2.5
DEFAULT_LANE_CHANGE_COST = 0.0
DEFAULT_JERK_WEIGHT = 0.10
LATERAL_MOTION_STATES = {
    'EMERGENCY_LANE_CHANGING',
    'LEADER_LANE_CHANGING',
}


def _rows_by_vehicle(rows):
    grouped = defaultdict(list)
    for row in rows:
        if row.get('vehicle_type') != 'CAV':
            continue
        grouped[row.get('vehicle_id')].append(row)
    for vehicle_id in grouped:
        grouped[vehicle_id].sort(key=lambda item: float(item.get('time', 0.0)))
    return grouped


def _row_is_cost_active(row):
    flag = row.get('debug_gfs_cost_active', '')
    if isinstance(flag, bool):
        return flag
    if flag in ('True', 'true', '1', 1):
        return True
    if flag in ('False', 'false', '0', 0):
        return False
    return True


def _to_float(value, default=None):
    if value in ('', None):
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _rho(value, mode='square', huber_delta=1.0):
    value = abs(float(value))
    if mode == 'huber':
        delta = max(float(huber_delta), 1e-6)
        if value <= delta:
            return 0.5 * value ** 2
        return delta * (value - 0.5 * delta)
    return value ** 2


def _normalization_duration(cost_window_start=DEFAULT_COST_WINDOW_START,
                            cost_window_end=DEFAULT_COST_WINDOW_END,
                            observed_times=None):
    """Return the time denominator used by all GFS cost components."""

    if cost_window_start is not None and cost_window_end is not None:
        return max(float(cost_window_end) - float(cost_window_start), 1e-6)
    observed_times = list(observed_times or [])
    if len(observed_times) >= 2:
        return max(max(observed_times) - min(observed_times), 1e-6)
    return 0.0


def _segment_dt(previous, current):
    return max(
        float(current.get('time', 0.0)) -
        float(previous.get('time', 0.0)),
        1e-6)


def _vehicle_accel_segments(vehicle_rows):
    segments = []
    for previous, current in zip(vehicle_rows, vehicle_rows[1:]):
        dt = _segment_dt(previous, current)
        accel_x = (
            float(current.get('spd', 0.0)) -
            float(previous.get('spd', 0.0))) / dt
        segments.append({
            'previous': previous,
            'current': current,
            'dt': dt,
            'accel_x': accel_x,
        })
    return segments


def _vehicle_lateral_segments(vehicle_rows):
    samples = []
    for first, second, third in zip(
            vehicle_rows, vehicle_rows[1:], vehicle_rows[2:]):
        dt1 = _segment_dt(first, second)
        dt2 = _segment_dt(second, third)
        vy1 = (float(second.get('y', 0.0)) -
               float(first.get('y', 0.0))) / dt1
        vy2 = (float(third.get('y', 0.0)) -
               float(second.get('y', 0.0))) / dt2
        ay = (vy2 - vy1) / max((dt1 + dt2) / 2.0, 1e-6)
        samples.append({
            'first': first,
            'second': second,
            'third': third,
            'dt': dt2,
            'ay': ay,
        })
    return samples


def _in_longitudinal_maneuver(row, decel, stop_speed_epsilon=0.25,
                              brake_epsilon=1e-6):
    if not _row_is_cost_active(row):
        return False
    speed = abs(_to_float(row.get('spd'), 0.0))
    brake = abs(_to_float(row.get('brake'), 0.0))
    status = row.get('status', '')
    if speed <= stop_speed_epsilon and brake <= brake_epsilon and \
            abs(decel) <= 1e-6:
        return False
    if status in ('SINGLE',):
        return False
    return True


def _row_has_lateral_motion(row):
    return row.get('status', '') in LATERAL_MOTION_STATES


def load_trajectory_csv(csv_path):
    """Load a trajectory csv produced by the evaluation manager."""

    with open(csv_path, 'r', newline='') as csv_file:
        return list(csv.DictReader(csv_file))


def compute_braking_intervention_cost(
        rows, b_ref=DEFAULT_BRAKE_REF,
        jerk_ref=DEFAULT_LONGITUDINAL_JERK_REF,
        jerk_weight=DEFAULT_JERK_WEIGHT,
        time_ref=DEFAULT_BRAKE_TIME_REF,
        loss='square'):
    """Compute longitudinal braking resource use over maneuver windows."""

    grouped = _rows_by_vehicle(rows)
    total_cost = 0.0
    vehicle_count = 0

    for vehicle_rows in grouped.values():
        vehicle_cost = 0.0
        used = False
        previous_accel = None
        previous_dt = None
        for segment in _vehicle_accel_segments(vehicle_rows):
            current = segment['current']
            dt = segment['dt']
            decel = max(-segment['accel_x'], 0.0)
            if not _in_longitudinal_maneuver(current, decel):
                previous_accel = segment['accel_x']
                previous_dt = dt
                continue
            cost_density = _rho(decel / max(b_ref, 1e-6), mode=loss)
            if previous_accel is not None:
                avg_dt = max((previous_dt + dt) / 2.0, 1e-6)
                jerk_x = abs((segment['accel_x'] - previous_accel) / avg_dt)
                cost_density += jerk_weight * _rho(
                    jerk_x / max(jerk_ref, 1e-6), mode=loss)
            vehicle_cost += cost_density * dt
            used = True
            previous_accel = segment['accel_x']
            previous_dt = dt
        if used:
            total_cost += vehicle_cost
            vehicle_count += 1

    if vehicle_count == 0 or time_ref <= 0.0:
        return 0.0
    return total_cost / max(vehicle_count * time_ref, 1e-6)


def compute_longitudinal_cost(rows, a_max=9.0,
                              cost_window_start=DEFAULT_COST_WINDOW_START,
                              cost_window_end=DEFAULT_COST_WINDOW_END):
    """Backward-compatible alias for braking intervention cost."""

    del cost_window_start, cost_window_end
    return compute_braking_intervention_cost(rows, b_ref=a_max)


def compute_waiting_cost(rows, a_max=9.0, lambda_r=1.0,
                         cost_window_start=DEFAULT_COST_WINDOW_START,
                         cost_window_end=DEFAULT_COST_WINDOW_END):
    """Compute the waiting-to-lane-change cost."""

    grouped = _rows_by_vehicle(rows)
    total_cost = 0.0
    vehicle_count = 0
    observed_times = []

    for vehicle_rows in grouped.values():
        vehicle_cost = 0.0
        used = False
        for previous, current in zip(vehicle_rows, vehicle_rows[1:]):
            if not _row_is_cost_active(current):
                continue
            if current.get('status', '') != 'WAITING_LANE_CHANGING':
                continue
            dt = max(float(current.get('time', 0.0)) -
                     float(previous.get('time', 0.0)), 1e-6)
            d_req = float(current.get('debug_dece_needed', 0.0) or 0.0)
            vehicle_cost += (1.0 + lambda_r * ((d_req / a_max) ** 2)) * dt
            observed_times.extend([
                float(previous.get('time', 0.0)),
                float(current.get('time', 0.0)),
            ])
            used = True
        if used:
            total_cost += vehicle_cost
            vehicle_count += 1

    event_duration = _normalization_duration(
        cost_window_start, cost_window_end, observed_times)
    if vehicle_count == 0 or event_duration <= 0.0:
        return 0.0
    return total_cost / max(vehicle_count * event_duration, 1e-6)


def compute_lateral_comfort_cost(rows, ay_max=3.0,
                                 cost_window_start=DEFAULT_COST_WINDOW_START,
                                 cost_window_end=DEFAULT_COST_WINDOW_END):
    """Backward-compatible alias for lateral dissolution maneuver cost."""

    del cost_window_start, cost_window_end
    return compute_lateral_maneuver_cost(rows, ay_ref=ay_max)


def compute_lateral_maneuver_cost(
        rows, ay_ref=DEFAULT_LATERAL_ACCEL_REF,
        jerk_ref=DEFAULT_LATERAL_JERK_REF,
        jerk_weight=DEFAULT_JERK_WEIGHT,
        lane_change_cost=DEFAULT_LANE_CHANGE_COST,
        time_ref=DEFAULT_LANE_CHANGE_TIME_REF,
        loss='square'):
    """Compute dissolution lane-change cost and lateral dynamic cost."""

    grouped = _rows_by_vehicle(rows)
    total_cost = 0.0
    vehicle_count = len(grouped)

    for vehicle_rows in grouped.values():
        vehicle_cost = 0.0
        did_lane_change = any(
            _row_is_cost_active(row) and _row_has_lateral_motion(row)
            for row in vehicle_rows)
        if did_lane_change:
            vehicle_cost += lane_change_cost

        previous_ay = None
        previous_dt = None
        for sample in _vehicle_lateral_segments(vehicle_rows):
            third = sample['third']
            if not _row_is_cost_active(third) or \
                    not _row_has_lateral_motion(third):
                previous_ay = sample['ay']
                previous_dt = sample['dt']
                continue
            cost_density = _rho(
                abs(sample['ay']) / max(ay_ref, 1e-6), mode=loss)
            if previous_ay is not None:
                avg_dt = max((previous_dt + sample['dt']) / 2.0, 1e-6)
                jerk_y = abs((sample['ay'] - previous_ay) / avg_dt)
                cost_density += jerk_weight * _rho(
                    jerk_y / max(jerk_ref, 1e-6), mode=loss)
            vehicle_cost += cost_density * sample['dt'] / max(time_ref, 1e-6)
            previous_ay = sample['ay']
            previous_dt = sample['dt']
        total_cost += vehicle_cost

    if vehicle_count == 0:
        return 0.0
    return total_cost / max(vehicle_count, 1)


def compute_safety_feasibility(
        rows, b_physical_max=DEFAULT_BRAKE_REF,
        min_safe_gap=3.0,
        ay_executable_max=DEFAULT_LATERAL_ACCEL_REF,
        jerk_y_executable_max=DEFAULT_LATERAL_JERK_REF):
    """Return a feasibility flag and available safety failure reasons."""

    grouped = _rows_by_vehicle(rows)
    reasons = []
    if not grouped:
        reasons.append('no_cav_rows')

    for row in rows:
        for collision_key in (
                'collision', 'front_collision', 'debug_collision'):
            value = row.get(collision_key, '')
            if value in (True, 'True', 'true', '1', 1):
                reasons.append(collision_key)
        required_decel = _to_float(row.get('debug_dece_needed'))
        if required_decel is not None and required_decel > b_physical_max:
            reasons.append('required_deceleration_exceeds_physical_limit')
        for gap_key in ('debug_hazard_gap', 'debug_selected_front_gap'):
            gap = _to_float(row.get(gap_key))
            if gap is not None and gap < min_safe_gap:
                reasons.append(f'{gap_key}_below_min_safe_gap')

    for vehicle_rows in grouped.values():
        previous_ay = None
        previous_dt = None
        for sample in _vehicle_lateral_segments(vehicle_rows):
            third = sample['third']
            if not _row_is_cost_active(third) or \
                    not _row_has_lateral_motion(third):
                previous_ay = sample['ay']
                previous_dt = sample['dt']
                continue
            if abs(sample['ay']) > ay_executable_max:
                reasons.append('lateral_acceleration_exceeds_limit')
            if previous_ay is not None:
                avg_dt = max((previous_dt + sample['dt']) / 2.0, 1e-6)
                jerk_y = abs((sample['ay'] - previous_ay) / avg_dt)
                if jerk_y > jerk_y_executable_max:
                    reasons.append('lateral_jerk_exceeds_limit')
            previous_ay = sample['ay']
            previous_dt = sample['dt']

    unique_reasons = sorted(set(reasons))
    return {
        'F_safe': 0 if unique_reasons else 1,
        'safety_fail_reasons': ';'.join(unique_reasons),
    }


def compute_episode_cost(episode_trace, a_max=9.0, lambda_r=1.0, ay_max=3.0,
                         weights=None, fail_cost=DEFAULT_FAIL_COST,
                         min_safe_gap=3.0,
                         cost_window_start=DEFAULT_COST_WINDOW_START,
                         cost_window_end=DEFAULT_COST_WINDOW_END):
    """Aggregate the two-layer collision-avoidance objective.

    The objective first checks safety feasibility. Unsafe episodes receive
    ``fail_cost``. Safe episodes compare only maneuver effort:
    braking intervention ``J_B`` and lateral dissolution maneuver ``J_L``.
    """

    if isinstance(episode_trace, str):
        rows = load_trajectory_csv(episode_trace)
    else:
        rows = episode_trace
    weights = weights or {
        'braking': 1.0,
        'lateral': 1.0,
    }
    del lambda_r, cost_window_start, cost_window_end
    safety = compute_safety_feasibility(
        rows, b_physical_max=a_max, min_safe_gap=min_safe_gap,
        ay_executable_max=ay_max)
    j_b = compute_braking_intervention_cost(rows, b_ref=a_max)
    j_l = compute_lateral_maneuver_cost(rows, ay_ref=ay_max)
    j_man = weights.get('braking', weights.get('longitudinal', 1.0)) * j_b + \
        weights.get('lateral', 1.0) * j_l
    total = fail_cost if safety['F_safe'] == 0 else j_man
    return {
        'F_safe': safety['F_safe'],
        'safety_fail_reasons': safety['safety_fail_reasons'],
        'J_B': j_b,
        'J_L': j_l,
        'J_man': j_man,
        'J_lon': j_b,
        'J_wait': 0.0,
        'J_lat_comfort': j_l,
        'total_cost': total,
    }


def compute_fitness(cost_value, epsilon=1e-6):
    """Convert average cost to a fitness value."""

    return 1.0 / (cost_value + epsilon)
