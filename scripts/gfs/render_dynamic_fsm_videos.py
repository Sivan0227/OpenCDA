"""Render lightweight top-down videos from dynamic GFS/FSM trajectory CSVs."""

import argparse
import csv
import json
import math
import re
from collections import defaultdict
from pathlib import Path

import cv2
import imageio.v2 as imageio
import numpy as np


STATUS_COLORS = {
    "LEADING_MODE": (50, 90, 210),
    "MAINTINING": (85, 130, 130),
    "EMERGENCY_DECELERATING": (230, 145, 45),
    "LEADER_LANE_CHANGING": (170, 70, 220),
    "EMERGENCY_LANE_CHANGING": (60, 160, 230),
    "WAITING_LANE_CHANGING": (220, 70, 70),
    "SINGLE": (55, 145, 85),
}
LANE_CHANGE_STATUSES = {
    "LEADER_LANE_CHANGING",
    "EMERGENCY_LANE_CHANGING",
}

LANES_TO_RENDER = {"-1", "-5", "-6", "-7"}
DEFAULT_VIEW_X = (200.0, 600.0)
DEFAULT_VIEW_Y = (140.0, 155.0)
CAV_LENGTH_M = 4.8
CAV_WIDTH_M = 2.0
HDV_LENGTH_M = 4.6
HDV_WIDTH_M = 1.9


def _float_or_none(value):
    if value in (None, "", "None"):
        return None
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _int_or_none(value):
    if value in (None, "", "None"):
        return None
    try:
        return int(float(value))
    except (TypeError, ValueError):
        return None


def _read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def _trajectory_paths_from_result(result_json):
    result = _read_json(result_json)
    paths = []
    for item in result.get("results", []):
        path = item.get("trajectory_path", "")
        if item.get("status") in ("ok", "cached") and path:
            paths.append((item.get("output_tag", Path(path).parent.name), Path(path)))
    return paths


def _load_rows(csv_path, start_time=None, end_time=None,
               view_x=None, view_y=None):
    rows = []
    with Path(csv_path).open(newline="", encoding="utf-8") as csv_file:
        for row in csv.DictReader(csv_file):
            t = _float_or_none(row.get("time"))
            x = _float_or_none(row.get("x"))
            y = _float_or_none(row.get("y"))
            if t is None or x is None or y is None:
                continue
            if row.get("lane_id", "") not in LANES_TO_RENDER:
                continue
            if start_time is not None and t < start_time:
                continue
            if end_time is not None and t > end_time:
                continue
            if view_x is not None and not (view_x[0] <= x <= view_x[1]):
                continue
            if view_y is not None and not (view_y[0] <= y <= view_y[1]):
                continue
            row["_time"] = round(t, 1)
            row["_x"] = x
            row["_y"] = y
            row["_spd"] = _float_or_none(row.get("spd"))
            row["_yaw"] = _float_or_none(
                row.get("debug_ego_yaw") or row.get("yaw"))
            rows.append(row)
    _add_estimated_yaws(rows)
    display_ids = _build_display_ids(rows)
    for row in rows:
        row["_display_id"] = display_ids.get(_vehicle_key(row), "?")
    return rows


def _vehicle_key(row):
    return (row.get("vehicle_type", ""), row.get("vehicle_id", ""))


def _add_estimated_yaws(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[_vehicle_key(row)].append(row)
    for vehicle_rows in groups.values():
        vehicle_rows.sort(key=lambda item: item["_time"])
        for index, row in enumerate(vehicle_rows):
            if row.get("_yaw") is not None:
                continue
            before = vehicle_rows[index - 1] if index > 0 else None
            after = vehicle_rows[index + 1] \
                if index + 1 < len(vehicle_rows) else None
            if before is not None and after is not None:
                dx = after["_x"] - before["_x"]
                dy = after["_y"] - before["_y"]
            elif before is not None:
                dx = row["_x"] - before["_x"]
                dy = row["_y"] - before["_y"]
            elif after is not None:
                dx = after["_x"] - row["_x"]
                dy = after["_y"] - row["_y"]
            else:
                dx = dy = 0.0
            if abs(dx) > 1e-5 or abs(dy) > 1e-5:
                row["_yaw"] = math.degrees(math.atan2(dy, dx))
            else:
                row["_yaw"] = 0.0


def _build_display_ids(rows):
    display_ids = {}
    cav_keys = set()
    cav_indices = {}
    for row in sorted(rows, key=lambda item: item["_time"]):
        if row.get("vehicle_type") != "CAV":
            continue
        key = _vehicle_key(row)
        cav_keys.add(key)
        index = _int_or_none(row.get("platoon_index"))
        if index is not None and key not in cav_indices:
            cav_indices[key] = index

    used = set(cav_indices.values())
    next_cav_index = 0
    for key in sorted(
            cav_keys,
            key=lambda item: int(item[1]) if str(item[1]).isdigit()
            else item[1]):
        if key not in cav_indices:
            while next_cav_index in used:
                next_cav_index += 1
            cav_indices[key] = next_cav_index
            used.add(next_cav_index)
    display_ids.update(cav_indices)

    hdv_first = {}
    for row in rows:
        if row.get("vehicle_type") == "CAV":
            continue
        key = _vehicle_key(row)
        if key not in hdv_first:
            hdv_first[key] = (row["_time"], row["_x"], row["_y"], key[1])
    next_id = (max(display_ids.values()) + 1) if display_ids else 0
    for key in sorted(hdv_first, key=lambda item: hdv_first[item]):
        display_ids[key] = next_id
        next_id += 1
    return display_ids


def _case_summary(rows):
    cav_rows = [row for row in rows if row.get("vehicle_type") == "CAV"]
    ids = sorted({row.get("vehicle_id", "") for row in cav_rows},
                 key=lambda item: int(item) if str(item).isdigit() else item)
    statuses = defaultdict(set)
    thresholds = []
    reasons = defaultdict(int)
    for row in cav_rows:
        if row.get("status"):
            statuses[row.get("vehicle_id", "")].add(row.get("status"))
        threshold = _float_or_none(row.get("debug_gfs_threshold"))
        if threshold is not None:
            thresholds.append(threshold)
        reason = row.get("debug_reason", "")
        if reason:
            reasons[reason] += 1
    first_threshold = thresholds[0] if thresholds else None
    return {
        "cav_ids": ids,
        "first_threshold": first_threshold,
        "status_sets": {
            vehicle_id: sorted(values)
            for vehicle_id, values in statuses.items()
        },
        "top_debug_reasons": sorted(
            reasons.items(), key=lambda item: item[1], reverse=True)[:8],
    }


def _bounds(rows):
    xs = [row["_x"] for row in rows]
    ys = [row["_y"] for row in rows]
    if not xs or not ys:
        return 0.0, 1.0, 0.0, 1.0
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    xpad = max((xmax - xmin) * 0.06, 10.0)
    ypad = max((ymax - ymin) * 0.12, 3.0)
    return xmin - xpad, xmax + xpad, ymin - ypad, ymax + ypad


def _binned_lane_points(points, xmin, xmax, bin_count=24):
    if xmax <= xmin:
        return []
    buckets = defaultdict(list)
    bin_width = (xmax - xmin) / float(bin_count)
    for x, y in points:
        if x < xmin or x > xmax:
            continue
        index = int((x - xmin) / max(bin_width, 1e-6))
        index = max(0, min(bin_count - 1, index))
        buckets[index].append((x, y))

    medians = []
    for index in sorted(buckets):
        bucket = buckets[index]
        if len(bucket) < 2 and len(points) >= 8:
            continue
        xs = [item[0] for item in bucket]
        ys = [item[1] for item in bucket]
        medians.append((float(np.median(xs)), float(np.median(ys))))
    return medians


def _fit_lane_centerline(points, xmin, xmax):
    binned = _binned_lane_points(points, xmin, xmax)
    xs_all = [item[0] for item in points if xmin <= item[0] <= xmax]
    if xs_all:
        observed_min = max(min(xs_all), xmin)
        observed_max = min(max(xs_all), xmax)
    else:
        observed_min, observed_max = xmin, xmax
    enough_coverage = xs_all and \
        (observed_max - observed_min) >= (xmax - xmin) * 0.25
    line_xmin = xmin if enough_coverage else observed_min
    line_xmax = xmax if enough_coverage else observed_max

    if len(binned) >= 2:
        xs = np.array([item[0] for item in binned], dtype=float)
        ys = np.array([item[1] for item in binned], dtype=float)
        slope, intercept = np.polyfit(xs, ys, 1)
        y0 = float(slope * line_xmin + intercept)
        y1 = float(slope * line_xmax + intercept)
        return {
            "points": [(line_xmin, y0), (line_xmax, y1)],
            "label_x": line_xmin,
            "label_y": y0,
            "sort_y": float(
                slope * ((line_xmin + line_xmax) / 2.0) + intercept),
        }
    if points:
        y = float(np.median([item[1] for item in points]))
        return {
            "points": [(line_xmin, y), (line_xmax, y)],
            "label_x": line_xmin,
            "label_y": y,
            "sort_y": y,
        }
    return None


def _has_enough_lane_coverage(points, xmin, xmax):
    if len(points) < 8:
        return False
    xs = [item[0] for item in points if xmin <= item[0] <= xmax]
    if not xs:
        return False
    span = max(xs) - min(xs)
    binned_count = len(_binned_lane_points(points, xmin, xmax))
    return span >= (xmax - xmin) * 0.25 and binned_count >= 4


def _select_lane_points(candidates, xmin, xmax):
    for points in candidates:
        if _has_enough_lane_coverage(points, xmin, xmax):
            return points
    for points in candidates:
        if len(points) >= 2:
            return points
    return []


def _lane_centerlines(rows, xmin, xmax):
    all_points = defaultdict(list)
    hdv_points = defaultdict(list)
    regular_cav_points = defaultdict(list)
    stable_cav_points = defaultdict(list)

    for row in rows:
        lane = row.get("lane_id", "")
        if lane not in LANES_TO_RENDER:
            continue
        point = (row["_x"], row["_y"])
        all_points[lane].append(point)
        if row.get("vehicle_type") != "CAV":
            hdv_points[lane].append(point)
            continue
        status = row.get("status", "")
        fsm = row.get("fsm", "")
        status_text = f"{status} {fsm}"
        if status in ("LEADING_MODE", "MAINTINING"):
            regular_cav_points[lane].append(point)
        if "LANE_CHANGING" not in status_text:
            stable_cav_points[lane].append(point)

    centerlines = []
    for lane in LANES_TO_RENDER:
        points = _select_lane_points(
            [
                hdv_points.get(lane, []),
                regular_cav_points.get(lane, []),
                stable_cav_points.get(lane, []),
                all_points.get(lane, []),
            ],
            xmin,
            xmax)
        centerline = _fit_lane_centerline(points, xmin, xmax)
        if centerline is None:
            continue
        centerline["lane"] = lane
        centerlines.append(centerline)
    return sorted(centerlines, key=lambda item: item["sort_y"])


def _draw_text(img, text, x, y, scale=0.55, color=(30, 30, 30),
               thickness=1):
    cv2.putText(
        img,
        str(text),
        (int(x), int(y)),
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        color,
        thickness,
        cv2.LINE_AA)


def _draw_centered_text(img, text, x, y, scale=0.42,
                        color=(255, 255, 255), outline=(20, 20, 20)):
    text = str(text)
    (width, height), _ = cv2.getTextSize(
        text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
    origin = (int(round(x - width / 2)), int(round(y + height / 2)))
    cv2.putText(
        img, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale,
        outline, 3, cv2.LINE_AA)
    cv2.putText(
        img, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale,
        color, 1, cv2.LINE_AA)


def _lane_change_time_text(row):
    lane_change_time = _float_or_none(
        row.get("debug_lane_change_time") or row.get("lane_change_time"))
    if lane_change_time is None:
        match = re.search(
            r"_(\d+(?:\.\d+)?)s$", row.get("debug_reason", ""))
        if match:
            lane_change_time = _float_or_none(match.group(1))
    if lane_change_time is None:
        return ""
    return f" lcT={lane_change_time:.1f}s"


def _lane_change_time_value(row):
    lane_change_time = _float_or_none(
        row.get("debug_lane_change_time") or row.get("lane_change_time"))
    if lane_change_time is None:
        match = re.search(
            r"_(\d+(?:\.\d+)?)s$", row.get("debug_reason", ""))
        if match:
            lane_change_time = _float_or_none(match.group(1))
    return lane_change_time


def _build_gfs_threshold_history(rows):
    threshold_by_time = {}
    for row in rows:
        if row.get("vehicle_type") != "CAV":
            continue
        threshold = _float_or_none(row.get("debug_gfs_threshold"))
        if threshold is None:
            continue
        t = row["_time"]
        display_id = _int_or_none(row.get("_display_id"))
        current = threshold_by_time.get(t)
        if current is None or (
                display_id is not None and display_id < current[0]):
            threshold_by_time[t] = (display_id if display_id is not None
                                    else 999, threshold)

    history = []
    last_threshold = None
    for t in sorted(threshold_by_time):
        threshold = threshold_by_time[t][1]
        if last_threshold is None or abs(threshold - last_threshold) > 1e-6:
            history.append((t, threshold))
            last_threshold = threshold
    return history


def _build_decel_to_lane_change_history(rows_by_vehicle):
    transitions = {}
    for vehicle_id, vehicle_rows in rows_by_vehicle.items():
        display_id = None
        for row in vehicle_rows:
            display_id = _int_or_none(row.get("_display_id"))
            if display_id is not None:
                break
        if display_id is None:
            continue
        previous_status = ""
        decel_seen = False
        for row in sorted(vehicle_rows, key=lambda item: item["_time"]):
            status = row.get("status", "")
            reason = row.get("debug_reason", "")
            changed_by_reason = reason.startswith(
                "dynamic_decel_to_lane_change_")
            changed_by_status = (
                previous_status == "EMERGENCY_DECELERATING" and
                status in LANE_CHANGE_STATUSES)
            if changed_by_reason or (decel_seen and changed_by_status):
                transitions[display_id] = row["_time"]
                break
            if status == "EMERGENCY_DECELERATING":
                decel_seen = True
            previous_status = status
    return transitions


def _build_lane_change_time_history(rows):
    history = defaultdict(list)
    for row in rows:
        if row.get("vehicle_type") != "CAV":
            continue
        display_id = _int_or_none(row.get("_display_id"))
        if display_id is None:
            continue
        lane_change_time = _lane_change_time_value(row)
        if lane_change_time is None:
            continue
        history[display_id].append((row["_time"], lane_change_time))
    for values in history.values():
        values.sort(key=lambda item: item[0])
    return history


def _last_lane_change_time(lane_change_time_history, display_id,
                           current_time):
    values = lane_change_time_history.get(display_id, [])
    latest = None
    for time_value, lane_change_time in values:
        if time_value > current_time + 1e-9:
            break
        latest = lane_change_time
    return latest


def _draw_wrapped_text(img, text, x, y, max_width, scale=0.34,
                       line_height=18, color=(70, 70, 70)):
    words = str(text).split()
    line = ""
    for word in words:
        candidate = word if not line else f"{line} {word}"
        (width, _), _ = cv2.getTextSize(
            candidate, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
        if line and width > max_width:
            _draw_text(img, line, x, y, scale=scale, color=color)
            y += line_height
            line = word
        else:
            line = candidate
    if line:
        _draw_text(img, line, x, y, scale=scale, color=color)
        y += line_height
    return y


def _draw_gfs_threshold_chain(img, history, current_time, x, y, max_width):
    tokens = [
        f"{threshold:.1f}"
        for t, threshold in history
        if t <= current_time + 1e-9
    ]
    if not tokens:
        return _draw_wrapped_text(
            img, "b_tol: --", x, y, max_width, scale=0.30)
    return _draw_wrapped_text(
        img, "b_tol: " + " -> ".join(tokens), x, y, max_width,
        scale=0.26, line_height=14)


def _draw_fsm_lane_change_times(img, cav_rows, x, y, max_width):
    tokens = []
    for row in sorted(
            cav_rows, key=lambda item: int(item.get("_display_id", 99))):
        lane_change_time = _lane_change_time_value(row)
        if lane_change_time is None:
            tokens.append(f"#{row.get('_display_id', '?')}:--")
        else:
            tokens.append(
                f"#{row.get('_display_id', '?')}:{lane_change_time:.1f}s")
    if not tokens:
        return _draw_wrapped_text(
            img, "lcT: --", x, y, max_width, scale=0.34)
    return _draw_wrapped_text(
        img, "lcT: " + "  ".join(tokens), x, y, max_width,
        scale=0.34, line_height=18)


def _draw_fsm_decel_to_lane_change(img, cav_rows, transitions, current_time,
                                   x, y, max_width):
    tokens = []
    for row in sorted(
            cav_rows, key=lambda item: int(item.get("_display_id", 99))):
        transition_time = transitions.get(row.get("vehicle_id", ""))
        if transition_time is not None and transition_time <= current_time:
            tokens.append(
                f"#{row.get('_display_id', '?')}:Y@{transition_time:.1f}")
        else:
            tokens.append(f"#{row.get('_display_id', '?')}:N")
    if not tokens:
        return _draw_wrapped_text(
            img, "D->LC: --", x, y, max_width, scale=0.34)
    return _draw_wrapped_text(
        img, "D->LC: " + "  ".join(tokens), x, y, max_width,
        scale=0.34, line_height=18)


def _draw_fsm_member_rows(img, cav_rows, transitions,
                          lane_change_time_history, current_time, x, y):
    rows_by_display_id = {}
    for row in cav_rows:
        display_id = _int_or_none(row.get("_display_id"))
        if display_id is None:
            continue
        rows_by_display_id[display_id] = row

    display_ids = list(range(6))
    for display_id in display_ids:
        row = rows_by_display_id.get(display_id)
        lane_change_time = _last_lane_change_time(
            lane_change_time_history, display_id, current_time)
        transition_time = transitions.get(display_id)
        speed = _float_or_none(row.get("_spd")) if row else None
        used_acc = _float_or_none(
            row.get("debug_emergency_acc_final")) if row else None
        speed_text = "v=--" if speed is None else f"v={speed:.1f}"
        acc_text = "a=--" if used_acc is None else f"a={used_acc:.2f}"
        if lane_change_time is None:
            lc_text = "lcT=--"
        else:
            lc_text = f"lcT={lane_change_time:.1f}s"
        if transition_time is not None and transition_time <= current_time:
            switch_text = f"D2LC=Y@{transition_time:.1f}"
        else:
            switch_text = "D2LC=N"
        text = (
            f"CAV{display_id} {speed_text} {acc_text} "
            f"{lc_text} {switch_text}")
        _draw_text(img, text, x, y, scale=0.31, color=(55, 55, 55))
        y += 21
    return y


def _draw_cav_state_rows(img, cav_rows, x, y):
    rows_by_display_id = {}
    for row in cav_rows:
        display_id = _int_or_none(row.get("_display_id"))
        if display_id is None:
            continue
        rows_by_display_id[display_id] = row

    for display_id in range(6):
        row = rows_by_display_id.get(display_id)
        if row is None:
            color = (170, 170, 170)
            label = f"#{display_id} lane=-- --"
        else:
            status = row.get("status", "")
            color = STATUS_COLORS.get(status, (80, 80, 80))
            label = (
                f"#{display_id} lane={row.get('lane_id')} {status}")
        cv2.rectangle(img, (x, y - 13), (x + 13, y), color, -1)
        _draw_text(img, label, x + 20, y, scale=0.40)
        y += 24
    return y


def _make_mapper(xmin, xmax, ymin, ymax, plot_rect):
    x0, y0, x1, y1 = plot_rect
    xrange = max(xmax - xmin, 1e-6)
    yrange = max(ymax - ymin, 1e-6)

    def mapper(x, y):
        px = x0 + (x - xmin) / xrange * (x1 - x0)
        py = y0 + (y - ymin) / yrange * (y1 - y0)
        return int(round(px)), int(round(py))

    return mapper


def _vehicle_polygon(row, mapper, length_m, width_m):
    yaw = math.radians(row.get("_yaw") or 0.0)
    cx = row["_x"]
    cy = row["_y"]
    forward = (math.cos(yaw), math.sin(yaw))
    lateral = (-math.sin(yaw), math.cos(yaw))
    half_l = length_m / 2.0
    half_w = width_m / 2.0
    corners = [
        (cx + forward[0] * half_l + lateral[0] * half_w,
         cy + forward[1] * half_l + lateral[1] * half_w),
        (cx + forward[0] * half_l - lateral[0] * half_w,
         cy + forward[1] * half_l - lateral[1] * half_w),
        (cx - forward[0] * half_l - lateral[0] * half_w,
         cy - forward[1] * half_l - lateral[1] * half_w),
        (cx - forward[0] * half_l + lateral[0] * half_w,
         cy - forward[1] * half_l + lateral[1] * half_w),
    ]
    return np.array([mapper(x, y) for x, y in corners], dtype=np.int32)


def _draw_vehicle(img, row, mapper, is_cav):
    x, y = mapper(row["_x"], row["_y"])
    label = row.get("_display_id", "?")
    yaw = math.radians(row.get("_yaw") or 0.0)
    if is_cav:
        status = row.get("status", "")
        color = STATUS_COLORS.get(status, (80, 80, 80))
        radius = 13
        cv2.circle(img, (x, y), radius, color, -1, lineType=cv2.LINE_AA)
        cv2.circle(
            img, (x, y), radius, (255, 255, 255), 2,
            lineType=cv2.LINE_AA)
        front = (
            int(round(x + math.cos(yaw) * radius * 1.35)),
            int(round(y + math.sin(yaw) * radius * 1.35)))
        cv2.line(img, (x, y), front, (20, 20, 20), 2, lineType=cv2.LINE_AA)
        _draw_centered_text(img, label, x, y, scale=0.42)
        choice = row.get("lane_choice", "")
        if choice:
            arrow_color = (30, 30, 30)
            dy = -22 if choice == "left" else 22
            cv2.arrowedLine(
                img, (x + 20, y), (x + 20, y + dy), arrow_color, 2,
                tipLength=0.35, line_type=cv2.LINE_AA)
    else:
        radius = 10
        cv2.circle(
            img, (x, y), radius, (150, 150, 150), -1,
            lineType=cv2.LINE_AA)
        cv2.circle(
            img, (x, y), radius, (245, 245, 245), 1,
            lineType=cv2.LINE_AA)
        front = (
            int(round(x + math.cos(yaw) * radius * 1.25)),
            int(round(y + math.sin(yaw) * radius * 1.25)))
        cv2.line(img, (x, y), front, (80, 80, 80), 1, lineType=cv2.LINE_AA)
        _draw_centered_text(img, label, x, y, scale=0.34)


def _draw_trails(img, rows_by_vehicle, current_time, mapper):
    for vehicle_id, vehicle_rows in rows_by_vehicle.items():
        trail = [
            row for row in vehicle_rows
            if current_time - 2.5 <= row["_time"] <= current_time
        ]
        if len(trail) < 2:
            continue
        pts = np.array([
            mapper(row["_x"], row["_y"]) for row in trail
        ], dtype=np.int32)
        color = STATUS_COLORS.get(trail[-1].get("status", ""),
                                  (90, 90, 90))
        cv2.polylines(img, [pts], False, color, 2, lineType=cv2.LINE_AA)


def _render_video(tag, csv_path, output_path, fps, start_time, end_time,
                  view_x, view_y):
    rows = _load_rows(csv_path, start_time, end_time, view_x, view_y)
    if not rows:
        raise RuntimeError(f"no rows to render: {csv_path}")

    width, height = 1280, 720
    plot_rect = (55, 105, 900, 665)
    side_x = 930
    if view_x is not None and view_y is not None:
        xmin, xmax = view_x
        ymin, ymax = view_y
    else:
        xmin, xmax, ymin, ymax = _bounds(rows)
    mapper = _make_mapper(xmin, xmax, ymin, ymax, plot_rect)
    lanes = _lane_centerlines(rows, xmin, xmax)
    times = sorted({row["_time"] for row in rows})
    rows_by_time = defaultdict(list)
    rows_by_vehicle = defaultdict(list)
    for row in rows:
        rows_by_time[row["_time"]].append(row)
        if row.get("vehicle_type") == "CAV":
            rows_by_vehicle[row.get("vehicle_id", "")].append(row)
    summary = _case_summary(rows)
    gfs_threshold_history = _build_gfs_threshold_history(rows)
    decel_to_lane_change_history = _build_decel_to_lane_change_history(
        rows_by_vehicle)
    lane_change_time_history = _build_lane_change_time_history(rows)

    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    writer = imageio.get_writer(
        str(output_path),
        fps=fps,
        codec="libx264",
        quality=7,
        macro_block_size=16)
    try:
        for frame_index, current_time in enumerate(times):
            img = np.full((height, width, 3), 248, dtype=np.uint8)
            cv2.rectangle(img, (0, 0), (width, 82), (235, 239, 244), -1)
            _draw_text(img, tag, 24, 34, scale=0.64, thickness=2)
            _draw_text(
                img,
                f"t={current_time:.1f}s  fps={fps}  "
                f"initial b_tol={summary['first_threshold']}",
                24,
                65,
                scale=0.56)

            cv2.rectangle(
                img,
                (plot_rect[0], plot_rect[1]),
                (plot_rect[2], plot_rect[3]),
                (255, 255, 255),
                -1)
            cv2.rectangle(
                img,
                (plot_rect[0], plot_rect[1]),
                (plot_rect[2], plot_rect[3]),
                (210, 210, 210),
                1)

            for lane_info in lanes:
                points = np.array([
                    mapper(x_value, y_value)
                    for x_value, y_value in lane_info["points"]
                ], dtype=np.int32)
                cv2.line(
                    img,
                    tuple(points[0]),
                    tuple(points[-1]),
                    (215, 215, 215),
                    1,
                    lineType=cv2.LINE_AA)
                label_x, label_y = mapper(
                    lane_info["label_x"], lane_info["label_y"])
                _draw_text(
                    img, f"lane {lane_info['lane']}",
                    plot_rect[0] + 4, label_y - 4,
                    scale=0.38, color=(120, 120, 120))

            _draw_trails(img, rows_by_vehicle, current_time, mapper)

            frame_rows = rows_by_time[current_time]
            for row in frame_rows:
                if row.get("vehicle_type") != "CAV":
                    _draw_vehicle(img, row, mapper, is_cav=False)
            cav_rows = [
                row for row in frame_rows
                if row.get("vehicle_type") == "CAV"
            ]
            for row in cav_rows:
                _draw_vehicle(img, row, mapper, is_cav=True)

            _draw_text(img, "CAV state", side_x, 118, scale=0.62, thickness=2)
            y = 148
            y = _draw_cav_state_rows(img, cav_rows, side_x, y)

            _draw_text(img, "GFS", side_x, y + 12, scale=0.58, thickness=2)
            y += 40
            y = _draw_gfs_threshold_chain(
                img, gfs_threshold_history, current_time, side_x, y, 315)

            y += 34
            _draw_text(img, "FSM", side_x, y + 12, scale=0.58, thickness=2)
            y += 40
            y = _draw_fsm_member_rows(
                img, cav_rows, decel_to_lane_change_history,
                lane_change_time_history, current_time, side_x, y)

            progress = frame_index / max(len(times) - 1, 1)
            cv2.rectangle(img, (55, 684), (900, 694), (226, 226, 226), -1)
            cv2.rectangle(
                img, (55, 684), (55 + int(845 * progress), 694),
                (60, 130, 220), -1)
            writer.append_data(img)
    finally:
        writer.close()

    summary["trajectory_csv"] = str(Path(csv_path).resolve())
    summary["video_path"] = str(output_path.resolve())
    return summary


def build_parser():
    parser = argparse.ArgumentParser(
        description="Render top-down videos from trajectory CSV outputs.")
    parser.add_argument("--result-json", default="")
    parser.add_argument("--trajectory-csv", action="append", default=[])
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--start-time", type=float, default=17.0)
    parser.add_argument("--end-time", type=float, default=35.0)
    parser.add_argument("--view-x-min", type=float, default=DEFAULT_VIEW_X[0])
    parser.add_argument("--view-x-max", type=float, default=DEFAULT_VIEW_X[1])
    parser.add_argument("--view-y-min", type=float, default=DEFAULT_VIEW_Y[0])
    parser.add_argument("--view-y-max", type=float, default=DEFAULT_VIEW_Y[1])
    parser.add_argument("--auto-bounds", action="store_true")
    parser.add_argument("--limit", type=int, default=0)
    return parser


def main():
    args = build_parser().parse_args()
    items = []
    if args.result_json:
        items.extend(_trajectory_paths_from_result(args.result_json))
    for path in args.trajectory_csv:
        csv_path = Path(path)
        items.append((csv_path.parent.parent.name, csv_path))
    if args.limit:
        items = items[:args.limit]

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    manifest = []
    view_x = None if args.auto_bounds else (args.view_x_min, args.view_x_max)
    view_y = None if args.auto_bounds else (args.view_y_min, args.view_y_max)
    for tag, csv_path in items:
        safe_tag = "".join(
            char if char.isalnum() or char in ("_", "-") else "_"
            for char in tag)
        output_path = output_dir / f"{safe_tag}.mp4"
        print(f"render {csv_path} -> {output_path}")
        summary = _render_video(
            safe_tag, csv_path, output_path, args.fps,
            args.start_time, args.end_time, view_x, view_y)
        manifest.append(summary)

    manifest_path = output_dir / "video_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"wrote {manifest_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
