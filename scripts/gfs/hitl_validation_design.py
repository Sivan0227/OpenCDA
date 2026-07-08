"""Generate HITL validation scenes with a constrained incomplete-block design."""

import argparse
import csv
import itertools
import json
import random
import sys
from collections import Counter, OrderedDict, defaultdict
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from opencda.core.application.platooning.gfs.training.plan import (  # noqa: E402
    DEFAULT_LANE_CHANGE_TIME,
)


DESIGN_NAME_ZH = "受约束分层随机不完全区组设计"
DESIGN_NAME_EN = "constrained stratified randomized incomplete block design"

TTC_LEVELS = (2.0, 2.5, 3.0, 3.5, 4.0)
FLOW_LEVELS = (0, 600, 1200, 1800, 2400)
SPEED_LEVELS = (80.0, 90.0, 100.0)
TREND_ORDER = (
    "low_open",
    "longitudinal_urgent",
    "lateral_blocked",
    "coupled_strong",
    "strategy_boundary",
)

PARTICIPANT_TTC_FLOW_BLOCKS = OrderedDict([
    ("P1", [
        (2.0, 0), (2.0, 2400), (2.5, 1200), (2.5, 2400),
        (3.0, 600), (3.0, 1800), (3.5, 0), (3.5, 1200),
        (4.0, 600), (4.0, 1800),
    ]),
    ("P2", [
        (2.0, 0), (2.0, 1800), (2.5, 600), (2.5, 2400),
        (3.0, 0), (3.0, 1200), (3.5, 600), (3.5, 1800),
        (4.0, 1200), (4.0, 2400),
    ]),
    ("P3", [
        (2.0, 1200), (2.0, 2400), (2.5, 600), (2.5, 1800),
        (3.0, 1800), (3.0, 2400), (3.5, 0), (3.5, 1200),
        (4.0, 0), (4.0, 600),
    ]),
    ("P4", [
        (2.0, 0), (2.0, 2400), (2.5, 1200), (2.5, 1800),
        (3.0, 1200), (3.0, 2400), (3.5, 600), (3.5, 1800),
        (4.0, 0), (4.0, 600),
    ]),
    ("P5", [
        (2.0, 600), (2.0, 1200), (2.5, 0), (2.5, 2400),
        (3.0, 1800), (3.0, 2400), (3.5, 0), (3.5, 1200),
        (4.0, 600), (4.0, 1800),
    ]),
    ("P6", [
        (2.0, 600), (2.0, 2400), (2.5, 1200), (2.5, 1800),
        (3.0, 0), (3.0, 600), (3.5, 1800), (3.5, 2400),
        (4.0, 0), (4.0, 1200),
    ]),
    ("P7", [
        (2.0, 1200), (2.0, 1800), (2.5, 0), (2.5, 600),
        (3.0, 0), (3.0, 1800), (3.5, 600), (3.5, 2400),
        (4.0, 1200), (4.0, 2400),
    ]),
    ("P8", [
        (2.0, 0), (2.0, 600), (2.5, 1200), (2.5, 2400),
        (3.0, 600), (3.0, 1200), (3.5, 0), (3.5, 1800),
        (4.0, 1800), (4.0, 2400),
    ]),
    ("P9", [
        (2.0, 600), (2.0, 1800), (2.5, 0), (2.5, 1800),
        (3.0, 600), (3.0, 2400), (3.5, 1200), (3.5, 2400),
        (4.0, 0), (4.0, 1200),
    ]),
    ("P10", [
        (2.0, 1200), (2.0, 1800), (2.5, 0), (2.5, 600),
        (3.0, 0), (3.0, 1200), (3.5, 600), (3.5, 2400),
        (4.0, 1800), (4.0, 2400),
    ]),
])

REPEAT_80_CELLS = {
    (3.5, 0), (3.5, 600), (4.0, 0), (4.0, 600),
    (3.0, 2400), (3.5, 2400), (4.0, 1800), (4.0, 2400),
}
REPEAT_90_CELLS = {
    (3.0, 1200), (3.0, 1800), (3.5, 1200), (3.5, 1800),
    (3.0, 0), (3.0, 600), (4.0, 1200), (2.0, 1200),
    (2.5, 1200),
}
REPEAT_100_CELLS = {
    (2.0, 1800), (2.0, 2400), (2.5, 1800), (2.5, 2400),
    (2.0, 0), (2.0, 600), (2.5, 0), (2.5, 600),
}
PRACTICE_SCENES = (
    (4.0, 0, 80.0),
    (3.0, 1200, 90.0),
)

SCHEDULE_FIELDS = [
    "participant_id",
    "session_phase",
    "order_index",
    "block_index",
    "scenario_in_block",
    "case_id",
    "sample_id",
    "ttc_threshold",
    "flow",
    "speed_kmh",
    "lane_change_time",
    "seed",
    "enters_statistics",
    "trend_primary",
    "trend_labels",
    "low_open",
    "longitudinal_urgent",
    "lateral_blocked",
    "coupled_strong",
    "strategy_boundary",
    "repeat_speed_for_cell",
]

CELL_BALANCE_FIELDS = [
    "ttc_threshold",
    "flow",
    "formal_count",
    "speed_80_count",
    "speed_90_count",
    "speed_100_count",
    "repeat_speed_for_cell",
    "trend_labels",
]

PARTICIPANT_BALANCE_FIELDS = [
    "participant_id",
    "formal_count",
    "practice_count",
    "ttc_counts_json",
    "flow_counts_json",
    "speed_counts_json",
    "trend_counts_json",
    "block_1_speed_levels",
    "block_2_speed_levels",
]


def _safe_token(value):
    return str(value).replace(".", "p").replace("-", "m")


def participant_sort_key(participant_id):
    return int(participant_id[1:])


def classify_trends(ttc_threshold, flow):
    ttc = float(ttc_threshold)
    flow = int(flow)
    labels = []
    if ttc in (3.5, 4.0) and flow in (0, 600):
        labels.append("low_open")
    if ttc in (2.0, 2.5) and flow in (0, 600, 1200):
        labels.append("longitudinal_urgent")
    if ttc >= 3.0 and flow in (1800, 2400):
        labels.append("lateral_blocked")
    if ttc in (2.0, 2.5) and flow in (1800, 2400):
        labels.append("coupled_strong")
    if ttc in (3.0, 3.5) and flow in (1200, 1800):
        labels.append("strategy_boundary")
    return tuple(label for label in TREND_ORDER if label in labels)


def repeat_speed_for_cell(ttc_threshold, flow):
    cell = (float(ttc_threshold), int(flow))
    if cell in REPEAT_80_CELLS:
        return 80.0
    if cell in REPEAT_90_CELLS:
        return 90.0
    if cell in REPEAT_100_CELLS:
        return 100.0
    raise ValueError(f"No repeat speed configured for cell {cell}")


def speed_multiset_for_cell(ttc_threshold, flow):
    return tuple(sorted(SPEED_LEVELS + (
        repeat_speed_for_cell(ttc_threshold, flow),)))


def _unique_permutations(values):
    return sorted(set(itertools.permutations(values)))


def _participant_speed_targets(participant_ids, random_seed):
    rng = random.Random(random_seed + 101)
    extra_speeds = [80.0] * 3 + [90.0] * 4 + [100.0] * 3
    rng.shuffle(extra_speeds)
    targets = {}
    for participant_id, extra_speed in zip(participant_ids, extra_speeds):
        target = Counter({80.0: 3, 90.0: 3, 100.0: 3})
        target[extra_speed] += 1
        targets[participant_id] = target
    return targets


def _cell_occurrences():
    occurrences = defaultdict(list)
    for participant_id, cells in PARTICIPANT_TTC_FLOW_BLOCKS.items():
        for cell_index, (ttc, flow) in enumerate(cells, start=1):
            occurrences[(float(ttc), int(flow))].append({
                "participant_id": participant_id,
                "cell_index": cell_index,
                "ttc_threshold": float(ttc),
                "flow": int(flow),
            })
    for cell_rows in occurrences.values():
        cell_rows.sort(key=lambda row: participant_sort_key(
            row["participant_id"]))
    return dict(occurrences)


def assign_speeds(random_seed=31, max_attempts=200):
    """Assign speed levels while preserving cell and participant balance."""

    participant_ids = list(PARTICIPANT_TTC_FLOW_BLOCKS.keys())
    targets = _participant_speed_targets(participant_ids, random_seed)
    occurrences = _cell_occurrences()
    cell_options = {
        cell: _unique_permutations(speed_multiset_for_cell(*cell))
        for cell in occurrences
    }

    for attempt in range(max_attempts):
        rng = random.Random(random_seed + attempt * 997)
        remaining = {
            participant_id: Counter(targets[participant_id])
            for participant_id in participant_ids
        }
        assignments = {}

        def feasible_options(cell):
            rows = occurrences[cell]
            options = []
            for option in cell_options[cell]:
                if all(remaining[row["participant_id"]][speed] > 0
                       for row, speed in zip(rows, option)):
                    score = sum(
                        remaining[row["participant_id"]][speed]
                        for row, speed in zip(rows, option))
                    options.append((score + rng.random() * 0.01, option))
            options.sort(reverse=True)
            return [option for _, option in options]

        def search(unassigned):
            if not unassigned:
                return True
            ranked_cells = []
            for cell in unassigned:
                options = feasible_options(cell)
                if not options:
                    return False
                ranked_cells.append((len(options), rng.random(), cell, options))
            ranked_cells.sort()
            _, _, cell, options = ranked_cells[0]
            rows = occurrences[cell]
            next_unassigned = [item for item in unassigned if item != cell]
            for option in options:
                for row, speed in zip(rows, option):
                    remaining[row["participant_id"]][speed] -= 1
                assignments[cell] = {
                    row["participant_id"]: speed
                    for row, speed in zip(rows, option)
                }
                if search(next_unassigned):
                    return True
                assignments.pop(cell, None)
                for row, speed in zip(rows, option):
                    remaining[row["participant_id"]][speed] += 1
            return False

        cells = list(occurrences)
        rng.shuffle(cells)
        if search(cells):
            return assignments, targets

    raise RuntimeError("Unable to assign speeds under balance constraints")


def _is_extreme_first_scene(scene):
    return (
        float(scene["ttc_threshold"]) <= 2.0 and
        int(scene["flow"]) >= 2400 and
        float(scene["speed_kmh"]) >= 100.0
    )


def _order_valid(scenes):
    if not scenes or _is_extreme_first_scene(scenes[0]):
        return False
    for index in range(1, len(scenes)):
        prev = scenes[index - 1]
        curr = scenes[index]
        if prev["ttc_threshold"] == curr["ttc_threshold"] and \
                prev["flow"] == curr["flow"]:
            return False
        if prev["coupled_strong"] and curr["coupled_strong"]:
            return False
    for index in range(2, len(scenes)):
        if scenes[index]["speed_kmh"] == scenes[index - 1]["speed_kmh"] == \
                scenes[index - 2]["speed_kmh"]:
            return False
    for start in (0, 5):
        if len({scene["speed_kmh"] for scene in scenes[start:start + 5]}) < 2:
            return False
    return True


def _order_score(scenes):
    score = 0
    for start in (0, 5):
        speed_levels = len({
            scene["speed_kmh"] for scene in scenes[start:start + 5]
        })
        score += speed_levels
    early_extreme_penalty = sum(
        1 for scene in scenes[:3]
        if scene["coupled_strong"] and scene["speed_kmh"] >= 100.0)
    return score - early_extreme_penalty * 0.1


def randomize_formal_order(scenes, random_seed=31, max_attempts=20000):
    rng = random.Random(random_seed)
    best = None
    best_score = -1.0
    for _ in range(max_attempts):
        candidate = list(scenes)
        rng.shuffle(candidate)
        if not _order_valid(candidate):
            continue
        score = _order_score(candidate)
        if score > best_score:
            best = candidate
            best_score = score
            if score >= 6.0:
                break
    if best is None:
        raise RuntimeError("Unable to randomize formal scenes")
    return best


def _case_id(participant_id, phase, order_index, ttc, flow, speed, seed):
    return (
        f"hitl_{participant_id}_{phase}_{int(order_index):02d}_"
        f"t{_safe_token(ttc)}_f{int(flow)}_v{_safe_token(speed)}_"
        f"seed{int(seed):05d}"
    )


def _decorate_scene(scene):
    trends = classify_trends(scene["ttc_threshold"], scene["flow"])
    scene["trend_primary"] = trends[0] if trends else "other"
    scene["trend_labels"] = ";".join(trends)
    for trend in TREND_ORDER:
        scene[trend] = trend in trends
    scene["repeat_speed_for_cell"] = repeat_speed_for_cell(
        scene["ttc_threshold"], scene["flow"])
    return scene


def _build_formal_scenes(random_seed, seed_base, lane_change_time):
    assignments, _ = assign_speeds(random_seed=random_seed)
    scenes_by_participant = defaultdict(list)
    for participant_id, cells in PARTICIPANT_TTC_FLOW_BLOCKS.items():
        for cell_index, (ttc, flow) in enumerate(cells, start=1):
            speed = assignments[(float(ttc), int(flow))][participant_id]
            formal_seed = seed_base + participant_sort_key(
                participant_id) * 100 + cell_index
            scene = {
                "participant_id": participant_id,
                "session_phase": "formal",
                "cell_index": cell_index,
                "ttc_threshold": float(ttc),
                "flow": int(flow),
                "speed_kmh": float(speed),
                "lane_change_time": float(lane_change_time),
                "seed": formal_seed,
                "enters_statistics": True,
                "sample_id": f"{participant_id}_formal_{cell_index:02d}",
            }
            scenes_by_participant[participant_id].append(_decorate_scene(scene))
    return scenes_by_participant


def _practice_scenes(participant_id, seed_base, lane_change_time):
    rows = []
    participant_number = participant_sort_key(participant_id)
    for index, (ttc, flow, speed) in enumerate(PRACTICE_SCENES, start=1):
        seed = seed_base + 9000 + participant_number * 10 + index
        scene = {
            "participant_id": participant_id,
            "session_phase": "practice",
            "order_index": index,
            "block_index": 0,
            "scenario_in_block": index,
            "ttc_threshold": float(ttc),
            "flow": int(flow),
            "speed_kmh": float(speed),
            "lane_change_time": float(lane_change_time),
            "seed": seed,
            "enters_statistics": False,
            "sample_id": f"{participant_id}_practice_{index:02d}",
        }
        scene = _decorate_scene(scene)
        scene["case_id"] = _case_id(
            participant_id, "practice", index, ttc, flow, speed, seed)
        rows.append(scene)
    return rows


def generate_hitl_design(random_seed=31, seed_base=7000,
                         lane_change_time=DEFAULT_LANE_CHANGE_TIME,
                         max_order_attempts=20000):
    """Generate practice and formal schedules for all participants."""

    schedule = []
    formal_by_participant = _build_formal_scenes(
        random_seed=random_seed,
        seed_base=seed_base,
        lane_change_time=lane_change_time)
    for participant_id in PARTICIPANT_TTC_FLOW_BLOCKS:
        schedule.extend(_practice_scenes(
            participant_id, seed_base, lane_change_time))
        order_seed = random_seed + participant_sort_key(participant_id) * 1009
        ordered = randomize_formal_order(
            formal_by_participant[participant_id],
            random_seed=order_seed,
            max_attempts=max_order_attempts)
        for order_index, scene in enumerate(ordered, start=1):
            scene = dict(scene)
            block_index = 1 if order_index <= 5 else 2
            scenario_in_block = order_index if order_index <= 5 \
                else order_index - 5
            scene["order_index"] = order_index
            scene["block_index"] = block_index
            scene["scenario_in_block"] = scenario_in_block
            scene["case_id"] = _case_id(
                participant_id, "formal", order_index,
                scene["ttc_threshold"], scene["flow"], scene["speed_kmh"],
                scene["seed"])
            schedule.append(scene)
    return schedule


def formal_rows(schedule):
    return [row for row in schedule if row["session_phase"] == "formal"]


def practice_rows(schedule):
    return [row for row in schedule if row["session_phase"] == "practice"]


def validate_hitl_design(schedule):
    errors = []
    formal = formal_rows(schedule)
    practice = practice_rows(schedule)
    if len(formal) != 100:
        errors.append(f"Expected 100 formal rows, got {len(formal)}")
    if len(practice) != 20:
        errors.append(f"Expected 20 practice rows, got {len(practice)}")

    grid = {
        (ttc, flow, speed)
        for ttc in TTC_LEVELS
        for flow in FLOW_LEVELS
        for speed in SPEED_LEVELS
    }
    seen_grid = {
        (row["ttc_threshold"], row["flow"], row["speed_kmh"])
        for row in formal
    }
    missing_grid = sorted(grid - seen_grid)
    if missing_grid:
        errors.append(f"Missing ODD combinations: {missing_grid}")

    cell_counts = Counter(
        (row["ttc_threshold"], row["flow"]) for row in formal)
    for ttc in TTC_LEVELS:
        for flow in FLOW_LEVELS:
            if cell_counts[(ttc, flow)] != 4:
                errors.append(
                    f"Cell {(ttc, flow)} count {cell_counts[(ttc, flow)]}")

    speed_counts = Counter(row["speed_kmh"] for row in formal)
    if speed_counts != Counter({80.0: 33, 90.0: 34, 100.0: 33}):
        errors.append(f"Unexpected global speed counts {speed_counts}")

    repeat_counts = Counter()
    for ttc in TTC_LEVELS:
        for flow in FLOW_LEVELS:
            rows = [
                row for row in formal
                if row["ttc_threshold"] == ttc and row["flow"] == flow
            ]
            counts = Counter(row["speed_kmh"] for row in rows)
            for speed in SPEED_LEVELS:
                if counts[speed] < 1:
                    errors.append(f"Cell {(ttc, flow)} misses speed {speed}")
            repeated = [speed for speed, count in counts.items() if count == 2]
            if len(repeated) != 1:
                errors.append(f"Cell {(ttc, flow)} repeat speeds {counts}")
            else:
                repeat_counts[repeated[0]] += 1
                expected_repeat = repeat_speed_for_cell(ttc, flow)
                if repeated[0] != expected_repeat:
                    errors.append(
                        f"Cell {(ttc, flow)} repeat {repeated[0]}, "
                        f"expected {expected_repeat}")
    if repeat_counts != Counter({80.0: 8, 90.0: 9, 100.0: 8}):
        errors.append(f"Unexpected repeat counts {repeat_counts}")

    for participant_id in PARTICIPANT_TTC_FLOW_BLOCKS:
        participant_formal = [
            row for row in formal if row["participant_id"] == participant_id
        ]
        participant_practice = [
            row for row in practice if row["participant_id"] == participant_id
        ]
        if len(participant_formal) != 10:
            errors.append(f"{participant_id} formal count mismatch")
        if len(participant_practice) != 2:
            errors.append(f"{participant_id} practice count mismatch")
        if Counter(row["ttc_threshold"] for row in participant_formal) != \
                Counter({level: 2 for level in TTC_LEVELS}):
            errors.append(f"{participant_id} TTC balance mismatch")
        if Counter(row["flow"] for row in participant_formal) != \
                Counter({level: 2 for level in FLOW_LEVELS}):
            errors.append(f"{participant_id} flow balance mismatch")
        trend_union = set()
        for row in participant_formal:
            trend_union.update(row["trend_labels"].split(";"))
        if not set(TREND_ORDER).issubset(trend_union):
            errors.append(f"{participant_id} trend coverage mismatch")
        ordered = sorted(participant_formal, key=lambda row: row["order_index"])
        if not _order_valid(ordered):
            errors.append(f"{participant_id} formal order violates constraints")
    return errors


def cell_balance_rows(schedule):
    formal = formal_rows(schedule)
    rows = []
    for ttc in TTC_LEVELS:
        for flow in FLOW_LEVELS:
            cell_rows = [
                row for row in formal
                if row["ttc_threshold"] == ttc and row["flow"] == flow
            ]
            speed_counts = Counter(row["speed_kmh"] for row in cell_rows)
            rows.append({
                "ttc_threshold": ttc,
                "flow": flow,
                "formal_count": len(cell_rows),
                "speed_80_count": speed_counts[80.0],
                "speed_90_count": speed_counts[90.0],
                "speed_100_count": speed_counts[100.0],
                "repeat_speed_for_cell": repeat_speed_for_cell(ttc, flow),
                "trend_labels": ";".join(classify_trends(ttc, flow)),
            })
    return rows


def participant_balance_rows(schedule):
    rows = []
    for participant_id in PARTICIPANT_TTC_FLOW_BLOCKS:
        participant_rows = [
            row for row in schedule if row["participant_id"] == participant_id
        ]
        formal = [
            row for row in participant_rows
            if row["session_phase"] == "formal"
        ]
        practice = [
            row for row in participant_rows
            if row["session_phase"] == "practice"
        ]
        trend_counts = Counter()
        for row in formal:
            trend_counts.update(row["trend_labels"].split(";"))
        block_speed_levels = {}
        for block_index in (1, 2):
            speeds = sorted({
                row["speed_kmh"] for row in formal
                if row["block_index"] == block_index
            })
            block_speed_levels[block_index] = speeds
        rows.append({
            "participant_id": participant_id,
            "formal_count": len(formal),
            "practice_count": len(practice),
            "ttc_counts_json": json.dumps(dict(Counter(
                row["ttc_threshold"] for row in formal)), sort_keys=True),
            "flow_counts_json": json.dumps(dict(Counter(
                row["flow"] for row in formal)), sort_keys=True),
            "speed_counts_json": json.dumps(dict(Counter(
                row["speed_kmh"] for row in formal)), sort_keys=True),
            "trend_counts_json": json.dumps(dict(trend_counts), sort_keys=True),
            "block_1_speed_levels": json.dumps(block_speed_levels[1]),
            "block_2_speed_levels": json.dumps(block_speed_levels[2]),
        })
    return rows


def _csv_row(row, fieldnames):
    output = {}
    for fieldname in fieldnames:
        value = row.get(fieldname, "")
        if isinstance(value, bool):
            value = int(value)
        output[fieldname] = value
    return output


def write_csv(path, fieldnames, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(_csv_row(row, fieldnames))


def write_outputs(schedule, args):
    run_dir = Path(args.output_dir) if args.output_dir else \
        Path(args.repo_root) / "data_outputs" / "gfs" / \
        "hitl_validation_design" / args.run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    schedule_csv = run_dir / "hitl_schedule.csv"
    cell_csv = run_dir / "hitl_cell_balance.csv"
    participant_csv = run_dir / "hitl_participant_balance.csv"
    manifest_path = run_dir / "hitl_design_manifest.json"
    write_csv(schedule_csv, SCHEDULE_FIELDS, schedule)
    write_csv(cell_csv, CELL_BALANCE_FIELDS, cell_balance_rows(schedule))
    write_csv(
        participant_csv,
        PARTICIPANT_BALANCE_FIELDS,
        participant_balance_rows(schedule))
    errors = validate_hitl_design(schedule)
    manifest = {
        "run_id": args.run_id,
        "design_name_zh": DESIGN_NAME_ZH,
        "design_name_en": DESIGN_NAME_EN,
        "formal_scene_count": len(formal_rows(schedule)),
        "practice_scene_count": len(practice_rows(schedule)),
        "participant_count": len(PARTICIPANT_TTC_FLOW_BLOCKS),
        "formal_scenes_per_participant": 10,
        "practice_scenes_per_participant": 2,
        "ttc_levels": TTC_LEVELS,
        "flow_levels": FLOW_LEVELS,
        "speed_levels": SPEED_LEVELS,
        "speed_repeat_targets": {80: 8, 90: 9, 100: 8},
        "random_seed": args.random_seed,
        "sumo_seed_base": args.seed_base,
        "lane_change_time": args.lane_change_time,
        "schedule_csv": str(schedule_csv),
        "cell_balance_csv": str(cell_csv),
        "participant_balance_csv": str(participant_csv),
        "validation_errors": errors,
        "constraints": [
            "Each formal participant block has 10 scenarios.",
            "Each participant sees every TTC level twice.",
            "Each participant sees every flow level twice.",
            "Each participant covers all five trend classes.",
            "Each TTC-flow cell appears exactly four times globally.",
            "Each TTC-flow cell covers 80, 90, and 100 km/h at least once.",
            "Formal scenes are randomized into two five-scenario blocks.",
            "The first formal scene is not the most extreme scene.",
            "No two consecutive formal scenes are coupled-strong scenes.",
            "No speed level appears three times consecutively.",
            "Each five-scenario block contains at least two speed levels.",
        ],
    }
    manifest_path.write_text(
        json.dumps(manifest, indent=2), encoding="utf-8")
    return manifest


def build_parser():
    parser = argparse.ArgumentParser(
        description="Generate the HITL constrained incomplete-block schedule.")
    parser.add_argument("--repo-root", default=str(REPO_ROOT))
    parser.add_argument("--run-id", default="")
    parser.add_argument("--output-dir", default="")
    parser.add_argument("--random-seed", type=int, default=31)
    parser.add_argument("--seed-base", type=int, default=7000)
    parser.add_argument("--lane-change-time", type=float,
                        default=DEFAULT_LANE_CHANGE_TIME)
    parser.add_argument("--max-order-attempts", type=int, default=20000)
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    if not args.run_id:
        args.run_id = datetime.now().strftime("hitl_%Y%m%d_%H%M%S")
    schedule = generate_hitl_design(
        random_seed=args.random_seed,
        seed_base=args.seed_base,
        lane_change_time=args.lane_change_time,
        max_order_attempts=args.max_order_attempts)
    errors = validate_hitl_design(schedule)
    if errors:
        raise SystemExit("Invalid HITL design: " + "; ".join(errors))
    manifest = write_outputs(schedule, args)
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
