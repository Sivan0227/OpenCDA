from collections import Counter

from scripts.gfs.hitl_validation_design import (
    FLOW_LEVELS,
    PARTICIPANT_TTC_FLOW_BLOCKS,
    SPEED_LEVELS,
    TREND_ORDER,
    TTC_LEVELS,
    classify_trends,
    formal_rows,
    generate_hitl_design,
    practice_rows,
    repeat_speed_for_cell,
    validate_hitl_design,
)


def test_given_ttc_flow_blocks_are_balanced():
    cells = [
        (ttc, flow)
        for rows in PARTICIPANT_TTC_FLOW_BLOCKS.values()
        for ttc, flow in rows
    ]
    cell_counts = Counter(cells)

    assert len(cells) == 100
    assert len(cell_counts) == 25
    assert set(cell_counts.values()) == {4}
    for participant_id, rows in PARTICIPANT_TTC_FLOW_BLOCKS.items():
        assert len(rows) == 10
        assert Counter(ttc for ttc, _ in rows) == \
            Counter({level: 2 for level in TTC_LEVELS})
        assert Counter(flow for _, flow in rows) == \
            Counter({level: 2 for level in FLOW_LEVELS})


def test_generated_hitl_design_satisfies_balance_constraints():
    schedule = generate_hitl_design(random_seed=31, seed_base=7000)
    errors = validate_hitl_design(schedule)
    formal = formal_rows(schedule)

    assert errors == []
    assert len(formal) == 100
    assert len(practice_rows(schedule)) == 20
    assert len({
        (row["ttc_threshold"], row["flow"], row["speed_kmh"])
        for row in formal
    }) == 75
    assert Counter(row["speed_kmh"] for row in formal) == \
        Counter({80.0: 33, 90.0: 34, 100.0: 33})


def test_every_cell_covers_all_speeds_and_expected_repeat():
    schedule = generate_hitl_design(random_seed=31, seed_base=7000)
    formal = formal_rows(schedule)
    repeat_counts = Counter()

    for ttc in TTC_LEVELS:
        for flow in FLOW_LEVELS:
            rows = [
                row for row in formal
                if row["ttc_threshold"] == ttc and row["flow"] == flow
            ]
            speed_counts = Counter(row["speed_kmh"] for row in rows)
            assert all(speed_counts[speed] >= 1 for speed in SPEED_LEVELS)
            repeated = [
                speed for speed, count in speed_counts.items()
                if count == 2
            ]
            assert repeated == [repeat_speed_for_cell(ttc, flow)]
            repeat_counts[repeated[0]] += 1

    assert repeat_counts == Counter({80.0: 8, 90.0: 9, 100.0: 8})


def test_each_participant_has_trend_coverage_and_order_constraints():
    schedule = generate_hitl_design(random_seed=31, seed_base=7000)
    formal = formal_rows(schedule)

    for participant_id in PARTICIPANT_TTC_FLOW_BLOCKS:
        rows = sorted(
            [row for row in formal if row["participant_id"] == participant_id],
            key=lambda row: row["order_index"])
        trend_union = set()
        for row in rows:
            trend_union.update(classify_trends(
                row["ttc_threshold"], row["flow"]))
        assert set(TREND_ORDER).issubset(trend_union)
        assert not (
            rows[0]["ttc_threshold"] == 2.0 and
            rows[0]["flow"] == 2400 and
            rows[0]["speed_kmh"] == 100.0
        )
        for index in range(1, len(rows)):
            assert not (
                rows[index - 1]["coupled_strong"] and
                rows[index]["coupled_strong"]
            )
        for index in range(2, len(rows)):
            assert not (
                rows[index - 2]["speed_kmh"] ==
                rows[index - 1]["speed_kmh"] ==
                rows[index]["speed_kmh"]
            )
        for block_index in (1, 2):
            block_speeds = {
                row["speed_kmh"] for row in rows
                if row["block_index"] == block_index
            }
            assert len(block_speeds) >= 2
