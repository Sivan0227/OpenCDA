"""Training plan definitions for automated GFS optimization."""

import random
from dataclasses import asdict, dataclass
from itertools import product
from typing import List


DEFAULT_FLOW_LEVELS = (0, 600, 1200, 1800, 2400)
DEFAULT_TTC_THRESHOLDS = (2.0, 2.5, 3.0, 3.5, 4.0)
DEFAULT_SPEED_LEVELS = (80.0, 90.0, 100.0)
DEFAULT_CENTER_FLOW = 1200
DEFAULT_CENTER_TTC = 3.5
DEFAULT_CENTER_SPEED = 90.0
DEFAULT_LANE_CHANGE_TIME = 2.5
DEFAULT_SAMPLE_COUNT = 400
DEFAULT_SEED_COUNT = 20


@dataclass(frozen=True)
class GFSScenarioCase:
    """One simulation case used to evaluate an individual."""

    case_id: str
    flow: int
    ttc_threshold: float
    seed: int = 0
    speed_kmh: float = DEFAULT_CENTER_SPEED
    lane_change_time: float = DEFAULT_LANE_CHANGE_TIME
    sample_id: str = ""
    odd_split: str = "all"
    scenario: str = "platoon_split_town06_cosim"
    sim_duration: float = 40.0
    startup_buffer_sec: float = 10.0
    shutdown_buffer_sec: float = 8.0
    timeout_sec: float = 240.0
    retry_count: int = 1
    front_speed: float = 0.0
    accept_dece: float = 9.0
    platoon_length: int = 6

    def label_tuple(self):
        """Return the legacy data collector label tuple."""

        return (
            self.front_speed,
            self.ttc_threshold,
            self.accept_dece,
            self.flow,
            self.flow,
            self.platoon_length,
            self.lane_change_time,
        )

    def to_dict(self):
        return asdict(self)


@dataclass(frozen=True)
class GFSTrainingStage:
    """A named training stage with its own scenario sampling policy."""

    name: str
    cases: List[GFSScenarioCase]
    generations: int
    cases_per_individual: int
    stage_type: str = "ga"
    full_eval_elites: bool = True

    def to_dict(self):
        payload = asdict(self)
        payload["cases"] = [case.to_dict() for case in self.cases]
        return payload


def _token(value):
    text = str(value).replace(".", "p").replace("-", "m")
    return "".join(
        char for char in text if char.isalnum() or char in ("_", "-"))


def _flow_levels(current_flow):
    levels = list(DEFAULT_FLOW_LEVELS)
    current = int(current_flow)
    if current not in levels:
        levels.append(current)
    return tuple(sorted(levels))


def _all_odd_combinations(flow_levels, ttc_thresholds, speed_levels):
    return [
        (int(flow), float(ttc), float(speed))
        for flow, ttc, speed in product(
            flow_levels, ttc_thresholds, speed_levels)
    ]


def _protected_train_combinations(flow_levels, ttc_thresholds, speed_levels,
                                  current_flow):
    center_flow = int(current_flow)
    protected = set()
    for ttc in ttc_thresholds:
        protected.add((center_flow, float(ttc), DEFAULT_CENTER_SPEED))
    for flow in flow_levels:
        protected.add((int(flow), DEFAULT_CENTER_TTC, DEFAULT_CENTER_SPEED))
    for speed in speed_levels:
        protected.add((center_flow, DEFAULT_CENTER_TTC, float(speed)))
    return protected


def _split_odd_combinations(combinations, lhs_seed, train_fraction,
                            protected_train=()):
    if train_fraction <= 0.0 or train_fraction >= 1.0:
        raise ValueError("train_fraction must be between 0 and 1")
    shuffled = list(combinations)
    random.Random(lhs_seed).shuffle(shuffled)
    split_at = int(round(len(shuffled) * train_fraction))
    split_at = max(1, min(len(shuffled) - 1, split_at))
    protected = set(protected_train) & set(combinations)
    train = set(protected)
    for combo in shuffled:
        if len(train) >= split_at:
            break
        train.add(combo)
    test = set(combinations) - train
    return train, test


def _lhs_batch(sample_count, flow_levels, ttc_thresholds, speed_levels,
               lhs_seed):
    rng = random.Random(lhs_seed)
    dimensions = [
        ("flow", tuple(flow_levels)),
        ("ttc", tuple(ttc_thresholds)),
        ("speed", tuple(speed_levels)),
    ]
    columns = {}
    for name, levels in dimensions:
        values = []
        for index in range(sample_count):
            quantile = (index + rng.random()) / max(sample_count, 1)
            level_index = min(int(quantile * len(levels)), len(levels) - 1)
            values.append(levels[level_index])
        rng.shuffle(values)
        columns[name] = values
    return [
        (int(columns["flow"][index]),
         float(columns["ttc"][index]),
         float(columns["speed"][index]))
        for index in range(sample_count)
    ]


def sample_odd_combinations(sample_count=0, current_flow=DEFAULT_CENTER_FLOW,
                            ttc_thresholds=DEFAULT_TTC_THRESHOLDS,
                            speed_levels=DEFAULT_SPEED_LEVELS,
                            lhs_seed=7, odd_split="all",
                            train_fraction=0.7):
    """Return ODD tuples, optionally sampled by discrete LHS.

    ``odd_split`` can be ``train`` or ``test`` to make the exact
    (flow, TTC, speed) triples disjoint between training and testing. When
    ``sample_count`` is larger than the available discrete pool, repeated ODD
    triples are allowed but keep distinct sample ids and random seeds.
    """

    flow_levels = _flow_levels(current_flow)
    combinations = _all_odd_combinations(
        flow_levels, ttc_thresholds, speed_levels)
    if odd_split in ("train", "test"):
        protected = _protected_train_combinations(
            flow_levels, ttc_thresholds, speed_levels, current_flow)
        train_pool, test_pool = _split_odd_combinations(
            combinations, lhs_seed, train_fraction, protected)
        allowed = train_pool if odd_split == "train" else test_pool
    elif odd_split == "all":
        allowed = set(combinations)
    else:
        raise ValueError(f"Unknown ODD split: {odd_split}")

    if sample_count <= 0:
        return [combo for combo in combinations if combo in allowed]

    samples = []
    attempt_seed = lhs_seed
    attempts = 0
    while len(samples) < sample_count:
        remaining = sample_count - len(samples)
        batch_size = max(sample_count, remaining)
        for combo in _lhs_batch(
                batch_size, flow_levels, ttc_thresholds, speed_levels,
                attempt_seed):
            if combo in allowed:
                samples.append(combo)
                if len(samples) >= sample_count:
                    break
        attempts += 1
        attempt_seed += 1
        if attempts > 100 and not samples:
            raise ValueError("Unable to sample any ODD combinations")
    return samples[:sample_count]


def _case_id(split, sample_index, flow, ttc, speed, seed):
    return (
        f"{split}_s{sample_index:04d}_"
        f"f{flow}_t{_token(ttc)}_v{_token(speed)}_seed{int(seed):03d}"
    )


def build_default_cases(current_flow=DEFAULT_CENTER_FLOW, sim_duration=40.0,
                        startup_buffer_sec=10.0, shutdown_buffer_sec=8.0,
                        timeout_sec=240.0, seed=0,
                        scenario="platoon_split_town06_cosim",
                        lane_change_time=DEFAULT_LANE_CHANGE_TIME,
                        ttc_thresholds=DEFAULT_TTC_THRESHOLDS,
                        speed_levels=DEFAULT_SPEED_LEVELS,
                        sample_count=0, seed_count=1, lhs_seed=7,
                        odd_split="all", train_fraction=0.7):
    """Build full-grid or Latin-hypercube sampled scenario cases."""

    cases = []
    odd_samples = sample_odd_combinations(
        sample_count=sample_count,
        current_flow=current_flow,
        ttc_thresholds=ttc_thresholds,
        speed_levels=speed_levels,
        lhs_seed=lhs_seed,
        odd_split=odd_split,
        train_fraction=train_fraction)
    for sample_index, (flow, ttc, speed) in enumerate(odd_samples):
        sample_id = f"{odd_split}_s{sample_index:04d}"
        for seed_offset in range(max(int(seed_count), 1)):
            case_seed = int(seed) + seed_offset
            cases.append(GFSScenarioCase(
                case_id=_case_id(
                    odd_split, sample_index, flow, ttc, speed, case_seed),
                flow=flow,
                ttc_threshold=ttc,
                seed=case_seed,
                speed_kmh=speed,
                lane_change_time=lane_change_time,
                sample_id=sample_id,
                odd_split=odd_split,
                scenario=scenario,
                sim_duration=sim_duration,
                startup_buffer_sec=startup_buffer_sec,
                shutdown_buffer_sec=shutdown_buffer_sec,
                timeout_sec=timeout_sec,
            ))
    return cases


def _anchor_case(current_flow, flow, ttc, speed, sim_duration,
                 startup_buffer_sec, shutdown_buffer_sec, timeout_sec,
                 scenario, lane_change_time):
    del current_flow
    return GFSScenarioCase(
        case_id=_case_id("anchor", 0, flow, ttc, speed, 0),
        flow=int(flow),
        ttc_threshold=float(ttc),
        seed=0,
        speed_kmh=float(speed),
        lane_change_time=lane_change_time,
        sample_id="anchor",
        odd_split="anchor",
        scenario=scenario,
        sim_duration=sim_duration,
        startup_buffer_sec=startup_buffer_sec,
        shutdown_buffer_sec=shutdown_buffer_sec,
        timeout_sec=timeout_sec,
    )


def build_default_training_plan(current_flow=DEFAULT_CENTER_FLOW,
                                sim_duration=40.0,
                                startup_buffer_sec=10.0,
                                shutdown_buffer_sec=8.0,
                                timeout_sec=240.0,
                                scenario="platoon_split_town06_cosim",
                                lane_change_time=DEFAULT_LANE_CHANGE_TIME,
                                sample_count=0, seed_count=1, lhs_seed=7,
                                odd_split="train", train_fraction=0.7):
    """Return the staged curriculum described in the training plan."""

    cases = build_default_cases(
        current_flow=current_flow,
        sim_duration=sim_duration,
        startup_buffer_sec=startup_buffer_sec,
        shutdown_buffer_sec=shutdown_buffer_sec,
        timeout_sec=timeout_sec,
        scenario=scenario,
        lane_change_time=lane_change_time,
        sample_count=sample_count,
        seed_count=seed_count,
        lhs_seed=lhs_seed,
        odd_split=odd_split,
        train_fraction=train_fraction,
    )
    center = _anchor_case(
        current_flow, int(current_flow), DEFAULT_CENTER_TTC,
        DEFAULT_CENTER_SPEED, sim_duration, startup_buffer_sec,
        shutdown_buffer_sec, timeout_sec, scenario, lane_change_time)
    ttc_curriculum = [
        _anchor_case(
            current_flow, int(current_flow), ttc, DEFAULT_CENTER_SPEED,
            sim_duration, startup_buffer_sec, shutdown_buffer_sec,
            timeout_sec, scenario, lane_change_time)
        for ttc in DEFAULT_TTC_THRESHOLDS
    ]
    flow_curriculum = [
        _anchor_case(
            current_flow, flow, DEFAULT_CENTER_TTC, DEFAULT_CENTER_SPEED,
            sim_duration, startup_buffer_sec, shutdown_buffer_sec,
            timeout_sec, scenario, lane_change_time)
        for flow in _flow_levels(current_flow)
    ]
    speed_curriculum = [
        _anchor_case(
            current_flow, int(current_flow), DEFAULT_CENTER_TTC, speed,
            sim_duration, startup_buffer_sec, shutdown_buffer_sec,
            timeout_sec, scenario, lane_change_time)
        for speed in DEFAULT_SPEED_LEVELS
    ]
    mixed_cases_per_individual = min(10, max(len(cases), 1))
    mixed_full_eval = len(cases) <= 100

    return [
        GFSTrainingStage(
            name="baseline",
            cases=cases,
            generations=1,
            cases_per_individual=len(cases),
            stage_type="evaluation",
            full_eval_elites=False,
        ),
        GFSTrainingStage(
            name="single_scene_warmup",
            cases=[center],
            generations=10,
            cases_per_individual=1,
        ),
        GFSTrainingStage(
            name="ttc_curriculum",
            cases=ttc_curriculum,
            generations=10,
            cases_per_individual=len(ttc_curriculum),
        ),
        GFSTrainingStage(
            name="flow_curriculum",
            cases=flow_curriculum,
            generations=10,
            cases_per_individual=len(flow_curriculum),
        ),
        GFSTrainingStage(
            name="speed_curriculum",
            cases=speed_curriculum,
            generations=10,
            cases_per_individual=len(speed_curriculum),
        ),
        GFSTrainingStage(
            name="mixed_all_scenarios",
            cases=cases,
            generations=20,
            cases_per_individual=mixed_cases_per_individual,
            full_eval_elites=mixed_full_eval,
        ),
        GFSTrainingStage(
            name="final_validation",
            cases=cases,
            generations=1,
            cases_per_individual=len(cases),
            stage_type="validation",
            full_eval_elites=False,
        ),
    ]
