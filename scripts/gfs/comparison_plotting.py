"""Plot strategy-comparison figures from trajectory CSV artifacts."""

import csv
import math
from collections import defaultdict
from pathlib import Path


STATE_ORDER = [
    "LEADING_MODE",
    "MAINTINING",
    "EMERGENCY_DECELERATING",
    "LEADER_LANE_CHANGING",
    "EMERGENCY_LANE_CHANGING",
    "WAITING_LANE_CHANGING",
    "SINGLE",
]

STATE_COLORS = [
    "#4C78A8",
    "#72B7B2",
    "#F58518",
    "#E45756",
    "#B279A2",
    "#FF9DA6",
    "#54A24B",
]

PLAN_VIEW_X_RANGE = (0.0, 600.0)
PLAN_VIEW_Y_RANGE = (140.0, 160.0)

TEXT = {
    "en": {
        "total_cost": "Total cost",
        "component_cost": "Mean component cost",
        "cost_title": "Strategy cost comparison",
        "component_title": "Cost components by strategy",
        "case": "Case",
        "time": "Time (s)",
        "vehicle_order": "Vehicle order (front to rear)",
        "fsm_title": "FSM state timeline",
        "fsm_legend_title": "FSM state",
        "x_position": "Longitudinal position x (m)",
        "lane_id": "Lane id",
        "y_position": "Lateral position y (m)",
        "xt_title": "Longitudinal space-time trajectories",
        "lane_time_title": "Lane-time trajectories",
        "xy_title": "Plan-view trajectories",
        "missing": "missing trajectory",
        "flow": "flow",
        "ttc": "TTC",
    },
    "zh": {
        "total_cost": "总成本",
        "component_cost": "平均分项成本",
        "cost_title": "策略成本对比",
        "component_title": "不同策略的成本分项",
        "case": "工况",
        "time": "时间 (s)",
        "vehicle_order": "车辆顺序（前到后）",
        "fsm_title": "FSM 状态时序格子",
        "fsm_legend_title": "FSM 状态",
        "x_position": "纵向位置 x (m)",
        "lane_id": "车道编号",
        "y_position": "横向位置 y (m)",
        "xt_title": "纵向时空轨迹",
        "lane_time_title": "车道-时间轨迹",
        "xy_title": "俯视轨迹",
        "missing": "缺少轨迹",
        "flow": "流量",
        "ttc": "TTC",
    },
}

POLICY_LABELS = {
    "fixed_fsm_3p6": {
        "en": "Fixed FSM (3.6)",
        "zh": "固定FSM(3.6)",
    },
    "trained_gfs": {
        "en": "Trained GFS-FSM",
        "zh": "训练后GFS-FSM",
    },
    "brake_only_decel6": {
        "en": "Full compression FSM (6)",
        "zh": "全收缩FSM(6)",
    },
    "ordinary_idm_no_compression": {
        "en": "Ordinary IDM",
        "zh": "普通IDM",
    },
    "full_dissolution_decel0p5": {
        "en": "Dissolution FSM (0.5)",
        "zh": "全解散FSM(0.5)",
    },
    "baseline": {
        "en": "Fixed FSM baseline",
        "zh": "固定FSM基线",
    },
}

COMPONENT_LABELS = {
    "J_lon": {
        "en": "Longitudinal cost",
        "zh": "纵向成本",
    },
    "J_wait": {
        "en": "Waiting cost",
        "zh": "等待成本",
    },
    "J_lat_comfort": {
        "en": "Lateral comfort cost",
        "zh": "横向舒适成本",
    },
}

STATE_LABELS = {
    "LEADING_MODE": {
        "en": "Leading",
        "zh": "领航",
    },
    "MAINTINING": {
        "en": "Maintaining",
        "zh": "保持队列",
    },
    "EMERGENCY_DECELERATING": {
        "en": "Emergency decel.",
        "zh": "应急减速",
    },
    "LEADER_LANE_CHANGING": {
        "en": "Leader lane change",
        "zh": "头车换道",
    },
    "EMERGENCY_LANE_CHANGING": {
        "en": "Emergency lane change",
        "zh": "应急换道",
    },
    "WAITING_LANE_CHANGING": {
        "en": "Waiting lane change",
        "zh": "等待换道",
    },
    "SINGLE": {
        "en": "Single",
        "zh": "单车模式",
    },
}


def _setup_matplotlib(lang):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if lang == "zh":
        plt.rcParams["font.sans-serif"] = [
            "Microsoft YaHei",
            "SimHei",
            "Noto Sans CJK SC",
            "Arial Unicode MS",
            "DejaVu Sans",
        ]
        plt.rcParams["axes.unicode_minus"] = False
    return plt


def _read_csv(path):
    with open(path, "r", newline="", encoding="utf-8") as csv_file:
        return list(csv.DictReader(csv_file))


def _to_float(value, default=None):
    if value in ("", None):
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _mean(values):
    values = [value for value in values if value is not None]
    return sum(values) / len(values) if values else None


def _safe_token(value):
    return "".join(
        char if char.isalnum() or char in ("-", "_", ".") else "_"
        for char in str(value)
    ).strip("_")


def _policy_column(row):
    return row.get("policy", row.get("strategy", ""))


def _policy_label(policy, lang):
    return POLICY_LABELS.get(policy, {}).get(lang, policy)


def _component_label(component, lang):
    return COMPONENT_LABELS.get(component, {}).get(lang, component)


def _state_label(state, lang):
    return STATE_LABELS.get(state, {}).get(lang, state)


def _case_key(row):
    return (
        int(float(row.get("flow", 0) or 0)),
        float(row.get("ttc_threshold", 0) or 0),
        row.get("case_id", ""),
    )


def _case_title(row, lang):
    text = TEXT[lang]
    flow = row.get("flow", "")
    ttc = row.get("ttc_threshold", "")
    return f"{text['flow']}={flow}, {text['ttc']}={ttc}s"


def _style_axes(ax, grid_axis="y"):
    ax.grid(True, axis=grid_axis, alpha=0.25, linewidth=0.8)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)


def _state_legend_handles(lang):
    from matplotlib.patches import Patch

    return [
        Patch(
            facecolor=STATE_COLORS[index],
            edgecolor="none",
            label=_state_label(state, lang),
        )
        for index, state in enumerate(STATE_ORDER)
    ]


def _add_fsm_legend(fig, lang, ncol=4, y=0.005):
    fig.legend(
        handles=_state_legend_handles(lang),
        loc="lower center",
        ncol=ncol,
        frameon=False,
        bbox_to_anchor=(0.5, y),
        fontsize=8,
        title=TEXT[lang]["fsm_legend_title"],
        title_fontsize=8,
    )


def _save(fig, path, rect=None):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if rect is None:
        fig.tight_layout()
    else:
        fig.tight_layout(rect=rect)
    fig.savefig(path, dpi=300, bbox_inches="tight")
    import matplotlib.pyplot as plt
    plt.close(fig)
    return path


def _load_trajectory(path):
    path = Path(path)
    if not path.exists():
        return []
    return _read_csv(path)


def _cav_rows(rows):
    return [row for row in rows if row.get("vehicle_type") == "CAV"]


def _vehicle_order(rows):
    grouped = defaultdict(list)
    for row in _cav_rows(rows):
        grouped[row.get("vehicle_id", "")].append(row)

    order = []
    for vehicle_id, vehicle_rows in grouped.items():
        first = min(vehicle_rows, key=lambda item: _to_float(
            item.get("time"), 0.0))
        order.append((vehicle_id, _to_float(first.get("x"), 0.0)))
    return [item[0] for item in sorted(order, key=lambda item: -item[1])]


def _state_grid(rows):
    cav = _cav_rows(rows)
    if not cav:
        return [], [], []
    times = sorted({_to_float(row.get("time"), 0.0) for row in cav})
    vehicles = _vehicle_order(rows)
    time_index = {time: idx for idx, time in enumerate(times)}
    vehicle_index = {vehicle_id: idx for idx, vehicle_id in enumerate(vehicles)}
    state_to_idx = {state: idx for idx, state in enumerate(STATE_ORDER)}
    grid = [
        [math.nan for _ in times]
        for _ in vehicles
    ]
    for row in cav:
        vehicle_id = row.get("vehicle_id", "")
        time = _to_float(row.get("time"), 0.0)
        state = row.get("fsm") or row.get("status") or ""
        if vehicle_id not in vehicle_index or time not in time_index:
            continue
        grid[vehicle_index[vehicle_id]][time_index[time]] = \
            state_to_idx.get(state, math.nan)
    return grid, times, vehicles


def _plot_one_fsm_grid(ax, rows, title, lang):
    import numpy as np
    from matplotlib.colors import ListedColormap, BoundaryNorm

    grid, times, vehicles = _state_grid(rows)
    text = TEXT[lang]
    if not grid:
        ax.text(0.5, 0.5, text["missing"], ha="center", va="center")
        ax.set_axis_off()
        return
    data = np.array(grid, dtype=float)
    cmap = ListedColormap(STATE_COLORS)
    norm = BoundaryNorm(range(len(STATE_ORDER) + 1), cmap.N)
    extent = [min(times), max(times), len(vehicles) - 0.5, -0.5]
    ax.imshow(data, aspect="auto", cmap=cmap, norm=norm,
              interpolation="nearest", extent=extent)
    for boundary in range(1, len(vehicles)):
        ax.axhline(boundary - 0.5, color="#D0D0D0",
                   linewidth=0.55, alpha=0.65)
    ax.set_title(title, fontsize=9)
    ax.set_xlabel(text["time"], fontsize=8)
    ax.set_ylabel(text["vehicle_order"], fontsize=8)
    ax.set_yticks(range(len(vehicles)))
    ax.set_yticklabels([f"CAV{i + 1}" for i in range(len(vehicles))],
                       fontsize=7)
    ax.tick_params(axis="x", labelsize=7)


def _plot_one_xt(ax, rows, title, lang):
    text = TEXT[lang]
    grouped = defaultdict(list)
    for row in rows:
        grouped[(row.get("vehicle_type"), row.get("vehicle_id"))].append(row)
    if not grouped:
        ax.text(0.5, 0.5, text["missing"], ha="center", va="center")
        ax.set_axis_off()
        return
    for (vehicle_type, vehicle_id), vehicle_rows in grouped.items():
        vehicle_rows = sorted(vehicle_rows, key=lambda item: _to_float(
            item.get("time"), 0.0))
        t = [_to_float(row.get("time"), 0.0) for row in vehicle_rows]
        x = [_to_float(row.get("x")) for row in vehicle_rows]
        if vehicle_type == "CAV":
            ax.plot(t, x, linewidth=1.6, label=f"CAV {vehicle_id}")
        else:
            ax.plot(t, x, linewidth=0.6, alpha=0.25, color="#888888")
    ax.set_title(title, fontsize=9)
    ax.set_xlabel(text["time"], fontsize=8)
    ax.set_ylabel(text["x_position"], fontsize=8)
    _style_axes(ax)
    ax.tick_params(labelsize=7)


def _plot_one_lane_time(ax, rows, title, lang):
    text = TEXT[lang]
    grouped = defaultdict(list)
    for row in _cav_rows(rows):
        grouped[row.get("vehicle_id")].append(row)
    if not grouped:
        ax.text(0.5, 0.5, text["missing"], ha="center", va="center")
        ax.set_axis_off()
        return
    for vehicle_id, vehicle_rows in grouped.items():
        vehicle_rows = sorted(vehicle_rows, key=lambda item: _to_float(
            item.get("time"), 0.0))
        t = [_to_float(row.get("time"), 0.0) for row in vehicle_rows]
        lane = [_to_float(row.get("lane_id")) for row in vehicle_rows]
        ax.step(t, lane, where="post", linewidth=1.4, label=f"CAV {vehicle_id}")
    ax.set_title(title, fontsize=9)
    ax.set_xlabel(text["time"], fontsize=8)
    ax.set_ylabel(text["lane_id"], fontsize=8)
    _style_axes(ax)
    ax.tick_params(labelsize=7)


def _plot_one_xy(ax, rows, title, lang):
    text = TEXT[lang]
    grouped = defaultdict(list)
    for row in rows:
        grouped[(row.get("vehicle_type"), row.get("vehicle_id"))].append(row)
    if not grouped:
        ax.text(0.5, 0.5, text["missing"], ha="center", va="center")
        ax.set_axis_off()
        return
    for (vehicle_type, vehicle_id), vehicle_rows in grouped.items():
        vehicle_rows = sorted(vehicle_rows, key=lambda item: _to_float(
            item.get("time"), 0.0))
        x = [_to_float(row.get("x")) for row in vehicle_rows]
        y = [_to_float(row.get("y")) for row in vehicle_rows]
        if vehicle_type == "CAV":
            ax.plot(x, y, linewidth=1.5, label=f"CAV {vehicle_id}")
        else:
            ax.plot(x, y, linewidth=0.5, alpha=0.2, color="#888888")
    ax.set_title(title, fontsize=9)
    ax.set_xlabel(text["x_position"], fontsize=8)
    ax.set_ylabel(text["y_position"], fontsize=8)
    ax.set_xlim(*PLAN_VIEW_X_RANGE)
    ax.set_ylim(*PLAN_VIEW_Y_RANGE)
    _style_axes(ax, grid_axis="both")
    ax.tick_params(labelsize=7)


def _rows_by_policy_case(case_rows):
    grouped = defaultdict(dict)
    for row in case_rows:
        policy = _policy_column(row)
        case_id = row.get("case_id", "")
        grouped[policy][case_id] = row
    return grouped


def _plot_3x3_for_policy(policy, rows_by_case, output_dir, lang, plotter,
                         prefix, title_key):
    plt = _setup_matplotlib(lang)
    text = TEXT[lang]
    ordered = sorted(rows_by_case.values(), key=_case_key)
    if not ordered:
        return None
    fig, axes = plt.subplots(3, 3, figsize=(12, 9), squeeze=False)
    for index, row in enumerate(ordered[:9]):
        ax = axes[index // 3][index % 3]
        trajectory_path = row.get("trajectory_path", "")
        trajectory_rows = _load_trajectory(trajectory_path) \
            if trajectory_path else []
        plotter(ax, trajectory_rows, _case_title(row, lang), lang)
    for index in range(len(ordered), 9):
        axes[index // 3][index % 3].set_axis_off()
    fig.suptitle(
        f"{text[title_key]} - {_policy_label(policy, lang)}",
        fontsize=14,
        y=0.995)
    path = Path(output_dir) / f"{prefix}_{_safe_token(policy)}_{lang}.png"
    if plotter is _plot_one_fsm_grid:
        _add_fsm_legend(fig, lang)
        return _save(fig, path, rect=(0, 0.06, 1, 0.97))
    return _save(fig, path)


def _plot_individual_fsm(policy, rows_by_case, output_dir, lang):
    plt = _setup_matplotlib(lang)
    paths = []
    for row in sorted(rows_by_case.values(), key=_case_key):
        trajectory_path = row.get("trajectory_path", "")
        if not trajectory_path:
            continue
        trajectory_rows = _load_trajectory(trajectory_path)
        if not trajectory_rows:
            continue
        fig, ax = plt.subplots(figsize=(7.0, 2.8))
        _plot_one_fsm_grid(ax, trajectory_rows, _case_title(row, lang), lang)
        _add_fsm_legend(fig, lang, ncol=3, y=-0.03)
        path = Path(output_dir) / _safe_token(policy) / \
            f"fsm_grid_{_safe_token(row.get('case_id', 'case'))}_{lang}.png"
        paths.append(_save(fig, path, rect=(0, 0.12, 1, 1)))
    return paths


def _plot_strategy_costs(case_rows, output_dir, lang):
    plt = _setup_matplotlib(lang)
    import numpy as np

    text = TEXT[lang]
    grouped = defaultdict(list)
    for row in case_rows:
        grouped[_policy_column(row)].append(row)
    policies = sorted(grouped)
    means = [
        _mean([_to_float(row.get("total_cost")) for row in grouped[policy]])
        for policy in policies
    ]
    fig, ax = plt.subplots(figsize=(7.4, 4.2))
    x = np.arange(len(policies))
    ax.bar(x, means, color="#0B3954")
    ax.set_xticks(x)
    ax.set_xticklabels(
        [_policy_label(policy, lang) for policy in policies],
        rotation=25,
        ha="right")
    ax.set_ylabel(text["total_cost"])
    ax.set_title(text["cost_title"])
    _style_axes(ax)
    return _save(fig, Path(output_dir) /
                 f"strategy_total_cost_{lang}.png")


def _plot_component_costs(case_rows, output_dir, lang):
    plt = _setup_matplotlib(lang)
    import numpy as np

    text = TEXT[lang]
    grouped = defaultdict(list)
    for row in case_rows:
        grouped[_policy_column(row)].append(row)
    policies = sorted(grouped)
    components = ["J_lon", "J_wait", "J_lat_comfort"]
    x = np.arange(len(policies))
    width = 0.24
    fig, ax = plt.subplots(figsize=(8.0, 4.4))
    colors = ["#0B3954", "#F4A261", "#C81D25"]
    for idx, component in enumerate(components):
        values = [
            _mean([_to_float(row.get(component)) for row in grouped[policy]])
            for policy in policies
        ]
        ax.bar(x + (idx - 1) * width, values, width=width,
               label=_component_label(component, lang),
               color=colors[idx])
    ax.set_xticks(x)
    ax.set_xticklabels(
        [_policy_label(policy, lang) for policy in policies],
        rotation=25,
        ha="right")
    ax.set_ylabel(text["component_cost"])
    ax.set_title(text["component_title"])
    _style_axes(ax)
    ax.legend(frameon=False)
    return _save(fig, Path(output_dir) /
                 f"strategy_component_cost_{lang}.png")


def plot_comparison_artifacts(case_csv, output_dir, languages=("en", "zh"),
                              include_individual_fsm=True):
    """Generate strategy comparison cost, FSM, and trajectory figures."""

    case_rows = _read_csv(case_csv)
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    grouped = _rows_by_policy_case(case_rows)
    paths = []

    for lang in languages:
        paths.append(_plot_strategy_costs(case_rows, output_dir, lang))
        paths.append(_plot_component_costs(case_rows, output_dir, lang))
        for policy, rows_by_case in grouped.items():
            fsm_dir = output_dir / "fsm_grids"
            trajectory_dir = output_dir / "space_time"
            if include_individual_fsm:
                paths.extend(_plot_individual_fsm(policy, rows_by_case,
                                                  fsm_dir, lang))
            for plotter, prefix, title_key in [
                    (_plot_one_fsm_grid, "fsm_3x3", "fsm_title"),
                    (_plot_one_xt, "space_time_xt_3x3", "xt_title"),
                    (_plot_one_lane_time, "space_time_lane_3x3",
                     "lane_time_title"),
                    (_plot_one_xy, "space_time_xy_3x3", "xy_title"),
            ]:
                path = _plot_3x3_for_policy(
                    policy=policy,
                    rows_by_case=rows_by_case,
                    output_dir=trajectory_dir if prefix.startswith(
                        "space_time") else fsm_dir,
                    lang=lang,
                    plotter=plotter,
                    prefix=prefix,
                    title_key=title_key)
                if path is not None:
                    paths.append(path)

    return [str(path) for path in paths if path is not None]
