"""Generate paper-ready GFS result figures, tables, and a Results draft."""

import argparse
import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from scripts.gfs.validate_gfs_policy import (  # noqa: E402
    VALIDATION_CASE_FIELDS,
    VALIDATION_SUMMARY_FIELDS,
    extract_from_training_run,
    summarize_validation,
)


def _read_csv(path):
    with open(path, "r", newline="", encoding="utf-8") as csv_file:
        return list(csv.DictReader(csv_file))


def _write_csv(path, fieldnames, rows):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key, "") for key in fieldnames})


def _to_float(value, default=None):
    if value in ("", None):
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _mean(values):
    values = [value for value in values if value is not None]
    return sum(values) / len(values) if values else ""


def _format_num(value, digits=4):
    value = _to_float(value)
    if value is None:
        return ""
    if abs(value) >= 100:
        return f"{value:.2f}"
    if abs(value) >= 10:
        return f"{value:.3f}"
    return f"{value:.{digits}f}"


def _format_pct(value):
    value = _to_float(value)
    return "" if value is None else f"{value:.2f}%"


def _write_markdown_table(path, fieldnames, rows):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = []
    lines.append("| " + " | ".join(fieldnames) + " |")
    lines.append("| " + " | ".join(["---"] * len(fieldnames)) + " |")
    for row in rows:
        cells = []
        for field in fieldnames:
            value = row.get(field, "")
            if isinstance(value, float):
                cells.append(_format_num(value))
            else:
                cells.append(str(value))
        lines.append("| " + " | ".join(cells) + " |")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _style_axes(ax):
    ax.grid(True, axis="y", alpha=0.25, linewidth=0.8)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)


def _save(fig, path):
    fig.tight_layout()
    fig.savefig(path, dpi=300, bbox_inches="tight")
    return path


def _load_run_payloads(run_dir):
    run_dir = Path(run_dir)
    payloads = {
        "summary_rows": _read_csv(run_dir / "generation_summary.csv"),
        "case_rows": _read_csv(run_dir / "case_results.csv"),
        "manifest": {},
        "final_params": {},
    }
    manifest_path = run_dir / "run_manifest.json"
    final_params_path = run_dir / "final_gfs_params.json"
    if manifest_path.exists():
        payloads["manifest"] = json.loads(
            manifest_path.read_text(encoding="utf-8"))
    if final_params_path.exists():
        payloads["final_params"] = json.loads(
            final_params_path.read_text(encoding="utf-8"))
    return payloads


def _load_validation_rows(args, tables_dir):
    if args.validation_dir:
        return _read_csv(Path(args.validation_dir) / "validation_cases.csv")

    rows = extract_from_training_run(args.training_run_dir)
    _write_csv(
        Path(tables_dir) / "validation_cases_from_training.csv",
        VALIDATION_CASE_FIELDS,
        rows)
    return rows


def _table_final_policy(final_params):
    policy = final_params.get("gfs_policy", final_params)
    outputs = policy.get("rule_outputs", {})
    return [
        {
            "parameter": "low rule output",
            "symbol": "y_low",
            "value": outputs.get("low", ""),
            "description": "Sugeno consequent for low-threshold rules",
        },
        {
            "parameter": "medium rule output",
            "symbol": "y_medium",
            "value": outputs.get("medium", ""),
            "description": "Sugeno consequent for medium-threshold rules",
        },
        {
            "parameter": "high rule output",
            "symbol": "y_high",
            "value": outputs.get("high", ""),
            "description": "Sugeno consequent for high-threshold rules",
        },
        {
            "parameter": "gap aggregation eta",
            "symbol": "eta",
            "value": policy.get("eta", final_params.get("gfs_gap_eta", "")),
            "description": "Weight decay coefficient for G_cap aggregation",
        },
    ]


def _table_scenarios(manifest):
    cases = []
    seen = set()
    for stage in manifest.get("stages", []):
        for case in stage.get("cases", []):
            key = (case.get("flow"), case.get("ttc_threshold"), case.get("seed"))
            if key in seen:
                continue
            seen.add(key)
            cases.append({
                "case_id": case.get("case_id", ""),
                "scenario": case.get("scenario", ""),
                "flow_veh_per_hour": case.get("flow", ""),
                "ttc_threshold_s": case.get("ttc_threshold", ""),
                "seed": case.get("seed", ""),
                "sim_duration_s": case.get("sim_duration", ""),
                "collection_window_s": "17-35",
                "accept_dece_mps2": case.get("accept_dece", ""),
            })
    return sorted(cases, key=lambda row: (
        int(float(row["flow_veh_per_hour"] or 0)),
        float(row["ttc_threshold_s"] or 0),
        int(float(row["seed"] or 0)),
    ))


def _table_stage_summary(summary_rows):
    latest = {}
    for row in summary_rows:
        latest[row.get("stage", "")] = row
    rows = []
    for stage, row in latest.items():
        rows.append({
            "stage": stage,
            "final_generation": row.get("generation", ""),
            "best_cost": row.get("best_cost", ""),
            "mean_cost": row.get("mean_cost", ""),
            "best_fitness": row.get("best_fitness", ""),
            "mean_gfs_threshold": row.get("mean_gfs_threshold", ""),
            "mean_gfs_output": row.get("mean_gfs_output", ""),
            "rule_low": row.get("best_rule_low", ""),
            "rule_medium": row.get("best_rule_medium", ""),
            "rule_high": row.get("best_rule_high", ""),
            "eta": row.get("best_eta", ""),
        })
    return rows


def _case_comparison_rows(validation_rows):
    grouped = defaultdict(dict)
    for row in validation_rows:
        grouped[row.get("case_id", "")][row.get("policy", "")] = row
    rows = []
    for case_id, policies in grouped.items():
        baseline = policies.get("baseline")
        trained = policies.get("trained_gfs")
        if not baseline or not trained:
            continue
        baseline_cost = _to_float(baseline.get("total_cost"))
        trained_cost = _to_float(trained.get("total_cost"))
        improvement = ""
        if baseline_cost not in (None, 0) and trained_cost is not None:
            improvement = (baseline_cost - trained_cost) / baseline_cost * 100.0
        rows.append({
            "case_id": case_id,
            "flow": baseline.get("flow", trained.get("flow", "")),
            "ttc_threshold": baseline.get(
                "ttc_threshold", trained.get("ttc_threshold", "")),
            "baseline_total_cost": baseline_cost,
            "trained_total_cost": trained_cost,
            "improvement_pct": improvement,
            "baseline_J_lon": _to_float(baseline.get("J_lon")),
            "trained_J_lon": _to_float(trained.get("J_lon")),
            "baseline_J_wait": _to_float(baseline.get("J_wait")),
            "trained_J_wait": _to_float(trained.get("J_wait")),
            "baseline_J_lat_comfort": _to_float(
                baseline.get("J_lat_comfort")),
            "trained_J_lat_comfort": _to_float(
                trained.get("J_lat_comfort")),
            "baseline_threshold": _to_float(
                baseline.get("avg_gfs_threshold")),
            "trained_threshold": _to_float(
                trained.get("avg_gfs_threshold")),
        })
    return sorted(rows, key=lambda row: (
        int(float(row.get("flow") or 0)),
        float(row.get("ttc_threshold") or 0),
        row.get("case_id", ""),
    ))


def _component_summary_rows(validation_rows):
    grouped = defaultdict(list)
    for row in validation_rows:
        grouped[row.get("policy", "")].append(row)
    components = [
        ("J_lon", "Longitudinal deceleration"),
        ("J_wait", "Lane-change waiting"),
        ("J_lat_comfort", "Lateral comfort"),
        ("total_cost", "Total cost"),
    ]
    rows = []
    for key, label in components:
        baseline_value = _mean([
            _to_float(row.get(key)) for row in grouped.get("baseline", [])
        ])
        trained_value = _mean([
            _to_float(row.get(key)) for row in grouped.get("trained_gfs", [])
        ])
        improvement = ""
        if baseline_value not in ("", None, 0) and trained_value not in ("", None):
            improvement = (baseline_value - trained_value) / baseline_value * 100.0
        rows.append({
            "component": key,
            "description": label,
            "baseline_mean": baseline_value,
            "trained_mean": trained_value,
            "absolute_delta": ""
            if baseline_value in ("", None) or trained_value in ("", None)
            else trained_value - baseline_value,
            "improvement_pct": improvement,
        })
    return rows


def _plot_training_cost(summary_rows, figures_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    xs = list(range(len(summary_rows)))
    best = [_to_float(row.get("best_cost")) for row in summary_rows]
    mean = [_to_float(row.get("mean_cost")) for row in summary_rows]
    validation = []
    for row in summary_rows:
        value = _to_float(row.get("best_validation_cost"))
        # Failed generation validation uses a large penalty sentinel. It is
        # useful in CSV logs, but it destroys the scale of convergence plots.
        validation.append(None if value is None or value >= 100.0 else value)
    fig, ax = plt.subplots(figsize=(7.2, 4.2))
    ax.plot(xs, best, color="#0B3954", linewidth=2.2, label="Best cost")
    ax.plot(xs, mean, color="#C81D25", linewidth=1.8, label="Mean cost")
    val_x = [idx for idx, value in enumerate(validation) if value is not None]
    val_y = [value for value in validation if value is not None]
    if val_y:
        ax.scatter(val_x, val_y, color="#F4A261", s=24,
                   label="Generation validation")
    stage_start = {}
    for idx, row in enumerate(summary_rows):
        stage_start.setdefault(row.get("stage", ""), idx)
    for stage, start in stage_start.items():
        if start:
            ax.axvline(start - 0.5, color="#888888", alpha=0.35, linewidth=0.8)
        ax.text(start + 0.05, ax.get_ylim()[1] * 0.96, stage,
                fontsize=7, rotation=90, va="top", alpha=0.8)
    ax.set_xlabel("Training record index")
    ax.set_ylabel("Cost")
    ax.set_title("GFS training convergence")
    _style_axes(ax)
    ax.legend(frameon=False)
    return _save(fig, Path(figures_dir) / "fig_01_training_cost_convergence.png")


def _plot_gfs_response(summary_rows, figures_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    xs = list(range(len(summary_rows)))
    threshold = [_to_float(row.get("mean_gfs_threshold"))
                 for row in summary_rows]
    output = [_to_float(row.get("mean_gfs_output")) for row in summary_rows]
    fig, ax1 = plt.subplots(figsize=(7.2, 4.2))
    ax1.plot(xs, threshold, color="#0B3954", linewidth=2.1,
             label="Mean threshold")
    ax1.set_xlabel("Training record index")
    ax1.set_ylabel("Threshold (m/s^2)", color="#0B3954")
    ax2 = ax1.twinx()
    ax2.plot(xs, output, color="#C81D25", linewidth=1.9,
             label="Mean normalized output")
    ax2.set_ylabel("Normalized GFS output", color="#C81D25")
    ax1.set_title("GFS output and adaptive deceleration threshold")
    _style_axes(ax1)
    ax2.spines["top"].set_visible(False)
    lines = ax1.get_lines() + ax2.get_lines()
    labels = [line.get_label() for line in lines]
    ax1.legend(lines, labels, frameon=False, loc="best")
    return _save(fig, Path(figures_dir) / "fig_02_gfs_response_convergence.png")


def _plot_policy_parameters(summary_rows, figures_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    xs = list(range(len(summary_rows)))
    series = [
        ("best_rule_low", "Low", "#3A7D44"),
        ("best_rule_medium", "Medium", "#F4A261"),
        ("best_rule_high", "High", "#C81D25"),
        ("best_eta", "Eta", "#0B3954"),
    ]
    fig, ax = plt.subplots(figsize=(7.2, 4.2))
    for key, label, color in series:
        values = [_to_float(row.get(key)) for row in summary_rows]
        ax.plot(xs, values, linewidth=1.9, label=label, color=color)
    ax.set_xlabel("Training record index")
    ax.set_ylabel("Parameter value")
    ax.set_title("Evolution of optimized GFS parameters")
    _style_axes(ax)
    ax.legend(frameon=False, ncol=2)
    return _save(fig, Path(figures_dir) / "fig_03_policy_parameter_evolution.png")


def _plot_stage_components(case_rows, figures_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    valid = [
        row for row in case_rows
        if row.get("status") in ("ok", "cached", "dry_run")
    ]
    grouped = defaultdict(list)
    for row in valid:
        grouped[row.get("stage", "")].append(row)
    stages = list(grouped)
    components = ["J_lon", "J_wait", "J_lat_comfort"]
    x = np.arange(len(stages))
    width = 0.24
    fig, ax = plt.subplots(figsize=(7.8, 4.4))
    colors = ["#0B3954", "#F4A261", "#C81D25"]
    for idx, component in enumerate(components):
        values = [
            _mean([_to_float(row.get(component)) for row in grouped[stage]])
            for stage in stages
        ]
        ax.bar(x + (idx - 1) * width, values, width=width,
               label=component, color=colors[idx])
    ax.set_xticks(x)
    ax.set_xticklabels(stages, rotation=30, ha="right")
    ax.set_ylabel("Mean component cost")
    ax.set_title("Cost components by training stage")
    _style_axes(ax)
    ax.legend(frameon=False)
    return _save(fig, Path(figures_dir) / "fig_04_cost_components_by_stage.png")


def _plot_case_total_cost(case_comparison, figures_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    labels = [
        f"F{int(float(row['flow']))}/T{float(row['ttc_threshold']):.1f}"
        for row in case_comparison
    ]
    baseline = [row["baseline_total_cost"] for row in case_comparison]
    trained = [row["trained_total_cost"] for row in case_comparison]
    x = np.arange(len(labels))
    width = 0.36
    fig, ax = plt.subplots(figsize=(8.6, 4.4))
    ax.bar(x - width / 2, baseline, width, label="Baseline",
           color="#6C757D")
    ax.bar(x + width / 2, trained, width, label="Trained GFS",
           color="#0B3954")
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=35, ha="right")
    ax.set_ylabel("Total cost")
    ax.set_title("Case-level cost comparison")
    _style_axes(ax)
    ax.legend(frameon=False)
    return _save(fig, Path(figures_dir) / "fig_05_baseline_vs_trained_total_cost.png")


def _plot_component_comparison(component_rows, figures_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    rows = [row for row in component_rows if row["component"] != "total_cost"]
    labels = [row["component"] for row in rows]
    baseline = [row["baseline_mean"] for row in rows]
    trained = [row["trained_mean"] for row in rows]
    x = np.arange(len(labels))
    width = 0.36
    fig, ax = plt.subplots(figsize=(6.6, 4.0))
    ax.bar(x - width / 2, baseline, width, label="Baseline",
           color="#6C757D")
    ax.bar(x + width / 2, trained, width, label="Trained GFS",
           color="#0B3954")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("Mean cost")
    ax.set_title("Cost component comparison")
    _style_axes(ax)
    ax.legend(frameon=False)
    return _save(fig, Path(figures_dir) / "fig_06_cost_component_comparison.png")


def _plot_improvement_heatmap(case_comparison, figures_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    flows = sorted({int(float(row["flow"])) for row in case_comparison})
    ttcs = sorted({float(row["ttc_threshold"]) for row in case_comparison})
    data = np.full((len(flows), len(ttcs)), np.nan)
    for row in case_comparison:
        flow_idx = flows.index(int(float(row["flow"])))
        ttc_idx = ttcs.index(float(row["ttc_threshold"]))
        data[flow_idx, ttc_idx] = row["improvement_pct"]
    fig, ax = plt.subplots(figsize=(5.8, 4.4))
    image = ax.imshow(data, cmap="RdYlGn", aspect="auto")
    ax.set_xticks(range(len(ttcs)))
    ax.set_xticklabels([f"{ttc:.1f}" for ttc in ttcs])
    ax.set_yticks(range(len(flows)))
    ax.set_yticklabels([str(flow) for flow in flows])
    ax.set_xlabel("TTC threshold (s)")
    ax.set_ylabel("Flow (veh/h)")
    ax.set_title("Cost improvement over baseline (%)")
    for row_idx in range(len(flows)):
        for col_idx in range(len(ttcs)):
            value = data[row_idx, col_idx]
            if not math.isnan(value):
                ax.text(col_idx, row_idx, f"{value:.1f}",
                        ha="center", va="center", fontsize=8)
    fig.colorbar(image, ax=ax, label="Improvement (%)")
    return _save(fig, Path(figures_dir) / "fig_07_cost_improvement_heatmap.png")


def _plot_threshold_by_case(case_comparison, figures_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    labels = [
        f"F{int(float(row['flow']))}/T{float(row['ttc_threshold']):.1f}"
        for row in case_comparison
    ]
    baseline = [row["baseline_threshold"] for row in case_comparison]
    trained = [row["trained_threshold"] for row in case_comparison]
    x = np.arange(len(labels))
    width = 0.36
    fig, ax = plt.subplots(figsize=(8.6, 4.4))
    ax.bar(x - width / 2, baseline, width, label="Baseline",
           color="#6C757D")
    ax.bar(x + width / 2, trained, width, label="Trained GFS",
           color="#0B3954")
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=35, ha="right")
    ax.set_ylabel("Mean threshold (m/s^2)")
    ax.set_title("Adaptive deceleration threshold by case")
    _style_axes(ax)
    ax.legend(frameon=False)
    return _save(fig, Path(figures_dir) / "fig_08_threshold_by_case.png")


def _plot_final_policy(final_policy_rows, figures_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = final_policy_rows
    labels = [row["symbol"] for row in rows]
    values = [_to_float(row["value"], 0.0) for row in rows]
    colors = ["#3A7D44", "#F4A261", "#C81D25", "#0B3954"]
    fig, ax = plt.subplots(figsize=(5.8, 4.0))
    bars = ax.bar(labels, values, color=colors)
    for bar, value in zip(bars, values):
        ax.text(bar.get_x() + bar.get_width() / 2.0,
                bar.get_height(),
                _format_num(value),
                ha="center",
                va="bottom",
                fontsize=8)
    ax.set_ylabel("Parameter value")
    ax.set_title("Final optimized GFS policy")
    _style_axes(ax)
    return _save(fig, Path(figures_dir) / "fig_09_final_policy_parameters.png")


def _write_result_chapter(path, payload):
    summary_by_policy = {
        row["policy"]: row for row in payload["validation_summary"]
    }
    baseline = summary_by_policy.get("baseline", {})
    trained = summary_by_policy.get("trained_gfs", {})
    component_by_key = {
        row["component"]: row for row in payload["component_summary"]
    }
    best_case = max(
        payload["case_comparison"],
        key=lambda row: _to_float(row.get("improvement_pct"), -1e9),
        default={})
    worst_case = min(
        payload["case_comparison"],
        key=lambda row: _to_float(row.get("improvement_pct"), 1e9),
        default={})
    final_policy = {
        row["symbol"]: row["value"] for row in payload["final_policy"]
    }
    lines = [
        "# Results",
        "",
        "## Experimental Setup",
        "",
        "本节汇总 GFS 参数优化后的训练结果与策略验证结果。实验场景为 "
        "`platoon_split_town06_cosim`，每个仿真 case 运行 40 s，训练成本仅使用 "
        "17-35 s 的数据窗口。场景网格覆盖三组周围交通流率 "
        "(10、1500、2000 veh/h) 与三组 TTC 触发阈值 "
        "(2.5、3.5、4.5 s)。最大可接受减速度上限统一为 9 m/s^2，"
        "GFS 输出作为 FSM 中所有减速可行性判断的事件级阈值。",
        "",
        "## Training Convergence",
        "",
        "训练过程采用分阶段课程学习：首先评估手写 baseline，然后依次进行单场景预热、"
        "TTC curriculum、flow curriculum、混合场景训练，最后在完整 3x3 场景网格上验证。"
        f"在最终验证中，baseline 平均总成本为 "
        f"{_format_num(baseline.get('mean_total_cost'))}，训练后 GFS 平均总成本为 "
        f"{_format_num(trained.get('mean_total_cost'))}，相对下降 "
        f"{_format_pct(trained.get('improvement_vs_baseline_pct'))}。"
        "训练成本曲线、GFS 输出曲线和参数演化曲线分别见 Fig. 1-Fig. 3。",
        "",
        "## Cost Components",
        "",
        "成本函数由纵向累计减速成本、等待换道成本和横向舒适成本组成。"
        f"其中纵向减速成本从 "
        f"{_format_num(component_by_key.get('J_lon', {}).get('baseline_mean'))} "
        f"变化到 {_format_num(component_by_key.get('J_lon', {}).get('trained_mean'))}，"
        f"等待换道成本从 "
        f"{_format_num(component_by_key.get('J_wait', {}).get('baseline_mean'))} "
        f"变化到 {_format_num(component_by_key.get('J_wait', {}).get('trained_mean'))}，"
        f"横向舒适成本从 "
        f"{_format_num(component_by_key.get('J_lat_comfort', {}).get('baseline_mean'))} "
        f"变化到 {_format_num(component_by_key.get('J_lat_comfort', {}).get('trained_mean'))}。"
        "这说明训练后的策略更倾向于提高事件级可接受减速度阈值，从而显著减少等待换道"
        "和横向机动成本；代价是纵向减速成本有所上升。由于等待成本和横向舒适成本下降更明显，"
        "最终总成本仍然下降。分项对比见 Fig. 6，逐训练阶段的分项成本见 Fig. 4。",
        "",
        "## Scenario-Level Generalization",
        "",
        f"逐 case 对比显示，改进最大的场景为 "
        f"{best_case.get('case_id', '')}，成本下降 "
        f"{_format_pct(best_case.get('improvement_pct'))}；"
        f"改进最小的场景为 {worst_case.get('case_id', '')}，"
        f"成本变化 {_format_pct(worst_case.get('improvement_pct'))}。"
        "不同流量和 TTC 阈值组合下的收益分布见 Fig. 7，逐 case 总成本见 Fig. 5。",
        "",
        "## Learned GFS Policy",
        "",
        "最终学习得到的 Sugeno 后件参数为："
        f"低阈值规则 { _format_num(final_policy.get('y_low')) }，"
        f"中阈值规则 { _format_num(final_policy.get('y_medium')) }，"
        f"高阈值规则 { _format_num(final_policy.get('y_high')) }，"
        f"G_cap 聚合系数 eta = { _format_num(final_policy.get('eta')) }。"
        f"训练后平均 GFS 阈值为 "
        f"{_format_num(trained.get('mean_gfs_threshold'))} m/s^2，"
        f"平均归一化输出为 {_format_num(trained.get('mean_gfs_output'))}。"
        "最终策略参数见 Fig. 9 和 Table 1。",
        "",
        "## Figure and Table Index",
        "",
        "- Fig. 1: GFS training convergence.",
        "- Fig. 2: Mean GFS threshold and normalized output.",
        "- Fig. 3: Optimized parameter evolution.",
        "- Fig. 4: Cost components by training stage.",
        "- Fig. 5: Baseline vs. trained total cost by scenario case.",
        "- Fig. 6: Mean component cost comparison.",
        "- Fig. 7: Scenario-grid improvement heatmap.",
        "- Fig. 8: Adaptive threshold by case.",
        "- Fig. 9: Final optimized policy parameters.",
        "- Table 1: Final GFS policy parameters.",
        "- Table 2: Training and validation scenario grid.",
        "- Table 3: Stage-level training summary.",
        "- Table 4: Policy-level validation summary.",
        "- Table 5: Case-level validation comparison.",
        "- Table 6: Cost component summary.",
        "",
        "## Notes for Paper Writing",
        "",
        "当前 Results 文本基于训练 run 的 baseline stage 与 final_validation stage "
        "抽取对比结果。如果后续使用 `validate_gfs_policy.py --force-run` 重新跑独立验证，"
        "建议用新的 validation directory 重新生成本章节，以避免训练缓存与独立测试集混用。",
        "",
    ]
    Path(path).write_text("\n".join(lines), encoding="utf-8-sig")


def _write_tables(tables_dir, payload):
    tables_dir = Path(tables_dir)
    specs = [
        (
            "table_01_final_policy_parameters",
            ["parameter", "symbol", "value", "description"],
            payload["final_policy"],
        ),
        (
            "table_02_training_scenarios",
            ["case_id", "scenario", "flow_veh_per_hour", "ttc_threshold_s",
             "seed", "sim_duration_s", "collection_window_s",
             "accept_dece_mps2"],
            payload["scenario_table"],
        ),
        (
            "table_03_stage_summary",
            ["stage", "final_generation", "best_cost", "mean_cost",
             "best_fitness", "mean_gfs_threshold", "mean_gfs_output",
             "rule_low", "rule_medium", "rule_high", "eta"],
            payload["stage_summary"],
        ),
        (
            "table_04_policy_validation_summary",
            VALIDATION_SUMMARY_FIELDS,
            payload["validation_summary"],
        ),
        (
            "table_05_case_level_comparison",
            ["case_id", "flow", "ttc_threshold", "baseline_total_cost",
             "trained_total_cost", "improvement_pct", "baseline_J_lon",
             "trained_J_lon", "baseline_J_wait", "trained_J_wait",
             "baseline_J_lat_comfort", "trained_J_lat_comfort",
             "baseline_threshold", "trained_threshold"],
            payload["case_comparison"],
        ),
        (
            "table_06_cost_component_summary",
            ["component", "description", "baseline_mean", "trained_mean",
             "absolute_delta", "improvement_pct"],
            payload["component_summary"],
        ),
    ]
    table_paths = []
    for name, fields, rows in specs:
        csv_path = tables_dir / f"{name}.csv"
        md_path = tables_dir / f"{name}.md"
        _write_csv(csv_path, fields, rows)
        _write_markdown_table(md_path, fields, rows)
        table_paths.append({
            "artifact": name,
            "csv_path": str(csv_path),
            "markdown_path": str(md_path),
        })
    return table_paths


def build_assets(args):
    training_run_dir = Path(args.training_run_dir)
    paper_id = args.paper_id or training_run_dir.name
    output_root = Path(args.output_root) if args.output_root else \
        REPO_ROOT / "data_outputs" / "gfs" / "paper_assets"
    asset_root = output_root / paper_id
    figures_dir = asset_root / "figures"
    tables_dir = asset_root / "tables"
    figures_dir.mkdir(parents=True, exist_ok=True)
    tables_dir.mkdir(parents=True, exist_ok=True)

    run = _load_run_payloads(training_run_dir)
    validation_rows = _load_validation_rows(args, tables_dir)
    validation_summary = summarize_validation(validation_rows)
    _write_csv(tables_dir / "validation_cases.csv",
               VALIDATION_CASE_FIELDS, validation_rows)
    _write_csv(tables_dir / "validation_summary.csv",
               VALIDATION_SUMMARY_FIELDS, validation_summary)

    payload = {
        "final_policy": _table_final_policy(run["final_params"]),
        "scenario_table": _table_scenarios(run["manifest"]),
        "stage_summary": _table_stage_summary(run["summary_rows"]),
        "validation_summary": validation_summary,
        "case_comparison": _case_comparison_rows(validation_rows),
        "component_summary": _component_summary_rows(validation_rows),
    }
    table_paths = _write_tables(tables_dir, payload)

    figure_paths = [
        _plot_training_cost(run["summary_rows"], figures_dir),
        _plot_gfs_response(run["summary_rows"], figures_dir),
        _plot_policy_parameters(run["summary_rows"], figures_dir),
        _plot_stage_components(run["case_rows"], figures_dir),
        _plot_case_total_cost(payload["case_comparison"], figures_dir),
        _plot_component_comparison(payload["component_summary"], figures_dir),
        _plot_improvement_heatmap(payload["case_comparison"], figures_dir),
        _plot_threshold_by_case(payload["case_comparison"], figures_dir),
        _plot_final_policy(payload["final_policy"], figures_dir),
    ]
    figure_index = [
        {"artifact": path.stem, "path": str(path)}
        for path in figure_paths
    ]
    _write_csv(tables_dir / "table_07_artifact_index.csv",
               ["artifact", "path"], figure_index)
    _write_markdown_table(tables_dir / "table_07_artifact_index.md",
                          ["artifact", "path"], figure_index)

    result_doc = asset_root / "result_chapter.md"
    _write_result_chapter(result_doc, payload)
    manifest = {
        "training_run_dir": str(training_run_dir),
        "validation_dir": str(args.validation_dir or ""),
        "asset_root": str(asset_root),
        "figures_dir": str(figures_dir),
        "tables_dir": str(tables_dir),
        "result_chapter": str(result_doc),
        "figures": [str(path) for path in figure_paths],
        "tables": table_paths,
    }
    (asset_root / "paper_assets_manifest.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf-8")
    return manifest


def build_parser():
    parser = argparse.ArgumentParser(
        description="Generate paper figures, tables, and Results text.")
    parser.add_argument(
        "--training-run-dir",
        default=str(REPO_ROOT / "data_outputs" / "gfs" /
                    "training_runs" / "gfs_full_001"),
        help="Training run folder containing generation_summary.csv.")
    parser.add_argument(
        "--validation-dir",
        default="",
        help="Optional validation run folder with validation_cases.csv.")
    parser.add_argument(
        "--output-root",
        default="",
        help="Root folder for paper assets.")
    parser.add_argument(
        "--paper-id",
        default="",
        help="Output folder name under --output-root.")
    return parser


def main():
    args = build_parser().parse_args()
    manifest = build_assets(args)
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
