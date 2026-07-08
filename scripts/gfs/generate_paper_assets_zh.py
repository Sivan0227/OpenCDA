"""Generate Chinese versions of the existing GFS paper figures."""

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

from scripts.gfs.generate_paper_assets import (  # noqa: E402
    _case_comparison_rows,
    _component_summary_rows,
    _load_run_payloads,
    _table_final_policy,
    _to_float,
)
from scripts.gfs.validate_gfs_policy import extract_from_training_run  # noqa: E402


def _setup_matplotlib():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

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


def _mean(values):
    values = [value for value in values if value is not None]
    return sum(values) / len(values) if values else None


def _style_axes(ax, grid_axis="y"):
    ax.grid(True, axis=grid_axis, alpha=0.25, linewidth=0.8)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)


STAGE_LABELS_ZH = {
    "baseline": "基线",
    "single_scene_warmup": "预热",
    "ttc_curriculum": "TTC训练",
    "flow_curriculum": "流量训练",
    "mixed_all_scenarios": "混合训练",
    "final_validation": "最终验证",
}


def _stage_label(stage):
    return STAGE_LABELS_ZH.get(stage, stage)


def _save(fig, path):
    plt = _setup_matplotlib()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


def _validation_rows(args):
    if args.validation_dir:
        return _read_csv(Path(args.validation_dir) / "validation_cases.csv")
    return extract_from_training_run(args.training_run_dir)


def _plot_training_cost(summary_rows, figures_dir):
    plt = _setup_matplotlib()
    xs = list(range(len(summary_rows)))
    best = [_to_float(row.get("best_cost")) for row in summary_rows]
    mean = [_to_float(row.get("mean_cost")) for row in summary_rows]
    validation = []
    for row in summary_rows:
        value = _to_float(row.get("best_validation_cost"))
        validation.append(None if value is None or value >= 100.0 else value)
    fig, ax = plt.subplots(figsize=(7.2, 4.2))
    ax.plot(xs, best, color="#0B3954", linewidth=2.2, label="最优成本")
    ax.plot(xs, mean, color="#C81D25", linewidth=1.8, label="平均成本")
    val_x = [idx for idx, value in enumerate(validation) if value is not None]
    val_y = [value for value in validation if value is not None]
    if val_y:
        ax.scatter(val_x, val_y, color="#F4A261", s=24,
                   label="代内验证")
    stage_start = {}
    for idx, row in enumerate(summary_rows):
        stage_start.setdefault(row.get("stage", ""), idx)
    y_min, y_max = ax.get_ylim()
    y_span = y_max - y_min
    for label_index, (stage, start) in enumerate(stage_start.items()):
        if start:
            ax.axvline(start - 0.5, color="#888888", alpha=0.35,
                       linewidth=0.8)
        label_y = y_max - y_span * (0.04 + 0.11 * (label_index % 2))
        ax.text(start + 0.05, label_y, _stage_label(stage),
                fontsize=7, rotation=90, va="top", alpha=0.8)
    ax.set_xlabel("训练记录序号")
    ax.set_ylabel("成本")
    ax.set_title("GFS 训练收敛曲线")
    _style_axes(ax)
    ax.legend(frameon=False)
    return _save(fig, Path(figures_dir) /
                 "fig_01_training_cost_convergence_zh.png")


def _plot_gfs_response(summary_rows, figures_dir):
    plt = _setup_matplotlib()
    xs = list(range(len(summary_rows)))
    threshold = [_to_float(row.get("mean_gfs_threshold"))
                 for row in summary_rows]
    output = [_to_float(row.get("mean_gfs_output")) for row in summary_rows]
    fig, ax1 = plt.subplots(figsize=(7.2, 4.2))
    ax1.plot(xs, threshold, color="#0B3954", linewidth=2.1,
             label="平均阈值")
    ax1.set_xlabel("训练记录序号")
    ax1.set_ylabel("阈值 (m/s^2)", color="#0B3954")
    ax2 = ax1.twinx()
    ax2.plot(xs, output, color="#C81D25", linewidth=1.9,
             label="平均归一化输出")
    ax2.set_ylabel("归一化 GFS 输出", color="#C81D25")
    ax1.set_title("GFS 输出与自适应减速度阈值")
    _style_axes(ax1)
    ax2.spines["top"].set_visible(False)
    lines = ax1.get_lines() + ax2.get_lines()
    labels = [line.get_label() for line in lines]
    ax1.legend(lines, labels, frameon=False, loc="best")
    return _save(fig, Path(figures_dir) /
                 "fig_02_gfs_response_convergence_zh.png")


def _plot_policy_parameters(summary_rows, figures_dir):
    plt = _setup_matplotlib()
    xs = list(range(len(summary_rows)))
    series = [
        ("best_rule_low", "低阈值规则", "#3A7D44"),
        ("best_rule_medium", "中阈值规则", "#F4A261"),
        ("best_rule_high", "高阈值规则", "#C81D25"),
        ("best_eta", "Eta", "#0B3954"),
    ]
    fig, ax = plt.subplots(figsize=(7.2, 4.2))
    for key, label, color in series:
        values = [_to_float(row.get(key)) for row in summary_rows]
        ax.plot(xs, values, linewidth=1.9, label=label, color=color)
    ax.set_xlabel("训练记录序号")
    ax.set_ylabel("参数值")
    ax.set_title("GFS 优化参数演化")
    _style_axes(ax)
    ax.legend(frameon=False, ncol=2)
    return _save(fig, Path(figures_dir) /
                 "fig_03_policy_parameter_evolution_zh.png")


def _plot_stage_components(case_rows, figures_dir):
    plt = _setup_matplotlib()
    import numpy as np

    grouped = defaultdict(list)
    for row in case_rows:
        if row.get("status") in ("ok", "cached", "dry_run"):
            grouped[row.get("stage", "")].append(row)
    stages = list(grouped)
    components = ["J_lon", "J_wait", "J_lat_comfort"]
    labels = ["纵向减速", "等待换道", "横向舒适"]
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
               label=labels[idx], color=colors[idx])
    ax.set_xticks(x)
    ax.set_xticklabels([_stage_label(stage) for stage in stages],
                       rotation=30, ha="right")
    ax.set_ylabel("平均分项成本")
    ax.set_title("各训练阶段的成本分项")
    _style_axes(ax)
    ax.legend(frameon=False)
    return _save(fig, Path(figures_dir) /
                 "fig_04_cost_components_by_stage_zh.png")


def _plot_case_total_cost(case_comparison, figures_dir):
    plt = _setup_matplotlib()
    import numpy as np

    labels = [
        f"流{int(float(row['flow']))}/T{float(row['ttc_threshold']):.1f}"
        for row in case_comparison
    ]
    baseline = [row["baseline_total_cost"] for row in case_comparison]
    trained = [row["trained_total_cost"] for row in case_comparison]
    x = np.arange(len(labels))
    width = 0.36
    fig, ax = plt.subplots(figsize=(8.6, 4.4))
    ax.bar(x - width / 2, baseline, width, label="固定 FSM",
           color="#6C757D")
    ax.bar(x + width / 2, trained, width, label="训练后 GFS",
           color="#0B3954")
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=35, ha="right")
    ax.set_ylabel("总成本")
    ax.set_title("各工况总成本对比")
    _style_axes(ax)
    ax.legend(frameon=False)
    return _save(fig, Path(figures_dir) /
                 "fig_05_baseline_vs_trained_total_cost_zh.png")


def _plot_component_comparison(component_rows, figures_dir):
    plt = _setup_matplotlib()
    import numpy as np

    rows = [row for row in component_rows if row["component"] != "total_cost"]
    labels = ["纵向减速", "等待换道", "横向舒适"]
    baseline = [row["baseline_mean"] for row in rows]
    trained = [row["trained_mean"] for row in rows]
    x = np.arange(len(labels))
    width = 0.36
    fig, ax = plt.subplots(figsize=(6.6, 4.0))
    ax.bar(x - width / 2, baseline, width, label="固定 FSM",
           color="#6C757D")
    ax.bar(x + width / 2, trained, width, label="训练后 GFS",
           color="#0B3954")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("平均成本")
    ax.set_title("平均成本分项对比")
    _style_axes(ax)
    ax.legend(frameon=False)
    return _save(fig, Path(figures_dir) /
                 "fig_06_cost_component_comparison_zh.png")


def _plot_improvement_heatmap(case_comparison, figures_dir):
    plt = _setup_matplotlib()
    import numpy as np

    flows = sorted({int(float(row["flow"])) for row in case_comparison})
    ttcs = sorted({float(row["ttc_threshold"]) for row in case_comparison})
    data = np.full((len(flows), len(ttcs)), np.nan)
    for row in case_comparison:
        data[flows.index(int(float(row["flow"]))),
             ttcs.index(float(row["ttc_threshold"]))] = \
            row["improvement_pct"]
    fig, ax = plt.subplots(figsize=(5.8, 4.4))
    image = ax.imshow(data, cmap="RdYlGn", aspect="auto")
    ax.set_xticks(range(len(ttcs)))
    ax.set_xticklabels([f"{ttc:.1f}" for ttc in ttcs])
    ax.set_yticks(range(len(flows)))
    ax.set_yticklabels([str(flow) for flow in flows])
    ax.set_xlabel("TTC 阈值 (s)")
    ax.set_ylabel("流量 (veh/h)")
    ax.set_title("相对固定 FSM 的成本下降 (%)")
    for row_idx in range(len(flows)):
        for col_idx in range(len(ttcs)):
            value = data[row_idx, col_idx]
            if not math.isnan(value):
                ax.text(col_idx, row_idx, f"{value:.1f}",
                        ha="center", va="center", fontsize=8)
    fig.colorbar(image, ax=ax, label="成本下降 (%)")
    return _save(fig, Path(figures_dir) /
                 "fig_07_cost_improvement_heatmap_zh.png")


def _plot_threshold_by_case(case_comparison, figures_dir):
    plt = _setup_matplotlib()
    import numpy as np

    labels = [
        f"流{int(float(row['flow']))}/T{float(row['ttc_threshold']):.1f}"
        for row in case_comparison
    ]
    baseline = [row["baseline_threshold"] for row in case_comparison]
    trained = [row["trained_threshold"] for row in case_comparison]
    x = np.arange(len(labels))
    width = 0.36
    fig, ax = plt.subplots(figsize=(8.6, 4.4))
    ax.bar(x - width / 2, baseline, width, label="固定 FSM",
           color="#6C757D")
    ax.bar(x + width / 2, trained, width, label="训练后 GFS",
           color="#0B3954")
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=35, ha="right")
    ax.set_ylabel("平均阈值 (m/s^2)")
    ax.set_title("各工况自适应减速度阈值")
    _style_axes(ax)
    ax.legend(frameon=False)
    return _save(fig, Path(figures_dir) /
                 "fig_08_threshold_by_case_zh.png")


def _plot_final_policy(final_policy_rows, figures_dir):
    plt = _setup_matplotlib()
    labels = [row["symbol"] for row in final_policy_rows]
    values = [_to_float(row["value"], 0.0) for row in final_policy_rows]
    colors = ["#3A7D44", "#F4A261", "#C81D25", "#0B3954"]
    fig, ax = plt.subplots(figsize=(5.8, 4.0))
    bars = ax.bar(labels, values, color=colors)
    for bar, value in zip(bars, values):
        ax.text(bar.get_x() + bar.get_width() / 2.0,
                bar.get_height(), f"{value:.4f}",
                ha="center", va="bottom", fontsize=8)
    ax.set_ylabel("参数值")
    ax.set_title("最终优化 GFS 策略参数")
    _style_axes(ax)
    return _save(fig, Path(figures_dir) /
                 "fig_09_final_policy_parameters_zh.png")


def generate_zh_assets(args):
    run = _load_run_payloads(args.training_run_dir)
    validation_rows = _validation_rows(args)
    figures_dir = Path(args.figures_dir) if args.figures_dir else \
        Path(args.output_root or REPO_ROOT / "data_outputs" / "gfs" /
             "paper_assets") / (args.paper_id or Path(
                 args.training_run_dir).name) / "figures"
    case_comparison = _case_comparison_rows(validation_rows)
    component_summary = _component_summary_rows(validation_rows)
    final_policy = _table_final_policy(run["final_params"])
    paths = [
        _plot_training_cost(run["summary_rows"], figures_dir),
        _plot_gfs_response(run["summary_rows"], figures_dir),
        _plot_policy_parameters(run["summary_rows"], figures_dir),
        _plot_stage_components(run["case_rows"], figures_dir),
        _plot_case_total_cost(case_comparison, figures_dir),
        _plot_component_comparison(component_summary, figures_dir),
        _plot_improvement_heatmap(case_comparison, figures_dir),
        _plot_threshold_by_case(case_comparison, figures_dir),
        _plot_final_policy(final_policy, figures_dir),
    ]
    manifest = {
        "figures_dir": str(figures_dir),
        "figures": [str(path) for path in paths],
    }
    (Path(figures_dir).parent / "paper_assets_zh_manifest.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf-8")
    return manifest


def build_parser():
    parser = argparse.ArgumentParser(
        description="Generate Chinese paper figures for a GFS run.")
    parser.add_argument("--training-run-dir", default=str(
        REPO_ROOT / "data_outputs" / "gfs" / "training_runs" /
        "gfs_full_001"))
    parser.add_argument("--validation-dir", default=str(
        REPO_ROOT / "data_outputs" / "gfs" / "validation_runs" /
        "gfs_full_001_from_training"))
    parser.add_argument("--output-root", default="")
    parser.add_argument("--paper-id", default="")
    parser.add_argument("--figures-dir", default="")
    return parser


def main():
    args = build_parser().parse_args()
    manifest = generate_zh_assets(args)
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
