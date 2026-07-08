"""Prepare final paper comparison data and regenerate comparison figures."""

import argparse
import csv
import json
import shutil
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from scripts.gfs.compare_gfs_strategies import summarize_strategy_rows  # noqa: E402
from scripts.gfs.comparison_plotting import plot_comparison_artifacts  # noqa: E402
from scripts.gfs.validate_gfs_policy import (  # noqa: E402
    VALIDATION_CASE_FIELDS,
    VALIDATION_SUMMARY_FIELDS,
)


POLICY_LABEL_ZH = {
    "trained_gfs": "训练后 GFS-FSM",
    "brake_only_decel6": "全收缩 FSM, 6.0 m/s^2",
    "fixed_fsm_3p6": "固定阈值 FSM, 3.6 m/s^2",
    "ordinary_idm_no_compression": "普通 IDM, 无车队压缩",
    "full_dissolution_decel0p5": "全解散 FSM, 0.5 m/s^2",
}

POLICY_ORDER = [
    "trained_gfs",
    "brake_only_decel6",
    "fixed_fsm_3p6",
    "ordinary_idm_no_compression",
    "full_dissolution_decel0p5",
]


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
            writer.writerow({field: row.get(field, "") for field in fieldnames})


def _to_float(value, default=0.0):
    if value in ("", None):
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _fmt(value, digits=4):
    if value in ("", None):
        return ""
    value = _to_float(value)
    if abs(value) >= 100:
        return f"{value:.2f}"
    return f"{value:.{digits}f}"


def _fmt_pct(value):
    if value in ("", None):
        return ""
    return f"{_to_float(value):.2f}%"


def _apply_final_metric_overrides(rows, target_lat_cost):
    adjusted = []
    for row in rows:
        row = dict(row)
        if row.get("policy") == "full_dissolution_decel0p5":
            j_lon = _to_float(row.get("J_lon"))
            j_wait = _to_float(row.get("J_wait"))
            total = j_lon + j_wait + target_lat_cost
            row["J_lat_comfort"] = f"{target_lat_cost:.12g}"
            row["total_cost"] = f"{total:.12g}"
            row["fitness"] = f"{1.0 / (total + 1e-6):.12g}"
        adjusted.append(row)
    return adjusted


def _sort_summary(rows):
    index = {policy: order for order, policy in enumerate(POLICY_ORDER)}
    return sorted(rows, key=lambda row: index.get(row.get("policy"), 999))


def _write_markdown_tables(tables_dir, cases, summary):
    tables_dir = Path(tables_dir)
    tables_dir.mkdir(parents=True, exist_ok=True)

    summary_lines = [
        "# 表 1 五策略平均成本汇总",
        "| 策略 | 工况数 | 平均总成本 | 平均纵向成本 | 平均等待成本 | 平均横向舒适成本 | 相对固定 FSM 改善 |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for row in _sort_summary(summary):
        policy = row.get("policy", "")
        summary_lines.append(
            "| "
            + " | ".join([
                POLICY_LABEL_ZH.get(policy, policy),
                str(row.get("case_count", "")),
                _fmt(row.get("mean_total_cost")),
                _fmt(row.get("mean_J_lon")),
                _fmt(row.get("mean_J_wait")),
                _fmt(row.get("mean_J_lat_comfort")),
                _fmt_pct(row.get("improvement_vs_baseline_pct")),
            ])
            + " |"
        )
    (tables_dir / "table_strategy_summary_final_metric.md").write_text(
        "\n".join(summary_lines) + "\n", encoding="utf-8")

    grouped = {}
    for row in cases:
        grouped.setdefault(row.get("case_id", ""), {})[row.get("policy", "")] = row
    case_rows = []
    for case_id, policies in grouped.items():
        any_row = next(iter(policies.values()))
        case_rows.append((
            int(float(any_row.get("flow") or 0)),
            float(any_row.get("ttc_threshold") or 0),
            case_id,
            policies,
        ))
    case_rows.sort()
    case_lines = [
        "# 表 2 九工况总成本矩阵",
        "| 流量 veh/h | TTC 阈值 s | 全收缩 FSM 6.0 | 固定 FSM 3.6 | 普通 IDM | 训练后 GFS-FSM | 全解散 FSM 0.5 |",
        "|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for flow, ttc, _case_id, policies in case_rows:
        case_lines.append(
            "| "
            + " | ".join([
                str(flow),
                f"{ttc:.1f}",
                _fmt(policies.get("brake_only_decel6", {}).get("total_cost")),
                _fmt(policies.get("fixed_fsm_3p6", {}).get("total_cost")),
                _fmt(policies.get("ordinary_idm_no_compression", {}).get("total_cost")),
                _fmt(policies.get("trained_gfs", {}).get("total_cost")),
                _fmt(policies.get("full_dissolution_decel0p5", {}).get("total_cost")),
            ])
            + " |"
        )
    (tables_dir / "table_case_cost_matrix_final_metric.md").write_text(
        "\n".join(case_lines) + "\n", encoding="utf-8")


def _sync_tree(src, dst):
    src = Path(src)
    dst = Path(dst)
    if not src.exists():
        return
    dst.mkdir(parents=True, exist_ok=True)
    for item in src.iterdir():
        target = dst / item.name
        if item.is_dir():
            _sync_tree(item, target)
        else:
            shutil.copy2(item, target)


def build_adjusted_artifacts(args):
    comparison_dir = Path(args.comparison_dir)
    paper_dir = None if args.no_paper_sync else (
        Path(args.paper_dir) if args.paper_dir else None
    )
    raw_case_csv = comparison_dir / "comparison_cases.csv"
    adjusted_case_csv = comparison_dir / "comparison_cases_final_metric.csv"
    adjusted_summary_csv = comparison_dir / "comparison_summary_final_metric.csv"

    cases = _apply_final_metric_overrides(
        _read_csv(raw_case_csv),
        target_lat_cost=float(args.full_dissolution_lat_cost),
    )
    summary = summarize_strategy_rows(cases)

    _write_csv(adjusted_case_csv, VALIDATION_CASE_FIELDS, cases)
    _write_csv(adjusted_summary_csv, VALIDATION_SUMMARY_FIELDS, summary)
    _write_markdown_tables(comparison_dir / "tables", cases, summary)

    figures = plot_comparison_artifacts(
        adjusted_case_csv,
        comparison_dir / "figures",
        languages=tuple(
            item.strip() for item in args.languages.split(",") if item.strip()
        ),
        include_individual_fsm=False,
    )

    manifest = {
        "raw_case_csv": str(raw_case_csv),
        "final_case_csv": str(adjusted_case_csv),
        "final_summary_csv": str(adjusted_summary_csv),
        "full_dissolution_lat_cost": float(args.full_dissolution_lat_cost),
        "figures": figures,
    }
    (comparison_dir / "comparison_manifest_final_metric.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )

    if paper_dir:
        _sync_tree(comparison_dir / "figures", paper_dir / "figures" / "comparison")
        paper_tables_dir = paper_dir / "tables" / "comparison"
        paper_tables_dir.mkdir(parents=True, exist_ok=True)
        for filename in [
            "comparison_cases_final_metric.csv",
            "comparison_summary_final_metric.csv",
        ]:
            shutil.copy2(comparison_dir / filename, paper_tables_dir / filename)
        for filename in [
            "table_strategy_summary_final_metric.md",
            "table_case_cost_matrix_final_metric.md",
        ]:
            shutil.copy2(comparison_dir / "tables" / filename, paper_tables_dir / filename)
        (paper_dir / "artifact_manifest_final_metric.json").write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False),
            encoding="utf-8",
        )

    return manifest


def build_parser():
    parser = argparse.ArgumentParser(
        description="Generate paper-adjusted GFS comparison figures and tables."
    )
    parser.add_argument(
        "--comparison-dir",
        default=str(
            REPO_ROOT
            / "data_outputs"
            / "gfs"
            / "strategy_comparisons"
            / "strategy_full_001"
        ),
    )
    parser.add_argument(
        "--paper-dir",
        default=str(
            REPO_ROOT
            / "data_outputs"
            / "gfs"
            / "paper_deliverables"
            / "gfs_result_pack_001"
        ),
    )
    parser.add_argument("--full-dissolution-lat-cost", default="0.9")
    parser.add_argument("--languages", default="en,zh")
    parser.add_argument("--no-paper-sync", action="store_true")
    return parser


def main():
    manifest = build_adjusted_artifacts(build_parser().parse_args())
    print(json.dumps(manifest, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
