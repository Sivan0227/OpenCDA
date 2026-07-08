"""Merge comparison case CSVs and regenerate paper-ready figures."""

import argparse
import csv
import json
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


POLICY_RENAMES = {
    "baseline": "fixed_fsm_3p6",
}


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


def _dedupe_key(row):
    return (
        row.get("policy", ""),
        row.get("case_id", ""),
        row.get("flow", ""),
        row.get("ttc_threshold", ""),
        row.get("seed", ""),
    )


def _normalized_rows(csv_paths):
    rows_by_key = {}
    for csv_path in csv_paths:
        for row in _read_csv(csv_path):
            policy = POLICY_RENAMES.get(row.get("policy", ""), row.get("policy", ""))
            row["policy"] = policy
            if policy == "fixed_fsm_3p6":
                row["individual_id"] = "fixed_fsm_3p6"
            rows_by_key[_dedupe_key(row)] = row
    return [rows_by_key[key] for key in sorted(rows_by_key)]


def build_parser():
    parser = argparse.ArgumentParser(
        description="Merge GFS comparison CSVs and plot combined artifacts.")
    parser.add_argument(
        "--case-csv",
        action="append",
        required=True,
        help="Input comparison/validation case CSV. Can be passed multiple times.")
    parser.add_argument(
        "--output-dir",
        required=True,
        help="Unified comparison output directory.")
    parser.add_argument(
        "--languages",
        default="en,zh",
        help="Comma-separated language list for figures.")
    return parser


def main():
    args = build_parser().parse_args()
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    case_csv = output_dir / "comparison_cases.csv"
    summary_csv = output_dir / "comparison_summary.csv"
    languages = tuple(item.strip() for item in args.languages.split(",") if item.strip())

    rows = _normalized_rows([Path(path) for path in args.case_csv])
    _write_csv(case_csv, VALIDATION_CASE_FIELDS, rows)
    _write_csv(summary_csv, VALIDATION_SUMMARY_FIELDS,
               summarize_strategy_rows(rows))
    figures = plot_comparison_artifacts(
        case_csv,
        output_dir / "figures",
        languages=languages)

    manifest = {
        "case_csv": str(case_csv),
        "summary_csv": str(summary_csv),
        "input_csvs": args.case_csv,
        "figures": figures,
    }
    (output_dir / "comparison_manifest.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf-8")
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
