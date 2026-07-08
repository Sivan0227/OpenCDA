"""CLI wrapper for plotting comparison trajectory artifacts."""

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from scripts.gfs.comparison_plotting import plot_comparison_artifacts


def build_parser():
    parser = argparse.ArgumentParser(
        description="Plot FSM grids and space-time trajectories.")
    parser.add_argument(
        "--case-csv",
        required=True,
        help="comparison_cases.csv or validation_cases.csv.")
    parser.add_argument(
        "--output-dir",
        required=True,
        help="Directory where figures are written.")
    parser.add_argument(
        "--languages",
        default="en,zh",
        help="Comma-separated language list, e.g. en,zh.")
    return parser


def main():
    args = build_parser().parse_args()
    languages = tuple(
        item.strip() for item in args.languages.split(",") if item.strip())
    paths = plot_comparison_artifacts(
        case_csv=Path(args.case_csv),
        output_dir=Path(args.output_dir),
        languages=languages)
    print(json.dumps({"figures": paths}, indent=2))


if __name__ == "__main__":
    main()
