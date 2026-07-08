"""Plot training curves for GFS optimization."""

import csv
from pathlib import Path


def _read_float(row, key):
    value = row.get(key, "")
    if value in ("", None):
        return None
    return float(value)


def plot_training_curves(summary_csv, case_csv, output_dir):
    """Generate the standard GFS training effect curves."""

    import matplotlib.pyplot as plt

    summary_csv = Path(summary_csv)
    case_csv = Path(case_csv)
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    summaries = []
    if summary_csv.exists():
        with open(summary_csv, "r", newline="", encoding="utf-8") as csv_file:
            summaries = list(csv.DictReader(csv_file))

    cases = []
    if case_csv.exists():
        with open(case_csv, "r", newline="", encoding="utf-8") as csv_file:
            cases = list(csv.DictReader(csv_file))

    if summaries:
        xs = list(range(len(summaries)))
        best_cost = [_read_float(row, "best_cost") for row in summaries]
        mean_cost = [_read_float(row, "mean_cost") for row in summaries]
        plt.figure()
        plt.plot(xs, best_cost, label="best train cost")
        plt.plot(xs, mean_cost, label="mean train cost")
        plt.xlabel("generation step")
        plt.ylabel("cost")
        plt.legend()
        plt.tight_layout()
        plt.savefig(output_dir / "training_cost_curve.png")
        plt.close()

        threshold = [_read_float(row, "mean_gfs_threshold")
                     for row in summaries]
        output = [_read_float(row, "mean_gfs_output") for row in summaries]
        plt.figure()
        plt.plot(xs, threshold, label="mean threshold")
        plt.plot(xs, output, label="mean normalized output")
        plt.xlabel("generation step")
        plt.ylabel("GFS output")
        plt.legend()
        plt.tight_layout()
        plt.savefig(output_dir / "gfs_output_curve.png")
        plt.close()

    if cases:
        cost_keys = ["J_lon", "J_wait", "J_lat_comfort"]
        plt.figure()
        for key in cost_keys:
            values = [_read_float(row, key) for row in cases]
            values = [value for value in values if value is not None]
            if values:
                plt.plot(range(len(values)), values, label=key)
        plt.xlabel("case evaluation")
        plt.ylabel("cost component")
        plt.legend()
        plt.tight_layout()
        plt.savefig(output_dir / "cost_components_curve.png")
        plt.close()

    return [
        output_dir / "training_cost_curve.png",
        output_dir / "gfs_output_curve.png",
        output_dir / "cost_components_curve.png",
    ]
