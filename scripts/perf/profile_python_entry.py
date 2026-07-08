"""Run a Python entry script under cProfile and export top hot functions.

Example:
    python scripts/perf/profile_python_entry.py --run-id town06_20fps -- \
        opencda.py -t platoon_split_town06_cosim -v 0.9.12
"""

import argparse
import cProfile
import csv
import json
import pstats
import runpy
import sys
import time
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]


def _stats_rows(stats, limit):
    rows = []
    repo_root = str(REPO_ROOT.resolve()).lower()
    for key, value in stats.stats.items():
        filename, line, func_name = key
        primitive_calls, total_calls, total_time, cumulative_time, _ = value
        if filename.startswith("<") and filename.endswith(">"):
            continue
        try:
            resolved = str(Path(filename).resolve())
        except OSError:
            continue
        if not resolved.lower().startswith(repo_root):
            continue
        try:
            rel_file = str(Path(resolved).relative_to(REPO_ROOT))
        except ValueError:
            rel_file = resolved
        rows.append({
            "file": rel_file,
            "line": line,
            "function": func_name,
            "primitive_calls": primitive_calls,
            "total_calls": total_calls,
            "total_time_sec": total_time,
            "cumulative_time_sec": cumulative_time,
            "self_ms_per_call": (
                total_time / primitive_calls * 1000.0
                if primitive_calls else 0.0),
            "cum_ms_per_call": (
                cumulative_time / primitive_calls * 1000.0
                if primitive_calls else 0.0),
        })
    rows.sort(key=lambda row: row["cumulative_time_sec"], reverse=True)
    return rows[:limit]


def _write_outputs(output_dir, profiler, elapsed_sec, args, entry_args,
                   exception_text=""):
    output_dir.mkdir(parents=True, exist_ok=True)
    stats_path = output_dir / "profile.pstats"
    profiler.dump_stats(str(stats_path))

    stats = pstats.Stats(str(stats_path))
    rows = _stats_rows(stats, args.limit)

    csv_path = output_dir / "profile_top_cumulative.csv"
    fieldnames = [
        "file", "line", "function", "primitive_calls", "total_calls",
        "total_time_sec", "cumulative_time_sec", "self_ms_per_call",
        "cum_ms_per_call",
    ]
    with open(csv_path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)

    json_path = output_dir / "profile_summary.json"
    payload = {
        "elapsed_sec": elapsed_sec,
        "entry_args": entry_args,
        "exception": exception_text,
        "stats_path": str(stats_path),
        "csv_path": str(csv_path),
        "top_cumulative": rows,
    }
    json_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")

    txt_path = output_dir / "profile_top_cumulative.txt"
    with open(txt_path, "w", encoding="utf-8") as text_file:
        text_file.write(f"elapsed_sec={elapsed_sec:.6f}\n")
        if exception_text:
            text_file.write(f"exception={exception_text}\n")
        text_file.write("Top repository functions by cumulative time:\n")
        for index, row in enumerate(rows, 1):
            text_file.write(
                f"{index:03d} {row['cumulative_time_sec']:.6f}s "
                f"{row['primitive_calls']} calls "
                f"{row['file']}:{row['line']}:{row['function']}\n")

    return {
        "stats": stats_path,
        "csv": csv_path,
        "json": json_path,
        "txt": txt_path,
    }


def build_parser():
    parser = argparse.ArgumentParser(
        description="Profile a Python entry script and export OpenCDA hot paths.")
    parser.add_argument(
        "--output-dir",
        default="data_outputs/perf_profiles",
        help="Root directory for profile artifacts.")
    parser.add_argument("--run-id", default="")
    parser.add_argument(
        "--limit",
        type=int,
        default=200,
        help="Number of repository functions to export.")
    parser.add_argument(
        "entry",
        nargs=argparse.REMAINDER,
        help="Entry script and arguments after --, for example: -- opencda.py -t ...")
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    entry_args = list(args.entry)
    if entry_args and entry_args[0] == "--":
        entry_args = entry_args[1:]
    if not entry_args:
        raise SystemExit("Provide an entry script after --")

    entry_script = Path(entry_args[0])
    if not entry_script.is_absolute():
        entry_script = REPO_ROOT / entry_script
    if not entry_script.exists():
        raise SystemExit(f"Entry script not found: {entry_script}")

    output_root = Path(args.output_dir)
    if not output_root.is_absolute():
        output_root = REPO_ROOT / output_root
    run_id = args.run_id or time.strftime("%Y%m%d_%H%M%S")
    output_dir = output_root / run_id

    old_argv = sys.argv[:]
    profiler = cProfile.Profile()
    start = time.perf_counter()
    exception_text = ""
    try:
        sys.argv = [str(entry_script)] + entry_args[1:]
        profiler.enable()
        runpy.run_path(str(entry_script), run_name="__main__")
    except BaseException as exc:
        exception_text = repr(exc)
        raise
    finally:
        profiler.disable()
        elapsed_sec = time.perf_counter() - start
        sys.argv = old_argv
        paths = _write_outputs(
            output_dir, profiler, elapsed_sec, args, entry_args,
            exception_text=exception_text)
        print(json.dumps({
            "output_dir": str(output_dir),
            "elapsed_sec": elapsed_sec,
            "exception": exception_text,
            "stats": str(paths["stats"]),
            "csv": str(paths["csv"]),
            "json": str(paths["json"]),
            "txt": str(paths["txt"]),
        }, indent=2))


if __name__ == "__main__":
    main()
