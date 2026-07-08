#!/usr/bin/env python3
"""Extract caller/callee call trees from cProfile pstats files."""

import argparse
import csv
import json
import pstats
from pathlib import Path


def _norm(path):
    return str(path).replace("\\", "/").lower()


def _find_root(stats, file_contains, function, line):
    matches = []
    file_contains = file_contains.lower().replace("\\", "/")
    for func in stats.stats:
        filename, lineno, name = func
        if function and name != function:
            continue
        if line is not None and lineno != line:
            continue
        if file_contains and file_contains not in _norm(filename):
            continue
        matches.append(func)
    if not matches:
        raise SystemExit(
            f"No root function matched file_contains={file_contains!r}, "
            f"function={function!r}, line={line!r}")
    if len(matches) > 1:
        candidates = "\n".join(f"{item}" for item in matches[:20])
        raise SystemExit(f"Multiple root functions matched:\n{candidates}")
    return matches[0]


def _callees(stats, caller):
    rows = []
    for func, data in stats.stats.items():
        callers = data[4]
        if caller not in callers:
            continue
        primitive_calls, total_calls, inline_time, cumulative_time = \
            callers[caller]
        rows.append({
            "func": func,
            "primitive_calls_from_parent": primitive_calls,
            "total_calls_from_parent": total_calls,
            "inline_time_from_parent_sec": inline_time,
            "cumulative_time_from_parent_sec": cumulative_time,
            "func_total_self_time_sec": data[2],
            "func_total_cumulative_time_sec": data[3],
        })
    rows.sort(
        key=lambda row: row["cumulative_time_from_parent_sec"],
        reverse=True)
    return rows


def _walk(stats, root, max_depth, min_cumulative_sec, max_children):
    output = []

    def visit(func, depth, path, inherited_cumulative):
        if depth > max_depth:
            return
        for row in _callees(stats, func)[:max_children]:
            cumulative = row["cumulative_time_from_parent_sec"]
            if cumulative < min_cumulative_sec:
                continue
            callee = row["func"]
            filename, line, function = callee
            item = {
                "depth": depth,
                "file": filename,
                "line": line,
                "function": function,
                "primitive_calls_from_parent":
                    row["primitive_calls_from_parent"],
                "total_calls_from_parent": row["total_calls_from_parent"],
                "inline_time_from_parent_sec":
                    row["inline_time_from_parent_sec"],
                "cumulative_time_from_parent_sec": cumulative,
                "func_total_self_time_sec": row["func_total_self_time_sec"],
                "func_total_cumulative_time_sec":
                    row["func_total_cumulative_time_sec"],
                "parent_path": " > ".join(
                    f"{item[2]}:{item[1]}" for item in path),
            }
            output.append(item)
            if callee not in path:
                visit(callee, depth + 1, path + [callee], cumulative)

    visit(root, 1, [root], stats.stats[root][3])
    return output


def _write_csv(path, rows):
    fieldnames = [
        "depth",
        "file",
        "line",
        "function",
        "primitive_calls_from_parent",
        "total_calls_from_parent",
        "inline_time_from_parent_sec",
        "cumulative_time_from_parent_sec",
        "func_total_self_time_sec",
        "func_total_cumulative_time_sec",
        "parent_path",
    ]
    with path.open("w", encoding="utf-8", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _write_markdown(path, root, root_stats, rows):
    root_file, root_line, root_function = root
    lines = [
        "# cProfile Call Tree",
        "",
        f"- root: `{root_file}:{root_line}:{root_function}`",
        f"- root primitive calls: `{root_stats[0]}`",
        f"- root total calls: `{root_stats[1]}`",
        f"- root self time: `{root_stats[2]:.3f}s`",
        f"- root cumulative time: `{root_stats[3]:.3f}s`",
        "",
        "| depth | callee | calls | self from parent | cumulative from parent |",
        "|---:|---|---:|---:|---:|",
    ]
    for row in rows:
        callee = f"{row['file']}:{row['line']}:{row['function']}"
        lines.append(
            f"| {row['depth']} | `{callee}` | "
            f"{row['primitive_calls_from_parent']} | "
            f"{row['inline_time_from_parent_sec']:.3f}s | "
            f"{row['cumulative_time_from_parent_sec']:.3f}s |")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(
        description="Extract a cProfile caller/callee tree.")
    parser.add_argument("pstats_path")
    parser.add_argument("--file-contains", required=True)
    parser.add_argument("--function", required=True)
    parser.add_argument("--line", type=int)
    parser.add_argument("--max-depth", type=int, default=2)
    parser.add_argument("--max-children", type=int, default=20)
    parser.add_argument("--min-cumulative-ms", type=float, default=10.0)
    parser.add_argument("--output-dir", default="")
    parser.add_argument("--name", default="")
    args = parser.parse_args()

    stats = pstats.Stats(args.pstats_path)
    root = _find_root(
        stats, args.file_contains, args.function, args.line)
    rows = _walk(
        stats,
        root,
        args.max_depth,
        args.min_cumulative_ms / 1000.0,
        args.max_children)

    output_dir = Path(args.output_dir) if args.output_dir else \
        Path(args.pstats_path).parent
    output_dir.mkdir(parents=True, exist_ok=True)
    stem = args.name or f"{args.function}_calltree"
    csv_path = output_dir / f"{stem}.csv"
    markdown_path = output_dir / f"{stem}.md"
    json_path = output_dir / f"{stem}.json"
    _write_csv(csv_path, rows)
    _write_markdown(markdown_path, root, stats.stats[root], rows)
    payload = {
        "root": {
            "file": root[0],
            "line": root[1],
            "function": root[2],
            "stats": {
                "primitive_calls": stats.stats[root][0],
                "total_calls": stats.stats[root][1],
                "self_time_sec": stats.stats[root][2],
                "cumulative_time_sec": stats.stats[root][3],
            },
        },
        "rows": rows,
    }
    json_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(json.dumps({
        "csv": str(csv_path),
        "markdown": str(markdown_path),
        "json": str(json_path),
        "row_count": len(rows),
    }, indent=2))


if __name__ == "__main__":
    main()
