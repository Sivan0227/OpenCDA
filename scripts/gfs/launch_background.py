"""Launch long-running GFS scripts in a detached Windows-friendly process."""

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OPEN_CDA_PYTHON = Path(
    r"C:\Users\pc\anaconda3\envs\opencda\python.exe")


def _default_python_exe():
    if DEFAULT_OPEN_CDA_PYTHON.exists():
        return str(DEFAULT_OPEN_CDA_PYTHON)
    return sys.executable


def build_parser():
    parser = argparse.ArgumentParser(
        description="Launch a long-running GFS Python script in background.")
    parser.add_argument(
        "--python-exe",
        default=_default_python_exe(),
        help="Python executable used for the background process.")
    parser.add_argument(
        "--script",
        default=str(REPO_ROOT / "scripts" / "gfs" /
                    "compare_gfs_strategies.py"),
        help="Python script to launch.")
    parser.add_argument(
        "--cwd",
        default=str(REPO_ROOT),
        help="Working directory for the background process.")
    parser.add_argument(
        "--output-dir",
        required=True,
        help="Directory for launcher metadata and logs.")
    parser.add_argument(
        "--stdout",
        default="run_stdout.log",
        help="Stdout log filename inside --output-dir.")
    parser.add_argument(
        "--stderr",
        default="run_stderr.log",
        help="Stderr log filename inside --output-dir.")
    parser.add_argument(
        "--wait",
        action="store_true",
        help="Wait for the launched process and record its exit code.")
    parser.add_argument(
        "--",
        dest="script_args",
        nargs=argparse.REMAINDER,
        help="Arguments forwarded to the launched script.")
    return parser


def main():
    parser = build_parser()
    args, remainder = parser.parse_known_args()
    script_args = list(args.script_args or [])
    script_args.extend(remainder)
    if script_args and script_args[0] == "--":
        script_args = script_args[1:]

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    stdout_path = output_dir / args.stdout
    stderr_path = output_dir / args.stderr
    command = [args.python_exe, args.script] + script_args

    creationflags = 0
    if hasattr(subprocess, "CREATE_NO_WINDOW"):
        creationflags |= subprocess.CREATE_NO_WINDOW
    if hasattr(subprocess, "CREATE_NEW_PROCESS_GROUP"):
        creationflags |= subprocess.CREATE_NEW_PROCESS_GROUP

    stdout_file = stdout_path.open("w", encoding="utf-8")
    stderr_file = stderr_path.open("w", encoding="utf-8")
    process = subprocess.Popen(
        command,
        cwd=args.cwd,
        stdout=stdout_file,
        stderr=stderr_file,
        creationflags=creationflags)

    metadata = {
        "pid": process.pid,
        "command": command,
        "cwd": args.cwd,
        "stdout": str(stdout_path),
        "stderr": str(stderr_path),
        "started_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    if args.wait:
        metadata["returncode"] = process.wait()
        metadata["finished_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
        stdout_file.close()
        stderr_file.close()
    (output_dir / "background_process.json").write_text(
        json.dumps(metadata, indent=2), encoding="utf-8")
    print(json.dumps(metadata, indent=2))


if __name__ == "__main__":
    main()
