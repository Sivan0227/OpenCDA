"""Run lightweight dynamic GFS/FSM verification without pytest or CARLA.

This script intentionally reuses the pure-logic tests in
``test.test_gfs_dynamic_fsm`` so the dynamic emergency-state paths can be
checked on machines that do not have the CARLA simulator Python package.
"""

import importlib
from pathlib import Path
import sys
import time


TEST_MODULE = "test.test_gfs_dynamic_fsm"
REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


def _iter_test_functions(module):
    for name in sorted(dir(module)):
        if not name.startswith("test_"):
            continue
        function = getattr(module, name)
        if callable(function):
            yield name, function


def main():
    module = importlib.import_module(TEST_MODULE)
    passed = 0
    start_time = time.perf_counter()
    for name, function in _iter_test_functions(module):
        case_start = time.perf_counter()
        try:
            function()
        except Exception as exc:
            elapsed_ms = (time.perf_counter() - case_start) * 1000.0
            print(f"FAIL {name} ({elapsed_ms:.2f} ms): {exc}")
            return 1
        elapsed_ms = (time.perf_counter() - case_start) * 1000.0
        print(f"PASS {name} ({elapsed_ms:.2f} ms)")
        passed += 1

    total_ms = (time.perf_counter() - start_time) * 1000.0
    print(f"dynamic FSM verification passed: {passed} checks, "
          f"{total_ms:.2f} ms total")
    return 0


if __name__ == "__main__":
    sys.exit(main())
