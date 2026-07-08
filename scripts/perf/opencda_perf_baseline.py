"""Collect a local performance baseline for OpenCDA hot paths.

This script intentionally does not change simulator behavior.  It exercises
the current Python implementations with deterministic synthetic data so we can
separate pure-code hot spots from CARLA/SUMO runtime costs.
"""

import argparse
import ast
import csv
import io
import json
import math
import os
import platform
import random
import shutil
import statistics
import sys
import time
import types
from collections import defaultdict
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


def _install_carla_stub():
    """Install the minimal CARLA API needed by imported OpenCDA modules."""

    if "carla" in sys.modules:
        return

    carla = types.ModuleType("carla")

    class Location:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x = float(x)
            self.y = float(y)
            self.z = float(z)

        def distance(self, other):
            return math.sqrt(
                (self.x - other.x) ** 2 +
                (self.y - other.y) ** 2 +
                (self.z - other.z) ** 2)

        def __add__(self, other):
            return Location(
                self.x + getattr(other, "x", 0.0),
                self.y + getattr(other, "y", 0.0),
                self.z + getattr(other, "z", 0.0))

    class Rotation:
        def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
            self.pitch = float(pitch)
            self.yaw = float(yaw)
            self.roll = float(roll)

    class Transform:
        def __init__(self, location=None, rotation=None):
            self.location = location or Location()
            self.rotation = rotation or Rotation()

    class Color:
        def __init__(self, r=0, g=0, b=0, a=0):
            self.r = r
            self.g = g
            self.b = b
            self.a = a

    class _LaneChange:
        Left = "Left"
        Right = "Right"
        Both = "Both"

    class _LaneType:
        Driving = "Driving"

    carla.Location = Location
    carla.Rotation = Rotation
    carla.Transform = Transform
    carla.Color = Color
    carla.LaneChange = _LaneChange
    carla.LaneType = _LaneType
    sys.modules["carla"] = carla


_install_carla_stub()

from opencda.core.application.platooning.fsm import FSM
from opencda.core.application.platooning.gfs.config.constants import (
    GFSOutputRange,
)
from opencda.core.application.platooning.gfs.feature_extraction import (
    GFSEventSnapshot,
    GFSFeatureExtractor,
)
from opencda.core.application.platooning.gfs.policy import GFSRuntimePolicy
from opencda.core.application.platooning.gfs.training.fitness import (
    compute_episode_cost,
)
from opencda.core.application.platooning.gfs.training.results import (
    parse_case_artifact,
)
from opencda.core.plan.collision_check import CollisionChecker
from opencda.core.plan.spline import calc_spline_course
from opencda.scenario_testing.evaluations.evaluate_manager import (
    EvaluationManager,
)


class BenchmarkResult:
    def __init__(self, name, category, unit, iterations, samples,
                 calls_per_iteration=1, notes=""):
        self.name = name
        self.category = category
        self.unit = unit
        self.iterations = iterations
        self.samples = samples
        self.calls_per_iteration = calls_per_iteration
        self.notes = notes

    def to_dict(self):
        total_calls = max(self.iterations * self.calls_per_iteration, 1)
        per_call_samples = [value / total_calls for value in self.samples]
        return {
            "name": self.name,
            "category": self.category,
            "unit": self.unit,
            "iterations": self.iterations,
            "calls_per_iteration": self.calls_per_iteration,
            "samples": self.samples,
            "best_total_sec": min(self.samples),
            "mean_total_sec": statistics.mean(self.samples),
            "median_total_sec": statistics.median(self.samples),
            "best_per_call_ms": min(per_call_samples) * 1000.0,
            "mean_per_call_ms": statistics.mean(per_call_samples) * 1000.0,
            "median_per_call_ms": statistics.median(per_call_samples) * 1000.0,
            "notes": self.notes,
        }


class FakeExtent:
    def __init__(self, x=2.1, y=0.9, z=0.8):
        self.x = x
        self.y = y
        self.z = z


class FakeBoundingBox:
    def __init__(self):
        self.extent = FakeExtent()
        self.location = sys.modules["carla"].Location()


class FakeVehicle:
    def __init__(self, x, y, yaw=15.0, speed=0.0):
        self._location = sys.modules["carla"].Location(x, y, 0.0)
        self._yaw = yaw
        self.bounding_box = FakeBoundingBox()
        self._speed = speed

    def get_location(self):
        return self._location

    def get_bounding_box(self):
        return self.bounding_box

    def get_velocity(self):
        return types.SimpleNamespace(x=self._speed, y=0.0, z=0.0)


class FakeWaypoint:
    def __init__(self, location, yaw=15.0):
        carla = sys.modules["carla"]
        self.transform = carla.Transform(
            carla.Location(location.x, location.y, location.z),
            carla.Rotation(yaw=yaw))
        self.lane_id = 1
        self.section_id = 1
        self.lane_width = 3.5


class FakeMap:
    def get_waypoint(self, location):
        return FakeWaypoint(location, yaw=15.0)


def _measure(name, category, unit, func, iterations, repeats=5,
             calls_per_iteration=1, notes=""):
    samples = []
    func()
    for _ in range(repeats):
        start = time.perf_counter()
        for _ in range(iterations):
            func()
        samples.append(time.perf_counter() - start)
    return BenchmarkResult(
        name=name,
        category=category,
        unit=unit,
        iterations=iterations,
        samples=samples,
        calls_per_iteration=calls_per_iteration,
        notes=notes)


def _source_line(path, needle):
    full_path = REPO_ROOT / path
    try:
        for line_no, line in enumerate(
                full_path.read_text(encoding="utf-8").splitlines(), 1):
            if needle in line:
                return f"{path}:{line_no}"
    except OSError:
        pass
    return path


def _call_name(node):
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        base = _call_name(node.value)
        return f"{base}.{node.attr}" if base else node.attr
    if isinstance(node, ast.Call):
        return _call_name(node.func)
    return ""


class _FunctionHotspotVisitor(ast.NodeVisitor):
    """Collect static cost signals for one function body."""

    CARLA_API = {
        "get_location", "get_transform", "get_velocity", "get_control",
        "get_world", "get_actor", "apply_control", "get_actors",
        "get_acceleration", "get_bounding_box", "destroy", "tick",
    }
    MAP_API = {
        "get_waypoint", "get_topology", "next", "previous",
        "get_left_lane", "get_right_lane",
    }
    IO_CALLS = {
        "open", "write", "writelines", "writerow", "writerows",
        "read", "read_text", "write_text", "dump", "dumps", "load",
        "loads", "save_yaml", "imwrite", "write_point_cloud", "savefig",
        "to_csv",
    }
    WAIT_CALLS = {"sleep", "waitKey", "pause"}
    PROCESS_CALLS = {"subprocess.run", "subprocess.Popen", "taskkill"}
    ARRAY_MODULES = {"np", "numpy", "scipy", "spatial", "math"}
    HEAVY_MODULES = {"cv2", "o3d", "open3d", "plt", "matplotlib", "traci"}

    def __init__(self):
        self.loop_count = 0
        self.max_loop_depth = 0
        self.current_loop_depth = 0
        self.call_count = 0
        self.carla_api_calls = 0
        self.map_api_calls = 0
        self.array_calls = 0
        self.heavy_module_calls = 0
        self.io_calls = 0
        self.wait_calls = 0
        self.process_calls = 0
        self.print_calls = 0
        self.append_calls = 0
        self.comprehensions = 0
        self.exception_handlers = 0
        self.evidence = []

    def _record(self, label, call_name):
        if len(self.evidence) < 12:
            self.evidence.append(f"{label}:{call_name}")

    def visit_For(self, node):
        self.loop_count += 1
        self.current_loop_depth += 1
        self.max_loop_depth = max(self.max_loop_depth, self.current_loop_depth)
        self.generic_visit(node)
        self.current_loop_depth -= 1

    def visit_While(self, node):
        self.loop_count += 1
        self.current_loop_depth += 1
        self.max_loop_depth = max(self.max_loop_depth, self.current_loop_depth)
        self.generic_visit(node)
        self.current_loop_depth -= 1

    def visit_ListComp(self, node):
        self.comprehensions += 1
        self.generic_visit(node)

    def visit_SetComp(self, node):
        self.comprehensions += 1
        self.generic_visit(node)

    def visit_DictComp(self, node):
        self.comprehensions += 1
        self.generic_visit(node)

    def visit_GeneratorExp(self, node):
        self.comprehensions += 1
        self.generic_visit(node)

    def visit_ExceptHandler(self, node):
        self.exception_handlers += 1
        self.generic_visit(node)

    def visit_Call(self, node):
        self.call_count += 1
        name = _call_name(node.func)
        attr = name.rsplit(".", 1)[-1] if name else ""
        root = name.split(".", 1)[0] if name else ""

        if attr in self.CARLA_API:
            self.carla_api_calls += 1
            self._record("carla", name)
        if attr in self.MAP_API:
            self.map_api_calls += 1
            self._record("map", name)
        if root in self.ARRAY_MODULES or name.startswith("np."):
            self.array_calls += 1
            self._record("array", name)
        if root in self.HEAVY_MODULES:
            self.heavy_module_calls += 1
            self._record("heavy", name)
        if attr in self.IO_CALLS or name in self.IO_CALLS:
            self.io_calls += 1
            self._record("io", name)
        if attr in self.WAIT_CALLS or name in self.WAIT_CALLS:
            self.wait_calls += 1
            self._record("wait", name)
        if name in self.PROCESS_CALLS:
            self.process_calls += 1
            self._record("process", name)
        if name == "print":
            self.print_calls += 1
            self._record("print", name)
        if attr == "append":
            self.append_calls += 1
            self._record("append", name)

        self.generic_visit(node)

    def score(self, line_count):
        score = 0
        score += self.loop_count * 6
        score += max(0, self.max_loop_depth - 1) * 12
        score += self.carla_api_calls * 5
        score += self.map_api_calls * 6
        score += self.array_calls * 3
        score += self.heavy_module_calls * 5
        score += self.io_calls * 7
        score += self.wait_calls * 8
        score += self.process_calls * 10
        score += self.print_calls * 8
        score += min(self.append_calls, 30) * 2
        score += self.comprehensions * 2
        score += min(self.call_count, 80) * 0.35
        score += min(max(line_count - 40, 0), 200) * 0.1
        return round(score, 3)

    def categories(self):
        categories = []
        if self.carla_api_calls:
            categories.append("carla_api")
        if self.map_api_calls:
            categories.append("map_api")
        if self.array_calls:
            categories.append("numeric")
        if self.heavy_module_calls:
            categories.append("heavy_library")
        if self.io_calls:
            categories.append("io")
        if self.wait_calls:
            categories.append("wait_or_ui")
        if self.process_calls:
            categories.append("process")
        if self.print_calls:
            categories.append("console")
        if self.append_calls:
            categories.append("collection_append")
        if self.loop_count:
            categories.append("loop")
        return ",".join(categories)


class _ModuleHotspotVisitor(ast.NodeVisitor):
    def __init__(self, path):
        self.path = path
        self.rows = []
        self.scope = []

    def visit_ClassDef(self, node):
        self.scope.append(node.name)
        for child in node.body:
            self.visit(child)
        self.scope.pop()

    def visit_FunctionDef(self, node):
        self._record_function(node)

    def visit_AsyncFunctionDef(self, node):
        self._record_function(node)

    def _record_function(self, node):
        visitor = _FunctionHotspotVisitor()
        for child in node.body:
            visitor.visit(child)
        end_lineno = getattr(node, "end_lineno", node.lineno)
        line_count = max(end_lineno - node.lineno + 1, 1)
        qualname = ".".join(self.scope + [node.name])
        score = visitor.score(line_count)
        if score <= 0:
            return
        self.rows.append({
            "file": str(self.path).replace("\\", "/"),
            "line": node.lineno,
            "qualname": qualname,
            "score": score,
            "line_count": line_count,
            "loop_count": visitor.loop_count,
            "max_loop_depth": visitor.max_loop_depth,
            "call_count": visitor.call_count,
            "carla_api_calls": visitor.carla_api_calls,
            "map_api_calls": visitor.map_api_calls,
            "array_calls": visitor.array_calls,
            "heavy_module_calls": visitor.heavy_module_calls,
            "io_calls": visitor.io_calls,
            "wait_calls": visitor.wait_calls,
            "process_calls": visitor.process_calls,
            "print_calls": visitor.print_calls,
            "append_calls": visitor.append_calls,
            "comprehensions": visitor.comprehensions,
            "categories": visitor.categories(),
            "evidence": "; ".join(visitor.evidence),
        })


def _scan_hotspot_inventory(scan_paths, score_threshold=8.0):
    rows = []
    excluded_parts = {
        "__pycache__", ".git", "data_outputs", "chapter5_work",
        "evaluation_outputs", "data_dumping",
    }
    for scan_path in scan_paths:
        root = Path(scan_path)
        if not root.is_absolute():
            root = REPO_ROOT / root
        if not root.exists():
            continue
        paths = [root] if root.is_file() else root.rglob("*.py")
        for path in paths:
            if any(part in excluded_parts for part in path.parts):
                continue
            if "scripts" in path.parts and "perf" in path.parts:
                continue
            try:
                rel_path = path.relative_to(REPO_ROOT)
            except ValueError:
                rel_path = path
            try:
                text = path.read_text(encoding="utf-8")
                tree = ast.parse(text, filename=str(rel_path))
            except (SyntaxError, UnicodeDecodeError, OSError):
                continue
            visitor = _ModuleHotspotVisitor(rel_path)
            visitor.visit(tree)
            rows.extend(
                row for row in visitor.rows
                if float(row["score"]) >= score_threshold)
    rows.sort(key=lambda row: row["score"], reverse=True)
    for rank, row in enumerate(rows, 1):
        row["rank"] = rank
    return rows


def _write_hotspot_inventory(output_dir, rows):
    json_path = output_dir / "hotspot_inventory.json"
    json_path.write_text(json.dumps(rows, indent=2), encoding="utf-8")

    csv_path = output_dir / "hotspot_inventory.csv"
    fieldnames = [
        "rank", "file", "line", "qualname", "score", "categories",
        "line_count", "loop_count", "max_loop_depth", "call_count",
        "carla_api_calls", "map_api_calls", "array_calls",
        "heavy_module_calls", "io_calls", "wait_calls", "process_calls",
        "print_calls", "append_calls", "comprehensions", "evidence",
    ]
    with open(csv_path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({field: row.get(field, "") for field in fieldnames})
    return json_path, csv_path


def _build_path(point_count):
    path_x = [i * 0.1 for i in range(point_count)]
    path_y = [math.sin(i * 0.01) * 1.2 for i in range(point_count)]
    path_yaw = [0.03 * math.sin(i * 0.02) for i in range(point_count)]
    return path_x, path_y, path_yaw


def _make_obstacles(count):
    obstacles = []
    for idx in range(count):
        x = 8.0 + idx * 1.7
        y = -2.0 + (idx % 5) * 0.9
        obstacles.append(FakeVehicle(x=x, y=y, yaw=15.0))
    return obstacles


def _make_vehicle_info(cavs, frames):
    keys = [
        "carla_actor_id", "platoon_id", "platoon_index", "front_actor_id",
        "front_status", "x", "y", "time", "lane_id", "road_id", "spd",
        "tgt_spd", "brake", "fsm", "status", "lane_choice",
        "used_lane_id", "left_block", "right_block", "informed",
        "debug_reason", "debug_dece_needed", "debug_status_before",
        "debug_status_after", "debug_front_actor_id", "debug_front_status",
        "debug_selected_lane_id", "debug_finish_ref_lane",
        "debug_ego_lane_id", "debug_ego_yaw", "debug_waiting_order_hold",
        "debug_selected_front_actor_id", "debug_selected_front_speed",
        "debug_selected_front_gap", "debug_selected_front_lane_id",
        "debug_selected_front_is_platoon", "debug_selected_front_source",
        "debug_selected_front_exclude_platoon", "debug_hazard_actor_id",
        "debug_hazard_speed", "debug_hazard_gap", "debug_hazard_lane_id",
        "debug_hazard_is_platoon", "debug_hazard_source",
        "debug_emergency_branch", "debug_emergency_obstacle_x",
        "debug_emergency_obstacle_y", "debug_emergency_obstacle_speed",
        "debug_emergency_expected_dis", "debug_emergency_acc_raw",
        "debug_emergency_acc_final", "debug_emergency_next_speed",
        "debug_gfs_event_id", "debug_gfs_event_active",
        "debug_gfs_threshold", "debug_gfs_normalized_output",
        "debug_gfs_trigger_ttc", "debug_gfs_event_source",
        "debug_gfs_r_lon", "debug_gfs_h_risk", "debug_gfs_c_lon",
        "debug_gfs_c_space",
        "debug_gfs_g_cap", "debug_gfs_cost_active",
        "debug_gfs_single_start_time",
    ]
    veh_info = []
    for cav_idx in range(cavs):
        info = {key: [] for key in keys}
        for frame in range(frames):
            t = frame * 0.05
            info["carla_actor_id"].append(1000 + cav_idx)
            info["platoon_id"].append("p0")
            info["platoon_index"].append(cav_idx)
            info["front_actor_id"].append(999 + cav_idx if cav_idx else "")
            info["front_status"].append("MAINTINING" if cav_idx else "")
            info["x"].append(20.0 + frame * 0.7 - cav_idx * 8.0)
            info["y"].append(3.5 + cav_idx * 0.05)
            info["time"].append(round(t, 3))
            info["lane_id"].append(1)
            info["road_id"].append(42)
            info["spd"].append(13.5 + math.sin(frame * 0.05))
            info["tgt_spd"].append(15.0)
            info["brake"].append(0.0 if frame % 20 else 0.2)
            info["fsm"].append("MAINTINING")
            info["status"].append(FSM.MAINTINING)
            info["lane_choice"].append("")
            info["used_lane_id"].append(1)
            info["left_block"].append(False)
            info["right_block"].append(frame % 17 == 0)
            info["informed"].append(True)
            info["debug_reason"].append("synthetic")
            info["debug_dece_needed"].append(2.0 if frame % 11 == 0 else 0.0)
            info["debug_status_before"].append("MAINTINING")
            info["debug_status_after"].append("MAINTINING")
            info["debug_front_actor_id"].append(
                999 + cav_idx if cav_idx else "")
            info["debug_front_status"].append("MAINTINING")
            info["debug_selected_lane_id"].append(1)
            info["debug_finish_ref_lane"].append(1)
            info["debug_ego_lane_id"].append(1)
            info["debug_ego_yaw"].append(0.0)
            info["debug_waiting_order_hold"].append(False)
            info["debug_selected_front_actor_id"].append(
                999 + cav_idx if cav_idx else "")
            info["debug_selected_front_speed"].append(12.0)
            info["debug_selected_front_gap"].append(15.0)
            info["debug_selected_front_lane_id"].append(1)
            info["debug_selected_front_is_platoon"].append(True)
            info["debug_selected_front_source"].append("synthetic")
            info["debug_selected_front_exclude_platoon"].append(False)
            info["debug_hazard_actor_id"].append("")
            info["debug_hazard_speed"].append("")
            info["debug_hazard_gap"].append("")
            info["debug_hazard_lane_id"].append("")
            info["debug_hazard_is_platoon"].append("")
            info["debug_hazard_source"].append("")
            info["debug_emergency_branch"].append("")
            info["debug_emergency_obstacle_x"].append("")
            info["debug_emergency_obstacle_y"].append("")
            info["debug_emergency_obstacle_speed"].append("")
            info["debug_emergency_expected_dis"].append("")
            info["debug_emergency_acc_raw"].append("")
            info["debug_emergency_acc_final"].append("")
            info["debug_emergency_next_speed"].append("")
            info["debug_gfs_event_id"].append("gfs_event_1")
            info["debug_gfs_event_active"].append(True)
            info["debug_gfs_threshold"].append(5.2)
            info["debug_gfs_normalized_output"].append(0.525)
            info["debug_gfs_trigger_ttc"].append(3.5)
            info["debug_gfs_event_source"].append("synthetic")
            info["debug_gfs_r_lon"].append(0.6)
            info["debug_gfs_h_risk"].append(0.25)
            info["debug_gfs_c_lon"].append(0.4)
            info["debug_gfs_c_space"].append(0.4)
            info["debug_gfs_g_cap"].append(0.5)
            info["debug_gfs_cost_active"].append(True)
            info["debug_gfs_single_start_time"].append("")
        veh_info.append(info)
    return veh_info


def _make_sumo_info(hdvs, frames):
    sumo_info = {}
    for idx in range(hdvs):
        info = defaultdict(list)
        for frame in range(frames):
            info["sumo_id"].append(f"hdv_{idx}")
            info["x"].append(30.0 + frame * 0.65 - idx * 4.0)
            info["y"].append((idx % 4) * 3.5)
            info["time"].append(round(frame * 0.05, 3))
            info["lane_id"].append(idx % 4)
            info["road_id"].append(42)
        sumo_info[5000 + idx] = info
    return sumo_info


def _collect_debug_frame(veh_info, frame):
    """Mirror the wide per-frame append pattern in platoon split scenarios."""

    for idx, info in enumerate(veh_info):
        info["carla_actor_id"].append(1000 + idx)
        info["platoon_id"].append("p0")
        info["platoon_index"].append(idx)
        info["front_actor_id"].append(999 + idx if idx else "")
        info["front_status"].append("MAINTINING" if idx else "")
        info["x"].append(20.0 + frame * 0.7 - idx * 8.0)
        info["y"].append(3.5 + idx * 0.05)
        info["time"].append(round(frame * 0.05, 3))
        info["lane_id"].append(1)
        info["road_id"].append(42)
        info["spd"].append(13.5)
        info["tgt_spd"].append(15.0)
        info["brake"].append(0.0)
        info["fsm"].append("MAINTINING")
        info["status"].append(FSM.MAINTINING)
        for key in [
                "lane_choice", "used_lane_id", "left_block", "right_block",
                "informed", "debug_reason", "debug_dece_needed",
                "debug_status_before", "debug_status_after",
                "debug_front_actor_id", "debug_front_status",
                "debug_selected_lane_id", "debug_finish_ref_lane",
                "debug_ego_lane_id", "debug_ego_yaw",
                "debug_waiting_order_hold",
                "debug_selected_front_actor_id",
                "debug_selected_front_speed", "debug_selected_front_gap",
                "debug_selected_front_lane_id",
                "debug_selected_front_is_platoon",
                "debug_selected_front_source",
                "debug_selected_front_exclude_platoon",
                "debug_hazard_actor_id", "debug_hazard_speed",
                "debug_hazard_gap", "debug_hazard_lane_id",
                "debug_hazard_is_platoon", "debug_hazard_source",
                "debug_emergency_branch", "debug_emergency_obstacle_x",
                "debug_emergency_obstacle_y",
                "debug_emergency_obstacle_speed",
                "debug_emergency_expected_dis",
                "debug_emergency_acc_raw", "debug_emergency_acc_final",
                "debug_emergency_next_speed", "debug_gfs_event_id",
                "debug_gfs_event_active", "debug_gfs_threshold",
                "debug_gfs_normalized_output", "debug_gfs_trigger_ttc",
                "debug_gfs_event_source", "debug_gfs_r_lon",
                "debug_gfs_h_risk", "debug_gfs_c_lon",
                "debug_gfs_c_space",
                "debug_gfs_g_cap", "debug_gfs_cost_active",
                "debug_gfs_single_start_time"]:
            info[key].append(0)


def _make_empty_vehicle_info(cavs):
    return [
        defaultdict(list)
        for _ in range(cavs)
    ]


def _trajectory_rows_from_info(veh_info):
    rows = []
    for info in veh_info:
        vehicle_id = info["carla_actor_id"][0]
        for frame, t in enumerate(info["time"]):
            rows.append({
                "vehicle_type": "CAV",
                "vehicle_id": str(vehicle_id),
                "time": str(t),
                "spd": str(info["spd"][frame]),
                "y": str(info["y"][frame]),
                "status": info["status"][frame].name,
                "debug_dece_needed": str(info["debug_dece_needed"][frame]),
                "debug_gfs_cost_active": str(
                    info["debug_gfs_cost_active"][frame]),
            })
    return rows


def _write_results(output_dir, results, metadata):
    output_dir.mkdir(parents=True, exist_ok=True)
    payload = {
        "metadata": metadata,
        "results": [result.to_dict() for result in results],
    }
    json_path = output_dir / "baseline_results.json"
    json_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")

    csv_path = output_dir / "baseline_results.csv"
    fieldnames = [
        "name", "category", "unit", "iterations", "calls_per_iteration",
        "best_total_sec", "mean_total_sec", "median_total_sec",
        "best_per_call_ms", "mean_per_call_ms", "median_per_call_ms",
        "notes",
    ]
    with open(csv_path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        for result in payload["results"]:
            writer.writerow({field: result.get(field, "") for field in fieldnames})
    return payload, json_path, csv_path


def _write_report(output_dir, payload, args, artifact_paths,
                  hotspot_rows=None, hotspot_paths=None):
    results = payload["results"]
    by_name = {row["name"]: row for row in results}
    hotspot_rows = hotspot_rows or []
    hotspot_paths = hotspot_paths or {}
    frame_budget_ms = 1000.0 / args.target_fps
    per_cav_budget_ms = frame_budget_ms / max(args.cavs, 1)

    def fmt(value, digits=4):
        if value == "" or value is None:
            return ""
        return f"{float(value):.{digits}f}"

    ranked = sorted(
        results,
        key=lambda row: row["mean_per_call_ms"],
        reverse=True)

    refs = {
        "behavior_run_step": _source_line(
            "opencda/core/plan/behavior_agent.py", "def run_step("),
        "behavior_collision_manager": _source_line(
            "opencda/core/plan/behavior_agent.py", "def collision_manager("),
        "collision_circle_check": _source_line(
            "opencda/core/plan/collision_check.py",
            "def collision_circle_check("),
        "local_generate_path": _source_line(
            "opencda/core/plan/local_planner_behavior.py",
            "def generate_path("),
        "local_run_step": _source_line(
            "opencda/core/plan/local_planner_behavior.py", "def run_step("),
        "scenario_fsm_print": _source_line(
            "opencda/scenario_testing/platoon_split_town06_cosim.py",
            "print(f\"[FSM"),
        "vehicle_manager_print": _source_line(
            "opencda/core/common/vehicle_manager.py",
            "print(f\"[VM id="),
        "scenario_debug_append": _source_line(
            "opencda/scenario_testing/platoon_split_town06_cosim.py",
            "debug_gfs_event_id\"].append("),
        "eval_save_csv": _source_line(
            "opencda/scenario_testing/evaluations/evaluate_manager.py",
            "def save_trajectory_csv("),
        "eval_plot_profiles": _source_line(
            "opencda/scenario_testing/evaluations/evaluate_manager.py",
            "def plot_cav_profiles("),
        "data_dumper_yaml": _source_line(
            "opencda/core/common/data_dumper.py", "def save_yaml_file("),
        "data_dumper_popleft": _source_line(
            "opencda/core/common/data_dumper.py",
            "trajectory_deque.popleft()"),
        "map_run_step": _source_line(
            "opencda/core/map/map_manager.py", "def run_step("),
        "gfs_snapshot": _source_line(
            "opencda/core/application/platooning/platoon_behavior_agent.py",
            "def _build_gfs_snapshot("),
        "gfs_start": _source_line(
            "opencda/core/application/platooning/platoon_behavior_agent.py",
            "def _start_gfs_event_if_needed("),
    }

    report_lines = [
        "# OpenCDA Performance Baseline",
        "",
        "This report is generated from synthetic/mocked local benchmarks. "
        "It is a baseline for code hot spots; CARLA/SUMO wall-clock profiling "
        "still needs to be run in the simulator environment.",
        "",
        "## Run Context",
        "",
        f"- Target frame rate: {args.target_fps} FPS "
        f"({fmt(frame_budget_ms, 3)} ms/frame).",
        f"- CAV count used for budget: {args.cavs}; "
        f"per-CAV tick budget if evenly split: {fmt(per_cav_budget_ms, 3)} ms.",
        f"- Synthetic frames: {args.frames}; synthetic HDVs: {args.hdvs}.",
        f"- Static hotspot functions scanned: {len(hotspot_rows)} "
        f"above score threshold {args.hotspot_score_threshold}.",
        f"- Python: {payload['metadata']['python']}",
        f"- Platform: {payload['metadata']['platform']}",
        f"- CARLA import available: {payload['metadata']['carla_available']}",
        "",
        "## Benchmark Summary",
        "",
        "| Rank | Benchmark | Category | Mean per call ms | Budget note |",
        "|---:|---|---|---:|---|",
    ]

    for rank, row in enumerate(ranked, 1):
        mean_ms = row["mean_per_call_ms"]
        if row["unit"] in ("per frame", "per behavior tick"):
            note = "frame-critical" if mean_ms > frame_budget_ms * 0.1 else ""
        elif row["unit"] in ("per obstacle scan", "per spline course"):
            note = "planner-critical" if mean_ms > per_cav_budget_ms * 0.1 else ""
        else:
            note = ""
        report_lines.append(
            f"| {rank} | `{row['name']}` | {row['category']} | "
            f"{fmt(mean_ms, 4)} | {note} |")

    report_lines.extend([
        "",
        "## Static Hotspot Inventory",
        "",
        "The table below is a repository-wide static scan, not a timing result. "
        "It catches functions that should be measured in the real simulator "
        "because they contain loops, CARLA/SUMO or map API calls, numeric "
        "kernels, file I/O, plotting, process waits, console output, or wide "
        "append/write patterns.",
        "",
        "| Rank | Function | File | Score | Categories | Evidence |",
        "|---:|---|---|---:|---|---|",
    ])
    for row in hotspot_rows[:args.hotspot_top]:
        evidence = str(row.get("evidence", "")).replace("|", "/")
        report_lines.append(
            f"| {row.get('rank')} | `{row.get('qualname')}` | "
            f"`{row.get('file')}:{row.get('line')}` | "
            f"{fmt(row.get('score'), 1)} | {row.get('categories', '')} | "
            f"{evidence} |")

    gfs = by_name.get("gfs_policy_threshold")
    gfs_full = by_name.get("gfs_feature_policy_6veh")
    collision_20 = by_name.get("collision_circle_600pt_20_obstacles")
    spline_120 = by_name.get("spline_course_120m_ds0p1")
    csv_write = by_name.get("evaluate_manager_csv_write_full")
    debug_append = by_name.get("scenario_debug_append_full_frame")
    csv_parse = by_name.get("parse_case_artifact_full_csv")

    report_lines.extend([
        "",
        "## Bottleneck Findings",
        "",
        "1. GFS pure fuzzy inference is not the dominant CPU cost in this "
        "local baseline. `gfs_policy_threshold` measured "
        f"{fmt(gfs['mean_per_call_ms'] if gfs else 0.0, 6)} ms/call; "
        "the combined six-vehicle feature plus policy synthetic path measured "
        f"{fmt(gfs_full['mean_per_call_ms'] if gfs_full else 0.0, 6)} ms/event. "
        f"The real risk remains snapshot construction at `{refs['gfs_snapshot']}` "
        "because it calls map/vehicle APIs and lane feasibility checks.",
        "",
        "2. Collision checking is the largest planner-side pure-code suspect. "
        f"`collision_circle_600pt_20_obstacles` measured "
        f"{fmt(collision_20['mean_per_call_ms'] if collision_20 else 0.0, 4)} "
        "ms per synthetic obstacle scan. The hot loop is "
        f"`{refs['collision_circle_check']}`, called from "
        f"`{refs['behavior_collision_manager']}` once per candidate obstacle.",
        "",
        "3. Spline trajectory generation is a recurring per-tick cost. "
        f"`spline_course_120m_ds0p1` measured "
        f"{fmt(spline_120['mean_per_call_ms'] if spline_120 else 0.0, 4)} "
        f"ms per course. The production path is `{refs['local_generate_path']}` "
        f"and `{refs['local_run_step']}`; `BehaviorAgent.run_step` calls it "
        f"from `{refs['behavior_run_step']}` before collision checks.",
        "",
        "4. Online data collection and end-of-run CSV writing are non-trivial. "
        f"`scenario_debug_append_full_frame` measured "
        f"{fmt(debug_append['mean_per_call_ms'] if debug_append else 0.0, 4)} "
        f"ms/frame for {args.cavs} CAVs. `evaluate_manager_csv_write_full` "
        f"measured {fmt(csv_write['mean_per_call_ms'] if csv_write else 0.0, 4)} "
        "ms for the synthetic full CSV write. The wide append/write paths are "
        f"`{refs['scenario_debug_append']}` and `{refs['eval_save_csv']}`.",
        "",
        "5. Training/evaluation parsing has avoidable repeated work. "
        f"`parse_case_artifact_full_csv` measured "
        f"{fmt(csv_parse['mean_per_call_ms'] if csv_parse else 0.0, 4)} ms "
        "per full CSV parse. This is not the main 20 FPS inference blocker, "
        "but it affects iteration speed after each scenario.",
        "",
        "6. Console output is in the online hot path. The scenario prints FSM "
        f"status at `{refs['scenario_fsm_print']}` and `VehicleManager` prints "
        f"every CAV tick at `{refs['vehicle_manager_print']}`. The benchmark "
        "uses redirected output, so real console cost can be worse.",
        "",
        "7. Map rasterization and data dumping need simulator-side profiling. "
        f"`MapManager.run_step` at `{refs['map_run_step']}` can rasterize static "
        "and dynamic BEV maps when enabled. `DataDumper.save_yaml_file` at "
        f"`{refs['data_dumper_yaml']}` writes YAML/images and currently touches "
        f"the planner trajectory deque at `{refs['data_dumper_popleft']}`.",
        "",
        "## Real-Simulator Profiling Gaps",
        "",
        "- CARLA is not importable in this Python environment, so real "
        "`VehicleManager.run_step`, map API calls, actor access, SUMO bridge, "
        "and renderer costs are not measured here.",
        "- `cv2`, `open3d`, and `pytest` are also not importable in this "
        "environment, so sensor dumping, BEV visualization, and test runtime "
        "coverage need the OpenCDA/CARLA conda environment.",
        "- The next simulator baseline should instrument one 20 FPS run and "
        "record per-tick sections: localization, perception/object list, "
        "map manager, behavior/GFS/FSM, local planner, collision checks, "
        "controller, data collection, SUMO bridge, and render/print.",
        "",
        "## Artifacts",
        "",
        f"- JSON: `{artifact_paths['json']}`",
        f"- CSV: `{artifact_paths['csv']}`",
        f"- Hotspot inventory JSON: `{hotspot_paths.get('json', '')}`",
        f"- Hotspot inventory CSV: `{hotspot_paths.get('csv', '')}`",
        "",
    ])

    report_path = output_dir / "baseline_report.md"
    report_path.write_text("\n".join(report_lines), encoding="utf-8")
    return report_path


def run_baseline(args):
    random.seed(args.seed)
    output_dir = Path(args.output_dir)
    if not output_dir.is_absolute():
        output_dir = REPO_ROOT / output_dir
    if args.run_id:
        output_dir = output_dir / args.run_id
    else:
        output_dir = output_dir / time.strftime("%Y%m%d_%H%M%S")
    if output_dir.exists() and args.clean_output:
        shutil.rmtree(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    repeats = args.repeats
    results = []

    policy = GFSRuntimePolicy(
        GFSOutputRange(minimum=1.0, maximum=9.0),
        rule_outputs={"low": 0.3507, "medium": 0.7248, "high": 0.8983})
    snapshots = [
        GFSEventSnapshot(
            event_id=f"e{i}",
            trigger_tick=i,
            features={
                "R_lon": (i % 100) / 100.0,
                "H_risk": ((i * 7) % 100) / 100.0,
                "C_space": ((i * 13) % 100) / 100.0,
                "G_cap": ((i * 17) % 100) / 100.0,
            })
        for i in range(128)
    ]
    snap_index = {"value": 0}

    def gfs_policy_call():
        index = snap_index["value"]
        policy.compute_event_threshold(snapshots[index % len(snapshots)])
        snap_index["value"] = index + 1

    results.append(_measure(
        "gfs_policy_threshold",
        "GFS inference",
        "per event",
        gfs_policy_call,
        args.fast_iterations,
        repeats=repeats,
        notes="Pure fuzzy-policy threshold computation."))

    extractor = GFSFeatureExtractor(a_max=9.0, emergency_safe_gap=3.0, eta=0.6)

    def gfs_feature_call():
        snapshot = GFSEventSnapshot(event_id="synthetic", trigger_tick=1)
        extractor.set_snapshot_features(
            snapshot,
            required_decels=[9.0, 5.0, 3.5, 0.5, 7.0, 2.0],
            compression_gaps=[8.0, 6.0, 5.0, 4.0, 3.5],
            lane_feasibility_flags=[
                (True, False), (False, False), (True, True),
                (False, True), (False, False), (True, False),
            ])

    results.append(_measure(
        "gfs_feature_extraction_6veh",
        "GFS inference",
        "per event",
        gfs_feature_call,
        args.medium_iterations,
        repeats=repeats,
        notes="Pure feature aggregation, without CARLA map/API calls."))

    def gfs_feature_policy_call():
        snapshot = GFSEventSnapshot(event_id="synthetic", trigger_tick=1)
        extractor.set_snapshot_features(
            snapshot,
            required_decels=[9.0, 5.0, 3.5, 0.5, 7.0, 2.0],
            compression_gaps=[8.0, 6.0, 5.0, 4.0, 3.5],
            lane_feasibility_flags=[
                (True, False), (False, False), (True, True),
                (False, True), (False, False), (True, False),
            ])
        policy.compute_event_threshold(snapshot)

    results.append(_measure(
        "gfs_feature_policy_6veh",
        "GFS inference",
        "per event",
        gfs_feature_policy_call,
        args.medium_iterations,
        repeats=repeats,
        notes="Synthetic six-vehicle GFS feature plus fuzzy policy path."))

    def spline_120m():
        calc_spline_course(
            [0.0, 20.0, 45.0, 75.0, 120.0],
            [0.0, 0.4, 1.6, 2.4, 3.5],
            ds=0.1)

    results.append(_measure(
        "spline_course_120m_ds0p1",
        "trajectory planning",
        "per spline course",
        spline_120m,
        args.spline_iterations,
        repeats=repeats,
        notes="Equivalent interpolation density to LocalPlanner.generate_path."))

    def spline_300m():
        calc_spline_course(
            [0.0, 40.0, 90.0, 160.0, 230.0, 300.0],
            [0.0, 0.2, 1.0, 1.5, 2.5, 3.5],
            ds=0.1)

    results.append(_measure(
        "spline_course_300m_ds0p1",
        "trajectory planning",
        "per spline course",
        spline_300m,
        max(1, args.spline_iterations // 4),
        repeats=repeats,
        notes="Longer path to expose 0.1m sampling scaling."))

    collision = CollisionChecker(time_ahead=2.0, circle_radius=1.0)
    fake_map = FakeMap()
    path_600 = _build_path(600)
    path_1200 = _build_path(1200)
    single_obstacle = FakeVehicle(x=18.0, y=0.2, yaw=15.0)
    obstacles_20 = _make_obstacles(20)
    obstacles_50 = _make_obstacles(50)

    def collision_single():
        collision.collision_circle_check(
            path_600[0], path_600[1], path_600[2],
            single_obstacle, speed=20.0, carla_map=fake_map)

    results.append(_measure(
        "collision_circle_600pt_single_obstacle",
        "collision checking",
        "per obstacle",
        collision_single,
        args.collision_iterations,
        repeats=repeats,
        notes="One obstacle over a 600-point path."))

    def collision_20():
        for obstacle in obstacles_20:
            collision.collision_circle_check(
                path_600[0], path_600[1], path_600[2],
                obstacle, speed=20.0, carla_map=fake_map)

    results.append(_measure(
        "collision_circle_600pt_20_obstacles",
        "collision checking",
        "per obstacle scan",
        collision_20,
        max(1, args.collision_iterations // 20),
        repeats=repeats,
        calls_per_iteration=1,
        notes="BehaviorAgent.collision_manager style scan over 20 obstacles."))

    def collision_50():
        for obstacle in obstacles_50:
            collision.collision_circle_check(
                path_1200[0], path_1200[1], path_1200[2],
                obstacle, speed=25.0, carla_map=fake_map)

    results.append(_measure(
        "collision_circle_1200pt_50_obstacles",
        "collision checking",
        "per obstacle scan",
        collision_50,
        max(1, args.collision_iterations // 80),
        repeats=repeats,
        calls_per_iteration=1,
        notes="Dense traffic stress case."))

    empty_info = _make_empty_vehicle_info(args.cavs)

    def debug_append_frame():
        frame = len(empty_info[0]["x"])
        _collect_debug_frame(empty_info, frame)

    results.append(_measure(
        "scenario_debug_append_full_frame",
        "online data collection",
        "per frame",
        debug_append_frame,
        args.frames,
        repeats=repeats,
        notes="Wide CAV debug list append for all synthetic CAVs."))

    console_stream = io.StringIO()

    def console_print_frame():
        print("[FSM t=1.00s]\n" + "\n".join(
            f"  CAV{i}(platoon): MAINTINING" for i in range(args.cavs)),
              file=console_stream)
        for i in range(args.cavs):
            print(f"[VM id={1000+i}] spd=13.50 target=15.00 brake=0.000",
                  file=console_stream)
        if console_stream.tell() > 1_000_000:
            console_stream.seek(0)
            console_stream.truncate(0)

    results.append(_measure(
        "console_status_format_and_print",
        "online logging",
        "per frame",
        console_print_frame,
        args.frames,
        repeats=repeats,
        notes="Redirected stdout; real terminal output can cost more."))

    veh_info = _make_vehicle_info(args.cavs, args.frames)
    sumo_info = _make_sumo_info(args.hdvs, args.frames)
    eval_manager = EvaluationManager.__new__(EvaluationManager)
    eval_manager.eval_save_path = str(output_dir / "evaluation_csv")

    def csv_write_full():
        csv_path = Path(eval_manager.eval_save_path) / "trajectory.csv"
        if csv_path.exists():
            csv_path.unlink()
        eval_manager.save_trajectory_csv(veh_info, sumo_info)

    results.append(_measure(
        "evaluate_manager_csv_write_full",
        "data storage",
        "per full csv write",
        csv_write_full,
        args.csv_write_iterations,
        repeats=repeats,
        notes="Full-width CAV+HDV trajectory.csv writer."))

    trajectory_csv = Path(eval_manager.eval_save_path) / "trajectory.csv"

    def parse_full_csv():
        parse_case_artifact(trajectory_path=str(trajectory_csv))

    results.append(_measure(
        "parse_case_artifact_full_csv",
        "post-run cost parsing",
        "per csv parse",
        parse_full_csv,
        args.csv_parse_iterations,
        repeats=repeats,
        notes="Load full trajectory.csv then compute GFS costs/statistics."))

    rows = _trajectory_rows_from_info(veh_info)

    def compute_cost_rows():
        compute_episode_cost(rows)

    results.append(_measure(
        "compute_episode_cost_cav_rows",
        "post-run cost parsing",
        "per cost computation",
        compute_cost_rows,
        args.cost_iterations,
        repeats=repeats,
        notes="In-memory CAV rows only, excludes CSV load."))

    metadata = {
        "python": sys.version.replace("\n", " "),
        "platform": platform.platform(),
        "processor": platform.processor(),
        "cwd": str(REPO_ROOT),
        "target_fps": args.target_fps,
        "cavs": args.cavs,
        "frames": args.frames,
        "hdvs": args.hdvs,
        "scan_paths": args.scan_path,
        "hotspot_score_threshold": args.hotspot_score_threshold,
        "carla_available": False,
        "notes": (
            "CARLA is stubbed for local pure-Python hot-path measurements. "
            "Run in the CARLA/OpenCDA environment for full simulator timing."),
    }

    try:
        __import__("carla")
        metadata["carla_available"] = (
            getattr(sys.modules["carla"], "__file__", None) is not None)
    except Exception:
        metadata["carla_available"] = False

    hotspot_rows = _scan_hotspot_inventory(
        args.scan_path,
        score_threshold=args.hotspot_score_threshold)
    hotspot_json_path, hotspot_csv_path = _write_hotspot_inventory(
        output_dir, hotspot_rows)
    metadata["hotspot_inventory_count"] = len(hotspot_rows)

    payload, json_path, csv_path = _write_results(output_dir, results, metadata)
    report_path = _write_report(
        output_dir,
        payload,
        args,
        {"json": json_path, "csv": csv_path},
        hotspot_rows=hotspot_rows,
        hotspot_paths={"json": hotspot_json_path, "csv": hotspot_csv_path})

    print(json.dumps({
        "output_dir": str(output_dir),
        "json": str(json_path),
        "csv": str(csv_path),
        "hotspot_json": str(hotspot_json_path),
        "hotspot_csv": str(hotspot_csv_path),
        "report": str(report_path),
    }, indent=2))
    return {
        "output_dir": output_dir,
        "json": json_path,
        "csv": csv_path,
        "hotspot_json": hotspot_json_path,
        "hotspot_csv": hotspot_csv_path,
        "report": report_path,
    }


def build_parser():
    parser = argparse.ArgumentParser(
        description="Run OpenCDA synthetic performance baseline benchmarks.")
    parser.add_argument(
        "--output-dir",
        default="data_outputs/perf_baseline",
        help="Root directory for generated baseline artifacts.")
    parser.add_argument(
        "--run-id",
        default="",
        help="Optional deterministic run id under --output-dir.")
    parser.add_argument("--clean-output", action="store_true")
    parser.add_argument("--target-fps", type=float, default=20.0)
    parser.add_argument("--cavs", type=int, default=6)
    parser.add_argument("--hdvs", type=int, default=80)
    parser.add_argument("--frames", type=int, default=360)
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--fast-iterations", type=int, default=100000)
    parser.add_argument("--medium-iterations", type=int, default=30000)
    parser.add_argument("--spline-iterations", type=int, default=80)
    parser.add_argument("--collision-iterations", type=int, default=400)
    parser.add_argument("--csv-write-iterations", type=int, default=1)
    parser.add_argument("--csv-parse-iterations", type=int, default=3)
    parser.add_argument("--cost-iterations", type=int, default=100)
    parser.add_argument(
        "--scan-path",
        action="append",
        default=["opencda", "scripts"],
        help="Path to scan for static hotspot candidates. Can repeat.")
    parser.add_argument(
        "--hotspot-score-threshold",
        type=float,
        default=8.0,
        help="Minimum static hotspot score to include in inventory.")
    parser.add_argument(
        "--hotspot-top",
        type=int,
        default=80,
        help="Number of static hotspot rows shown in the markdown report.")
    parser.add_argument(
        "--quick",
        action="store_true",
        help="Use shorter iterations for quick smoke baselines.")
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    if args.quick:
        args.repeats = min(args.repeats, 3)
        args.fast_iterations = min(args.fast_iterations, 10000)
        args.medium_iterations = min(args.medium_iterations, 3000)
        args.spline_iterations = min(args.spline_iterations, 20)
        args.collision_iterations = min(args.collision_iterations, 80)
        args.csv_parse_iterations = min(args.csv_parse_iterations, 1)
        args.cost_iterations = min(args.cost_iterations, 20)
    run_baseline(args)


if __name__ == "__main__":
    main()
