# -*- coding: utf-8 -*-
"""Print CARLA blueprint and vehicle-physics parameters for two vehicles.

The CARLA blueprint itself only stores lightweight metadata. Detailed
dynamics, such as mass, drag, torque curve, steering curve, gears, and wheel
brake/steering settings, are available after spawning a vehicle actor and
calling ``get_physics_control()``.

Usage:
    python scripts/print_carla_vehicle_dynamics.py --host 127.0.0.1 --port 2000

If your CARLA build names either vehicle differently, list vehicle IDs with
``--list-vehicles`` and pass the exact ID via ``--tesla-blueprint`` or
``--lincoln-blueprint``.
"""

import argparse
import json
import sys
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple


DEFAULT_TARGETS = {
    "tesla_model3": [
        "vehicle.tesla.model3",
    ],
    "lincoln_mkz_2020": [
        "vehicle.lincoln.mkz_2020",
        "vehicle.lincoln.mkz2020",
    ],
}

VEHICLE_PHYSICS_FIELDS = (
    "torque_curve",
    "max_rpm",
    "moi",
    "damping_rate_full_throttle",
    "damping_rate_zero_throttle_clutch_engaged",
    "damping_rate_zero_throttle_clutch_disengaged",
    "use_gear_autobox",
    "gear_switch_time",
    "clutch_strength",
    "final_ratio",
    "forward_gears",
    "mass",
    "drag_coefficient",
    "center_of_mass",
    "steering_curve",
    "wheels",
    "use_sweep_wheel_collision",
)

WHEEL_PHYSICS_FIELDS = (
    "tire_friction",
    "damping_rate",
    "max_steer_angle",
    "radius",
    "max_brake_torque",
    "max_handbrake_torque",
    "lat_stiff_max_load",
    "lat_stiff_value",
    "long_stiff_value",
    "position",
)

GEAR_PHYSICS_FIELDS = (
    "ratio",
    "down_ratio",
    "up_ratio",
)


def import_carla_module():
    """Import carla lazily so --help works without CARLA installed."""
    try:
        import carla  # pylint: disable=import-error
    except ImportError as exc:
        raise SystemExit(
            "Could not import the 'carla' Python module. Run this script with "
            "CARLA's PythonAPI on PYTHONPATH, or install the matching CARLA "
            "egg for your simulator version."
        ) from exc

    return carla


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Spawn probe vehicles and print blueprint metadata plus CARLA "
            "VehiclePhysicsControl parameters."
        )
    )
    parser.add_argument("--host", default="127.0.0.1", help="CARLA server host.")
    parser.add_argument("--port", type=int, default=2000, help="CARLA server port.")
    parser.add_argument(
        "--timeout",
        type=float,
        default=10.0,
        help="Client timeout in seconds.",
    )
    parser.add_argument(
        "--tesla-blueprint",
        default=None,
        help=(
            "Exact Tesla blueprint ID. Useful if your CARLA build names Model 3 "
            "differently."
        ),
    )
    parser.add_argument(
        "--lincoln-blueprint",
        default=None,
        help="Exact Lincoln MKZ 2020 blueprint ID.",
    )
    parser.add_argument(
        "--spawn-index",
        type=int,
        default=None,
        help=(
            "Optional map spawn-point index used for each probe vehicle. "
            "By default the script tries all spawn points until one succeeds."
        ),
    )
    parser.add_argument(
        "--list-vehicles",
        action="store_true",
        help="List all vehicle blueprint IDs and exit.",
    )
    parser.add_argument(
        "--pretty",
        action="store_true",
        help="Also print a compact human-readable summary before the JSON.",
    )
    return parser.parse_args()


def blueprint_exists(blueprint_library: Any, blueprint_id: str) -> bool:
    return any(bp.id == blueprint_id for bp in blueprint_library.filter(blueprint_id))


def find_blueprint_by_id(blueprint_library: Any, blueprint_id: str) -> Any:
    if not blueprint_exists(blueprint_library, blueprint_id):
        return None
    return blueprint_library.find(blueprint_id)


def close_vehicle_matches(
        blueprint_library: Any,
        required_terms: Sequence[str]) -> List[str]:
    vehicle_ids = sorted(bp.id for bp in blueprint_library.filter("vehicle.*"))
    matches = []

    for vehicle_id in vehicle_ids:
        lower_id = vehicle_id.lower()
        if all(term.lower() in lower_id for term in required_terms):
            matches.append(vehicle_id)

    return matches


def resolve_blueprint(
        blueprint_library: Any,
        target_name: str,
        explicit_blueprint_id: Optional[str],
        candidate_blueprint_ids: Sequence[str],
        close_match_terms: Sequence[str]) -> Tuple[Any, str, List[str]]:
    if explicit_blueprint_id:
        blueprint = find_blueprint_by_id(blueprint_library, explicit_blueprint_id)
        if blueprint is None:
            close_matches = close_vehicle_matches(
                blueprint_library,
                close_match_terms,
            )
            raise LookupError(
                "Explicit blueprint {!r} was not found for {}. Close matches: {}"
                .format(explicit_blueprint_id, target_name, close_matches)
            )
        return blueprint, "explicit", []

    for blueprint_id in candidate_blueprint_ids:
        blueprint = find_blueprint_by_id(blueprint_library, blueprint_id)
        if blueprint is not None:
            return blueprint, "candidate", []

    close_matches = close_vehicle_matches(blueprint_library, close_match_terms)
    raise LookupError(
        "No default blueprint candidate was found for {}. Tried: {}. "
        "Close matches: {}"
        .format(target_name, list(candidate_blueprint_ids), close_matches)
    )


def serialize_carla_value(value: Any) -> Any:
    if value is None or isinstance(value, (bool, int, float, str)):
        return value

    if isinstance(value, (list, tuple)):
        return [serialize_carla_value(item) for item in value]

    if hasattr(value, "x") and hasattr(value, "y") and hasattr(value, "z"):
        return {
            "x": serialize_carla_value(value.x),
            "y": serialize_carla_value(value.y),
            "z": serialize_carla_value(value.z),
        }

    if hasattr(value, "x") and hasattr(value, "y"):
        return {
            "x": serialize_carla_value(value.x),
            "y": serialize_carla_value(value.y),
        }

    if hasattr(value, "pitch") and hasattr(value, "yaw") and hasattr(value, "roll"):
        return {
            "pitch": serialize_carla_value(value.pitch),
            "yaw": serialize_carla_value(value.yaw),
            "roll": serialize_carla_value(value.roll),
        }

    if hasattr(value, "location") and hasattr(value, "rotation"):
        return {
            "location": serialize_carla_value(value.location),
            "rotation": serialize_carla_value(value.rotation),
        }

    if hasattr(value, "extent") and hasattr(value, "location"):
        return {
            "location": serialize_carla_value(value.location),
            "extent": serialize_carla_value(value.extent),
        }

    return str(value)


def serialize_known_fields(obj: Any, fields: Iterable[str]) -> Dict[str, Any]:
    result = {}

    for field in fields:
        if not hasattr(obj, field):
            continue

        value = getattr(obj, field)
        if field == "wheels":
            result[field] = [
                serialize_known_fields(wheel, WHEEL_PHYSICS_FIELDS)
                for wheel in value
            ]
        elif field == "forward_gears":
            result[field] = [
                serialize_known_fields(gear, GEAR_PHYSICS_FIELDS)
                for gear in value
            ]
        else:
            result[field] = serialize_carla_value(value)

    return result


def serialize_blueprint_attributes(blueprint: Any) -> List[Dict[str, Any]]:
    attributes = []

    for attribute in blueprint:
        attributes.append({
            "id": attribute.id,
            "value": str(attribute),
            "type": str(attribute.type),
            "is_modifiable": bool(attribute.is_modifiable),
            "recommended_values": list(attribute.recommended_values),
        })

    return sorted(attributes, key=lambda item: item["id"])


def set_probe_attributes(blueprint: Any, role_name: str) -> None:
    if blueprint.has_attribute("role_name"):
        blueprint.set_attribute("role_name", role_name)


def spawn_probe_vehicle(
        world: Any,
        blueprint: Any,
        spawn_index: Optional[int]) -> Tuple[Any, Any]:
    carla = import_carla_module()
    spawn_points = list(world.get_map().get_spawn_points())

    if spawn_index is not None:
        if spawn_index < 0 or spawn_index >= len(spawn_points):
            raise RuntimeError(
                "spawn-index {} is outside the available range 0..{}"
                .format(spawn_index, max(len(spawn_points) - 1, 0))
            )
        spawn_points = [spawn_points[spawn_index]]

    if not spawn_points:
        spawn_points = [carla.Transform(carla.Location(x=0.0, y=0.0, z=0.5))]

    for transform in spawn_points:
        actor = world.try_spawn_actor(blueprint, transform)
        if actor is not None:
            return actor, transform

    raise RuntimeError(
        "Could not spawn {} at any tested spawn point. Try --spawn-index "
        "on an empty spawn point or clear nearby vehicles."
        .format(blueprint.id)
    )


def collect_vehicle_report(
        world: Any,
        target_name: str,
        blueprint: Any,
        match_source: str,
        spawn_index: Optional[int]) -> Dict[str, Any]:
    set_probe_attributes(blueprint, "dynamics_probe")
    actor = None

    try:
        actor, transform = spawn_probe_vehicle(world, blueprint, spawn_index)
        physics_control = actor.get_physics_control()

        return {
            "target": target_name,
            "blueprint_id": blueprint.id,
            "match_source": match_source,
            "probe_spawn_transform": serialize_carla_value(transform),
            "bounding_box": serialize_carla_value(actor.bounding_box),
            "blueprint_attributes": serialize_blueprint_attributes(blueprint),
            "vehicle_physics_control": serialize_known_fields(
                physics_control,
                VEHICLE_PHYSICS_FIELDS,
            ),
        }
    finally:
        if actor is not None:
            actor.destroy()


def print_pretty_summary(reports: Sequence[Dict[str, Any]]) -> None:
    for report in reports:
        physics = report["vehicle_physics_control"]
        print("=" * 78)
        print("{} ({})".format(report["target"], report["blueprint_id"]))
        print("- mass: {} kg".format(physics.get("mass", "n/a")))
        print("- drag_coefficient: {}".format(
            physics.get("drag_coefficient", "n/a")))
        print("- max_rpm: {}".format(physics.get("max_rpm", "n/a")))
        print("- moi: {}".format(physics.get("moi", "n/a")))
        print("- gear_switch_time: {}".format(
            physics.get("gear_switch_time", "n/a")))
        print("- clutch_strength: {}".format(
            physics.get("clutch_strength", "n/a")))
        print("- wheel_count: {}".format(len(physics.get("wheels", []))))
        print("- torque_curve_points: {}".format(
            len(physics.get("torque_curve", []))))
        print("- steering_curve_points: {}".format(
            len(physics.get("steering_curve", []))))
    print("=" * 78)


def list_vehicle_blueprints(blueprint_library: Any) -> None:
    for blueprint in sorted(
            blueprint_library.filter("vehicle.*"),
            key=lambda item: item.id):
        print(blueprint.id)


def main() -> int:
    args = parse_args()
    carla = import_carla_module()

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    blueprint_library = world.get_blueprint_library()

    if args.list_vehicles:
        list_vehicle_blueprints(blueprint_library)
        return 0

    targets = [
        (
            "tesla_model3",
            args.tesla_blueprint,
            DEFAULT_TARGETS["tesla_model3"],
            ["tesla", "model3"],
        ),
        (
            "lincoln_mkz_2020",
            args.lincoln_blueprint,
            DEFAULT_TARGETS["lincoln_mkz_2020"],
            ["lincoln", "mkz"],
        ),
    ]

    reports = []
    for target_name, explicit_id, candidates, close_terms in targets:
        blueprint, match_source, _ = resolve_blueprint(
            blueprint_library,
            target_name,
            explicit_id,
            candidates,
            close_terms,
        )
        reports.append(collect_vehicle_report(
            world,
            target_name,
            blueprint,
            match_source,
            args.spawn_index,
        ))

    if args.pretty:
        print_pretty_summary(reports)

    print(json.dumps(reports, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (LookupError, RuntimeError) as error:
        print("ERROR: {}".format(error), file=sys.stderr)
        sys.exit(1)
