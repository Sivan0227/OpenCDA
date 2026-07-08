import sys
import types
import math

import numpy as np


class _Location:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z

    def distance(self, other):
        return ((self.x - other.x) ** 2 +
                (self.y - other.y) ** 2 +
                (self.z - other.z) ** 2) ** 0.5

    def __add__(self, other):
        return _Location(
            self.x + other.x,
            self.y + other.y,
            self.z + other.z)

    def __sub__(self, other):
        return _Location(
            self.x - other.x,
            self.y - other.y,
            self.z - other.z)


class _Rotation:
    def __init__(self, yaw=0.0, pitch=0.0, roll=0.0):
        self.yaw = yaw
        self.pitch = pitch
        self.roll = roll


class _Transform:
    def __init__(self, location=None, yaw=0.0):
        self.location = location or _Location()
        self.rotation = _Rotation(yaw=yaw)

    def transform(self, location):
        return _Location(
            self.location.x + location.x,
            self.location.y + location.y,
            self.location.z + location.z)

    def get_forward_vector(self):
        yaw_rad = math.radians(self.rotation.yaw)
        return _Vector3D(math.cos(yaw_rad), math.sin(yaw_rad), 0.0)


class _Vector3D:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z


class _Color:
    def __init__(self, r=0, g=0, b=0, a=0):
        self.r = r
        self.g = g
        self.b = b
        self.a = a


class _Extent:
    def __init__(self, x=1.0, y=1.0, z=1.0):
        self.x = x
        self.y = y
        self.z = z


class _BoundingBox:
    def __init__(self, extent=None, location=None):
        self.extent = extent or _Extent()
        self.location = location or _Location()


sys.modules.setdefault(
    "carla",
    types.SimpleNamespace(
        Location=_Location,
        Transform=_Transform,
        Vector3D=_Vector3D,
        Color=_Color,
        Actor=object,
        Waypoint=object,
    ),
)


def test_cav_world_caches_sumo_speed_per_tick():
    from opencda.core.common.cav_world import CavWorld

    calls = []

    class _VehicleApi:
        @staticmethod
        def getSpeed(sumo_id):
            calls.append(sumo_id)
            return {"sumo-a": 7.5, "sumo-b": 3.0}[sumo_id]

    old_traci = sys.modules.get("traci")
    sys.modules["traci"] = types.SimpleNamespace(vehicle=_VehicleApi)

    try:
        cav_world = CavWorld()
        cav_world.update_sumo_vehicles({"sumo-a": 10, "sumo-b": 11})

        assert cav_world.get_sumo_speed_by_carla_id(10) == 7.5
        assert cav_world.get_sumo_speed_by_carla_id("10") == 7.5
        assert cav_world.get_sumo_speed_by_carla_id(11) == 3.0
        assert cav_world.get_sumo_speed_by_carla_id(999) == -1
        assert calls == ["sumo-a", "sumo-b"]

        cav_world.update_sumo_vehicles({"sumo-a": 10})
        assert cav_world.get_sumo_speed_by_carla_id(10) == 7.5
        assert calls == ["sumo-a", "sumo-b", "sumo-a"]
    finally:
        if old_traci is None:
            sys.modules.pop("traci", None)
        else:
            sys.modules["traci"] = old_traci


def test_cav_world_uses_sumo_speed_snapshot_before_traci():
    from opencda.core.common.cav_world import CavWorld

    class _VehicleApi:
        @staticmethod
        def getSpeed(sumo_id):
            raise AssertionError("snapshot speed should avoid TraCI getSpeed")

    old_traci = sys.modules.get("traci")
    sys.modules["traci"] = types.SimpleNamespace(vehicle=_VehicleApi)

    try:
        cav_world = CavWorld()
        cav_world.update_sumo_vehicles(
            {"sumo-a": 10, "sumo-b": 11},
            {"sumo-a": 7.5, "sumo-b": 3.0})

        assert cav_world.get_sumo_speed_by_carla_id(10) == 7.5
        assert cav_world.get_sumo_speed_by_carla_id("11") == 3.0
        assert cav_world.get_sumo_speed_by_carla_id(999) == -1
    finally:
        if old_traci is None:
            sys.modules.pop("traci", None)
        else:
            sys.modules["traci"] = old_traci


def test_cav_world_vehicle_actor_snapshot_reuses_same_frame():
    from opencda.core.common.cav_world import CavWorld

    class _ActorList(list):
        def filter(self, pattern):
            assert pattern == "*vehicle*"
            return self

    class _Snapshot:
        def __init__(self, frame):
            self.frame = frame

    class _World:
        def __init__(self):
            self.frame = 1
            self.calls = 0

        def get_snapshot(self):
            return _Snapshot(self.frame)

        def get_actors(self):
            self.calls += 1
            return _ActorList([object()])

    cav_world = CavWorld()
    world = _World()

    first = cav_world.get_vehicle_actor_snapshot(world)
    second = cav_world.get_vehicle_actor_snapshot(world)
    assert first is second
    assert world.calls == 1

    cav_world.update_sumo_vehicles({"sumo-a": 1})
    after_sumo_update = cav_world.get_vehicle_actor_snapshot(world)
    assert after_sumo_update is first
    assert world.calls == 1

    world.frame = 2
    third = cav_world.get_vehicle_actor_snapshot(world)
    assert third is not first
    assert world.calls == 2


def test_cav_world_vehicle_actor_snapshot_reuses_same_loaded_world_wrappers():
    from opencda.core.common.cav_world import CavWorld

    class _ActorList(list):
        def filter(self, pattern):
            assert pattern == "*vehicle*"
            return self

    class _Snapshot:
        def __init__(self, frame):
            self.frame = frame

    class _Map:
        name = "Town06"

    class _World:
        def __init__(self, actor):
            self.frame = 7
            self.calls = 0
            self.actor = actor

        def get_snapshot(self):
            return _Snapshot(self.frame)

        @staticmethod
        def get_map():
            return _Map()

        def get_actors(self):
            self.calls += 1
            return _ActorList([self.actor])

    cav_world = CavWorld()
    first_world = _World(object())
    same_loaded_world = _World(object())

    first = cav_world.get_vehicle_actor_snapshot(first_world)
    second = cav_world.get_vehicle_actor_snapshot(same_loaded_world)

    assert first is second
    assert first_world.calls == 1
    assert same_loaded_world.calls == 0

    same_loaded_world.frame = 8
    third = cav_world.get_vehicle_actor_snapshot(same_loaded_world)
    assert third is not first
    assert same_loaded_world.calls == 1


def test_cav_world_vehicle_actor_location_snapshot_reuses_same_frame():
    from opencda.core.common.cav_world import CavWorld

    class _Actor:
        def __init__(self, actor_id):
            self.id = actor_id
            self.location_calls = 0

        def get_location(self):
            self.location_calls += 1
            return ("loc", self.id, self.location_calls)

    class _ActorList(list):
        def filter(self, pattern):
            assert pattern == "*vehicle*"
            return self

    class _Snapshot:
        def __init__(self, frame):
            self.frame = frame

    class _World:
        def __init__(self, actors):
            self.frame = 1
            self.calls = 0
            self.actors = actors

        def get_snapshot(self):
            return _Snapshot(self.frame)

        def get_actors(self):
            self.calls += 1
            return _ActorList(self.actors)

    actors = [_Actor(1), _Actor(2)]
    cav_world = CavWorld()
    world = _World(actors)

    first = cav_world.get_vehicle_actor_location_snapshot(world)
    second = cav_world.get_vehicle_actor_location_snapshot(world)
    assert first is second
    assert world.calls == 1
    assert [actor.location_calls for actor in actors] == [1, 1]

    cav_world.update_sumo_vehicles({"sumo-a": 1})
    after_sumo_update = cav_world.get_vehicle_actor_location_snapshot(world)
    assert after_sumo_update is first
    assert world.calls == 1
    assert [actor.location_calls for actor in actors] == [1, 1]

    world.frame = 2
    third = cav_world.get_vehicle_actor_location_snapshot(world)
    assert third is not first
    assert world.calls == 2
    assert [actor.location_calls for actor in actors] == [2, 2]


def test_cav_world_vehicle_actor_location_snapshot_uses_world_snapshot():
    from opencda.core.common.cav_world import CavWorld

    class _Actor:
        def __init__(self, actor_id):
            self.id = actor_id
            self.location_calls = 0

        def get_location(self):
            self.location_calls += 1
            return _Location(x=-1.0)

    class _ActorList(list):
        def filter(self, pattern):
            assert pattern == "*vehicle*"
            return self

    class _ActorSnapshot:
        def __init__(self, location):
            self.transform = _Transform(location)

        def get_transform(self):
            return self.transform

    class _Snapshot:
        def __init__(self, frame):
            self.frame = frame

        def find(self, actor_id):
            return _ActorSnapshot(_Location(x=float(actor_id)))

    class _World:
        def __init__(self, actors):
            self.frame = 1
            self.calls = 0
            self.actors = actors

        def get_snapshot(self):
            return _Snapshot(self.frame)

        def get_actors(self):
            self.calls += 1
            return _ActorList(self.actors)

    actors = [_Actor(10), _Actor(11)]
    cav_world = CavWorld()
    world = _World(actors)

    first = cav_world.get_vehicle_actor_location_snapshot(world)

    assert [location.x for _, location in first] == [10.0, 11.0]
    assert [actor.location_calls for actor in actors] == [0, 0]


def test_obstacle_vehicle_skips_carla_velocity_when_sumo_speed_is_known():
    import carla
    from opencda.core.sensing.perception.obstacle_vehicle import \
        ObstacleVehicle

    class _Vehicle:
        id = 42
        type_id = "vehicle.test"
        attributes = {}
        bounding_box = types.SimpleNamespace(
            extent=types.SimpleNamespace(x=2.0, y=1.0, z=1.0),
            location=types.SimpleNamespace(x=0.0, y=0.0, z=0.0))

        def __init__(self):
            self.velocity_calls = 0

        def get_location(self):
            return carla.Location(x=1.0, y=2.0, z=0.0)

        def get_velocity(self):
            self.velocity_calls += 1
            return carla.Vector3D(9.0, 0.0, 0.0)

    vehicle = _Vehicle()
    obstacle = ObstacleVehicle(
        None,
        None,
        vehicle,
        None,
        {"sumo-a": 42},
        sumo_speed_lookup=lambda carla_id: 3.5,
        load_transform=False)

    assert vehicle.velocity_calls == 0
    assert obstacle.get_velocity().x == 3.5


def test_obstacle_vehicle_reads_carla_velocity_when_sumo_speed_missing():
    import carla
    from opencda.core.sensing.perception.obstacle_vehicle import \
        ObstacleVehicle

    class _Vehicle:
        id = 42
        type_id = "vehicle.test"
        attributes = {}
        bounding_box = types.SimpleNamespace(
            extent=types.SimpleNamespace(x=2.0, y=1.0, z=1.0),
            location=types.SimpleNamespace(x=0.0, y=0.0, z=0.0))

        def __init__(self):
            self.velocity_calls = 0

        def get_location(self):
            return carla.Location(x=1.0, y=2.0, z=0.0)

        def get_velocity(self):
            self.velocity_calls += 1
            return carla.Vector3D(9.0, 0.0, 0.0)

    vehicle = _Vehicle()
    obstacle = ObstacleVehicle(
        None,
        None,
        vehicle,
        None,
        {"sumo-a": 42},
        sumo_speed_lookup=lambda carla_id: -1,
        load_transform=False)

    assert vehicle.velocity_calls == 1
    assert obstacle.get_velocity().x == 9.0


def test_cav_world_traffic_light_actor_snapshot_reuses_same_frame():
    from opencda.core.common.cav_world import CavWorld

    class _ActorList(list):
        def __init__(self, *args):
            super().__init__(*args)
            self.filters = []

        def filter(self, pattern):
            self.filters.append(pattern)
            return self

    class _Snapshot:
        def __init__(self, frame):
            self.frame = frame

    class _World:
        def __init__(self):
            self.frame = 1
            self.calls = 0

        def get_snapshot(self):
            return _Snapshot(self.frame)

        def get_actors(self):
            self.calls += 1
            return _ActorList([object()])

    cav_world = CavWorld()
    world = _World()

    first = cav_world.get_traffic_light_actor_snapshot(world)
    second = cav_world.get_traffic_light_actor_snapshot(world)
    assert first is second
    assert world.calls == 1
    assert first.filters == ["traffic.traffic_light*"]

    world.frame = 2
    third = cav_world.get_traffic_light_actor_snapshot(world)
    assert third is not first
    assert world.calls == 2


def test_cav_world_traffic_light_info_snapshot_reuses_static_geometry():
    from opencda.core.common.cav_world import CavWorld

    class _ActorList(list):
        def filter(self, pattern):
            assert pattern == "traffic.traffic_light*"
            return self

    class _Snapshot:
        def __init__(self, frame):
            self.frame = frame

    class _TriggerVolume:
        location = _Location(1.0, 2.0, 0.0)
        extent = _Extent(x=0.0, y=0.0, z=1.0)

    class _TrafficLightActor:
        id = 7
        trigger_volume = _TriggerVolume()

        @staticmethod
        def get_transform():
            return _Transform(_Location(10.0, 20.0, 0.0), yaw=0.0)

    class _World:
        def __init__(self):
            self.calls = 0
            self.frame = 1

        def get_snapshot(self):
            return _Snapshot(self.frame)

        def get_actors(self):
            self.calls += 1
            return _ActorList([_TrafficLightActor()])

    class _Waypoint:
        def __init__(self, is_intersection=False):
            self.road_id = 42
            self.is_intersection = is_intersection
            self.transform = _Transform(_Location(11.0, 22.0, 1.0), yaw=0.0)

        def next(self, distance):
            return [_Waypoint(is_intersection=True)]

    class _Map:
        def __init__(self, name="Town06"):
            self.name = name
            self.calls = 0

        def get_waypoint(self, location):
            self.calls += 1
            return _Waypoint()

    cav_world = CavWorld()
    world = _World()
    same_loaded_world = _World()
    carla_map = _Map()
    same_loaded_map = _Map()

    first = cav_world.get_traffic_light_info_snapshot(world, carla_map)
    same_loaded_world.frame = 2
    second = cav_world.get_traffic_light_info_snapshot(
        same_loaded_world, same_loaded_map)

    assert first is second
    assert world.calls == 1
    assert same_loaded_world.calls == 0
    assert carla_map.calls == 1
    assert same_loaded_map.calls == 0
    assert first[0]["actor"].id == 7
    assert first[0]["road_id"] == 42


def test_spline2d_batch_matches_scalar_methods():
    from opencda.core.plan.spline import Spline2D

    sp = Spline2D(
        [0.0, 3.0, 6.0, 10.0, 15.0],
        [0.0, 1.0, -0.5, 2.0, 2.5],
    )
    s_values = np.arange(0.2, sp.s[-1] - 0.2, 0.17)
    x_values, y_values, yaw_values, curvature_values = sp.calc_many(s_values)

    scalar_x = []
    scalar_y = []
    scalar_yaw = []
    scalar_curvature = []
    for s in s_values:
        x, y = sp.calc_position(s)
        scalar_x.append(x)
        scalar_y.append(y)
        scalar_yaw.append(sp.calc_yaw(s))
        scalar_curvature.append(sp.calc_curvature(s))

    np.testing.assert_allclose(x_values, scalar_x)
    np.testing.assert_allclose(y_values, scalar_y)
    np.testing.assert_allclose(yaw_values, scalar_yaw)
    np.testing.assert_allclose(curvature_values, scalar_curvature)


def test_spline_thomas_solver_matches_dense_system():
    from opencda.core.plan.spline import Spline

    x = [0.0, 1.5, 3.0, 4.0, 7.5, 9.0]
    y = [0.0, 2.0, -1.0, 3.0, 1.5, 2.5]
    sp = Spline(x, y)
    h = np.diff(np.asarray(x, dtype=float))
    dense_c = np.linalg.solve(
        sp._Spline__calc_A(h),
        sp._Spline__calc_B(h))

    np.testing.assert_allclose(sp.c, dense_c, rtol=1e-12, atol=1e-12)


def test_adjacent_lane_collision_path_batch_matches_scalar_spline():
    from opencda.core.plan.collision_check import CollisionChecker
    from opencda.core.plan.spline import Spline2D

    class _Waypoint:
        def __init__(self, x, y):
            self.transform = _Transform(_Location(x, y, 0.0), yaw=0.0)

        def next(self, distance):
            loc = self.transform.location
            return [_Waypoint(loc.x + distance, loc.y + 0.35 * distance)]

        def previous(self, distance):
            loc = self.transform.location
            return [_Waypoint(loc.x - distance, loc.y - 0.35 * distance)]

    checker = CollisionChecker()
    ego_loc = _Location(0.0, 0.0, 0.0)
    target_wpt = _Waypoint(10.0, 2.0)

    rx, ry, ryaw = checker.adjacent_lane_collision_check(
        ego_loc=ego_loc,
        target_wpt=target_wpt,
        overtake=False,
        carla_map=None,
        world=None)

    diff_s = math.hypot(
        target_wpt.transform.location.x - ego_loc.x,
        target_wpt.transform.location.y - ego_loc.y) + 3
    target_wpt_previous = target_wpt.previous(diff_s)[0]
    target_wpt_middle = target_wpt_previous.next(diff_s / 2)[0]
    x = [
        target_wpt.transform.location.x,
        target_wpt_middle.transform.location.x,
        target_wpt_previous.transform.location.x,
    ]
    y = [
        target_wpt.transform.location.y,
        target_wpt_middle.transform.location.y,
        target_wpt_previous.transform.location.y,
    ]
    sp = Spline2D(x, y)
    s_values = np.arange(sp.s[0], sp.s[-1], 0.1)

    scalar_rx = []
    scalar_ry = []
    scalar_ryaw = []
    for s in s_values:
        ix, iy = sp.calc_position(s)
        scalar_rx.append(ix)
        scalar_ry.append(iy)
        scalar_ryaw.append(sp.calc_yaw(s))

    np.testing.assert_allclose(rx, scalar_rx)
    np.testing.assert_allclose(ry, scalar_ry)
    np.testing.assert_allclose(ryaw, scalar_ryaw)


def test_behavior_agent_obstacle_lane_id_cache_reuses_waypoint():
    from opencda.core.plan.behavior_agent import BehaviorAgent

    class _Waypoint:
        lane_id = 4

    class _Map:
        def __init__(self):
            self.calls = 0

        def get_waypoint(self, location):
            self.calls += 1
            return _Waypoint()

    class _Obstacle:
        @staticmethod
        def get_location():
            return _Location(x=1.0, y=2.0, z=0.0)

    agent = object.__new__(BehaviorAgent)
    agent._map = _Map()
    agent._obstacle_lane_id_cache = {}
    agent._waypoint_cache = {}
    obstacle = _Obstacle()

    assert agent.get_obstacle_lane_id(obstacle) == 4
    assert agent.get_obstacle_lane_id(obstacle) == 4
    assert agent._map.calls == 1


def test_behavior_agent_white_list_empty_skips_waypoint_lookup():
    from opencda.core.plan.behavior_agent import BehaviorAgent

    class _Map:
        def get_waypoint(self, location):
            raise AssertionError("white_list_match should not query map")

    agent = object.__new__(BehaviorAgent)
    agent._map = _Map()
    agent.white_list = []
    obstacles = [object(), object()]

    matched = agent.white_list_match(obstacles)
    assert matched == obstacles
    assert matched is not obstacles


def test_behavior_agent_white_list_reuses_waypoint_cache():
    from opencda.core.plan.behavior_agent import BehaviorAgent

    class _Waypoint:
        lane_id = 4

    class _Map:
        def __init__(self):
            self.calls = 0

        def get_waypoint(self, location):
            self.calls += 1
            return _Waypoint()

    class _Obstacle:
        def __init__(self, location):
            self._location = location

        def get_location(self):
            return self._location

    class _V2X:
        def __init__(self, location):
            self._pos = _Transform(location)

        def get_ego_pos(self):
            return self._pos

    class _VehicleManager:
        def __init__(self, location):
            self.v2x_manager = _V2X(location)

    agent = object.__new__(BehaviorAgent)
    agent._map = _Map()
    agent._waypoint_cache = {}
    agent.white_list = [_VehicleManager(_Location(x=100.0, y=100.0, z=0.0))]
    obstacles = [
        _Obstacle(_Location(x=1.0, y=2.0, z=0.0)),
        _Obstacle(_Location(x=4.0, y=2.0, z=0.0)),
    ]

    matched = agent.white_list_match(obstacles)

    assert matched == obstacles
    assert agent._map.calls == 3


def test_behavior_agent_ego_waypoint_cache_resets_per_tick():
    from opencda.core.plan.behavior_agent import BehaviorAgent

    class _Waypoint:
        lane_id = 4

    class _Map:
        def __init__(self):
            self.calls = 0

        def get_waypoint(self, location):
            self.calls += 1
            return _Waypoint()

    agent = object.__new__(BehaviorAgent)
    agent._map = _Map()
    agent._ego_pos = _Transform(_Location(x=1.0, y=2.0, z=0.0))
    agent._waypoint_cache = {}
    agent._ego_waypoint_cache_key = None
    agent._ego_waypoint_cache = None
    agent._ego_next_waypoint_cache = {}

    first = agent.get_ego_waypoint()
    second = agent.get_ego_waypoint()
    assert first is second
    assert agent._map.calls == 1

    agent._reset_tick_caches()
    third = agent.get_ego_waypoint()
    assert third is not first
    assert agent._map.calls == 2


def test_platooning_lane_change_feasible_reuses_target_waypoint():
    from opencda.core.application.platooning.platoon_behavior_agent import \
        PlatooningBehaviorAgent

    agent = object.__new__(PlatooningBehaviorAgent)
    agent._candidate_lane_waypoint = lambda *args, **kwargs: (_ for _ in ()).throw(
        AssertionError("target_wpt should be reused"))
    agent._build_obstacle_lane_cache = lambda: (_ for _ in ()).throw(
        AssertionError("provided obstacle cache should be reused"))
    agent.check_block = lambda target_wpt, obstacle_lane_cache: False
    target_wpt = types.SimpleNamespace(lane_id=3)

    assert agent.lane_change_feasible(
        "left", obstacle_lane_cache={3: []}, target_wpt=target_wpt)


def test_platooning_obstacle_lane_cache_reuses_same_tick_bucket():
    from opencda.core.application.platooning.platoon_behavior_agent import \
        PlatooningBehaviorAgent

    obstacles = [object(), object(), object()]
    lane_ids = {id(obstacles[0]): 1, id(obstacles[1]): 2, id(obstacles[2]): 1}
    calls = {"count": 0}

    agent = object.__new__(PlatooningBehaviorAgent)
    agent.obstacle_vehicles = obstacles
    agent._tick_obstacle_lane_cache = None
    agent._perf_start = lambda: 0.0
    agent._perf_add_elapsed = lambda *args, **kwargs: None

    def _lane_id(obstacle):
        calls["count"] += 1
        return lane_ids[id(obstacle)]

    agent.get_obstacle_lane_id = _lane_id

    first = agent._build_obstacle_lane_cache()
    second = agent._build_obstacle_lane_cache()

    assert first is second
    assert first[1] == [obstacles[0], obstacles[2]]
    assert first[2] == [obstacles[1]]
    assert calls["count"] == len(obstacles)


def test_platooning_obstacle_lane_cache_filters_far_block_candidates():
    from opencda.core.application.platooning.platoon_behavior_agent import \
        PlatooningBehaviorAgent

    class _Obstacle:
        def __init__(self, x, speed):
            self.loc = _Location(x=x, y=0.0, z=0.0)
            self.velocity = _Vector3D(speed, 0.0, 0.0)

        def get_location(self):
            return self.loc

        def get_velocity(self):
            return self.velocity

    near = _Obstacle(x=12.0, speed=0.0)
    far = _Obstacle(x=100.0, speed=0.0)
    behind = _Obstacle(x=-20.0, speed=0.0)
    target_wpt = types.SimpleNamespace(
        lane_id=3,
        transform=_Transform(_Location(x=15.0, y=0.0, z=0.0)))
    calls = []

    agent = object.__new__(PlatooningBehaviorAgent)
    agent.obstacle_vehicles = [near, far, behind]
    agent._tick_obstacle_lane_cache = None
    agent._ego_pos = _Transform(_Location(x=0.0, y=0.0, z=0.0))
    agent._ego_speed = 30.0
    agent.inter_gap = 0.6
    agent.emgc_lc_time = 3.0
    agent._perf_start = lambda: 0.0
    agent._perf_add_elapsed = lambda *args, **kwargs: None

    def _lane_id(obstacle):
        calls.append(obstacle)
        return 3

    agent.get_obstacle_lane_id = _lane_id

    cache = agent._build_obstacle_lane_cache(target_wpts=[target_wpt])

    assert cache == {3: [near]}
    assert calls == [near]
    assert agent._tick_obstacle_lane_cache is None


def test_platooning_candidate_lane_waypoint_reuses_ego_next():
    from opencda.core.application.platooning.platoon_behavior_agent import \
        PlatooningBehaviorAgent

    class _LaneWaypoint:
        def __init__(self, lane_id):
            self.lane_id = lane_id

    class _Waypoint:
        lane_id = 1

        def __init__(self):
            self.next_calls = 0

        def next(self, distance):
            self.next_calls += 1
            assert distance == 5
            return [self]

        @staticmethod
        def get_left_lane():
            return _LaneWaypoint(2)

        @staticmethod
        def get_right_lane():
            return _LaneWaypoint(3)

    class _Map:
        def __init__(self, waypoint):
            self.calls = 0
            self.waypoint = waypoint

        def get_waypoint(self, location):
            self.calls += 1
            return self.waypoint

    ego_wpt = _Waypoint()
    agent = object.__new__(PlatooningBehaviorAgent)
    agent._map = _Map(ego_wpt)
    agent._ego_pos = _Transform(_Location(x=1.0, y=2.0, z=0.0))
    agent._ego_speed = 0.0
    agent.emgc_lc_time = 3.0
    agent._waypoint_cache = {}
    agent._ego_waypoint_cache_key = None
    agent._ego_waypoint_cache = None
    agent._ego_next_waypoint_cache = {}

    assert agent._candidate_lane_waypoint("left").lane_id == 2
    assert agent._candidate_lane_waypoint("right").lane_id == 3
    assert agent._map.calls == 1
    assert ego_wpt.next_calls == 1


def test_platooning_front_scan_cache_reuses_same_tick_result():
    from opencda.core.application.platooning.platoon_behavior_agent import \
        PlatooningBehaviorAgent

    class _Obstacle:
        def __init__(self, actor_id, x):
            self.actor_id = actor_id
            self.loc = _Location(x=x, y=0.0, z=0.0)
            self.location_calls = 0

        def get_location(self):
            self.location_calls += 1
            return self.loc

        @staticmethod
        def get_velocity():
            return _Vector3D(4.0, 0.0, 0.0)

        @staticmethod
        def get_bounding_box():
            return _BoundingBox()

    far = _Obstacle(actor_id=1, x=20.0)
    near = _Obstacle(actor_id=2, x=8.0)
    behind = _Obstacle(actor_id=3, x=-2.0)

    agent = object.__new__(PlatooningBehaviorAgent)
    agent._ego_pos = _Transform(_Location(x=0.0, y=0.0, z=0.0))
    agent.obstacle_vehicles = [far, near, behind]
    agent.lat_thresh = 2.0
    agent._front_scan_cache = {}
    agent.vehicle_manager = types.SimpleNamespace()
    agent.v2x_manager = types.SimpleNamespace(
        check_in_platoon=lambda *args, **kwargs: False)
    agent.get_cached_waypoint = lambda loc: types.SimpleNamespace(lane_id=7)
    agent._is_cav_vehicle = lambda obstacle: False
    agent._get_debug_actor_id = lambda obstacle: obstacle.actor_id
    agent._perf_start = lambda: 0.0
    agent._perf_add_elapsed = lambda *args, **kwargs: None

    first = agent._scan_front_vehicle(
        exclude_platoon=False, exclude_cav=False)
    second = agent._scan_front_vehicle(
        exclude_platoon=False, exclude_cav=False)

    assert first == second
    assert first[0] is near
    assert sum(o.location_calls for o in [far, near, behind]) == 3

    agent._scan_front_vehicle(exclude_platoon=False, exclude_cav=True)
    assert sum(o.location_calls for o in [far, near, behind]) == 6


def test_vehicle_manager_collision_check_skips_impossible_lane_queries():
    from opencda.core.common.vehicle_manager import VehicleManager

    class _Box:
        extent = _Extent(x=1.0, y=1.0, z=1.0)

    class _Obstacle:
        def __init__(self, x):
            self.loc = _Location(x=x, y=0.0, z=0.0)

        def get_location(self):
            return self.loc

        @staticmethod
        def get_bounding_box():
            return _Box()

    behind = _Obstacle(-5.0)
    far = _Obstacle(20.0)
    near = _Obstacle(2.5)
    lane_queries = []

    agent = types.SimpleNamespace()
    agent.vehicle = types.SimpleNamespace(bounding_box=_Box())
    agent.obstacle_vehicles = [behind, far, near]
    agent.get_cached_waypoint = lambda loc: types.SimpleNamespace(lane_id=1)

    def _lane_id(obstacle):
        lane_queries.append(obstacle)
        return 1

    agent.get_obstacle_lane_id = _lane_id

    manager = object.__new__(VehicleManager)
    manager.agent = agent

    assert manager.check_collision(_Location(x=0.0, y=0.0, z=0.0))
    assert lane_queries == [near]


def test_sensor_transform_fast_bbox_matches_original_path():
    from opencda.core.sensing.perception import sensor_transformation as st

    class _Vehicle:
        def __init__(self):
            self.bounding_box = _BoundingBox(
                extent=_Extent(x=1.5, y=0.8, z=0.7),
                location=_Location(0.1, 0.0, 0.2),
            )
            self.transform = _Transform(_Location(12.0, 4.0, 0.3), yaw=8.0)

        def get_transform(self):
            return self.transform

    camera = types.SimpleNamespace(
        attributes={
            "image_size_x": "800",
            "image_size_y": "600",
            "fov": "100",
        }
    )
    camera_transform = _Transform(_Location(10.0, 2.0, 1.5), yaw=3.0)
    camera_k_matrix = st.get_camera_intrinsic(camera)
    world_sensor_matrix = np.linalg.inv(
        st.x_to_world_transformation(camera_transform))

    expected = st.get_2d_bb(_Vehicle(), camera, camera_transform)
    actual = st.get_2d_bb_with_matrices(
        _Vehicle(), camera_k_matrix, world_sensor_matrix)
    np.testing.assert_allclose(actual, expected)


def test_obstacle_vehicle_reuses_precomputed_location():
    from opencda.core.sensing.perception.obstacle_vehicle import \
        ObstacleVehicle

    class _Vehicle:
        id = 7
        type_id = "vehicle.test"
        attributes = {}
        bounding_box = _BoundingBox(
            extent=_Extent(x=1.0, y=0.5, z=0.5),
            location=_Location(0.0, 0.0, 0.0),
        )

        @staticmethod
        def get_location():
            raise AssertionError("precomputed location should be reused")

        @staticmethod
        def get_velocity():
            return _Vector3D(3.0, 0.0, 0.0)

    location = _Location(12.0, 5.0, 0.0)
    obstacle = ObstacleVehicle(
        None,
        None,
        _Vehicle(),
        None,
        {},
        load_transform=False,
        vehicle_location=location)

    assert obstacle.get_location() is location
    assert obstacle.get_velocity().x == 3.0


def _reference_collision_circle_check(
        checker, path_x, path_y, path_yaw, obstacle_vehicle, speed, carla_map,
        adjacent_check=False):
    from math import sin, cos
    import math
    from scipy import spatial

    distance_check = min(max(int(checker.time_ahead * speed / 0.1), 90),
                         len(path_x)) \
        if not adjacent_check else len(path_x)
    obstacle_vehicle_loc = obstacle_vehicle.get_location()
    obstacle_vehicle_yaw = \
        carla_map.get_waypoint(obstacle_vehicle_loc).transform.rotation.yaw

    collision_free = True
    for i in range(0, distance_check, 10):
        ptx, pty, yaw = path_x[i], path_y[i], path_yaw[i]

        circle_locations = np.zeros((len(checker._circle_offsets), 2))
        circle_offsets = np.array(checker._circle_offsets)
        circle_locations[:, 0] = ptx + circle_offsets * cos(yaw)
        circle_locations[:, 1] = pty + circle_offsets * sin(yaw)

        corrected_extent_x = obstacle_vehicle.bounding_box.extent.x * \
            math.cos(math.radians(obstacle_vehicle_yaw))
        corrected_extent_y = obstacle_vehicle.bounding_box.extent.y * \
            math.sin(math.radians(obstacle_vehicle_yaw))

        obstacle_vehicle_bbx_array = \
            np.array([[obstacle_vehicle_loc.x - corrected_extent_x,
                       obstacle_vehicle_loc.y - corrected_extent_y],
                      [obstacle_vehicle_loc.x - corrected_extent_x,
                       obstacle_vehicle_loc.y + corrected_extent_y],
                      [obstacle_vehicle_loc.x,
                       obstacle_vehicle_loc.y],
                      [obstacle_vehicle_loc.x + corrected_extent_x,
                       obstacle_vehicle_loc.y - corrected_extent_y],
                      [obstacle_vehicle_loc.x + corrected_extent_x,
                       obstacle_vehicle_loc.y + corrected_extent_y]])

        collision_dists = spatial.distance.cdist(
            obstacle_vehicle_bbx_array, circle_locations)
        collision_dists = np.subtract(collision_dists, checker._circle_radius)
        collision_free = collision_free and not np.any(collision_dists < 0)

        if not collision_free:
            break

    return collision_free


def test_collision_circle_check_matches_reference():
    from opencda.core.plan.collision_check import CollisionChecker

    class _Waypoint:
        def __init__(self, yaw):
            self.transform = _Transform(yaw=yaw)

    class _Map:
        @staticmethod
        def get_waypoint(location):
            return _Waypoint(yaw=0.0)

    class _Obstacle:
        def __init__(self, x, y):
            self.location = _Location(x=x, y=y, z=0.0)
            self.bounding_box = _BoundingBox(
                extent=_Extent(x=1.2, y=0.8, z=1.0),
                location=_Location(0.0, 0.0, 0.0),
            )

        def get_location(self):
            return self.location

    checker = CollisionChecker(time_ahead=1.2, circle_radius=1.0)
    path_x = np.linspace(0.0, 80.0, 801).tolist()
    path_y = [0.0] * len(path_x)
    path_yaw = [0.0] * len(path_x)

    for obstacle in (_Obstacle(20.0, 0.0), _Obstacle(20.0, 20.0)):
        expected = _reference_collision_circle_check(
            checker, path_x, path_y, path_yaw, obstacle, 10.0, _Map())
        actual = checker.collision_circle_check(
            path_x, path_y, path_yaw, obstacle, 10.0, _Map())
        assert actual == expected
