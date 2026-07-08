import importlib.util
import sys
import types
from types import SimpleNamespace


def _install_optional_test_doubles():
    if "carla" not in sys.modules:
        carla = types.ModuleType("carla")

        class Location:
            def __init__(self, x=0.0, y=0.0, z=0.0):
                self.x = x
                self.y = y
                self.z = z

            def __add__(self, other):
                return Location(
                    self.x + getattr(other, "x", 0.0),
                    self.y + getattr(other, "y", 0.0),
                    self.z + getattr(other, "z", 0.0))

        class Rotation:
            def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
                self.pitch = pitch
                self.yaw = yaw
                self.roll = roll

        class Transform:
            def __init__(self, location=None, rotation=None):
                self.location = location if location is not None else Location()
                self.rotation = rotation if rotation is not None else Rotation()

        class Color:
            def __init__(self, r=0, g=0, b=0, a=0):
                self.r = r
                self.g = g
                self.b = b
                self.a = a

        class VehicleControl:
            def __init__(self, throttle=0.0, steer=0.0, brake=0.0):
                self.throttle = throttle
                self.steer = steer
                self.brake = brake

        class LaneChange:
            Left = 1
            Right = 2
            Both = 3
            None_ = 0

        class LaneType:
            Driving = 1

        carla.Location = Location
        carla.Rotation = Rotation
        carla.Transform = Transform
        carla.Color = Color
        carla.VehicleControl = VehicleControl
        carla.LaneChange = LaneChange
        carla.LaneType = LaneType
        sys.modules["carla"] = carla

    if importlib.util.find_spec("networkx") is None:
        sys.modules.setdefault("networkx", types.ModuleType("networkx"))

    if importlib.util.find_spec("matplotlib") is None:
        matplotlib = types.ModuleType("matplotlib")
        pyplot = types.ModuleType("matplotlib.pyplot")
        sys.modules.setdefault("matplotlib", matplotlib)
        sys.modules.setdefault("matplotlib.pyplot", pyplot)


_install_optional_test_doubles()

from opencda.core.application.platooning.fsm import FSM
from opencda.core.application.platooning.gfs.config.constants import \
    GFSOutputRange
from opencda.core.application.platooning.platoon_behavior_agent import \
    PlatooningBehaviorAgent
from opencda.core.application.platooning.platooning_manager import \
    PlatooningManager


class DummyCavWorld:
    def update_platooning(self, _manager):
        pass


class DummyPlatoonManager:
    def __init__(self):
        self.lane_choice = None

    def set_lane_choice(self, choice):
        self.lane_choice = choice


class DummyVehicleManager:
    def __init__(self):
        self.lane_choice = None
        self.left_block = False
        self.right_block = False
        self.debug_reason = ""
        self.debug_dece_needed = None
        self.debug_status_before = ""
        self.debug_status_after = ""
        self.debug_front_actor_id = None
        self.debug_front_status = ""
        self.informed = False
        self.obstacle_veh_loc = None
        self.obstacle_veh_spd = None
        self.obstacle_veh_box = None

    def set_lane_choice(self, choice):
        self.lane_choice = choice


class DummyV2X:
    def __init__(self, status, platoon_manager=None, front=None,
                 is_first=True):
        self.status = status
        self.platoon_manager = platoon_manager or DummyPlatoonManager()
        self.front = front
        self.is_first = is_first

    def get_platoon_status(self):
        return self.status

    def set_platoon_status(self, status):
        self.status = status

    def get_platoon_front_rear(self):
        return self.front, None

    def get_whether_platoon_first(self):
        return self.is_first

    def in_platoon(self):
        return True

    def get_platoon_manager(self):
        return self.platoon_manager, None


def _box():
    return SimpleNamespace(
        extent=SimpleNamespace(x=2.0, y=1.0, z=1.0))


def _loc(x=20.0, y=0.0, z=0.0):
    return sys.modules["carla"].Location(x, y, z)


class DummyWaypoint:
    def __init__(self, lane_id, x=0.0, y=0.0):
        self.lane_id = lane_id
        self.transform = SimpleNamespace(location=_loc(x, y, 0.0))
        self._left = None
        self._right = None

    def get_left_lane(self):
        return self._left

    def get_right_lane(self):
        return self._right


class DummyObstacle:
    def __init__(self, location, vx=0.0):
        self._location = location
        self._velocity = SimpleNamespace(x=vx)

    def get_location(self):
        return self._location

    def get_velocity(self):
        return self._velocity


class DummyCavLocationManager:
    def __init__(self, actor_id, location):
        self.vehicle = SimpleNamespace(id=actor_id)
        self.v2x_manager = SimpleNamespace(
            get_ego_pos=lambda: SimpleNamespace(location=location))


class DummyCavWorldWithManagers:
    def __init__(self, managers):
        self._managers = managers

    def get_vehicle_managers(self):
        return self._managers


def _make_agent(status=FSM.WAITING_LANE_CHANGING, dece_needed=5.0,
                lane_options=None, lane_choice=None, abort_allowed=True,
                feasible_at_time=None):
    agent = object.__new__(PlatooningBehaviorAgent)
    agent.fsm_dynamic_switch_enabled = True
    agent.fsm_dynamic_switch_cooldown = 0.0
    agent.fsm_dynamic_decel_hysteresis = 0.2
    agent.fsm_dynamic_abort_lane_change_enabled = True
    agent.fsm_lane_change_abort_offset = 0.7
    agent.fsm_lane_change_commit_offset = 1.3
    agent.fsm_waiting_direction_confirm_time = 0.0
    agent.fsm_waiting_direction_switch_margin = 0.0
    agent.fsm_committed_lc_replan_enabled = True
    agent.fsm_committed_lc_min_time = 1.0
    agent.fsm_committed_lc_time_step = 0.5
    agent.emgc_lc_time = 2.5
    agent._sim_time = 10.0
    agent._last_dynamic_switch_time = -999.0
    agent._waiting_preferred_direction = None
    agent._waiting_preferred_since = None
    agent._dynamic_lc_time_override = None
    agent._lc_destination_set = False
    agent._lc_finish_stable_count = 0
    agent._lc_target_lane_id = None
    agent._lc_target_lane_locked = False
    agent._lc_committed_latched = False
    agent._lc_tail_origin_lane_id = 1
    agent._ego_speed = 90.0
    agent._ego_pos = SimpleNamespace(
        location=_loc(0.0, 0.0, 0.0),
        rotation=sys.modules["carla"].Rotation(yaw=0.0))
    agent.accept_dece = 4.0
    agent.vehicle = SimpleNamespace(bounding_box=_box())
    agent.vehicle_manager = DummyVehicleManager()
    agent.vehicle_manager.set_lane_choice(lane_choice)
    agent.v2x_manager = DummyV2X(status)
    trajectory = []
    agent._local_planner = SimpleNamespace(
        get_trajectory=lambda: trajectory)
    lane_options = lane_options or {"left": False, "right": False}
    feasible_at_time = feasible_at_time or (
        lambda direction, lane_time: lane_options.get(direction, False))

    agent._select_active_gfs_hazard = lambda _collision=None: (
        True, _loc(), 0.0, _box(), "test")
    agent._refresh_gfs_event_if_due = lambda *_args: None
    agent.calcu_decele = lambda *_args: dece_needed
    agent._evaluate_lane_options = lambda: dict(lane_options)
    agent._lane_change_abort_allowed = lambda: abort_allowed
    agent._lane_change_feasible_at_time = \
        lambda direction, lane_time, _cache=None: feasible_at_time(
            direction, lane_time)
    agent._build_obstacle_lane_cache = lambda: {}

    def set_status_debug(new_status, reason, value=None,
                         front_vehicle_manager=None):
        agent.vehicle_manager.debug_reason = reason
        agent.vehicle_manager.debug_dece_needed = value
        agent.vehicle_manager.debug_status_before = \
            agent.v2x_manager.status.name
        agent.vehicle_manager.debug_status_after = new_status.name
        agent.v2x_manager.set_platoon_status(new_status)

    agent._set_platoon_status_debug = set_status_debug
    return agent


def test_gfs_event_refresh_keeps_event_id_and_tracks_delta():
    manager = PlatooningManager(
        {"max_capacity": 6, "gfs_event_duration": 18.0},
        DummyCavWorld())
    first_snapshot = SimpleNamespace()
    context = manager.begin_gfs_event(
        first_snapshot,
        threshold=4.0,
        normalized_output=0.4,
        trigger_ttc=3.0,
        source="trigger",
        start_time=17.0)

    assert first_snapshot.event_id == context["event_id"]
    assert not manager.should_refresh_gfs_event(17.4, 0.5)
    assert manager.should_refresh_gfs_event(17.5, 0.5)

    next_snapshot = SimpleNamespace()
    refreshed = manager.refresh_gfs_event(
        next_snapshot,
        threshold=5.25,
        normalized_output=0.53,
        trigger_ttc=2.5,
        source="rolling",
        update_time=17.5)

    assert refreshed["event_id"] == context["event_id"]
    assert refreshed["update_seq"] == 1
    assert refreshed["last_threshold"] == 4.0
    assert refreshed["threshold_delta"] == 1.25
    assert next_snapshot.event_id == context["event_id"]


def test_gfs_rolling_disabled_returns_existing_context_without_rebuild():
    agent = _make_agent()
    context = {"active": True, "threshold": 4.0}
    agent.gfs_enabled = True
    agent.gfs_dynamic_rolling_enabled = False
    agent._get_gfs_context = lambda: context
    agent._build_gfs_snapshot = lambda *_args: (
        (_ for _ in ()).throw(AssertionError("snapshot should not rebuild")))

    result = PlatooningBehaviorAgent._refresh_gfs_event_if_due(
        agent, "disabled", _loc(), 0.0, _box())

    assert result == context


def test_initial_gfs_threshold_override_is_not_used_by_rolling_refresh():
    agent = _make_agent()
    agent.gfs_enabled = True
    agent.gfs_dynamic_rolling_enabled = True
    agent.gfs_roll_period = 0.5
    agent.gfs_initial_threshold_override = 3.0
    agent._gfs_output_range = GFSOutputRange(minimum=1.0, maximum=9.0)
    agent._gfs_event_duration = 18.0
    agent._gfs_local_context = {
        "active": False,
        "event_id": None,
        "threshold": None,
        "normalized_output": None,
        "trigger_ttc": None,
        "source": "",
        "start_time": None,
        "end_time": None,
        "snapshot": None,
        "update_seq": 0,
        "last_update_time": None,
        "last_threshold": None,
        "threshold_delta": 0.0,
        "refresh_source": "",
    }
    agent._sim_time = 17.0
    agent._get_platoon_manager = lambda: None
    agent._compute_gfs_trigger_ttc = lambda *_args: 3.5
    agent._build_gfs_snapshot = lambda *_args: SimpleNamespace(features={})
    agent._sync_gfs_state = lambda: None
    agent._perf_start = lambda: None
    agent._perf_add_elapsed = lambda *_args: None

    class Policy:
        def __init__(self):
            self.value = 8.0

        def compute_event_threshold(self, snapshot):
            snapshot.output_threshold = self.value
            snapshot.features["gfs_normalized_output"] = 0.875
            return self.value

    policy = Policy()
    agent._gfs_policy = policy

    context = PlatooningBehaviorAgent._start_gfs_event_if_needed(
        agent, "test", _loc(), 0.0, _box())

    assert context["threshold"] == 3.0
    assert context["normalized_output"] == 0.25
    assert context["snapshot"].features["gfs_initial_threshold_override"] == \
        3.0

    policy.value = 7.0
    agent._sim_time = 17.5

    refreshed = PlatooningBehaviorAgent._refresh_gfs_event_if_due(
        agent, "test", _loc(), 0.0, _box())

    assert refreshed["threshold"] == 7.0
    assert refreshed["last_threshold"] == 3.0
    assert refreshed["update_seq"] == 1


def test_dynamic_switch_disabled_does_not_probe_hazard_or_change_status():
    agent = _make_agent(status=FSM.WAITING_LANE_CHANGING, dece_needed=3.0)
    agent.fsm_dynamic_switch_enabled = False
    agent._select_active_gfs_hazard = lambda *_args: (
        (_ for _ in ()).throw(AssertionError("hazard should not be probed")))

    result = agent._dynamic_reconsider_emergency_state(
        FSM.WAITING_LANE_CHANGING, None, None, None, None)

    assert result == FSM.WAITING_LANE_CHANGING
    assert agent.v2x_manager.get_platoon_status() == \
        FSM.WAITING_LANE_CHANGING


def test_waiting_direction_can_be_reselected_after_lane_availability_changes():
    agent = _make_agent(lane_options={"left": False, "right": True})

    assert agent._choose_waiting_lane_direction(
        {"left": False, "right": True}) is None
    assert agent._choose_waiting_lane_direction(
        {"left": False, "right": True}) == "right"
    assert agent._waiting_preferred_direction == "right"

    assert agent._choose_waiting_lane_direction(
        {"left": True, "right": False}) is None
    assert agent._choose_waiting_lane_direction(
        {"left": True, "right": False}) == "left"
    assert agent._waiting_preferred_direction == "left"


def test_waiting_switches_back_to_decelerating_when_threshold_now_allows():
    agent = _make_agent(
        status=FSM.WAITING_LANE_CHANGING,
        dece_needed=3.7,
        lane_options={"left": True, "right": True})

    new_status = agent._dynamic_reconsider_emergency_state(
        FSM.WAITING_LANE_CHANGING, None, None, None, None)

    assert new_status == FSM.EMERGENCY_DECELERATING
    assert agent.v2x_manager.get_platoon_status() == \
        FSM.EMERGENCY_DECELERATING
    assert agent.vehicle_manager.lane_choice is None


def test_decelerating_moves_to_waiting_when_braking_insufficient_and_blocked():
    agent = _make_agent(
        status=FSM.EMERGENCY_DECELERATING,
        dece_needed=4.5,
        lane_options={"left": False, "right": False})

    new_status = agent._dynamic_reconsider_emergency_state(
        FSM.EMERGENCY_DECELERATING, None, None, None, None)

    assert new_status == FSM.WAITING_LANE_CHANGING
    assert agent.v2x_manager.get_platoon_status() == \
        FSM.WAITING_LANE_CHANGING
    assert agent.vehicle_manager.debug_reason == \
        "dynamic_decel_to_waiting_blocked"


def test_waiting_starts_lane_change_after_direction_confirmation():
    agent = _make_agent(
        status=FSM.WAITING_LANE_CHANGING,
        dece_needed=4.5,
        lane_options={"left": True, "right": False})

    first_status = agent._dynamic_reconsider_emergency_state(
        FSM.WAITING_LANE_CHANGING, None, None, None, None)
    second_status = agent._dynamic_reconsider_emergency_state(
        FSM.WAITING_LANE_CHANGING, None, None, None, None)

    assert first_status == FSM.WAITING_LANE_CHANGING
    assert second_status == FSM.LEADER_LANE_CHANGING
    assert agent.vehicle_manager.lane_choice == "left"
    assert agent.v2x_manager.platoon_manager.lane_choice == "right"


def test_dynamic_lane_change_with_no_direction_defers_to_initial_selection():
    agent = _make_agent(
        status=FSM.EMERGENCY_LANE_CHANGING,
        dece_needed=4.5,
        lane_options={"left": False, "right": True},
        lane_choice=None,
        abort_allowed=True)

    new_status = agent._dynamic_reconsider_emergency_state(
        FSM.EMERGENCY_LANE_CHANGING, None, None, None, None)

    assert new_status == FSM.EMERGENCY_LANE_CHANGING
    assert agent.vehicle_manager.lane_choice is None
    assert agent.v2x_manager.platoon_manager.lane_choice is None


def _front_manager_for_clear_wait(direction, y=0.0, yaw=0.0):
    pose = SimpleNamespace(
        location=_loc(0.0, y, 0.0),
        rotation=sys.modules["carla"].Rotation(yaw=yaw))
    front_v2x = SimpleNamespace(get_ego_pos=lambda: pose)
    return SimpleNamespace(lane_choice=direction, v2x_manager=front_v2x)


def test_front_clear_wait_keeps_same_direction_order_gate():
    agent = _make_agent()
    front = _front_manager_for_clear_wait("right")
    agent.get_cached_waypoint = lambda loc: SimpleNamespace(
        lane_id=-6,
        transform=SimpleNamespace(location=_loc(loc.x, 0.0, 0.0)))

    wait_needed = PlatooningBehaviorAgent._front_clear_lane_wait_needed(
        agent, front, FSM.LEADER_LANE_CHANGING, -6, "right")

    assert wait_needed


def test_front_clear_wait_skips_opposite_direction_order_gate():
    agent = _make_agent()
    front = _front_manager_for_clear_wait("right")
    agent.get_cached_waypoint = lambda loc: SimpleNamespace(
        lane_id=-6,
        transform=SimpleNamespace(location=_loc(loc.x, 0.0, 0.0)))

    wait_needed = PlatooningBehaviorAgent._front_clear_lane_wait_needed(
        agent, front, FSM.LEADER_LANE_CHANGING, -6, "left")

    assert not wait_needed


def test_preline_lane_change_switches_to_other_feasible_direction():
    agent = _make_agent(
        status=FSM.LEADER_LANE_CHANGING,
        dece_needed=4.5,
        lane_options={"left": True, "right": False},
        lane_choice="right",
        abort_allowed=True)

    new_status = agent._dynamic_reconsider_emergency_state(
        FSM.LEADER_LANE_CHANGING, None, None, None, None)

    assert new_status == FSM.LEADER_LANE_CHANGING
    assert agent.vehicle_manager.lane_choice == "left"
    assert agent.vehicle_manager.debug_reason == \
        "dynamic_lane_change_switch_left"


def test_preline_lane_change_returns_to_waiting_when_both_sides_blocked():
    agent = _make_agent(
        status=FSM.LEADER_LANE_CHANGING,
        dece_needed=4.5,
        lane_options={"left": False, "right": False},
        lane_choice="right",
        abort_allowed=True)

    new_status = agent._dynamic_reconsider_emergency_state(
        FSM.LEADER_LANE_CHANGING, None, None, None, None)

    assert new_status == FSM.WAITING_LANE_CHANGING
    assert agent.vehicle_manager.lane_choice is None
    assert agent.vehicle_manager.debug_reason == \
        "dynamic_lane_change_to_waiting_blocked"


def test_preline_lane_change_keeps_current_feasible_direction_when_threshold_allows():
    agent = _make_agent(
        status=FSM.EMERGENCY_LANE_CHANGING,
        dece_needed=3.6,
        lane_options={"left": False, "right": True},
        lane_choice="right",
        abort_allowed=True)

    new_status = agent._dynamic_reconsider_emergency_state(
        FSM.EMERGENCY_LANE_CHANGING, None, None, None, None)

    assert new_status == FSM.EMERGENCY_LANE_CHANGING
    assert agent.vehicle_manager.lane_choice == "right"


def test_lane_change_commitment_latches_after_offset_threshold():
    agent = _make_agent(lane_choice="right", abort_allowed=True)
    agent._lc_tail_origin_lane_id = -6
    agent._lc_target_lane_locked = False
    agent._lc_committed_latched = False
    agent._ego_pos.location = _loc(0.0, 1.4, 0.0)
    agent.get_ego_waypoint = lambda: SimpleNamespace(
        lane_id=-6,
        transform=SimpleNamespace(location=_loc(0.0, 0.0, 0.0)))

    assert PlatooningBehaviorAgent._lane_change_committed(agent)
    agent._ego_pos.location = _loc(0.0, 0.1, 0.0)

    assert PlatooningBehaviorAgent._lane_change_committed(agent)
    assert not PlatooningBehaviorAgent._lane_change_abort_allowed(agent)


def test_committed_feasibility_uses_locked_target_lane():
    agent = _make_agent(lane_choice="left", abort_allowed=False)
    agent._lc_target_lane_id = -5
    agent._ego_speed = 90.0
    agent.inter_gap = 0.6
    agent._ego_pos.location = _loc(100.0, 152.0, 0.0)

    base = DummyWaypoint(-7, x=105.0, y=152.0)
    adjacent_left = DummyWaypoint(-6, x=105.0, y=148.0)
    locked_target = DummyWaypoint(-5, x=105.0, y=144.0)
    base._left = adjacent_left
    adjacent_left._left = locked_target

    blocking_adjacent = DummyObstacle(_loc(101.0, 148.0, 0.0), vx=0.0)
    agent.obstacle_vehicles = [blocking_adjacent]
    agent.get_ego_next_waypoints = lambda _distance: [base]
    agent.get_obstacle_lane_id = lambda _vehicle: -6

    target_wpt = PlatooningBehaviorAgent._candidate_lane_waypoint_at_time(
        agent, "left", 2.5)

    assert target_wpt.lane_id == -5
    assert PlatooningBehaviorAgent._lane_change_feasible_at_time(
        agent, "left", 2.5)


def test_committed_lane_change_shortens_time_when_replan_is_feasible():
    def feasible_at_time(_direction, lane_time):
        return lane_time <= 1.5

    agent = _make_agent(
        status=FSM.LEADER_LANE_CHANGING,
        dece_needed=4.5,
        lane_choice="right",
        abort_allowed=False,
        feasible_at_time=feasible_at_time)

    new_status = agent._dynamic_reconsider_emergency_state(
        FSM.LEADER_LANE_CHANGING, None, None, None, None)

    assert new_status == FSM.LEADER_LANE_CHANGING
    assert agent._dynamic_lc_time_override == 1.5
    assert agent._lane_change_time() == 1.5
    assert agent.vehicle_manager.debug_reason == \
        "dynamic_committed_replan_1.50s"


def test_dynamic_hazard_skips_platoon_nearest_and_uses_informed_obstacle():
    agent = object.__new__(PlatooningBehaviorAgent)
    agent.vehicle_manager = DummyVehicleManager()
    agent.vehicle_manager.informed = True
    agent.vehicle_manager.obstacle_veh_loc = _loc(80.0, 0.0, 0.0)
    agent.vehicle_manager.obstacle_veh_spd = 0.0
    agent.vehicle_manager.obstacle_veh_box = _box()
    cav_loc = _loc(20.0, 0.0, 0.0)
    agent.v2x_manager = SimpleNamespace(
        cav_world=DummyCavWorldWithManagers({
            "front": DummyCavLocationManager(7, cav_loc)
        }),
        check_in_platoon=lambda _loc, _vm: False)
    agent._emergency_obstacle_hold_ticks = 0
    agent._emergency_obstacle_loc = None
    agent._emergency_obstacle_box = None

    has_hazard, loc, _, _, source = \
        PlatooningBehaviorAgent._select_active_gfs_hazard(
            agent,
            {"nearest_veh_info": {
                "pos": cav_loc,
                "spd": 4.0,
                "bounding_box": _box()
            }})

    assert has_hazard
    assert loc.x == 80.0
    assert source == "informed"


def test_dynamic_reconsider_ignores_current_platoon_front_without_global_hazard():
    agent = _make_agent(
        status=FSM.EMERGENCY_DECELERATING,
        dece_needed=float("inf"),
        lane_options={"left": True, "right": False})
    agent._select_active_gfs_hazard = lambda _collision=None: (
        False, None, None, None, "none")
    agent._is_platoon_hazard_candidate = lambda loc: loc.x == 20.0

    new_status = agent._dynamic_reconsider_emergency_state(
        FSM.EMERGENCY_DECELERATING, None, _loc(20.0), 0.0, _box())

    assert new_status == FSM.EMERGENCY_DECELERATING
    assert agent.vehicle_manager.lane_choice is None


def test_informed_obstacle_is_propagated_while_decelerating():
    calls = []
    agent = object.__new__(PlatooningBehaviorAgent)
    agent.vehicle_manager = DummyVehicleManager()
    agent.vehicle_manager.informed = True
    agent.vehicle_manager.obstacle_veh_loc = _loc(90.0, 0.0, 0.0)
    agent.vehicle_manager.obstacle_veh_spd = 0.0
    agent.vehicle_manager.obstacle_veh_box = _box()
    agent.v2x_manager = SimpleNamespace(
        cav_world=DummyCavWorldWithManagers({}),
        check_in_platoon=lambda _loc, _vm: False,
        inform_rear_veh_collision=lambda loc, spd, box:
            calls.append((loc, spd, box)))

    PlatooningBehaviorAgent._propagate_informed_emergency_obstacle(agent)

    assert len(calls) == 1
    assert calls[0][0].x == 90.0


def test_committed_replan_reuses_lane_cache_across_time_candidates():
    cache_calls = []
    checked_times = []

    agent = _make_agent(
        status=FSM.LEADER_LANE_CHANGING,
        dece_needed=4.5,
        lane_choice="right",
        abort_allowed=False,
        feasible_at_time=lambda _direction, lane_time: lane_time <= 1.5)
    agent._build_obstacle_lane_cache = lambda: cache_calls.append(True) or {
        -7: []
    }

    def feasible_with_cache(_direction, lane_time, obstacle_lane_cache=None):
        checked_times.append(lane_time)
        assert obstacle_lane_cache == {-7: []}
        return lane_time <= 1.5

    agent._lane_change_feasible_at_time = feasible_with_cache

    new_status = agent._dynamic_reconsider_emergency_state(
        FSM.LEADER_LANE_CHANGING, None, None, None, None)

    assert new_status == FSM.LEADER_LANE_CHANGING
    assert len(cache_calls) == 1
    assert checked_times[0] == agent.emgc_lc_time
    assert agent._dynamic_lc_time_override == 1.5


def test_committed_lane_change_returns_to_waiting_when_min_time_still_collides():
    attempted_times = []

    def collides_for_every_time(_direction, lane_time):
        attempted_times.append(lane_time)
        return False

    agent = _make_agent(
        status=FSM.LEADER_LANE_CHANGING,
        dece_needed=4.5,
        lane_choice="right",
        abort_allowed=False,
        feasible_at_time=collides_for_every_time)

    new_status = agent._dynamic_reconsider_emergency_state(
        FSM.LEADER_LANE_CHANGING, None, None, None, None)

    assert new_status == FSM.WAITING_LANE_CHANGING
    assert agent.vehicle_manager.lane_choice is None
    assert agent._dynamic_lc_time_override is None
    assert min(attempted_times) == agent.fsm_committed_lc_min_time
    assert agent.vehicle_manager.debug_reason == \
        "dynamic_committed_replan_failed"


def test_target_lane_reached_defers_dynamic_recheck_to_finish_logic():
    def fail_if_called(_direction, _lane_time):
        raise AssertionError("target-lane finish should run before recheck")

    agent = _make_agent(
        status=FSM.EMERGENCY_LANE_CHANGING,
        dece_needed=4.5,
        lane_choice="right",
        abort_allowed=False,
        feasible_at_time=fail_if_called)
    agent._lc_target_lane_id = -7
    agent.get_ego_waypoint = lambda: SimpleNamespace(
        lane_id=-7,
        transform=SimpleNamespace(location=_loc(0.0, 0.0, 0.0)))

    new_status = agent._dynamic_reconsider_emergency_state(
        FSM.EMERGENCY_LANE_CHANGING, None, None, None, None)

    assert new_status == FSM.EMERGENCY_LANE_CHANGING
    assert agent.vehicle_manager.lane_choice == "right"


def test_twenty_synthetic_dynamic_fsm_cases_are_stable():
    def always_feasible(_direction, _lane_time):
        return True

    def never_feasible(_direction, _lane_time):
        return False

    def feasible_at_or_below(limit):
        return lambda _direction, lane_time: lane_time <= limit

    cases = [
        {
            "name": "disabled_keeps_waiting",
            "status": FSM.WAITING_LANE_CHANGING,
            "dece": 3.0,
            "options": {"left": True, "right": True},
            "enabled": False,
            "expected_status": FSM.WAITING_LANE_CHANGING,
        },
        {
            "name": "no_hazard_keeps_decelerating",
            "status": FSM.EMERGENCY_DECELERATING,
            "dece": 5.0,
            "options": {"left": True, "right": True},
            "no_hazard": True,
            "expected_status": FSM.EMERGENCY_DECELERATING,
        },
        {
            "name": "non_emergency_status_unchanged",
            "status": FSM.MAINTINING,
            "dece": 5.0,
            "options": {"left": True, "right": True},
            "expected_status": FSM.MAINTINING,
        },
        {
            "name": "waiting_to_decelerating",
            "status": FSM.WAITING_LANE_CHANGING,
            "dece": 3.6,
            "options": {"left": True, "right": True},
            "expected_status": FSM.EMERGENCY_DECELERATING,
            "expected_lane": None,
        },
        {
            "name": "waiting_stays_blocked",
            "status": FSM.WAITING_LANE_CHANGING,
            "dece": 4.6,
            "options": {"left": False, "right": False},
            "expected_status": FSM.WAITING_LANE_CHANGING,
            "expected_lane": None,
        },
        {
            "name": "waiting_confirms_left_lane_change",
            "status": FSM.WAITING_LANE_CHANGING,
            "dece": 4.6,
            "options": {"left": True, "right": False},
            "preferred": "left",
            "expected_status": FSM.LEADER_LANE_CHANGING,
            "expected_lane": "left",
        },
        {
            "name": "waiting_confirms_right_lane_change",
            "status": FSM.WAITING_LANE_CHANGING,
            "dece": 4.6,
            "options": {"left": False, "right": True},
            "preferred": "right",
            "expected_status": FSM.LEADER_LANE_CHANGING,
            "expected_lane": "right",
        },
        {
            "name": "waiting_cooldown_prevents_decelerating_switch",
            "status": FSM.WAITING_LANE_CHANGING,
            "dece": 3.6,
            "options": {"left": False, "right": False},
            "cooldown": True,
            "expected_status": FSM.WAITING_LANE_CHANGING,
        },
        {
            "name": "decelerating_stays_when_threshold_enough",
            "status": FSM.EMERGENCY_DECELERATING,
            "dece": 4.1,
            "options": {"left": True, "right": True},
            "expected_status": FSM.EMERGENCY_DECELERATING,
        },
        {
            "name": "decelerating_to_waiting_when_blocked",
            "status": FSM.EMERGENCY_DECELERATING,
            "dece": 4.6,
            "options": {"left": False, "right": False},
            "expected_status": FSM.WAITING_LANE_CHANGING,
        },
        {
            "name": "decelerating_to_left_lane_change",
            "status": FSM.EMERGENCY_DECELERATING,
            "dece": 4.6,
            "options": {"left": True, "right": False},
            "preferred": "left",
            "expected_status": FSM.LEADER_LANE_CHANGING,
            "expected_lane": "left",
        },
        {
            "name": "decelerating_first_confirmation_waits",
            "status": FSM.EMERGENCY_DECELERATING,
            "dece": 4.6,
            "options": {"left": True, "right": False},
            "expected_status": FSM.EMERGENCY_DECELERATING,
            "expected_lane": None,
        },
        {
            "name": "preline_keeps_feasible_direction_when_threshold_allows",
            "status": FSM.LEADER_LANE_CHANGING,
            "dece": 3.6,
            "options": {"left": False, "right": True},
            "lane": "right",
            "abort": True,
            "expected_status": FSM.LEADER_LANE_CHANGING,
            "expected_lane": "right",
        },
        {
            "name": "preline_keeps_current_feasible_direction",
            "status": FSM.LEADER_LANE_CHANGING,
            "dece": 4.6,
            "options": {"left": False, "right": True},
            "lane": "right",
            "abort": True,
            "expected_status": FSM.LEADER_LANE_CHANGING,
            "expected_lane": "right",
        },
        {
            "name": "preline_switches_to_other_direction",
            "status": FSM.LEADER_LANE_CHANGING,
            "dece": 4.6,
            "options": {"left": True, "right": False},
            "lane": "right",
            "abort": True,
            "expected_status": FSM.LEADER_LANE_CHANGING,
            "expected_lane": "left",
        },
        {
            "name": "preline_both_blocked_to_waiting",
            "status": FSM.LEADER_LANE_CHANGING,
            "dece": 4.6,
            "options": {"left": False, "right": False},
            "lane": "right",
            "abort": True,
            "expected_status": FSM.WAITING_LANE_CHANGING,
            "expected_lane": None,
        },
        {
            "name": "preline_cooldown_prevents_waiting_fallback",
            "status": FSM.LEADER_LANE_CHANGING,
            "dece": 4.6,
            "options": {"left": False, "right": False},
            "lane": "right",
            "abort": True,
            "cooldown": True,
            "expected_status": FSM.LEADER_LANE_CHANGING,
            "expected_lane": "right",
        },
        {
            "name": "committed_current_plan_still_feasible",
            "status": FSM.LEADER_LANE_CHANGING,
            "dece": 4.6,
            "options": {"left": False, "right": True},
            "lane": "right",
            "abort": False,
            "feasible": always_feasible,
            "expected_status": FSM.LEADER_LANE_CHANGING,
            "expected_lane": "right",
            "expected_override": None,
        },
        {
            "name": "committed_replans_to_shorter_time",
            "status": FSM.LEADER_LANE_CHANGING,
            "dece": 4.6,
            "options": {"left": False, "right": True},
            "lane": "right",
            "abort": False,
            "feasible": feasible_at_or_below(1.5),
            "expected_status": FSM.LEADER_LANE_CHANGING,
            "expected_lane": "right",
            "expected_override": 1.5,
        },
        {
            "name": "committed_min_time_still_collides_to_waiting",
            "status": FSM.LEADER_LANE_CHANGING,
            "dece": 4.6,
            "options": {"left": False, "right": True},
            "lane": "right",
            "abort": False,
            "feasible": never_feasible,
            "expected_status": FSM.WAITING_LANE_CHANGING,
            "expected_lane": None,
            "expected_override": None,
        },
    ]

    assert len(cases) == 20
    for case in cases:
        agent = _make_agent(
            status=case["status"],
            dece_needed=case["dece"],
            lane_options=case["options"],
            lane_choice=case.get("lane"),
            abort_allowed=case.get("abort", True),
            feasible_at_time=case.get("feasible"))
        agent.fsm_dynamic_switch_enabled = case.get("enabled", True)
        if case.get("cooldown", False):
            agent.fsm_dynamic_switch_cooldown = 0.3
            agent._last_dynamic_switch_time = agent._sim_time
        if case.get("preferred") is not None:
            agent._waiting_preferred_direction = case["preferred"]
            agent._waiting_preferred_since = agent._sim_time
        if case.get("no_hazard", False):
            agent._select_active_gfs_hazard = lambda _collision=None: (
                False, None, None, None, "none")

        new_status = agent._dynamic_reconsider_emergency_state(
            case["status"], None, None, None, None)

        assert new_status == case["expected_status"], case["name"]
        if "expected_lane" in case:
            assert agent.vehicle_manager.lane_choice == \
                case["expected_lane"], case["name"]
        if "expected_override" in case:
            assert agent._dynamic_lc_time_override == \
                case["expected_override"], case["name"]
