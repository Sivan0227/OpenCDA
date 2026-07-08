# -*- coding: utf-8 -*-

"""Behavior manager for platooning specifically
"""
# Author: Runsheng Xu <rxx3386@ucla.edu>
# License: TDG-Attribution-NonCommercial-NoDistrib

import logging
import weakref
from collections import deque

import carla
import numpy as np

from opencda.core.application.platooning.fsm import FSM
from opencda.core.application.platooning.gfs.config.constants import \
    GFSOutputRange
from opencda.core.application.platooning.gfs.feature_extraction import \
    GFSFeatureExtractor
from opencda.core.application.platooning.gfs.policy import GFSRuntimePolicy

logger = logging.getLogger(__name__)
from opencda.core.application.platooning.platoon_debug_helper import \
    PlatoonDebugHelper
from opencda.core.common.misc import \
    compute_distance, get_speed, cal_distance_angle
from opencda.core.plan.behavior_agent import BehaviorAgent


class PlatooningBehaviorAgent(BehaviorAgent):
    _SINGLE_BEHAVIOR_TRACE_KEYS = (
        'behavior_set_destination_ms',
        'behavior_collision_manager_ms',
        'behavior_lane_change_mgmt_ms',
        'behavior_intersection_ms',
        'behavior_lane_permission_ms',
        'behavior_traffic_light_ms',
        'behavior_generate_path_ms',
        'local_path_buffer_filter_ms',
        'local_path_setup_ms',
        'local_path_history_nodes_ms',
        'local_path_waypoint_nodes_ms',
        'local_path_spline_init_ms',
        'local_path_spline_calc_ms',
        'local_path_mask_tolist_ms',
        'behavior_primary_collision_ms',
        'behavior_overtake_ms',
        'behavior_local_planner_ms',
    )

    """
    Platoon behavior agent that inherits the single vehicle behavior agent.

    Parameters
    ----------
    vehicle : carla.Vehicle
        The carla vehicle.

    vehicle_manager : opencda object
        The vehicle manager, used when joining platoon finished.

    v2x_manager : opencda object
        Used to received and deliver information.

    behavior_yaml : dict
        The configuration dictionary for BehaviorAgent.

    platoon_yaml : dict.
        The configuration dictionary for platoon behavior.

    carla_map : carla.Map
        The HD Map used in the simulation.

    Attributes
    ----------
    vehicle_manager : opencda object
        The weak reference of the vehicle manager, used when joining platoon
        finished.

    v2x_manager : opencda object
        The weak reference of the v2x_manager

    debug_helper : opencda Object
        A debug helper used to record the driving performance
         during platooning

    inter_gap : float
        The desired time gap between each platoon member.
    """

    def __init__(
            self,
            vehicle,
            vehicle_manager,
            v2x_manager,
            behavior_yaml,
            platoon_yaml,
            carla_map):

        super(
            PlatooningBehaviorAgent,
            self).__init__(
            vehicle,
            carla_map,
            behavior_yaml)

        self.vehicle_manager = weakref.ref(vehicle_manager)()
        # communication manager
        self.v2x_manager = weakref.ref(v2x_manager)()

        # used for gap keeping
        self.inter_gap = platoon_yaml['inter_gap']
        # used when open a gap
        self.open_gap = platoon_yaml['open_gap']
        # this is used to control gap opening during cooperative joining
        self.current_gap = self.inter_gap

        self.emergency_safey_gap = platoon_yaml['emergency_safey_gap']
        # 车队能稳定连续减速的减速度
        self.base_accept_dece = platoon_yaml['accept_dece']
        self.accept_dece = self.base_accept_dece
        self.max_dece = self.accept_dece
        

        self.lat_thresh = platoon_yaml['lat_thresh']
        self.ttc_threshold = platoon_yaml['ttc_threshold']

        self.dec_algo = platoon_yaml['dec_algo']
        self.comparison_strategy = platoon_yaml.get(
            'comparison_strategy', 'trained_gfs')
        self.gfs_enabled = platoon_yaml.get('gfs_enabled', True)
        self.force_no_lane_change = platoon_yaml.get(
            'force_no_lane_change', False)
        self.force_full_dissolution = platoon_yaml.get(
            'force_full_dissolution', False)
        self.non_ah_idm_comfort_dece = 3.0
        self.non_ah_idm_max_dece = platoon_yaml.get('gfs_output_max', 9.0)
        self.cacc_emergency_dece = platoon_yaml.get(
            'cacc_emergency_dece', platoon_yaml.get('gfs_output_max', 9.0))
        self.cftb_dece = 3
        self.phc_compression_time = platoon_yaml.get(
            'phc_compression_time', 2.0)
        self.phc_standstill_gap = platoon_yaml.get(
            'phc_standstill_gap', self.emergency_safey_gap)
        self.phc_emergency_headway = platoon_yaml.get(
            'phc_emergency_headway', self.inter_gap)
        self.phc_gap_gain = platoon_yaml.get('phc_gap_gain', 0.35)
        self.phc_speed_gain = platoon_yaml.get('phc_speed_gain', 0.8)
        self.phc_leader_gap_gain = platoon_yaml.get(
            'phc_leader_gap_gain', 1.0)
        self.phc_leader_speed_gain = platoon_yaml.get(
            'phc_leader_speed_gain', 0.2)
        self.phc_accel_upper = platoon_yaml.get('phc_accel_upper', 0.5)
        self.emergency_obstacle_hold_time = platoon_yaml.get(
            'emergency_obstacle_hold_time', 0.5)
        self.emergency_tail_hold_speed = platoon_yaml.get(
            'emergency_tail_hold_speed', 3.0)
        self.emergency_tail_min_dece = platoon_yaml.get(
            'emergency_tail_min_dece', 1.0)
        self.emergency_stop_speed_epsilon = platoon_yaml.get(
            'emergency_stop_speed_epsilon', 0.25)
        self.emergency_freeze_speed_thresh = platoon_yaml.get(
            'emergency_freeze_speed_thresh', 4)
        self.emergency_freeze_front_speed_thresh = platoon_yaml.get(
            'emergency_freeze_front_speed_thresh', 3)
        self.emergency_freeze_decel_high = platoon_yaml.get(
            'emergency_freeze_decel_high', 0.5)
        self.emergency_freeze_decel_low = platoon_yaml.get(
            'emergency_freeze_decel_low', 0.00)
        self._phc_active = False
        self._phc_elapsed = 0.0
        self._phc_delta_e = 0.0
        self._emergency_obstacle_loc = None
        self._emergency_obstacle_spd = None
        self._emergency_obstacle_box = None
        self._emergency_obstacle_hold_ticks = 0
        self._tick_obstacle_lane_cache = None
        self._front_scan_cache = {}

        self.emgc_lc_time = platoon_yaml['emgc_lc_time']

        self.lane_choice = "right"
        self._sim_time = 0.0
        self._gfs_output_range = GFSOutputRange(
            minimum=platoon_yaml.get('gfs_output_min', 1.0),
            maximum=platoon_yaml.get('gfs_output_max', 9.0))
        self._gfs_event_duration = platoon_yaml.get('gfs_event_duration', 30.0)
        self.gfs_dynamic_rolling_enabled = platoon_yaml.get(
            'gfs_dynamic_rolling_enabled', False)
        self.gfs_roll_period = platoon_yaml.get('gfs_roll_period', 0.5)
        self.gfs_initial_threshold_override = platoon_yaml.get(
            'gfs_initial_threshold_override', None)
        self.fsm_dynamic_switch_enabled = platoon_yaml.get(
            'fsm_dynamic_switch_enabled', False)
        self.fsm_dynamic_switch_cooldown = platoon_yaml.get(
            'fsm_dynamic_switch_cooldown', 0.3)
        self.fsm_dynamic_decel_hysteresis = platoon_yaml.get(
            'fsm_dynamic_decel_hysteresis', 0.2)
        self.fsm_dynamic_abort_lane_change_enabled = platoon_yaml.get(
            'fsm_dynamic_abort_lane_change_enabled', True)
        self.fsm_lane_change_abort_offset = platoon_yaml.get(
            'fsm_lane_change_abort_offset', 0.7)
        self.fsm_lane_change_commit_offset = platoon_yaml.get(
            'fsm_lane_change_commit_offset', 1.3)
        self.fsm_waiting_direction_confirm_time = platoon_yaml.get(
            'fsm_waiting_direction_confirm_time', 0.2)
        self.fsm_waiting_direction_switch_margin = platoon_yaml.get(
            'fsm_waiting_direction_switch_margin', 0.5)
        self.fsm_committed_lc_replan_enabled = platoon_yaml.get(
            'fsm_committed_lc_replan_enabled', True)
        self.fsm_committed_lc_min_time = platoon_yaml.get(
            'fsm_committed_lc_min_time', 1.0)
        self.fsm_committed_lc_time_step = platoon_yaml.get(
            'fsm_committed_lc_time_step', 0.1)
        self._gfs_policy_config = platoon_yaml.get('gfs_policy', {}) or {}
        gfs_eta = self._gfs_policy_config.get(
            'eta', platoon_yaml.get('gfs_gap_eta', 0.6))
        self._gfs_feature_extractor = GFSFeatureExtractor(
            a_max=self._gfs_output_range.maximum,
            emergency_safe_gap=self.emergency_safey_gap,
            eta=gfs_eta)
        self._gfs_policy = GFSRuntimePolicy.from_config(
            self._gfs_policy_config,
            output_range=self._gfs_output_range)
        self._gfs_local_context = {
            'active': False,
            'event_id': None,
            'threshold': None,
            'normalized_output': None,
            'trigger_ttc': None,
            'source': '',
            'start_time': None,
            'end_time': None,
            'snapshot': None,
            'update_seq': 0,
            'last_update_time': None,
            'last_threshold': None,
            'threshold_delta': 0.0,
            'refresh_source': '',
            'rolling_frozen': False,
        }
        self._single_mode_start_time = None
        self._single_lane_change_allowed = False
        self._last_dynamic_switch_time = -float('inf')
        self._waiting_preferred_direction = None
        self._waiting_preferred_since = None
        self._dynamic_lc_time_override = None

        # self.last_platoon = self.v2x_manager.get_platoon_last()
        # self.last_platoon_speed = self.last_platoon.agent._ego_speed

        # self.average_platoon_dis = self.last_platoon_speed/3.6*self.inter_gap

        # used for merging vehicle
        self.destination_changed = False

        # P0: flag to ensure set_destination() is called only once per lane-change session
        self._lc_destination_set = False
        # Fix3: snapshot of tail vehicle's lane_id at the start of each lane-change session
        # Avoids relying on used_lane_id which is frozen during EMERGENCY_LC and can
        # become stale once the tail itself finishes changing lanes.
        self._lc_tail_origin_lane_id = None
        self._lc_finish_stable_count = 0
        self._lc_target_lane_id = None
        self._lc_target_lane_locked = False
        self._lc_committed_latched = False

        # P1/P2: obstacle-scan rate limiting (only scan every N ticks)
        self._obs_scan_interval = 5  # scan obstacles every 5 ticks
        self._obs_scan_tick = 0
        self._cached_nearest_vm = None  # cached nearest obstacle vehicle

        # P3: V2X broadcast rate limiting in EMERGENCY_DECELERATING state
        self._v2x_bcast_interval = 3  # broadcast every 3 ticks
        self._v2x_bcast_tick = 0

        # merging vehicle needs to reach this speed before cooperative merge
        self.warm_up_speed = platoon_yaml['warm_up_speed']

        # used to calculate performance
        self.debug_helper = PlatoonDebugHelper(self.vehicle.id)
        self.time_gap = 100.0
        self.dist_gap = 100.0
        self._last_calculated_time_gap = 100.0
        self._last_calculated_dist_gap = 100.0

    def _update_debug_front_snapshot(self):
        front_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        if front_vehicle_manager:
            self.vehicle_manager.debug_front_actor_id = \
                front_vehicle_manager.vehicle.id
            self.vehicle_manager.debug_front_status = \
                front_vehicle_manager.v2x_manager.get_platoon_status().name
        else:
            self.vehicle_manager.debug_front_actor_id = None
            self.vehicle_manager.debug_front_status = ''
        return front_vehicle_manager

    def _set_platoon_status_debug(self, new_status, reason,
                                  dece_needed=None,
                                  front_vehicle_manager=None):
        status_before = self.v2x_manager.get_platoon_status()
        if front_vehicle_manager is None:
            front_vehicle_manager = self._update_debug_front_snapshot()
        else:
            if front_vehicle_manager:
                self.vehicle_manager.debug_front_actor_id = \
                    front_vehicle_manager.vehicle.id
                self.vehicle_manager.debug_front_status = \
                    front_vehicle_manager.v2x_manager.get_platoon_status().name
            else:
                self.vehicle_manager.debug_front_actor_id = None
                self.vehicle_manager.debug_front_status = ''
        self.vehicle_manager.debug_reason = reason
        self.vehicle_manager.debug_dece_needed = dece_needed
        self.vehicle_manager.debug_status_before = status_before.name
        self.vehicle_manager.debug_status_after = new_status.name
        if new_status != FSM.SINGLE:
            self._single_lane_change_allowed = False
        self.v2x_manager.set_platoon_status(new_status)

    def _remaining_active_platoon_members(self):
        platoon_manager, platoon_id = self.v2x_manager.get_platoon_manager()
        if platoon_manager is None or platoon_id is None:
            return [self.vehicle_manager]
        vehicle_manager_list = platoon_manager.vehicle_manager_list
        if platoon_id < 0 or platoon_id >= len(vehicle_manager_list):
            return [self.vehicle_manager]

        active_members = []
        for vm in vehicle_manager_list[platoon_id:]:
            if vm.v2x_manager.get_platoon_status() == FSM.SINGLE:
                break
            active_members.append(vm)
        return active_members or [self.vehicle_manager]

    def _recover_from_single_front(self, front_vehicle_manager):
        active_members = self._remaining_active_platoon_members()
        if len(active_members) > 1:
            self.v2x_manager.platooning_plugin.set_leader(True)
            self.v2x_manager.set_platoon_front(None)
            self._set_platoon_status_debug(
                FSM.LEADING_MODE,
                'follower_front_single_recover_leading',
                front_vehicle_manager=front_vehicle_manager)
        else:
            self.v2x_manager.platooning_plugin.set_leader(False)
            self._single_lane_change_allowed = True
            self._set_platoon_status_debug(
                FSM.SINGLE,
                'follower_front_single_recover_single',
                front_vehicle_manager=front_vehicle_manager)

    def _front_obstacle_requires_emergency_recovery_guard(self):
        nearest_veh, nearest_diff_x, nearest_spd, nearest_box, nearest_loc = \
            self._scan_front_vehicle(exclude_platoon=True, exclude_cav=True)
        if nearest_veh is None or nearest_loc is None or nearest_box is None:
            return False, None, None, None, 0.0
        if not self._is_longitudinal_emergency_hazard(nearest_loc):
            return False, None, None, None, 0.0

        if nearest_spd is None or not np.isfinite(nearest_spd):
            nearest_spd = 0.0
        dece_needed = self.calcu_decele(
            nearest_loc, nearest_spd, nearest_box)
        if dece_needed < self.emergency_tail_min_dece:
            return False, None, None, None, dece_needed

        self.vehicle_manager.debug_hazard_actor_id = \
            self._get_debug_actor_id(nearest_veh)
        self.vehicle_manager.debug_hazard_speed = nearest_spd
        self.vehicle_manager.debug_hazard_gap = max(nearest_diff_x, 0.0)
        self.vehicle_manager.debug_hazard_lane_id = \
            self.get_cached_waypoint(nearest_loc).lane_id
        self.vehicle_manager.debug_hazard_is_platoon = False
        self.vehicle_manager.debug_hazard_source = 'recovery_guard'
        return True, nearest_loc, nearest_spd, nearest_box, dece_needed

    def _remember_emergency_obstacle(self, obstacle_veh_loc,
                                     obstacle_veh_spd, obstacle_veh_box):
        if obstacle_veh_loc is None or obstacle_veh_box is None:
            return
        if not self._is_longitudinal_emergency_hazard(obstacle_veh_loc):
            return
        dt = max(getattr(self.get_local_planner(), 'dt', 0.1), 0.001)
        hold_ticks = max(1, int(np.ceil(
            self.emergency_obstacle_hold_time / dt)))
        self._emergency_obstacle_loc = obstacle_veh_loc
        self._emergency_obstacle_spd = obstacle_veh_spd
        self._emergency_obstacle_box = obstacle_veh_box
        self._emergency_obstacle_hold_ticks = hold_ticks

    def _consume_emergency_obstacle_memory(self):
        if self._emergency_obstacle_hold_ticks <= 0 or \
                self._emergency_obstacle_loc is None or \
                self._emergency_obstacle_box is None:
            return False, None, None, None
        self._emergency_obstacle_hold_ticks -= 1
        return True, self._emergency_obstacle_loc, \
            self._emergency_obstacle_spd, self._emergency_obstacle_box

    def _peek_emergency_obstacle_memory(self):
        if self._emergency_obstacle_hold_ticks <= 0 or \
                self._emergency_obstacle_loc is None or \
                self._emergency_obstacle_box is None:
            return False, None, None, None
        return True, self._emergency_obstacle_loc, \
            self._emergency_obstacle_spd, self._emergency_obstacle_box

    def _clear_emergency_obstacle_memory(self):
        self._emergency_obstacle_loc = None
        self._emergency_obstacle_spd = None
        self._emergency_obstacle_box = None
        self._emergency_obstacle_hold_ticks = 0

    def _propagate_informed_emergency_obstacle(self):
        if not self.vehicle_manager.informed or \
                self.vehicle_manager.obstacle_veh_loc is None or \
                self.vehicle_manager.obstacle_veh_box is None:
            return
        if not self._is_longitudinal_emergency_hazard(
                self.vehicle_manager.obstacle_veh_loc):
            return
        self.v2x_manager.inform_rear_veh_collision(
            self.vehicle_manager.obstacle_veh_loc,
            self.vehicle_manager.obstacle_veh_spd,
            self.vehicle_manager.obstacle_veh_box)

    @staticmethod
    def _get_debug_actor_id(vehicle):
        if vehicle is None:
            return None
        if hasattr(vehicle, 'id'):
            return vehicle.id
        if hasattr(vehicle, 'get_carla_id'):
            return vehicle.get_carla_id()
        return getattr(vehicle, 'carla_id', None)

    def _locate_cav_manager_by_actor_id(self, actor_id):
        if actor_id is None:
            return None
        for vm in self.v2x_manager.cav_world.get_vehicle_managers().values():
            if vm.vehicle.id == actor_id:
                return vm
        return None

    def _locate_cav_manager_by_location(self, loc, tol=1.0):
        if loc is None:
            return None
        cav_world = getattr(self.v2x_manager, 'cav_world', None)
        if cav_world is None:
            return None
        for vm in cav_world.get_vehicle_managers().values():
            ego_pos = vm.v2x_manager.get_ego_pos()
            if ego_pos is None:
                continue
            vm_loc = ego_pos.location
            if abs(loc.x - vm_loc.x) <= tol and abs(loc.y - vm_loc.y) <= tol:
                return vm
        return None

    def _is_cav_vehicle(self, vehicle):
        return self._locate_cav_manager_by_actor_id(
            self._get_debug_actor_id(vehicle)) is not None

    def _is_cav_at_location(self, loc):
        return self._locate_cav_manager_by_location(loc) is not None

    def _is_platoon_hazard_candidate(self, loc):
        if loc is None:
            return False
        if self._is_cav_at_location(loc):
            return True
        try:
            return self.v2x_manager.check_in_platoon(
                loc, self.vehicle_manager)
        except (AttributeError, TypeError):
            return False

    def _is_longitudinal_emergency_hazard(self, loc):
        if loc is None or self._ego_pos is None:
            return False
        if self._is_platoon_hazard_candidate(loc):
            return False

        ego_loc = self._ego_pos.location
        if loc.x <= ego_loc.x:
            return False
        if abs(ego_loc.y - loc.y) <= self.lat_thresh:
            return True
        try:
            ego_lane_id = self.get_cached_waypoint(ego_loc).lane_id
            hazard_lane_id = self.get_cached_waypoint(loc).lane_id
            return ego_lane_id == hazard_lane_id
        except (AttributeError, RuntimeError, TypeError):
            return False

    def _set_emergency_debug(self, branch='', obstacle_loc=None,
                             obstacle_spd=None, expected_dis=None,
                             acc_raw=None, acc_final=None,
                             next_speed=None):
        self.vehicle_manager.debug_emergency_branch = branch
        self.vehicle_manager.debug_emergency_obstacle_x = \
            None if obstacle_loc is None else obstacle_loc.x
        self.vehicle_manager.debug_emergency_obstacle_y = \
            None if obstacle_loc is None else obstacle_loc.y
        self.vehicle_manager.debug_emergency_obstacle_speed = obstacle_spd
        self.vehicle_manager.debug_emergency_expected_dis = expected_dis
        self.vehicle_manager.debug_emergency_acc_raw = acc_raw
        self.vehicle_manager.debug_emergency_acc_final = acc_final
        self.vehicle_manager.debug_emergency_next_speed = next_speed

    def _select_active_gfs_hazard(self, leader_front_collision=None):
        """Return the best current hazard candidate for GFS/FSM updates."""

        if self.vehicle_manager.informed and \
                self.vehicle_manager.obstacle_veh_loc is not None and \
                self.vehicle_manager.obstacle_veh_box is not None and \
                self._is_longitudinal_emergency_hazard(
                    self.vehicle_manager.obstacle_veh_loc):
            return True, self.vehicle_manager.obstacle_veh_loc, \
                self.vehicle_manager.obstacle_veh_spd, \
                self.vehicle_manager.obstacle_veh_box, 'informed'

        has_memory, loc, spd, box = self._peek_emergency_obstacle_memory()
        if has_memory and self._is_longitudinal_emergency_hazard(loc):
            return True, loc, spd, box, 'memory'

        if leader_front_collision:
            nearest = leader_front_collision.get('nearest_veh_info', {})
            loc = nearest.get('pos', None)
            box = nearest.get('bounding_box', None)
            if loc is not None and box is not None and \
                    self._is_longitudinal_emergency_hazard(loc):
                return True, loc, nearest.get('spd', 0.0), box, 'leader'

        return False, None, None, None, 'none'

    def _get_platoon_manager(self):
        if not self.v2x_manager.in_platoon():
            return None
        platoon_manager, _ = self.v2x_manager.get_platoon_manager()
        return platoon_manager

    def _get_gfs_context(self):
        platoon_manager = self._get_platoon_manager()
        if platoon_manager is not None:
            return platoon_manager.get_gfs_event_context(self._sim_time)

        context = self._gfs_local_context
        if context.get('active', False):
            end_time = context.get('end_time', None)
            if end_time is not None and self._sim_time >= end_time:
                self._clear_local_gfs_event()
        return self._gfs_local_context

    def _clear_local_gfs_event(self):
        self._gfs_local_context = {
            'active': False,
            'event_id': None,
            'threshold': None,
            'normalized_output': None,
            'trigger_ttc': None,
            'source': '',
            'start_time': None,
            'end_time': None,
            'snapshot': None,
            'update_seq': 0,
            'last_update_time': None,
            'last_threshold': None,
            'threshold_delta': 0.0,
            'refresh_source': '',
            'rolling_frozen': False,
        }

    def _sync_gfs_state(self):
        trace_start = self._perf_start()
        if not self.gfs_enabled:
            self.accept_dece = self.base_accept_dece
            self.max_dece = self.base_accept_dece
            self.vehicle_manager.debug_gfs_event_active = False
            self.vehicle_manager.debug_gfs_event_id = None
            self.vehicle_manager.debug_gfs_threshold = self.base_accept_dece
            self.vehicle_manager.debug_gfs_normalized_output = None
            self.vehicle_manager.debug_gfs_trigger_ttc = None
            self.vehicle_manager.debug_gfs_event_source = \
                self.comparison_strategy
            self.vehicle_manager.debug_gfs_r_lon = None
            self.vehicle_manager.debug_gfs_h_risk = None
            self.vehicle_manager.debug_gfs_c_lon = None
            self.vehicle_manager.debug_gfs_c_space = None
            self.vehicle_manager.debug_gfs_g_cap = None
            self.vehicle_manager.debug_gfs_rule_set_id = ''
            self.vehicle_manager.debug_gfs_rule_activations_json = ''
            self.vehicle_manager.debug_gfs_rule_contributions_json = ''
            self.vehicle_manager.debug_gfs_single_start_time = \
                self._single_mode_start_time
            self.vehicle_manager.debug_gfs_cost_active = \
                self._gfs_cost_is_active()
            self._perf_add_elapsed('gfs_sync_ms', trace_start)
            return

        context = self._get_gfs_context()
        threshold = context.get('threshold', None) \
            if context.get('active', False) else None
        if threshold is None:
            self.accept_dece = self.base_accept_dece
            self.max_dece = self.base_accept_dece
        else:
            self.accept_dece = threshold
            self.max_dece = threshold

        snapshot = context.get('snapshot', None)
        features = {} if snapshot is None else snapshot.features
        self.vehicle_manager.debug_gfs_event_active = \
            bool(context.get('active', False))
        self.vehicle_manager.debug_gfs_event_id = context.get('event_id', None)
        self.vehicle_manager.debug_gfs_threshold = threshold
        self.vehicle_manager.debug_gfs_normalized_output = \
            context.get('normalized_output', None)
        self.vehicle_manager.debug_gfs_trigger_ttc = \
            context.get('trigger_ttc', None)
        self.vehicle_manager.debug_gfs_event_source = \
            context.get('source', '')
        self.vehicle_manager.debug_gfs_r_lon = features.get('R_lon', None)
        self.vehicle_manager.debug_gfs_h_risk = features.get('H_risk', None)
        c_lon = features.get(
            'C_lon', features.get('C_space', None))
        self.vehicle_manager.debug_gfs_c_lon = c_lon
        self.vehicle_manager.debug_gfs_c_space = c_lon
        self.vehicle_manager.debug_gfs_g_cap = features.get('G_cap', None)
        self.vehicle_manager.debug_gfs_rule_set_id = features.get(
            'debug_gfs_rule_set_id', '')
        self.vehicle_manager.debug_gfs_rule_activations_json = features.get(
            'debug_gfs_rule_activations_json', '')
        self.vehicle_manager.debug_gfs_rule_contributions_json = features.get(
            'debug_gfs_rule_contributions_json', '')
        self.vehicle_manager.debug_gfs_single_start_time = \
            self._single_mode_start_time
        self.vehicle_manager.debug_gfs_cost_active = \
            self._gfs_cost_is_active()
        self._perf_add_elapsed('gfs_sync_ms', trace_start)

    def _gfs_cost_is_active(self):
        if self.v2x_manager.get_platoon_status() != FSM.SINGLE:
            return True
        if self._single_mode_start_time is None:
            return True
        return (self._sim_time - self._single_mode_start_time) < 1.0

    def _compute_trigger_ttc(self, obstacle_loc, obstacle_spd):
        if obstacle_loc is None or obstacle_spd is None:
            return None
        relative_speed = (self._ego_speed / 3.6) - obstacle_spd
        if relative_speed <= 1e-6:
            return None
        gap = self._bumper_gap(obstacle_loc, getattr(
            self.vehicle_manager, 'obstacle_veh_box', None))
        if gap <= 0.0:
            gap = compute_distance(self._ego_pos.location, obstacle_loc)
        return gap / relative_speed

    def _required_deceleration_for_vm(self, vm, front_loc, front_spd, front_box):
        if front_loc is None or vm.agent._ego_pos is None:
            return 0.0

        ego_speed = vm.agent._ego_speed / 3.6
        front_spd = front_spd if front_spd is not None else 0.0
        v_diff = max(0.0, ego_speed - front_spd)
        if v_diff <= 0.0:
            return 0.0

        required = self._gfs_feature_extractor.required_deceleration(
            ego_speed=ego_speed,
            front_speed=front_spd,
            center_distance=compute_distance(vm.agent._ego_pos.location, front_loc),
            front_extent=max(front_box.extent.y, front_box.extent.x),
            ego_extent=max(vm.vehicle.bounding_box.extent.y,
                           vm.vehicle.bounding_box.extent.x),
            safety_gap=vm.agent.emergency_safey_gap,
            tau=vm.agent.inter_gap)
        if not np.isfinite(required):
            return self._gfs_output_range.maximum
        return required

    def _candidate_lane_waypoint(self, direction, obstacle_lane_cache=None):
        next_wpts = self.get_ego_next_waypoints(
            max(self.emgc_lc_time * self._ego_speed / 3.6, 5))
        if not next_wpts:
            return None
        if direction == 'left':
            return next_wpts[0].get_left_lane()
        if direction == 'right':
            return next_wpts[0].get_right_lane()
        raise ValueError(f'Unsupported lane direction: {direction}')

    def lane_change_feasible(self, direction, obstacle_lane_cache=None,
                             target_wpt=None):
        """Return whether changing to the requested adjacent lane is feasible."""

        trace_start = self._perf_start()
        if target_wpt is None:
            target_wpt = self._candidate_lane_waypoint(
                direction, obstacle_lane_cache=obstacle_lane_cache)
        if target_wpt is None:
            self._perf_add_elapsed('lane_feasible_ms', trace_start)
            return False
        if obstacle_lane_cache is None:
            obstacle_lane_cache = self._build_obstacle_lane_cache()
        feasible = not self.check_block(target_wpt, obstacle_lane_cache)
        self._perf_add_elapsed('lane_feasible_ms', trace_start)
        return feasible

    def _build_gfs_snapshot(self, source, obstacle_loc, obstacle_spd,
                            obstacle_box, trigger_ttc):
        trace_start = self._perf_start()
        platoon_manager = self._get_platoon_manager()
        if platoon_manager is not None:
            vehicle_managers = platoon_manager.vehicle_manager_list
        else:
            vehicle_managers = [self.vehicle_manager]

        snapshot = self._gfs_feature_extractor.build_snapshot(
            event_id="pending",
            trigger_tick=int(round(self._sim_time / max(
                getattr(self.get_local_planner(), 'dt', 0.1), 1e-3))))
        snapshot.ttc = trigger_ttc

        required_decels = []
        compression_gaps = []
        required_distances = []
        nominal_distances = []
        compressed_distances = []
        lane_feasibility_flags = []
        raw_vehicle_states = []
        cumulative_compression_gain = 0.0

        for index, vm in enumerate(vehicle_managers):
            if index == 0:
                front_loc = obstacle_loc
                front_spd = obstacle_spd if obstacle_spd is not None else 0.0
                front_box = obstacle_box or vm.vehicle.bounding_box
            else:
                front_vm = vehicle_managers[index - 1]
                front_loc = front_vm.agent._ego_pos.location
                front_spd = front_vm.agent._ego_speed / 3.6
                front_box = front_vm.vehicle.bounding_box

            ego_speed = vm.agent._ego_speed / 3.6
            front_extent = max(front_box.extent.y, front_box.extent.x)
            ego_extent = max(vm.vehicle.bounding_box.extent.y,
                             vm.vehicle.bounding_box.extent.x)
            center_distance = compute_distance(
                vm.agent._ego_pos.location, front_loc)
            nominal_distance = \
                self._gfs_feature_extractor.effective_available_distance(
                    ego_speed=ego_speed,
                    center_distance=center_distance,
                    front_extent=front_extent,
                    ego_extent=ego_extent,
                    safety_gap=vm.agent.emergency_safey_gap,
                    tau=vm.agent.inter_gap)
            required_distances.append(
                self._gfs_feature_extractor.required_distance(
                    ego_speed=ego_speed,
                    front_speed=front_spd,
                    decel=self.base_accept_dece))
            nominal_distances.append(nominal_distance)

            required_decels.append(self._required_deceleration_for_vm(
                vm, front_loc, front_spd, front_box))

            if index > 0:
                gap = center_distance - front_extent - ego_extent
                gap = max(gap, 0.0)
                compression_gaps.append(max(gap, 0.0))
                cumulative_compression_gain += max(
                    gap - vm.agent.emergency_safey_gap, 0.0)
            compressed_distances.append(
                nominal_distance + cumulative_compression_gain)

            lane_query_distance = max(
                vm.agent.emgc_lc_time * vm.agent._ego_speed / 3.6, 5)
            next_wpts = vm.agent.get_ego_next_waypoints(lane_query_distance)
            base_lane_wpt = next_wpts[0] if next_wpts else None
            left_wpt = base_lane_wpt.get_left_lane() \
                if base_lane_wpt is not None else None
            right_wpt = base_lane_wpt.get_right_lane() \
                if base_lane_wpt is not None else None
            obstacle_lane_cache = None
            if left_wpt is not None or right_wpt is not None:
                obstacle_lane_cache = vm.agent._build_obstacle_lane_cache(
                    target_wpts=[left_wpt, right_wpt])
            lane_feasibility_flags.append((
                vm.agent.lane_change_feasible(
                    'left', obstacle_lane_cache, target_wpt=left_wpt)
                if left_wpt is not None else False,
                vm.agent.lane_change_feasible(
                    'right', obstacle_lane_cache, target_wpt=right_wpt)
                if right_wpt is not None else False,
            ))
            raw_vehicle_states.append({
                'vehicle_id': vm.vehicle.id,
                'x': vm.agent._ego_pos.location.x,
                'y': vm.agent._ego_pos.location.y,
                'speed': vm.agent._ego_speed / 3.6,
            })

        snapshot.raw_vehicle_states = raw_vehicle_states
        snapshot = self._gfs_feature_extractor.set_snapshot_features(
            snapshot,
            required_decels=required_decels,
            compression_gaps=compression_gaps,
            lane_feasibility_flags=lane_feasibility_flags,
            required_distances=required_distances,
            nominal_distances=nominal_distances,
            compressed_distances=compressed_distances)
        snapshot.features['event_source'] = source
        self._perf_add_elapsed('gfs_snapshot_ms', trace_start)
        return snapshot

    def _compute_gfs_trigger_ttc(self, obstacle_loc, obstacle_spd,
                                 obstacle_box):
        trigger_ttc = None
        if obstacle_loc is None:
            return trigger_ttc
        front_box = obstacle_box or self.vehicle.bounding_box
        gap = compute_distance(self._ego_pos.location, obstacle_loc)
        gap -= max(front_box.extent.y, front_box.extent.x)
        gap -= max(self.vehicle.bounding_box.extent.y,
                   self.vehicle.bounding_box.extent.x)
        relative_speed = (self._ego_speed / 3.6) - (
            obstacle_spd if obstacle_spd is not None else 0.0)
        if relative_speed > 1e-6:
            trigger_ttc = gap / relative_speed
        return trigger_ttc

    def _leading_emergency_deceleration_stopped(self):
        platoon_manager = self._get_platoon_manager()
        if platoon_manager is not None and \
                platoon_manager.vehicle_manager_list:
            leading_vm = platoon_manager.vehicle_manager_list[0]
        else:
            leading_vm = self.vehicle_manager

        stop_eps = max(
            getattr(leading_vm.agent, 'emergency_stop_speed_epsilon',
                    self.emergency_stop_speed_epsilon),
            self.emergency_stop_speed_epsilon)
        return leading_vm.v2x_manager.get_platoon_status() == \
            FSM.EMERGENCY_DECELERATING and \
            abs(getattr(leading_vm.agent, '_ego_speed', 0.0)) <= stop_eps

    def _refresh_local_gfs_event(self, snapshot, threshold,
                                 normalized_output, trigger_ttc, source):
        context = self._gfs_local_context
        if not context.get('active', False):
            return {
                'active': True,
                'event_id': 'gfs_local_event_1',
                'threshold': threshold,
                'normalized_output': normalized_output,
                'trigger_ttc': trigger_ttc,
                'source': source,
                'start_time': self._sim_time,
                'end_time': self._sim_time + self._gfs_event_duration,
                'snapshot': snapshot,
                'update_seq': 0,
                'last_update_time': self._sim_time,
                'last_threshold': None,
                'threshold_delta': 0.0,
                'refresh_source': source,
                'rolling_frozen': False,
            }

        previous_threshold = context.get('threshold', None)
        threshold_delta = 0.0 if previous_threshold is None else \
            threshold - previous_threshold
        context.update({
            'threshold': threshold,
            'normalized_output': normalized_output,
            'trigger_ttc': trigger_ttc,
            'source': source,
            'snapshot': snapshot,
            'update_seq': context.get('update_seq', 0) + 1,
            'last_update_time': self._sim_time,
            'last_threshold': previous_threshold,
            'threshold_delta': threshold_delta,
            'refresh_source': source,
        })
        return context

    def _refresh_gfs_event_if_due(self, source, obstacle_loc, obstacle_spd,
                                  obstacle_box):
        if not self.gfs_enabled or not self.gfs_dynamic_rolling_enabled:
            return self._get_gfs_context()

        platoon_manager = self._get_platoon_manager()
        context = self._get_gfs_context()
        if not context.get('active', False):
            return context

        if context.get('rolling_frozen', False):
            return context

        if self._leading_emergency_deceleration_stopped():
            context['rolling_frozen'] = True
            context['refresh_source'] = 'frozen_leader_stopped'
            return context

        if platoon_manager is not None:
            if not platoon_manager.should_refresh_gfs_event(
                    self._sim_time, self.gfs_roll_period):
                return context
        else:
            last_update_time = context.get('last_update_time', None)
            if last_update_time is not None and \
                    self._sim_time - last_update_time < \
                    max(self.gfs_roll_period, 1e-6):
                return context

        trigger_ttc = self._compute_gfs_trigger_ttc(
            obstacle_loc, obstacle_spd, obstacle_box)
        snapshot = self._build_gfs_snapshot(
            source, obstacle_loc, obstacle_spd, obstacle_box, trigger_ttc)
        threshold = self._gfs_policy.compute_event_threshold(snapshot)
        normalized_output = snapshot.features.get(
            'gfs_normalized_output', None)

        if platoon_manager is not None:
            context = platoon_manager.refresh_gfs_event(
                snapshot=snapshot,
                threshold=threshold,
                normalized_output=normalized_output,
                trigger_ttc=trigger_ttc,
                source=source,
                update_time=self._sim_time)
        else:
            context = self._refresh_local_gfs_event(
                snapshot, threshold, normalized_output, trigger_ttc, source)
            self._gfs_local_context = context

        self._sync_gfs_state()
        return context

    def _apply_initial_gfs_threshold_override(self, threshold, snapshot):
        """Optionally override only the first threshold of a new GFS event."""

        override = self.gfs_initial_threshold_override
        if override is None or override == '':
            return threshold
        threshold = min(max(float(override), self._gfs_output_range.minimum),
                        self._gfs_output_range.maximum)
        if snapshot is not None:
            snapshot.output_threshold = threshold
            denom = max(
                self._gfs_output_range.maximum -
                self._gfs_output_range.minimum,
                1e-6)
            snapshot.features['gfs_normalized_output'] = (
                threshold - self._gfs_output_range.minimum) / denom
            snapshot.features['gfs_initial_threshold_override'] = threshold
        return threshold

    def _start_gfs_event_if_needed(self, source, obstacle_loc, obstacle_spd,
                                   obstacle_box):
        trace_start = self._perf_start()
        if not self.gfs_enabled:
            self._sync_gfs_state()
            self._perf_add_elapsed('gfs_event_ms', trace_start)
            return self._get_gfs_context()

        context = self._get_gfs_context()
        if context.get('active', False):
            if self.gfs_dynamic_rolling_enabled:
                context = self._refresh_gfs_event_if_due(
                    source, obstacle_loc, obstacle_spd, obstacle_box)
            self._perf_add_elapsed('gfs_event_ms', trace_start)
            return context

        trigger_ttc = self._compute_gfs_trigger_ttc(
            obstacle_loc, obstacle_spd, obstacle_box)

        snapshot = self._build_gfs_snapshot(
            source, obstacle_loc, obstacle_spd, obstacle_box, trigger_ttc)
        threshold = self._gfs_policy.compute_event_threshold(snapshot)
        threshold = self._apply_initial_gfs_threshold_override(
            threshold, snapshot)
        normalized_output = snapshot.features.get('gfs_normalized_output', None)

        platoon_manager = self._get_platoon_manager()
        if platoon_manager is not None:
            context = platoon_manager.begin_gfs_event(
                snapshot=snapshot,
                threshold=threshold,
                normalized_output=normalized_output,
                trigger_ttc=trigger_ttc,
                source=source,
                start_time=self._sim_time)
        else:
            context = {
                'active': True,
                'event_id': 'gfs_local_event_1',
                'threshold': threshold,
                'normalized_output': normalized_output,
                'trigger_ttc': trigger_ttc,
                'source': source,
                'start_time': self._sim_time,
                'end_time': self._sim_time + self._gfs_event_duration,
                'snapshot': snapshot,
                'update_seq': 0,
                'last_update_time': self._sim_time,
                'last_threshold': None,
                'threshold_delta': 0.0,
                'refresh_source': source,
                'rolling_frozen': False,
            }
            self._gfs_local_context = context

        self._sync_gfs_state()
        self._perf_add_elapsed('gfs_event_ms', trace_start)
        return context

    def _stabilize_tail_emergency_decel(self, acc, front_speed_ms):
        return acc

    def _perf_record_scope_delta(self, prefix, before, keys):
        if not self._perf_trace_enabled():
            return
        for key in keys:
            delta = self.perf_last_agent_run.get(key, 0.0) - \
                before.get(key, 0.0)
            if delta:
                scoped_key = '{}_{}'.format(prefix, key)
                self.perf_last_agent_run[scoped_key] = \
                    self.perf_last_agent_run.get(scoped_key, 0.0) + delta

    def _run_scoped_behavior_step(
            self,
            trace_prefix,
            target_speed=None,
            collision_detector_enabled=True,
            lane_change_allowed=True):
        perf_before = dict(self.perf_last_agent_run) \
            if self._perf_trace_enabled() else {}
        keep_waypoint_on_hazard_stop = (
            trace_prefix == 'emergency_changing' and
            self.vehicle_manager.lane_choice in ('left', 'right') and
            self.v2x_manager.get_platoon_status() in [
                FSM.WAITING_LANE_CHANGING,
                FSM.LEADER_LANE_CHANGING,
                FSM.EMERGENCY_LANE_CHANGING])
        previous_keep_waypoint = getattr(
            self, '_keep_waypoint_on_hazard_stop', False)
        self._keep_waypoint_on_hazard_stop = keep_waypoint_on_hazard_stop
        try:
            result = super().run_step(
                target_speed, collision_detector_enabled, lane_change_allowed)
        finally:
            self._keep_waypoint_on_hazard_stop = previous_keep_waypoint
        self._perf_record_scope_delta(
            trace_prefix, perf_before, self._SINGLE_BEHAVIOR_TRACE_KEYS)
        return result

    def run_step(
            self,
            target_speed=None,
            leader_front_collision=None,
            collision_detector_enabled=True,
            lane_change_allowed=True):
        """
        Run a single step for navigation under platooning agent.
        Finite state machine is used to switch between different
        platooning states.

        Parameters
        ----------
        target_speed : float
            Target speed in km/h

        leader_front_collision : dict
            {"front_collision":,'nearest_veh_info':{'spd':,"loc"}}
            
        collision_detector_enabled : bool
            Whether collision detection enabled.

        lane_change_allowed : bool
            Whether lane change is allowed.
        """
        # reset time gap and distance gap record at the beginning
        self._reset_agent_run_perf()
        trace_stage_start = self._perf_start()
        self.time_gap = 100.0
        self.dist_gap = 100.0
        self._sim_time += max(getattr(self.get_local_planner(), 'dt', 0.1), 0.0)

        status = self.v2x_manager.get_platoon_status()
        if status == FSM.SINGLE:
            if self._single_mode_start_time is None:
                self._single_mode_start_time = self._sim_time
        else:
            self._single_mode_start_time = None
            self._single_lane_change_allowed = False
        self.vehicle_manager.debug_reason = ''
        self.vehicle_manager.debug_dece_needed = None
        self.vehicle_manager.debug_status_before = status.name
        self.vehicle_manager.debug_status_after = status.name
        self.vehicle_manager.debug_selected_lane_id = None
        self.vehicle_manager.debug_finish_ref_lane = None
        self.vehicle_manager.debug_ego_lane_id = \
            self.get_ego_waypoint().lane_id
        self.vehicle_manager.debug_ego_yaw = self._ego_pos.rotation.yaw
        self.vehicle_manager.debug_lane_change_time = \
            self._lane_change_time()
        self.vehicle_manager.debug_waiting_order_hold = False
        self.vehicle_manager.debug_selected_front_actor_id = None
        self.vehicle_manager.debug_selected_front_speed = None
        self.vehicle_manager.debug_selected_front_gap = None
        self.vehicle_manager.debug_selected_front_lane_id = None
        self.vehicle_manager.debug_selected_front_is_platoon = None
        self.vehicle_manager.debug_selected_front_source = ''
        self.vehicle_manager.debug_selected_front_exclude_platoon = False
        self.vehicle_manager.debug_hazard_actor_id = None
        self.vehicle_manager.debug_hazard_speed = None
        self.vehicle_manager.debug_hazard_gap = None
        self.vehicle_manager.debug_hazard_lane_id = None
        self.vehicle_manager.debug_hazard_is_platoon = None
        self.vehicle_manager.debug_hazard_source = ''
        self.vehicle_manager.debug_emergency_branch = ''
        self.vehicle_manager.debug_emergency_obstacle_x = None
        self.vehicle_manager.debug_emergency_obstacle_y = None
        self.vehicle_manager.debug_emergency_obstacle_speed = None
        self.vehicle_manager.debug_emergency_expected_dis = None
        self.vehicle_manager.debug_emergency_acc_raw = None
        self.vehicle_manager.debug_emergency_acc_final = None
        self.vehicle_manager.debug_emergency_next_speed = None
        self.vehicle_manager.debug_dynamic_hazard_source = ''
        self.vehicle_manager.debug_dynamic_hazard_x = None
        self.vehicle_manager.debug_dynamic_hazard_gap = None
        self.vehicle_manager.debug_dynamic_dece_needed = None
        self.vehicle_manager.debug_gfs_single_start_time = \
            self._single_mode_start_time
        self._sync_gfs_state()
        self._update_debug_front_snapshot()
        self._perf_add_elapsed('prepare_ms', trace_stage_start)
        trace_stage_start = self._perf_start()
        if status not in [FSM.EMERGENCY_DECELERATING,
                          FSM.WAITING_LANE_CHANGING]:
            self._reset_phc_state()
        if status not in [FSM.EMERGENCY_DECELERATING,
                          FSM.EMERGENCY_LANE_CHANGING,
                          FSM.LEADER_LANE_CHANGING,
                          FSM.WAITING_LANE_CHANGING]:
            self._clear_emergency_obstacle_memory()
        emergency_collision_status = leader_front_collision["front_collision"]
        obstacle_veh_spd = leader_front_collision['nearest_veh_info']['spd']
        obstacle_veh_loc = leader_front_collision['nearest_veh_info']['pos']
        obstacle_veh_box = leader_front_collision['nearest_veh_info']['bounding_box']
        if obstacle_veh_loc is not None and obstacle_veh_box is not None and \
                not self._is_longitudinal_emergency_hazard(
                    obstacle_veh_loc):
            emergency_collision_status = False
            obstacle_veh_spd = 0.0
            obstacle_veh_loc = None
            obstacle_veh_box = None
        if obstacle_veh_loc is not None and obstacle_veh_box is not None:
            self._remember_emergency_obstacle(
                obstacle_veh_loc, obstacle_veh_spd, obstacle_veh_box)
        if self.gfs_dynamic_rolling_enabled:
            has_hazard, hazard_loc, hazard_spd, hazard_box, hazard_source = \
                self._select_active_gfs_hazard(leader_front_collision)
            if has_hazard:
                self._refresh_gfs_event_if_due(
                    f'rolling_{hazard_source}',
                    hazard_loc,
                    hazard_spd,
                    hazard_box)
        stop_flag = False
        # logger.debug("before------------->",status)
        """首次出现collision风险的情况讨论"""
        
        # 如果头车前有碰撞
        if status == FSM.LEADING_MODE and emergency_collision_status:
            self._start_gfs_event_if_needed(
                'leader_front_collision',
                obstacle_veh_loc,
                obstacle_veh_spd,
                obstacle_veh_box)
            dece_needed = self.calcu_decele(
                obstacle_veh_loc, obstacle_veh_spd, obstacle_veh_box)
            # logger.debug("---------->",dece_needed)
            # logger.debug("---------->",leader_front_collision,obstacle_veh_spd,self._ego_speed,dece_needed,obstacle_veh_loc.x,self._ego_pos.location.x)
            if not self._deceleration_is_enough(dece_needed): # 如果减速度不够用就换道
                self._set_platoon_status_debug(
                    FSM.LEADER_LANE_CHANGING,
                    'leader_front_collision_lane_change',
                    dece_needed)
                self.v2x_manager.inform_rear_veh_collision(
                    obstacle_veh_loc,
                    obstacle_veh_spd,
                    obstacle_veh_box)
                logger.debug("collision warning! need emergency split contonl!")
            else: # 如果减速度够用就减速
                self._set_platoon_status_debug(
                    FSM.EMERGENCY_DECELERATING,
                    'leader_front_collision_decelerate',
                    dece_needed)
                logger.debug("collision warning! need emergency deceleration contonl!")
            stop_flag = True
        if status == FSM.LEADING_MODE:
            _, rear_vehicle_manager = self.v2x_manager.get_platoon_front_rear()
            if rear_vehicle_manager:
                if rear_vehicle_manager.v2x_manager.get_platoon_status() == FSM.EMERGENCY_DECELERATING:
                    have_harzerd_veh, obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box= self.check_stopping_vehicle()
                    if have_harzerd_veh: # 如果有将要碰撞车辆ttc过小
                        dece_needed = self.calcu_decele(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                        if not self._deceleration_is_enough(dece_needed): # 如果减速度不够用就换道
                            self._set_platoon_status_debug(
                                FSM.LEADER_LANE_CHANGING,
                                'leader_follow_rear_decel_lane_change',
                                dece_needed,
                                rear_vehicle_manager)
                        else: # 如果减速度够用就减速
                            self._set_platoon_status_debug(
                                FSM.EMERGENCY_DECELERATING,
                                'leader_follow_rear_decel_keep_decel',
                                dece_needed,
                                rear_vehicle_manager)
                elif rear_vehicle_manager.v2x_manager.get_platoon_status() == FSM.EMERGENCY_LANE_CHANGING:
                    self._set_platoon_status_debug(
                        FSM.LEADER_LANE_CHANGING,
                        'leader_follow_rear_lane_change',
                        front_vehicle_manager=rear_vehicle_manager)
        # 如果头车前有碰撞，车队紧急状态，后续分为减速和离队
        if status == FSM.MAINTINING:
            front_vehicle_manager, _=self.v2x_manager.get_platoon_front_rear()
            if front_vehicle_manager.v2x_manager.get_platoon_status() in [FSM.EMERGENCY_LANE_CHANGING, FSM.LEADER_LANE_CHANGING]:
                if self.vehicle_manager.informed:
                        obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box = \
                            self.vehicle_manager.obstacle_veh_loc,\
                            self.vehicle_manager.obstacle_veh_spd,\
                            self.vehicle_manager.obstacle_veh_box
                        dece_needed = self.calcu_decele(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                        if not self._deceleration_is_enough(dece_needed): # 如果减速度不够用就换道
                            self._set_platoon_status_debug(
                                FSM.EMERGENCY_LANE_CHANGING,
                                'maintaining_informed_front_lane_change',
                                dece_needed,
                                front_vehicle_manager)
                        else: # 如果减速度够用就减速
                            self._set_platoon_status_debug(
                                FSM.EMERGENCY_DECELERATING,
                                'maintaining_informed_front_decelerate',
                                dece_needed,
                                front_vehicle_manager)
                else:
                    have_harzerd_veh, obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box= self.check_stopping_vehicle()
                    if have_harzerd_veh: # 如果有将要碰撞车辆ttc过小
                        dece_needed = self.calcu_decele(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                        if not self._deceleration_is_enough(dece_needed): # 如果减速度不够用就换道
                            self._set_platoon_status_debug(
                                FSM.EMERGENCY_LANE_CHANGING,
                                'maintaining_detected_front_lane_change',
                                dece_needed,
                                front_vehicle_manager)
                        else: # 如果减速度够用就减速
                            self._set_platoon_status_debug(
                                FSM.EMERGENCY_DECELERATING,
                                'maintaining_detected_front_decelerate',
                                dece_needed,
                                front_vehicle_manager)
                    else:  # 如果没有碰撞
                        self._set_platoon_status_debug(
                            FSM.MAINTINING,
                            'maintaining_no_hazard',
                            front_vehicle_manager=front_vehicle_manager)
                        # logger.debug("here_3")
            elif front_vehicle_manager.v2x_manager.get_platoon_status() in [FSM.EMERGENCY_DECELERATING,FSM.WAITING_LANE_CHANGING]:
                    self._set_platoon_status_debug(
                        FSM.EMERGENCY_DECELERATING,
                        'maintaining_follow_front_decelerating',
                        front_vehicle_manager=front_vehicle_manager) 

        """接着出现collision风险的情况讨论"""
        # 如果头车前车无碰撞，头车恢复领队
        if not stop_flag:
            if self.v2x_manager.get_whether_platoon_first():
                # logger.debug("here___________________________________",emergency_collision_status,status)
                if status == FSM.EMERGENCY_DECELERATING:
                    have_harzerd_veh, obstacle_veh_loc, obstacle_veh_spd, \
                        obstacle_veh_box = self.check_stopping_vehicle()
                    if have_harzerd_veh:
                        dece_needed = self.calcu_decele(
                            obstacle_veh_loc,
                            obstacle_veh_spd,
                            obstacle_veh_box)
                        if not self._deceleration_is_enough(dece_needed):
                            self._set_platoon_status_debug(
                                FSM.LEADER_LANE_CHANGING,
                                'leader_emergency_follow_lane_change',
                                dece_needed)
                            self.v2x_manager.inform_rear_veh_collision(
                                obstacle_veh_loc,
                                obstacle_veh_spd,
                                obstacle_veh_box)
                        else:
                            # P3: rate-limit V2X broadcast to every
                            # _v2x_bcast_interval ticks.
                            self._v2x_bcast_tick += 1
                            if self._v2x_bcast_tick >= \
                                    self._v2x_bcast_interval:
                                self._v2x_bcast_tick = 0
                                self.v2x_manager.inform_rear_veh_collision(
                                    obstacle_veh_loc,
                                    obstacle_veh_spd,
                                    obstacle_veh_box)
                    elif not emergency_collision_status and \
                            self.check_dis() > 150:
                        self._set_platoon_status_debug(
                            FSM.LEADING_MODE,
                            'leader_emergency_recover')
                    # logger.debug("here too")
            # 如果不是头车
            elif status == FSM.EMERGENCY_DECELERATING:
                # 如果前车是换道，他是首辆车，需要找到真实的危险车辆位置
                front_vehicle_manager, _=self.v2x_manager.get_platoon_front_rear()
                front_status = \
                    front_vehicle_manager.v2x_manager.get_platoon_status()
                if front_status in [FSM.EMERGENCY_LANE_CHANGING,
                                    FSM.LEADER_LANE_CHANGING,
                                    FSM.WAITING_LANE_CHANGING]:
                    if self.vehicle_manager.informed:
                        obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box = \
                            self.vehicle_manager.obstacle_veh_loc,\
                            self.vehicle_manager.obstacle_veh_spd,\
                            self.vehicle_manager.obstacle_veh_box
                        dece_needed = self.calcu_decele(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                        if not self._deceleration_is_enough(dece_needed): # 如果减速度不够用就换道
                            self._set_platoon_status_debug(
                                FSM.EMERGENCY_LANE_CHANGING,
                                'follower_informed_front_lane_change',
                                dece_needed,
                                front_vehicle_manager)
                        else: # 如果减速度够用就减速
                            self._set_platoon_status_debug(
                                FSM.EMERGENCY_DECELERATING,
                                'follower_informed_front_decelerate',
                                dece_needed,
                                front_vehicle_manager)
                    else:
                        have_harzerd_veh, obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box= self.check_stopping_vehicle()
                        if have_harzerd_veh: # 如果有将要碰撞车辆ttc过小
                            dece_needed = self.calcu_decele(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                            if not self._deceleration_is_enough(dece_needed): # 如果减速度不够用就换道
                                self._set_platoon_status_debug(
                                    FSM.EMERGENCY_LANE_CHANGING,
                                    'follower_detected_front_lane_change',
                                    dece_needed,
                                    front_vehicle_manager)
                            else: # 如果减速度够用就减速
                                self._set_platoon_status_debug(
                                    FSM.EMERGENCY_DECELERATING,
                                    'follower_detected_front_decelerate',
                                    dece_needed,
                                    front_vehicle_manager)
                        else:  # 如果没有碰撞
                            self._set_platoon_status_debug(
                                FSM.MAINTINING,
                                'follower_no_hazard_recover',
                                front_vehicle_manager=front_vehicle_manager)
                            logger.debug("here_1")
                elif front_status == FSM.SINGLE:
                    have_harzerd_veh, obstacle_veh_loc, obstacle_veh_spd, \
                        obstacle_veh_box = self.check_stopping_vehicle()
                    if have_harzerd_veh:
                        self._remember_emergency_obstacle(
                            obstacle_veh_loc, obstacle_veh_spd,
                            obstacle_veh_box)
                    else:
                        have_harzerd_veh, obstacle_veh_loc, \
                            obstacle_veh_spd, obstacle_veh_box = \
                            self._consume_emergency_obstacle_memory()

                    if have_harzerd_veh:
                        dece_needed = self.calcu_decele(
                            obstacle_veh_loc, obstacle_veh_spd,
                            obstacle_veh_box)
                        if not self._deceleration_is_enough(dece_needed):
                            self._set_platoon_status_debug(
                                FSM.EMERGENCY_LANE_CHANGING,
                                'follower_front_single_lane_change',
                                dece_needed,
                                front_vehicle_manager)
                        else:
                            self._set_platoon_status_debug(
                                FSM.EMERGENCY_DECELERATING,
                                'follower_front_single_decelerate',
                                dece_needed,
                                front_vehicle_manager)
                    else:
                        guard_hazard, obstacle_veh_loc, obstacle_veh_spd, \
                            obstacle_veh_box, dece_needed = \
                            self._front_obstacle_requires_emergency_recovery_guard()
                        if guard_hazard:
                            self._remember_emergency_obstacle(
                                obstacle_veh_loc, obstacle_veh_spd,
                                obstacle_veh_box)
                            if not self._deceleration_is_enough(dece_needed):
                                self._set_platoon_status_debug(
                                    FSM.EMERGENCY_LANE_CHANGING,
                                    'follower_front_single_recovery_lane_change',
                                    dece_needed,
                                    front_vehicle_manager)
                            else:
                                self._set_platoon_status_debug(
                                    FSM.EMERGENCY_DECELERATING,
                                    'follower_front_single_recovery_decelerate',
                                    dece_needed,
                                    front_vehicle_manager)
                        else:
                            self._recover_from_single_front(
                                front_vehicle_manager)
                else: # 如果前车已经恢复maintain，本车也恢复
                    if front_status in [FSM.MAINTINING, FSM.LEADING_MODE]:
                        logger.debug("here_2")
                        self._set_platoon_status_debug(
                            FSM.MAINTINING,
                            'follower_front_recovered',
                            front_vehicle_manager=front_vehicle_manager)
        status = self.v2x_manager.get_platoon_status()
        if status in [FSM.EMERGENCY_DECELERATING,
                      FSM.WAITING_LANE_CHANGING,
                      FSM.EMERGENCY_LANE_CHANGING,
                      FSM.LEADER_LANE_CHANGING]:
            self._propagate_informed_emergency_obstacle()
        if self.fsm_dynamic_switch_enabled:
            status = self._dynamic_reconsider_emergency_state(
                status,
                leader_front_collision,
                obstacle_veh_loc,
                obstacle_veh_spd,
                obstacle_veh_box)
            status = self.v2x_manager.get_platoon_status()
        if self.v2x_manager.in_platoon() and status not in [FSM.LEADER_LANE_CHANGING,FSM.EMERGENCY_LANE_CHANGING,FSM.WAITING_LANE_CHANGING]:
            platooning_manager, platoon_id = self.vehicle_manager.v2x_manager.get_platoon_manager()
            if platoon_id == len(platooning_manager.vehicle_manager_list)-1:
                self.vehicle_manager.used_lane_id = \
                    self.get_cached_waypoint(
                        self.vehicle_manager.v2x_manager.get_ego_pos().location).lane_id
        self._perf_add_elapsed('emergency_fsm_ms', trace_stage_start)
        # logger.debug("after------------->",status)
        # front_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        # if status in [FSM.EMERGENCY_DECELERATING] and not front_vehicle_manager:
        #     if self._ego_state and self.v2x_manager.get_platoon_last().__ego_state:
        #         logger.debug("-------------------------------------------------")
        #         self.v2x_manager.set_platoon_status(FSM.LEADING_MODE)
        # case9: 前方紧急，头车需减速停车
        if status in [FSM.LEADER_LANE_CHANGING, FSM.EMERGENCY_LANE_CHANGING,FSM.WAITING_LANE_CHANGING]:
            trace_status_start = self._perf_start()
            lane_change_status = status in [
                FSM.LEADER_LANE_CHANGING,
                FSM.EMERGENCY_LANE_CHANGING]
            lane_change_started = lane_change_status and \
                self._lane_change_motion_started()
            lane_change_snapshot = self._lane_change_context_snapshot() \
                if lane_change_started else None
            target_speed, target_waypoint, new_status = \
                  self.run_step_emergency_changing()
            # logger.debug("-->new_status",new_status)
            if new_status == FSM.LANE_CHANGING_FINISH:
                self.lane_changing_finish_manager()
                self._perf_add_elapsed(
                    'branch_emergency_changing_ms', trace_status_start)
                return target_speed, target_waypoint
            if new_status == FSM.WAITING_LANE_CHANGING:
                if lane_change_started:
                    self._restore_lane_change_context_snapshot(
                        lane_change_snapshot)
                    front_vehicle_manager, _ = \
                        self.v2x_manager.get_platoon_front_rear()
                    if front_vehicle_manager:
                        self.v2x_manager.set_platoon_status(
                            FSM.EMERGENCY_LANE_CHANGING)
                    else:
                        self.v2x_manager.set_platoon_status(
                            FSM.LEADER_LANE_CHANGING)
                    self.vehicle_manager.debug_reason = \
                        'lane_change_continue_despite_wait_blocked'
                    self._perf_add_elapsed(
                        'branch_emergency_changing_ms',
                        trace_status_start)
                    return target_speed, target_waypoint
                self.v2x_manager.set_platoon_status(FSM.WAITING_LANE_CHANGING)
                target_speed, target_waypoint = self.run_step_emergency_deceleration(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box,target_speed)
                # target_speed, target_waypoint = self.hard_code_deceleration(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                self._perf_add_elapsed(
                    'branch_emergency_changing_ms', trace_status_start)
                return target_speed, target_waypoint
            else:
                front_vehicle_manager, _=self.v2x_manager.get_platoon_front_rear()
                if front_vehicle_manager:
                    self.v2x_manager.set_platoon_status(FSM.EMERGENCY_LANE_CHANGING)
                else:
                    self.v2x_manager.set_platoon_status(FSM.LEADER_LANE_CHANGING)
                self._perf_add_elapsed(
                    'branch_emergency_changing_ms', trace_status_start)
                return target_speed, target_waypoint
        # case1: the vehicle is not cda enabled
        if status == FSM.DISABLE:
            return super().run_step(target_speed,
                                    collision_detector_enabled)

        # case2: single vehicle keep searching platoon to join
        if status == FSM.SEARCHING:
            find_platoon, min_index, white_list = \
                self.v2x_manager.match_platoon()
            # we only ignore platoon members for collision detection during
            # joining process
            self.white_list = white_list

            # no platoon found, stay in searching status
            if not find_platoon:
                return super().run_step(target_speed,
                                        collision_detector_enabled)

            # platoon found and agreement achieved
            front_vehicle, rear_vehicle = \
                self.v2x_manager.get_platoon_front_rear()
            # if no front vehicle, meaning it will be a frontal joining
            if not front_vehicle and rear_vehicle:
                logger.debug('merging vehicle chooses frontal joining')
                self.v2x_manager.set_platoon_status(FSM.FRONT_JOINING)
            # if front vehicle and rear vehicle both exist
            if front_vehicle and rear_vehicle:
                logger.debug("merging vehicle chooses cut-in joining")
                self.v2x_manager.set_platoon_status(FSM.MOVE_TO_POINT)
            # if only front vehicle exits
            if front_vehicle and not rear_vehicle:
                logger.debug("merging vehicle chooses back joining")
                self.v2x_manager.set_platoon_status(FSM.BACK_JOINING)

            return super().run_step(target_speed, collision_detector_enabled)

        # case3.1: the merging vehicle chooses cut-in joining and is moving to
        # the meeting point
        if status == FSM.MOVE_TO_POINT:
            target_speed, target_waypoint, new_status = \
                self.run_step_cut_in_move2point()
            self.v2x_manager.set_platoon_status(new_status)
            return target_speed, target_waypoint
        # case3.2: the merging vehicle chooses cut-in joining and is ready for
        # merging
        if status == FSM.JOINING:
            target_speed, target_waypoint, new_status = \
                self.run_step_cut_in_joining()
            # if joining is finished
            if new_status == FSM.JOINING_FINISHED:
                self.joining_finish_manager()
            return target_speed, target_waypoint

        # case 4: the merging vehicle selects back joining
        if status == FSM.BACK_JOINING:
            target_speed, target_waypoint, new_status = \
                self.run_step_back_joining()
            # if joining is finshed
            if new_status == FSM.JOINING_FINISHED:
                self.joining_finish_manager()
            return target_speed, target_waypoint

        # case 5: the merging vehicle selects frontal joining
        if status == FSM.FRONT_JOINING:
            target_speed, target_waypoint, new_status = \
                self.run_step_front_joining()
            self.v2x_manager.set_platoon_status(new_status)

            # if joining abandoned
            if new_status == FSM.ABONDON:
                self.v2x_manager.set_platoon_status(FSM.SEARCHING)
                _, rear_vehicle_manager = \
                    self.v2x_manager.get_platoon_front_rear()

                self.v2x_manager.add_platoon_blacklist(
                    rear_vehicle_manager.v2x_manager.
                        get_platoon_manager()[0].pmid)

            if new_status == FSM.JOINING_FINISHED:
                self.joining_finish_manager('rear')

            return target_speed, target_waypoint

        # case 6: leading vehicle behavior
        if status == FSM.LEADING_MODE:
            trace_status_start = self._perf_start()
            result = super().run_step(
                target_speed, collision_detector_enabled,
                lane_change_allowed=False)
            self._perf_add_elapsed(
                'branch_leading_super_ms', trace_status_start)
            return result

        # case7: maintaining status
        if status == FSM.MAINTINING:
            logger.debug('MAINTINING')
            trace_status_start = self._perf_start()
            result = self.run_step_maintaining()
            self._perf_add_elapsed(
                'branch_maintaining_ms', trace_status_start)
            return result

        # case8: Open Gap status
        if status == FSM.OPEN_GAP:
            trace_status_start = self._perf_start()
            result = self.run_step_open_gap()
            self._perf_add_elapsed(
                'branch_open_gap_ms', trace_status_start)
            return result
        
        # case9: 前方紧急，头车需减速停车
        if status == FSM.EMERGENCY_DECELERATING:
            trace_status_start = self._perf_start()
            result = self.run_step_emergency_deceleration(
                obstacle_veh_loc, obstacle_veh_spd, obstacle_veh_box,
                target_speed)
            self._perf_add_elapsed(
                'branch_emergency_decelerating_ms', trace_status_start)
            return result

        if status == FSM.SINGLE:
            # ----------------------------------------------------------------
            # 目的：车辆处于 SINGLE 状态（已从编队脱离，等待重新加入或独立行驶）
            # 时，禁止一切换道行为，确保实验轨迹可控、不干扰其他编队成员。
            #
            # 修复原因：lane_change_allowed=False 只能阻止路线规划触发的换道，
            # 但父类 run_step 中的超车逻辑（overtake_management）不检查该标志，
            # 只检查 self.overtake_allowed。若前方有慢车且本车速度较快，
            # 超车机制会独立触发换道，导致 SINGLE 车辆意外偏离原车道。
            #
            # ⚠ 后果警告：设置 overtake_allowed=False 后，SINGLE 状态的车辆
            # 将完全跟随前方慢车，无法主动超车。若场景中存在长时间低速障碍，
            # 该车会持续减速等待，可能影响后续重新加入编队的时机。
            # 如需恢复超车能力，请在退出 SINGLE 状态时将 overtake_allowed
            # 重置为 self.overtake_allowed_origin。
            # ----------------------------------------------------------------
            single_lane_change_allowed = self._single_lane_change_allowed
            self.overtake_allowed = self.overtake_allowed_origin \
                if single_lane_change_allowed else False
            trace_status_start = self._perf_start()
            result = self._run_scoped_behavior_step(
                'single', 85, collision_detector_enabled,
                lane_change_allowed=lane_change_allowed
                if single_lane_change_allowed else False)
            self._perf_add_elapsed(
                'single_super_run_step_ms', trace_status_start)
            self._perf_add_elapsed(
                'branch_single_ms', trace_status_start)
            return result
    def update_information(self, ego_pos, ego_speed, objects):
        """
        Update the perception and localization
        information to the behavior agent.

        Parameters
        ----------
        ego_pos : carla.Transform
            Ego position from localization module.

        ego_speed : float
            km/h, ego speed.

        objects : dict
            Objects detection results from perception module.
        """
        # update localization information
        self._ego_speed = ego_speed
        self._ego_pos = ego_pos
        self._reset_tick_caches()
        self.break_distance = self._ego_speed / 3.6 * self.emergency_param
        # update the localization info to trajectory planner
        self.get_local_planner().update_information(ego_pos, ego_speed)

        # current version only consider about vehicles
        self.objects = objects
        obstacle_vehicles = objects['vehicles']
        self.obstacle_vehicles = self.white_list_match(obstacle_vehicles)
        self._obstacle_lane_id_cache = {}
        self._tick_obstacle_lane_cache = None
        self._front_scan_cache = {}

        # update the debug helper
        self.debug_helper.update(
            ego_speed,
            self.ttc,
            time_gap=self.time_gap,
            dist_gap=self.dist_gap)

        if self.ignore_traffic_light:
            self.light_state = "Green"
        else:
            # This method also includes stop signs and intersections.
            self.light_state = str(self.vehicle.get_traffic_light_state())

    def joining_finish_manager(self, insert_vehicle='front'):
        """
        Called when a joining is finish to update the platoon manager list.

        Parameters
        ----------
        insert_vehicle : string
            indicate use the front or rear vehicle index to update
            the platoon manager list.
        """
        frontal_vehicle_manager, rear_vehicle_manager = \
            self.v2x_manager.get_platoon_front_rear()
        if insert_vehicle == 'front':
            platoon_manger, index = \
                frontal_vehicle_manager.v2x_manager.get_platoon_manager()
            platoon_manger.set_member(self.vehicle_manager, index + 1)
            self._local_planner.debug_trajectory = False
        else:
            platoon_manger, index = \
                rear_vehicle_manager.v2x_manager.get_platoon_manager()
            platoon_manger.set_member(self.vehicle_manager, index, lead=True)

        platoon_manger.update_member_order()

    def calculate_gap(self, distance):
        """
        Calculate the current vehicle and frontal vehicle's time/distance gap.
        Note: please use groundtruth position of the frontal vehicle to
        calculate the correct distance.

        Parameters
        ----------
        distance : float
            Distance between the ego vehicle and frontal vehicle.
        """
        # we need to count the vehicle length in to calculate the gap
        boundingbox = self.vehicle.bounding_box
        veh_length = 2 * abs(boundingbox.location.y - boundingbox.extent.y)

        delta_v = self._ego_speed / 3.6
        time_gap = distance / delta_v if delta_v!= 0 else 1000
        self.time_gap = time_gap
        self.dist_gap = distance - veh_length
        self._last_calculated_time_gap = self.time_gap
        self._last_calculated_dist_gap = self.dist_gap

    def _finish_stopped_emergency_deceleration(self, trace_idm_start):
        """
        Hold a stopped emergency vehicle without accumulating deceleration.
        """
        trace_stage_start = self._perf_start()
        super().set_dece(0)
        super().set_next_spd(0)
        self.time_gap = self._last_calculated_time_gap
        self.dist_gap = self._last_calculated_dist_gap
        self._ego_state = False
        self._perf_add_elapsed('idm_stopped_hold_ms', trace_stage_start)
        self._perf_add_elapsed('idm_deceleration_ms', trace_idm_start)
        return 0, None

    def platooning_following_manager(self, inter_gap,target_spd):
        """
        Car following behavior in platooning with gap regulation.

        Parameters
        __________
        inter_gap : float
            The gap designed for platooning.
        """

        frontal_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        frontal_front_vehicle_manger, _ = \
            frontal_vehicle_manager.v2x_manager.get_platoon_front_rear()
        # logger.debug(len(self._local_planner.get_trajectory()
        #        ),self.get_local_planner().trajectory_update_freq - 2)
        if len(self._local_planner.get_trajectory()
               ) > self.get_local_planner().trajectory_update_freq - 2:
            return self._local_planner.run_step([], [], [], following=True)
        else:
            # this agent is a behavior agent
            frontal_trajectory = frontal_vehicle_manager. \
                agent.get_local_planner().get_trajectory()

            # get front speed
            frontal_speed = frontal_vehicle_manager.agent._ego_speed

            ego_trajetory = deque(maxlen=30)

            ego_loc_x, ego_loc_y, ego_loc_z = \
                self._ego_pos.location.x, \
                self._ego_pos.location.y, \
                self._ego_pos.location.z

            # get ego speed
            ego_speed = self._ego_speed
            # ego_trajetory.append([carla.Transform(
            #         carla.Location(ego_loc_x,
            #                        ego_loc_y,
            #                        ego_loc_z)), ego_speed])
            # compare speed with frontal veh
            frontal_speedd_diff = ego_speed - frontal_speed

            tracked_length = len(frontal_trajectory) - 1 \
                if not frontal_front_vehicle_manger \
                else len(frontal_trajectory)

            # todo: current not working well on curve
            for i in range(tracked_length):
                delta_t = self.get_local_planner().dt
                delta_t = delta_t + (90-target_spd)*0.0125
                if frontal_speedd_diff > 3.0:
                    delta_t = delta_t + frontal_speedd_diff * 0.0125
                if i == 0:
                    pos_x = (frontal_trajectory[i][0].location.x +
                             inter_gap / delta_t * ego_loc_x) / (1 + inter_gap / delta_t)
                    pos_y = (frontal_trajectory[i][0].location.y +
                             inter_gap / delta_t * ego_loc_y) / (1 + inter_gap / delta_t)
                else:
                    pos_x = (frontal_trajectory[i][0].location.x +
                             inter_gap / delta_t * ego_trajetory[i-1][0].location.x) / (1 + inter_gap / delta_t)
                    pos_y = (frontal_trajectory[i][0].location.y +
                             inter_gap / delta_t * ego_trajetory[i-1][0].location.y) / (1 + inter_gap / delta_t)
                distance = np.sqrt((pos_x - ego_loc_x)**2 + (pos_y - ego_loc_y)**2)
                velocity = distance / delta_t * 3.6
                ego_trajetory.append([carla.Transform(carla.Location(pos_x, pos_y, ego_loc_z)), velocity])
                ego_loc_x = pos_x
                ego_loc_y = pos_y

            if not ego_trajetory:
                wpt = self.get_ego_waypoint()
                next_wpt = wpt.next(max(2, int(self._ego_speed / 3.6 * 1)))[0]
                ego_trajetory.append((next_wpt.transform,
                                      self._ego_speed))
            else:
                tracked_length = len(frontal_trajectory) - 1 \
                if not frontal_front_vehicle_manger \
                else len(frontal_trajectory)
                velocity_index = 1 if len(ego_trajetory) > 1 else 0
                velocity = max(ego_trajetory[velocity_index][1], 0)
                ego_loc_x, ego_loc_y, ego_loc_z = \
                    self._ego_pos.location.x, \
                    self._ego_pos.location.y, \
                    self._ego_pos.location.z
                ego_trajetory = deque(maxlen=30)
                for i in range(tracked_length):
                    delta_t = self.get_local_planner().dt
                    if frontal_speedd_diff > 3.0:
                        '''
                        # only increase dt when V_ego > V_front (avoid collision)
                        # if V_ego < V_front (diff < 0), stick with small dt
                        # todo: change delta_t to a function:
                        #      --> 1. {V_ego > V_front}: decrease dt to increase
                                    gap, help avoid collision
                        #      --> 2. more difference, more dt adjustment
                        #      --> 3. {V_ego < V_front}: will not collide,
                                    keep default dt to keep gap
                        #      --> 4. {V_ego ~ V_front}: keep default
                                    dt to keep gap
                        '''
                        delta_t = delta_t + frontal_speedd_diff * 0.0125
                    if i == 0:
                        pos_x = ego_loc_x + velocity/3.6*delta_t
                        pos_y = (frontal_trajectory[i][0].location.y +
                                 inter_gap / delta_t * ego_loc_y) / (1 + inter_gap / delta_t)
                    else:
                        pos_x = ego_trajetory[i - 1][0].location.x + velocity/3.6*delta_t
                        pos_y = (frontal_trajectory[i][0].location.y +
                                 inter_gap / delta_t * ego_trajetory[i-1][0].location.y) / (1 + inter_gap / delta_t)
                    ego_trajetory.append([carla.Transform(
                            carla.Location(pos_x,
                                            pos_y,
                                            ego_loc_z)), velocity])



            return self._local_planner.run_step(
                [], [], [], trajectory=ego_trajetory)

    def platooning_merge_management(self, frontal_vehicle_vm):
        """
        Merge the vehicle into the platooning.

        Parameters
        ----------
        frontal_vehicle_vm : opencda object
            The vehivle manager of the front vehicle.
        Returns
        -------
        target_speed : float
            The target speed for ego vehicle.

        target_waypoint : carla.waypoint
            The target waypoint for ego vehicle.
        """
        logger.debug("start merging !")
        self.lane_change_allowed = True
        frontal_vehicle_loc = \
            frontal_vehicle_vm.v2x_manager.get_ego_pos().location
        frontal_vehicle_speed = \
            frontal_vehicle_vm.v2x_manager.get_ego_speed()

        # we choose next waypoint of the frontal vehicle as starting point to
        # have smooth speed
        frontal_vehicle_waypoint = self.get_cached_waypoint(
            frontal_vehicle_loc)
        frontal_vehicle_next_waypoint = frontal_vehicle_waypoint.next(
            frontal_vehicle_speed / 3.6)[0].transform.location

        # retrieve the platooning's destination
        platooning_manager, _ = \
            frontal_vehicle_vm.v2x_manager.get_platoon_manager()
        destination = platooning_manager.destination

        # regenerate route the route to make merge(lane change)
        self.set_destination(
            frontal_vehicle_next_waypoint,
            destination,
            clean=True)

        target_speed, target_waypoint = \
            super().run_step(target_speed=1.5 *
                                          frontal_vehicle_speed,
                             collision_detector_enabled=False)

        return target_speed, target_waypoint

    def run_step_maintaining(self,target_spd = 90):
        """
        Next step behavior planning for speed maintaining.

        Returns
        -------
        target_speed : float
            The target speed for ego vehicle.

        target_waypoint : carla.waypoint
            The target waypoint for ego vehicle.
        """
        frontal_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        self.current_gap = self.inter_gap

        frontal_vehicle = frontal_vehicle_manager.vehicle
        frontal_vehicle_loc = \
            frontal_vehicle_manager.v2x_manager.get_ego_pos().location
        ego_vehicle_loc = self._ego_pos.location

        # headway distance
        distance = compute_distance(ego_vehicle_loc, frontal_vehicle_loc)
        # we always use the true position to calculate the timegap for
        # evaluation
        self.calculate_gap(
            compute_distance(ego_vehicle_loc, frontal_vehicle.get_location()))

        # Distance is computed from the center of the two cars,
        # use bounding boxes to calculate the actual distance
        distance = distance - max(
            frontal_vehicle.bounding_box.extent.y,
            frontal_vehicle.bounding_box.extent.x) - max(
            self.vehicle.bounding_box.extent.y,
            self.vehicle.bounding_box.extent.x)

        # safe control for car following todo: make the coefficient
        # controllable
        if distance <= self._ego_speed / 3.6 * 0.01:
            logger.debug("emergency stop!")
            return 0, None

        target_speed, target_waypoint = self.platooning_following_manager(
            self.inter_gap,target_spd)

        return target_speed, target_waypoint

    def run_step_cut_in_move2point(self):
        """
        The vehicle is trying to get to the move in point.

        Returns
        -------
        target_speed : float
            The target speed for ego vehicle.

        target_waypoint : carla.waypoint
            The target waypoint for ego vehicle.
        """

        frontal_vehicle_manager, rear_vehicle_vm = \
            self.v2x_manager.get_platoon_front_rear()
        frontal_vehicle = frontal_vehicle_manager.vehicle
        frontal_vehicle_speed = \
            frontal_vehicle_manager.v2x_manager.get_ego_speed()

        ego_vehicle_loc = self._ego_pos.location
        ego_vehicle_yaw = self._ego_pos.rotation.yaw

        distance, angle = \
            cal_distance_angle(frontal_vehicle_manager.
                               v2x_manager.get_ego_pos().location,
                               ego_vehicle_loc, ego_vehicle_yaw)

        # calculate the time gap with the frontal vehicle
        self.calculate_gap(compute_distance(frontal_vehicle.get_location(),
                                            ego_vehicle_loc))

        # if there is a obstacle blocking ahead, we just change to back joining
        # mode todo: lane change not considered
        if self.hazard_flag:
            if rear_vehicle_vm:
                rear_vehicle_vm.v2x_manager.set_platoon_status(FSM.MAINTINING)
            # retrieve the last member in the platoon
            platoon_manager, _ = \
                frontal_vehicle_manager.v2x_manager.get_platoon_manager()
            last_member = platoon_manager.vehicle_manager_list[-1]

            # set the last member as the frontal vehicle
            self.v2x_manager.set_platoon_front(last_member)
            self.v2x_manager.set_platoon_rear(None)
            logger.debug('switch to back joining!')
            # slow down to join back
            return (*super().run_step(self.max_speed / 2), FSM.BACK_JOINING)

        # the vehicle needs to warm up first. But if the platooning is in car
        # following state, then we should ignore
        if self._ego_speed <= self.warm_up_speed and not \
                frontal_vehicle_manager.agent.car_following_flag:
            logger.debug("warming up speed")
            return (*super().run_step(self.tailgate_speed), FSM.MOVE_TO_POINT)

        # if the ego vehicle is still too far away from the front vehicle
        if distance > self._ego_speed / 3.6 * \
                (self.inter_gap + 0.5) and angle <= 80:
            logger.debug('trying to get the vehicle')
            return (
                *
                super().run_step(
                    2.0 *
                    frontal_vehicle_speed),
                FSM.MOVE_TO_POINT)

        # if the ego vehicle is too close or exceed the frontal vehicle
        if distance < self._ego_speed / 3.6 * self.inter_gap / 1.5 or \
                angle >= 70:
            logger.debug('too close, step back!')
            return (
                *
                super().run_step(
                    0.9 *
                    frontal_vehicle_speed),
                FSM.MOVE_TO_POINT)

        # communicate to the rear vehicle for open gap if rear vehicle exists
        if not rear_vehicle_vm:
            return (
                *self.platooning_merge_management(frontal_vehicle_manager),
                FSM.JOINING)

        distance, angle = cal_distance_angle(
            rear_vehicle_vm.v2x_manager.get_ego_pos().location,
            ego_vehicle_loc, ego_vehicle_yaw)

        # check whether the rear vehicle gives enough gap
        if distance < 1.0 * self.inter_gap / 2.0 * self._ego_speed / 3.6 \
                or angle <= 100 or \
                rear_vehicle_vm.agent.current_gap < self.open_gap:
            # force the rear vehicle open gap for self
            logger.debug("too close to rear vehicle!")
            rear_vehicle_vm.v2x_manager.set_platoon_status(FSM.OPEN_GAP)
            return (
                *
                super().run_step(
                    1.5 *
                    frontal_vehicle_speed),
                FSM.MOVE_TO_POINT)

        return (
            *self.platooning_merge_management(frontal_vehicle_manager),
            FSM.JOINING)

    def run_step_cut_in_joining(self):
        """
        Check if the vehicle has been joined successfully.

        Returns
        -------
        target_speed : float
            The target speed for ego vehicle.

        target_waypoint : carla.waypoint
            The target waypoint for ego vehicle.
        """
        logger.debug("merging speed %d" % self._ego_speed)

        frontal_vehicle_manager, rear_vehicle_vm = \
            self.v2x_manager.get_platoon_front_rear()

        frontal_vehicle = frontal_vehicle_manager.vehicle
        frontal_vehicle_speed = \
            frontal_vehicle_manager.v2x_manager.get_ego_speed()
        frontal_lane = self.get_cached_waypoint(
            frontal_vehicle_manager.v2x_manager.
            get_ego_pos().location).lane_id

        ego_vehicle_loc = self._ego_pos.location
        ego_vehicle_lane = self.get_ego_waypoint().lane_id
        ego_vehicle_yaw = self._ego_pos.rotation.yaw

        distance, angle = cal_distance_angle(frontal_vehicle.get_location(),
                                             ego_vehicle_loc, ego_vehicle_yaw)
        # calculate the time gap with the frontal vehicle
        self.calculate_gap(distance)

        if frontal_lane == ego_vehicle_lane and angle <= 5:
            logger.debug('merge finished')
            if rear_vehicle_vm:
                rear_vehicle_vm.v2x_manager.set_platoon_status(FSM.MAINTINING)
            return (*self.run_step_maintaining(), FSM.JOINING_FINISHED)

        return (
            *
            super().run_step(
                target_speed=frontal_vehicle_speed,
                collision_detector_enabled=False),
            FSM.JOINING)

    def run_step_open_gap(self,target_spd = 90):
        """
        Open gap for cut-in vehicle.

        Returns
        -------
        target_speed : float
            The target speed for ego vehicle.

        target_waypoint : carla.waypoint
            The target waypoint for ego vehicle.
        """
        frontal_vehicle_manager, rear_vehicle_manager \
            = self.v2x_manager.get_platoon_front_rear()

        # calculate the time gap under this state
        ego_vehicle_loc = self._ego_pos.location
        ego_vehicle_yaw = self._ego_pos.rotation.yaw

        distance, _ = \
            cal_distance_angle(frontal_vehicle_manager.vehicle.get_location(),
                               ego_vehicle_loc, ego_vehicle_yaw)
        self.calculate_gap(distance)

        # gradually open the gap TODO: Make this dynamic to map a linear
        # relationship with speed
        if self.current_gap < self.open_gap:
            self.current_gap += 0.01
        # logger.debug('current gap is %f' % self.current_gap)
        target_speed, target_loc = self.platooning_following_manager(
            self.current_gap, target_spd)

        return target_speed, target_loc

    def run_step_back_joining(self):
        """
        Back-joining Algorithm.

        Returns
        -------
        target_speed : float
            The target speed for ego vehicle.

        target_waypoint : carla.waypoint
            The target waypoint for ego vehicle.
        """
        frontal_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        # reset lane change flag every step

        # get necessary information of the ego vehicle and target vehicle in
        # the platooning
        frontal_vehicle = frontal_vehicle_manager.vehicle
        frontal_speed = frontal_vehicle_manager.v2x_manager.get_ego_speed()
        frontal_lane = self.get_cached_waypoint(
            frontal_vehicle_manager.v2x_manager.
            get_ego_pos().location).lane_id

        # retrieve the platooning's destination
        platooning_manager, _ = \
            frontal_vehicle_manager.v2x_manager.get_platoon_manager()
        frontal_destination = platooning_manager.destination

        # retrieve ego vehicle info todo: remove this later
        ego_vehicle_loc = self._ego_pos.location
        ego_wpt = self.get_ego_waypoint()
        ego_vehicle_lane = ego_wpt.lane_id
        ego_vehicle_yaw = self._ego_pos.rotation.yaw

        distance, angle = \
            cal_distance_angle(
                frontal_vehicle_manager.v2x_manager.get_ego_pos().location,
                ego_vehicle_loc, ego_vehicle_yaw)

        # calculate the time gap with the frontal vehicle(we use groundtruth
        # position for evaluation)
        self.calculate_gap(compute_distance(frontal_vehicle.get_location(),
                                            ego_vehicle_loc))

        # 0. make sure the vehicle is behind the ego vehicle
        if angle >= 60 or distance < self._ego_speed / 3.6 * 0.5:
            self.overtake_allowed = False
            logger.debug("angle is too large, wait")
            return (
                *
                super().run_step(
                    frontal_speed *
                    0.90,
                    lane_change_allowed=False),
                FSM.BACK_JOINING)

        else:
            self.overtake_allowed = True

        # 1. make sure the speed is warmed up first. Also we don't want to
        # reset destination during lane change
        if self._ego_speed < self.warm_up_speed or \
                self.get_local_planner().potential_curved_road:
            logger.debug('warm up speed')
            return (*super().run_step(self.tailgate_speed), FSM.BACK_JOINING)

        if not self.destination_changed:
            logger.debug('destination reset!!!!')
            self.destination_changed = True
            self.set_destination(
                self.get_ego_next_waypoints(4.5)[0].transform.location,
                frontal_destination,
                clean=True,
                clean_history=True)

        # 2. check if there is any other vehicle blocking between ego and
        # platooning

        vehicle_blocking_status = False
        for vehicle in self.obstacle_vehicles:
            vehicle_blocking_status = vehicle_blocking_status or \
                                      self._collision_check.is_in_range(
                                          self._ego_pos,
                                          frontal_vehicle,
                                          vehicle,
                                          self._map)

        # 3. if no other vehicle is blocking, the ego vehicle is in the
        # same lane with the platooning
        # and it is close enough, then we regard the back joining finished
        if frontal_lane == ego_vehicle_lane \
                and not vehicle_blocking_status \
                and distance < 1.0 * self._ego_speed / 3.6:
            logger.debug('joining finished !')
            return (*self.run_step_maintaining(), FSM.JOINING_FINISHED)

        # 4. If vehicle is not blocked, make ego back to the frontal vehicle's
        # lane
        if not vehicle_blocking_status:
            logger.debug('no vehicle is blocking!!!')
            if frontal_lane != ego_vehicle_lane:
                left_wpt = self.get_ego_next_waypoints(
                    max(1.2 * self._ego_speed / 3.6, 5))[0].get_left_lane()
                right_wpt = self.get_ego_next_waypoints(
                    max(1.2 * self._ego_speed / 3.6, 5))[0].get_right_lane()

                if not left_wpt and not right_wpt:
                    pass
                # if no right lane
                elif not right_wpt:
                    logger.debug('take left lane')
                    self.set_destination(
                        left_wpt.transform.location,
                        frontal_destination,
                        clean=True,
                        clean_history=True)
                # if no left lane available
                elif not left_wpt:
                    logger.debug('take right lane')
                    self.set_destination(
                        right_wpt.transform.location,
                        frontal_destination,
                        clean=True,
                        clean_history=True)
                # check which lane is closer to the platooning
                elif abs(left_wpt.lane_id - frontal_lane) < \
                        abs(right_wpt.lane_id - frontal_lane):
                    logger.debug('take left lane')
                    self.set_destination(
                        left_wpt.transform.location,
                        frontal_destination,
                        clean=True,
                        clean_history=True)
                else:
                    logger.debug('take right lane')
                    self.set_destination(
                        right_wpt.transform.location,
                        frontal_destination,
                        clean=True,
                        clean_history=True)

        return (*super().run_step(self.tailgate_speed), FSM.BACK_JOINING)

    def run_step_front_joining(self):
        """
        Front-joining algorithm.

        Returns
        -------
        target_speed : float
            The target speed for ego vehicle.

        target_waypoint : carla.waypoint
            The target waypoint for ego vehicle.
        """
        _, rear_vehicle_manager = self.v2x_manager.get_platoon_front_rear()
        # get necessary information of the ego vehicle and target vehicle in
        # the platooning
        rear_vehicle = rear_vehicle_manager.vehicle
        rear_vehicle_speed = rear_vehicle_manager.v2x_manager.get_ego_speed()

        rear_lane = \
            self.get_cached_waypoint(rear_vehicle_manager.v2x_manager.
                                     get_ego_pos().location).lane_id

        # retrieve the platooning's destination
        platooning_manager, _ = \
            rear_vehicle_manager.v2x_manager.get_platoon_manager()
        rear_destination = platooning_manager.destination

        # retrieve ego vehicle info
        ego_vehicle_loc = self._ego_pos.location
        ego_wpt = self.get_ego_waypoint()
        ego_vehicle_lane = ego_wpt.lane_id
        ego_vehicle_yaw = self._ego_pos.rotation.yaw

        distance, angle = \
            cal_distance_angle(
                rear_vehicle_manager.v2x_manager.get_ego_pos().location,
                ego_vehicle_loc, ego_vehicle_yaw)

        # if there is a vehicle blocking between, then abandon this joining

        vehicle_blocking_status = False
        for vehicle in self.obstacle_vehicles:
            vehicle_blocking_status = vehicle_blocking_status or \
                                      self._collision_check.is_in_range(
                                          self._ego_pos,
                                          rear_vehicle,
                                          vehicle,
                                          self._map)
        # if vehicle blocking between ego and platooning, then abandon this
        # joining
        if vehicle_blocking_status:
            logger.debug('abandon front joining')
            return (
                *
                super().run_step(
                    self.max_speed -
                    self.speed_lim_dist),
                FSM.ABONDON)

        # if the ego vehilce is already behind the platooning
        if angle <= 90:
            logger.debug('transition to other joining')
            return (*super().run_step(self.tailgate_speed), FSM.SEARCHING)

        # if vehicle is already in the same lane with the platooning
        if ego_vehicle_lane == rear_lane:
            # after in the same lane, no overtake is allowed anymore
            self.overtake_allowed = False

            if not self.destination_changed:
                self.set_destination(
                    self.get_ego_next_waypoints(4.5)[0].transform.location,
                    rear_destination)
            if distance < self._ego_speed / 3.6 * self.inter_gap * 1.5:
                logger.debug('joining finished')
                return (
                    *
                    super().run_step(
                        self.max_speed -
                        self.speed_lim_dist),
                    FSM.JOINING_FINISHED)
            else:
                return (
                    *
                    super().run_step(
                        rear_vehicle_speed *
                        0.95),
                    FSM.FRONT_JOINING)

        # if the ego is too close to the platooning or speed is too slow
        if distance < self._ego_speed / 3.6 * self.inter_gap \
                or self._ego_speed < self.warm_up_speed \
                or angle <= 90 or rear_vehicle_speed > self._ego_speed \
                or self.get_local_planner().potential_curved_road:
            logger.debug('need to speed up before change lane')
            return (*super().run_step(self.tailgate_speed), FSM.FRONT_JOINING)

        # set destination same as platooning
        if not self.destination_changed:
            logger.debug('destination reset!!!!')
            self.destination_changed = True
            self.set_destination(
                self.get_ego_next_waypoints(4.5)[0].transform.location,
                rear_destination,
                clean=True,
                clean_history=True)

        # check which lane is closer to operate lane change
        left_wpt = self.get_ego_next_waypoints(
            max(1.2 * self._ego_speed / 3.6, 5))[0].get_left_lane()
        right_wpt = self.get_ego_next_waypoints(
            max(1.2 * self._ego_speed / 3.6, 5))[0].get_right_lane()
        # check which lane is closer to the platooning
        if not left_wpt and not right_wpt:
            pass
        # check which lane is closer to the platooning
        elif not right_wpt or \
                abs(left_wpt.lane_id - rear_lane) < \
                abs(right_wpt.lane_id - rear_lane):
            logger.debug('take left lane')
            self.set_destination(
                left_wpt.transform.location,
                rear_destination,
                clean=True)
        else:
            logger.debug('take right lane')
            self.set_destination(
                right_wpt.transform.location,
                rear_destination,
                clean=True)

        return (*super().run_step(self.tailgate_speed), FSM.FRONT_JOINING)
    
    def run_step_emergency_deceleration(self,obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box,target_speed):
        """
        Next step behavior planning for speed maintaining.

        Returns
        -------
        target_speed : float
            The target speed for ego vehicle.

        target_waypoint : carla.waypoint
            The target waypoint for ego vehicle.
        """

        trace_start = self._perf_start()
        dec_algo = self.dec_algo.replace('-', '_')
        result = getattr(self, "{}_deceleration".format(dec_algo))(
            obstacle_veh_loc, obstacle_veh_spd, obstacle_veh_box,
            target_speed)
        self._perf_add_elapsed('emergency_decel_ms', trace_start)
        return result

    def run_step_centralized_deceleration(self, decel_cmd,
                                          target_speed=0.0):
        """
        Execute a centralized one-shot braking command.

        This bypasses the platoon-level FSM decision logic. The centralized
        manager decides the deceleration once; each vehicle only tracks the
        issued braking trajectory.
        """
        decel_cmd = max(0.0, decel_cmd)
        self._ego_state = False
        return self._run_acceleration_trajectory(-decel_cmd, target_speed)
        
    
    def hard_code_deceleration(self,obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box,target_speed):
        frontal_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        if frontal_vehicle_manager:
            # 头车，需要找到obstacle veh
            trace_stage_start = self._perf_start()
            trace_stage_start = self._perf_start()
            obstacle_veh_loc = frontal_vehicle_manager.v2x_manager.get_ego_pos().location
            obstacle_veh_spd = frontal_vehicle_manager.v2x_manager.get_ego_speed()
            obstacle_veh_box = frontal_vehicle_manager.vehicle.bounding_box
            distance = compute_distance(self._ego_pos.location, obstacle_veh_loc)

            # evaluation
            self.calculate_gap(compute_distance(self._ego_pos.location, obstacle_veh_loc))
            distance = distance - max(
                obstacle_veh_box.extent.y,
                obstacle_veh_box.extent.x) - max(
                self.vehicle.bounding_box.extent.y,
                self.vehicle.bounding_box.extent.x)
        
        trace_stage_start = self._perf_start()
        trace_stage_start = self._perf_start()
        self._local_planner.get_trajectory().clear()
        ego_trajetory = deque(maxlen=30)
        ego_loc = self._ego_pos.location
        base_wpt = self.get_ego_waypoint()

        # get ego speed
        ego_speed = self._ego_speed
        ego_trajetory.append([self._current_emergency_transform(),
                                ego_speed])
        # # get front speed
        # frontal_speed = obstacle_veh_spd

        # # compare speed with frontal veh
        # frontal_speedd_diff = ego_speed - frontal_speed

        delta_t = self.get_local_planner().dt
        sample_num = int(2.0 // delta_t)
        braking_dece = max(self.max_dece, 0.0)
        t_to_v0 = float('inf') if braking_dece <= 0.0 else \
            self._ego_speed / 3.6 / braking_dece
        for i in range(sample_num):

            t = delta_t*(i+1)
            if t <= t_to_v0:
                delta_x = ego_speed / 3.6 * t + \
                    1 / 2 * (-braking_dece) * (t ** 2)
            else:
                # delta_x = ego_speed/3.6 * t + 1/2 * (-self.max_dece) * (t**2)
                delta_x = (ego_speed / 3.6) ** 2 / (2 * braking_dece)
            # if i == 0 and not frontal_vehicle_manager:
            #     logger.debug(t_to_v0,delta_t,ego_speed,delta_x,max(0,ego_speed - t*self.max_dece))
            # if not frontal_vehicle_manager:
            #     logger.debug(ego_loc_x, ego_loc_x+delta_x)
            ego_trajetory.append([self._lane_follow_transform(
                                    base_wpt, delta_x, ego_loc),
                                    max(0, ego_speed - (t * braking_dece) * 3.6)])
        # if not frontal_vehicle_manager:
        #     logger.debug(ego_trajetory)
        self._perf_add_elapsed('idm_trajectory_build_ms', trace_stage_start)
        trace_stage_start = self._perf_start()
        result = self._local_planner.run_step(
            [], [], [], trajectory=ego_trajetory)
        self._perf_add_elapsed('idm_trajectory_planner_ms', trace_stage_start)
        self._perf_add_elapsed('idm_deceleration_ms', trace_idm_start)
        return result

    def phc_deceleration(self, obstacle_veh_loc, obstacle_veh_spd,
                         obstacle_veh_box, target_speed):
        """
        Predefined-time headway compression emergency planner.

        The leader brakes against the blocking vehicle. Followers track a
        temporary compressed spacing target that starts from the current gap
        and smoothly converges to the emergency headway within Tc.
        """
        return self._phc_deceleration(
            obstacle_veh_loc, obstacle_veh_spd, obstacle_veh_box,
            target_speed, use_compression=True)

    def non_phc_deceleration(self, obstacle_veh_loc, obstacle_veh_spd,
                             obstacle_veh_box, target_speed):
        """
        PHC controller without the cooperative headway-compression term.
        """
        return self._phc_deceleration(
            obstacle_veh_loc, obstacle_veh_spd, obstacle_veh_box,
            target_speed, use_compression=False)

    def _phc_deceleration(self, obstacle_veh_loc, obstacle_veh_spd,
                          obstacle_veh_box, target_speed, use_compression):
        frontal_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        if not frontal_vehicle_manager or \
                frontal_vehicle_manager.agent.v2x_manager. \
                get_platoon_status() == FSM.SINGLE:
            return self._phc_leader_deceleration(
                obstacle_veh_loc, obstacle_veh_spd, obstacle_veh_box,
                target_speed)

        if frontal_vehicle_manager.agent.v2x_manager.get_platoon_status() in \
                [FSM.EMERGENCY_LANE_CHANGING, FSM.LEADER_LANE_CHANGING]:
            if self.vehicle_manager.informed:
                obstacle_veh_loc = self.vehicle_manager.obstacle_veh_loc
                obstacle_veh_spd = self.vehicle_manager.obstacle_veh_spd
                obstacle_veh_box = self.vehicle_manager.obstacle_veh_box
                self._remember_emergency_obstacle(
                    obstacle_veh_loc, obstacle_veh_spd, obstacle_veh_box)
            else:
                have_harzerd_veh, obstacle_veh_loc, obstacle_veh_spd, \
                    obstacle_veh_box = self.check_stopping_vehicle()
                if have_harzerd_veh:
                    self._remember_emergency_obstacle(
                        obstacle_veh_loc, obstacle_veh_spd, obstacle_veh_box)
                else:
                    have_harzerd_veh, obstacle_veh_loc, obstacle_veh_spd, \
                        obstacle_veh_box = \
                        self._consume_emergency_obstacle_memory()
                if not have_harzerd_veh:
                    self._reset_phc_state()
                    super().set_dece(0)
                    super().set_next_spd(self._ego_speed)
                    return super().run_step(
                        self._ego_speed, collision_detector_enabled=False)

        front_loc = frontal_vehicle_manager.v2x_manager.get_ego_pos().location
        front_speed = frontal_vehicle_manager.v2x_manager.get_ego_speed()
        front_box = frontal_vehicle_manager.vehicle.bounding_box
        gap = self._bumper_gap(front_loc, front_box)
        self.calculate_gap(compute_distance(self._ego_pos.location, front_loc))

        ego_speed_ms = self._ego_speed / 3.6
        front_speed_ms = front_speed / 3.6
        delta_t = self.get_local_planner().dt
        self._init_phc_state(gap, ego_speed_ms)
        gamma = self._phc_gamma() if use_compression else 0.0
        desired_gap = self.phc_standstill_gap + \
            self.phc_emergency_headway * ego_speed_ms + gamma
        gap_error = gap - desired_gap
        front_acc = -getattr(frontal_vehicle_manager.agent, '_ego_dec', 0.0)
        acc_cmd = front_acc + self.phc_gap_gain * gap_error + \
            self.phc_speed_gain * (front_speed_ms - ego_speed_ms)
        acc_cmd = self._saturate(
            acc_cmd, -self.accept_dece, self.phc_accel_upper)

        self._ego_state = False
        self._phc_elapsed += delta_t
        return self._run_acceleration_trajectory(acc_cmd, target_speed)

    def _phc_leader_deceleration(self, obstacle_veh_loc, obstacle_veh_spd,
                                 obstacle_veh_box, target_speed):
        if abs(self._ego_speed) < 0.1:
            front_veh = self.find_front(exclude_platoon=True)
            if front_veh:
                self.calculate_gap(
                    compute_distance(self._ego_pos.location,
                                     front_veh.get_location()))
            self._reset_phc_state()
            super().set_dece(0)
            super().set_next_spd(0)
            self._ego_state = False
            return 0, None

        if not obstacle_veh_loc:
            has_memory, memory_loc, memory_spd, memory_box = \
                self._consume_emergency_obstacle_memory()
            if has_memory:
                obstacle_veh_loc = memory_loc
                obstacle_veh_spd = memory_spd
                obstacle_veh_box = memory_box

        if not obstacle_veh_loc:
            front_veh = self.find_front(exclude_platoon=True)
            if not front_veh:
                self._reset_phc_state()
                self.v2x_manager.set_platoon_status(FSM.LEADING_MODE)
                super().set_dece(0)
                super().set_next_spd(self._ego_speed)
                self._ego_state = False
                return super().run_step(
                    self._ego_speed, collision_detector_enabled=False)

            obstacle_veh_loc = front_veh.get_location()
            obstacle_veh_box = front_veh.get_bounding_box()
            obstacle_veh_spd = front_veh.get_velocity().x
            if obstacle_veh_spd > 0.1:
                self._reset_phc_state()
                super().set_dece(0)
                super().set_next_spd(obstacle_veh_spd * 3.6)
                self.calculate_gap(
                    compute_distance(self._ego_pos.location,
                                     front_veh.get_location()))
                self._ego_state = False
                return super().run_step(
                    min(target_speed, obstacle_veh_spd * 3.6),
                    collision_detector_enabled=False)
        else:
            self._remember_emergency_obstacle(
                obstacle_veh_loc, obstacle_veh_spd, obstacle_veh_box)

        gap = self._bumper_gap(obstacle_veh_loc, obstacle_veh_box)
        self.calculate_gap(
            compute_distance(self._ego_pos.location, obstacle_veh_loc))
        ego_speed_ms = self._ego_speed / 3.6
        obstacle_veh_spd = obstacle_veh_spd if obstacle_veh_spd is not None \
            else 0.0
        closing_speed = max(ego_speed_ms - obstacle_veh_spd, 0.0)
        gap = max(gap, 0.1)
        dece = self.phc_leader_gap_gain * closing_speed ** 2 / (2 * gap) + \
            self.phc_leader_speed_gain * closing_speed
        dece = self._saturate(dece, 0.0, self.accept_dece)
        self._ego_state = False
        return self._run_acceleration_trajectory(-dece, target_speed)

    def _init_phc_state(self, gap, ego_speed_ms):
        if self._phc_active:
            return
        self._phc_active = True
        self._phc_elapsed = 0.0
        self._phc_delta_e = gap - self.phc_standstill_gap - \
            self.phc_emergency_headway * ego_speed_ms

    def _reset_phc_state(self):
        self._phc_active = False
        self._phc_elapsed = 0.0
        self._phc_delta_e = 0.0

    def _phc_gamma(self):
        horizon = max(self.phc_compression_time, 0.001)
        zeta = self._saturate(self._phc_elapsed / horizon, 0.0, 1.0)
        return self._phc_delta_e * (1 - 3 * zeta ** 2 + 2 * zeta ** 3)

    def _bumper_gap(self, front_loc, front_box):
        gap = compute_distance(self._ego_pos.location, front_loc)
        gap -= self._box_extent(front_box) + \
            self._box_extent(self.vehicle.bounding_box)
        return max(gap, 0.0)

    @staticmethod
    def _box_extent(box):
        if box is None:
            return 0.0
        return max(box.extent.y, box.extent.x)

    @staticmethod
    def _saturate(value, low, high):
        return min(max(value, low), high)

    def _normalize_stop_speed(self, speed_kmh):
        if speed_kmh is None:
            return None
        return 0.0 if abs(speed_kmh) <= self.emergency_stop_speed_epsilon \
            else speed_kmh

    def _cap_target_speed(self, target_speed, speed):
        capped_speed = speed if target_speed is None else min(
            target_speed, speed)
        return self._normalize_stop_speed(capped_speed)

    def _lane_follow_transform(self, base_wpt, distance_ahead, fallback_loc):
        distance_ahead = max(float(distance_ahead), 0.0)
        try:
            wpt = base_wpt
            if wpt is not None and distance_ahead > 1e-3:
                next_wpts = wpt.next(distance_ahead)
                if next_wpts:
                    wpt = next_wpts[0]
            if wpt is not None:
                loc = wpt.transform.location
                return carla.Transform(
                    carla.Location(loc.x, loc.y, fallback_loc.z),
                    wpt.transform.rotation)
        except (AttributeError, RuntimeError, IndexError):
            pass

        yaw = math.radians(getattr(self._ego_pos.rotation, 'yaw', 0.0))
        return carla.Transform(
            carla.Location(
                fallback_loc.x + math.cos(yaw) * distance_ahead,
                fallback_loc.y + math.sin(yaw) * distance_ahead,
                fallback_loc.z),
            self._ego_pos.rotation)

    def _current_emergency_transform(self):
        return carla.Transform(
            carla.Location(
                self._ego_pos.location.x,
                self._ego_pos.location.y,
                self._ego_pos.location.z),
            self._ego_pos.rotation)

    def _should_freeze_emergency_decel(self, front_speed_ms):
        ego_speed_ms = self._ego_speed / 3.6
        if ego_speed_ms <= 0.0:
            return False
        if ego_speed_ms > self.emergency_freeze_speed_thresh:
            return False
        if front_speed_ms is None:
            return True
        return front_speed_ms <= self.emergency_freeze_front_speed_thresh

    def _frozen_emergency_decel(self):
        ego_speed_ms = self._ego_speed / 3.6
        ratio = self._saturate(
            ego_speed_ms / max(self.emergency_freeze_speed_thresh, 1e-6),
            0.0,
            1.0)
        # Delayed decay: preserve more deceleration than the linear curve,
        # but start easing earlier than the sqrt curve.
        return self.emergency_freeze_decel_low + (
            self.emergency_freeze_decel_high -
            self.emergency_freeze_decel_low) * (ratio ** 0.55)

    def _run_acceleration_trajectory(self, acc_cmd, target_speed):
        trace_idm_start = self._perf_start()
        trace_stage_start = self._perf_start()
        self._local_planner.get_trajectory().clear()
        ego_trajetory = deque(maxlen=30)
        ego_loc = self._ego_pos.location
        base_wpt = self.get_ego_waypoint()
        ego_speed = self._ego_speed
        ego_speed_ms = ego_speed / 3.6
        ego_trajetory.append([
            self._current_emergency_transform(),
            ego_speed])

        delta_t = self.get_local_planner().dt
        sample_num = int(2.0 // delta_t)
        for i in range(sample_num):
            t = delta_t * (i + 1)
            next_speed_ms = max(0.0, ego_speed_ms + acc_cmd * t)
            if acc_cmd < 0 and next_speed_ms <= 0.0:
                delta_x = ego_speed_ms ** 2 / max(-2 * acc_cmd, 0.001)
            else:
                delta_x = ego_speed_ms * t + 0.5 * acc_cmd * (t ** 2)
            delta_x = max(delta_x, 0.0)
            next_speed = self._normalize_stop_speed(next_speed_ms * 3.6)
            if acc_cmd > 0 and target_speed is not None:
                next_speed = min(next_speed, target_speed)
            ego_trajetory.append([
                self._lane_follow_transform(base_wpt, delta_x, ego_loc),
                next_speed])
            if i == 0:
                super().set_next_spd(next_speed)

        super().set_dece(max(0.0, -acc_cmd))
        self._perf_add_elapsed(
            'idm_trajectory_build_ms', trace_stage_start)
        trace_stage_start = self._perf_start()
        result = self._local_planner.run_step(
            [], [], [], trajectory=ego_trajetory)
        self._perf_add_elapsed(
            'idm_trajectory_planner_ms', trace_stage_start)
        self._perf_add_elapsed('idm_deceleration_ms', trace_idm_start)
        return result

    def cacc_deceleration(self, obstacle_veh_loc, obstacle_veh_spd,
                          obstacle_veh_box, target_speed):
        """
        CACC paper baseline: trigger emergency braking when the spacing
        reaches Dmin = 0.1 * v0(t).
        """
        frontal_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        if frontal_vehicle_manager and \
                frontal_vehicle_manager.agent.v2x_manager. \
                get_platoon_status() != FSM.SINGLE:
            obstacle_veh_loc = \
                frontal_vehicle_manager.v2x_manager.get_ego_pos().location
            obstacle_veh_spd = frontal_vehicle_manager.v2x_manager. \
                get_ego_speed() / 3.6
            obstacle_veh_box = frontal_vehicle_manager.vehicle.bounding_box

        if not obstacle_veh_loc:
            front_veh = self.find_front()
            if not front_veh:
                super().set_dece(0)
                super().set_next_spd(self._ego_speed)
                self._ego_state = False
                return super().run_step(
                    self._ego_speed, collision_detector_enabled=False)
            obstacle_veh_loc = front_veh.get_location()
            obstacle_veh_box = front_veh.get_bounding_box()
            obstacle_veh_spd = front_veh.get_velocity().x

        gap = self._bumper_gap(obstacle_veh_loc, obstacle_veh_box)
        self.calculate_gap(
            compute_distance(self._ego_pos.location, obstacle_veh_loc))
        d_min = 0.1 * (self._ego_speed / 3.6)
        if gap <= d_min:
            self._ego_state = False
            return self._run_acceleration_trajectory(
                -self.cacc_emergency_dece, target_speed)

        obstacle_veh_spd = obstacle_veh_spd if obstacle_veh_spd is not None \
            else 0.0
        obstacle_veh_spd_kmh = obstacle_veh_spd * 3.6
        next_speed = self._cap_target_speed(target_speed, obstacle_veh_spd_kmh)
        super().set_dece(0)
        super().set_next_spd(next_speed)
        self._ego_state = False
        return super().run_step(
            next_speed,
            collision_detector_enabled=False,
            lane_change_allowed=False)

    def non_ah_idm_deceleration(self, obstacle_veh_loc, obstacle_veh_spd,
                                obstacle_veh_box, target_speed):
        """
        Standard non-cooperative IDM braking baseline.

        This removes the AH-IDM cooperative shrinkage term and uses fixed
        comfortable / maximum deceleration values of 2.0 and 4.8 m/s^2.
        """
        frontal_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        if frontal_vehicle_manager and \
                frontal_vehicle_manager.agent.v2x_manager. \
                get_platoon_status() != FSM.SINGLE:
            obstacle_veh_loc = \
                frontal_vehicle_manager.v2x_manager.get_ego_pos().location
            obstacle_veh_spd = frontal_vehicle_manager.v2x_manager. \
                get_ego_speed() / 3.6
            obstacle_veh_box = frontal_vehicle_manager.vehicle.bounding_box

        if abs(self._ego_speed) < 0.1:
            super().set_dece(0)
            super().set_next_spd(0)
            self._ego_state = False
            return 0, None

        if not obstacle_veh_loc:
            front_veh = self.find_front(exclude_platoon=True)
            if not front_veh:
                super().set_dece(0)
                super().set_next_spd(self._ego_speed)
                self.v2x_manager.set_platoon_status(FSM.LEADING_MODE)
                self._ego_state = False
                return super().run_step(
                    self._ego_speed, collision_detector_enabled=False)
            obstacle_veh_loc = front_veh.get_location()
            obstacle_veh_box = front_veh.get_bounding_box()
            obstacle_veh_spd = front_veh.get_velocity().x

        obstacle_veh_spd = obstacle_veh_spd if obstacle_veh_spd is not None \
            else 0.0
        gap = self._bumper_gap(obstacle_veh_loc, obstacle_veh_box)
        self.calculate_gap(
            compute_distance(self._ego_pos.location, obstacle_veh_loc))
        acc = self._standard_idm_deceleration(gap, obstacle_veh_spd)

        if self._ego_speed / 3.6 <= obstacle_veh_spd:
            next_speed = self._cap_target_speed(
                target_speed, obstacle_veh_spd * 3.6)
            super().set_dece(0)
            super().set_next_spd(next_speed)
            self._ego_state = False
            return super().run_step(
                next_speed,
                collision_detector_enabled=False,
                lane_change_allowed=False)

        self._ego_state = False
        return self._run_acceleration_trajectory(-acc, target_speed)

    def _standard_idm_deceleration(self, gap, front_speed_ms):
        ego_speed_ms = self._ego_speed / 3.6
        delta_v = max(ego_speed_ms - front_speed_ms, 0.0)
        expected_dis = max(gap - self.emergency_safey_gap, 0.1)
        acc = abs(
            (ego_speed_ms * delta_v / (2 * expected_dis)) ** 2 /
            self.non_ah_idm_comfort_dece)
        return self._saturate(acc, 0.0, self.non_ah_idm_max_dece)

    def idm_deceleration(self,obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box,target_speed):
        # 如果是头车就按idm模型算，如果不是头车就按照maintianing算，但是间距要更改，自适应
        # 间距自适应规则：间距随减速度的增大而减小，在减速度0-max之间均匀从期望间距减小至安全间距
        trace_idm_start = self._perf_start()
        trace_stage_start = self._perf_start()
        ego_speed = self._ego_speed
        frontal_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        self._perf_add_elapsed('idm_front_context_ms', trace_stage_start)
        if not frontal_vehicle_manager or frontal_vehicle_manager.agent.v2x_manager.get_platoon_status() == FSM.SINGLE:
            # 头车
            # print("----------------------------------")
            # print("头车")
            if abs(self._ego_speed) < 0.1:
                # 此时已经静止
                # print("静止",self._ego_speed)
                return self._finish_stopped_emergency_deceleration(
                    trace_idm_start)
            if not obstacle_veh_loc:
                # logger.debug(self.vehicle_manager.informed)
                trace_stage_start = self._perf_start()
                front_veh = self.find_front(exclude_platoon=True)
                self._perf_add_elapsed(
                    'idm_find_front_ms', trace_stage_start)
                if front_veh:
                    obstacle_veh_loc = front_veh.get_location()
                    obstacle_veh_box = front_veh.get_bounding_box()
                    obstacle_veh_spd = front_veh.get_velocity().x
                    # logger.debug(obstacle_veh_spd)
                    if front_veh.get_velocity().x > 0.1:
                        super().set_dece(0)
                        super().set_next_spd(front_veh.get_velocity().x)
                        # evaluation
                        self.calculate_gap(compute_distance(self._ego_pos.location, front_veh.get_location()))
                        # 此时还在减速，但是已经和前车没有冲突了，就保持速度
                        self._ego_state = False
                        trace_stage_start = self._perf_start()
                        result = super().run_step(
                            obstacle_veh_spd, collision_detector_enabled=False)
                        self._perf_add_elapsed(
                            'idm_super_run_step_ms', trace_stage_start)
                        self._perf_add_elapsed(
                            'idm_deceleration_ms', trace_idm_start)
                        return result
                else:
                    super().set_dece(0)
                    super().set_next_spd(self._ego_speed)
                    self.v2x_manager.set_platoon_status(FSM.LEADING_MODE)
                    self._ego_state = False
                    trace_stage_start = self._perf_start()
                    result = super().run_step(
                        self._ego_speed, collision_detector_enabled=False)
                    self._perf_add_elapsed(
                        'idm_super_run_step_ms', trace_stage_start)
                    self._perf_add_elapsed(
                        'idm_deceleration_ms', trace_idm_start)
                    return result
            # use idm deceleration model
            # print(
            #     "idm_single_front_obstacle sense: obstacle_veh_spd=%.6f m/s, center_distance=%.6f m",
            #     obstacle_veh_spd,
            #     compute_distance(self._ego_pos.location, obstacle_veh_loc))
            trace_stage_start = self._perf_start()
            delta_v = abs(self._ego_speed/3.6-obstacle_veh_spd)
            
            expected_dis = compute_distance(self._ego_pos.location, obstacle_veh_loc) - self.emergency_safey_gap 
            # print("---->",self._ego_speed,delta_v, self._ego_pos.location.x, obstacle_veh_loc.x,expected_dis)
            expected_dis -= max(
                            obstacle_veh_box.extent.y,
                            obstacle_veh_box.extent.x) + max(
                            self.vehicle.bounding_box.extent.y,
                            self.vehicle.bounding_box.extent.x)
            
            acc = abs((self._ego_speed/3.6 * delta_v / (2*expected_dis))**2/self.cftb_dece)
            acc_raw = acc
            # print("------------>",acc)
            acc = min(acc,self.accept_dece)
            acc = self._stabilize_tail_emergency_decel(acc, obstacle_veh_spd)
            if self._should_freeze_emergency_decel(obstacle_veh_spd):
                acc = self._frozen_emergency_decel()
            preview_next_speed = max(
                0.0,
                self._ego_speed / 3.6 - acc * self.get_local_planner().dt)
            self._set_emergency_debug(
                branch='idm_single_front_obstacle',
                obstacle_loc=obstacle_veh_loc,
                obstacle_spd=obstacle_veh_spd,
                expected_dis=expected_dis,
                acc_raw=acc_raw,
                acc_final=acc,
                next_speed=preview_next_speed)
            self._perf_add_elapsed(
                'idm_single_front_calc_ms', trace_stage_start)
            logger.debug(self._ego_speed/3.6,obstacle_veh_spd,min(target_speed,obstacle_veh_spd*3.6)/3.6)
            if self._ego_speed/3.6-obstacle_veh_spd < 0:
                self._ego_follow_state = True
                exp_spd = min(target_speed,obstacle_veh_spd*3.6)
                logger.debug('匀速')
                vehicle_manager_list = self.v2x_manager.get_platoon_manager()[0].vehicle_manager_list
                if len(vehicle_manager_list) != 1:
                    all_avg = True
                    for i in range(len(vehicle_manager_list)):
                        if i == 0:
                            continue
                        rear_vm = vehicle_manager_list[i]
                        # logger.debug("rear_vm.agent._ego_state",rear_vm.agent._ego_state)
                        if not rear_vm.agent._ego_state:
                            all_avg= False
                            print("-------------------------------------------------")
                            # self.v2x_manager.set_platoon_status(FSM.LEADING_MODE)
                            # self._ego_state = True
                    if all_avg:                       
                        self._ego_state = True
                print("开始跟车")
                trace_stage_start = self._perf_start()
                result = super().run_step(
                    exp_spd, True, lane_change_allowed=False)
                self._perf_add_elapsed(
                    'idm_super_run_step_ms', trace_stage_start)
                self._perf_add_elapsed(
                    'idm_deceleration_ms', trace_idm_start)
                return result
            # self._ego_state = False
            # logger.debug("-------------->",self._ego_speed,
            #       compute_distance(self._ego_pos.location, obstacle_veh_loc),
            #       expected_dis,
            #       acc)
            # logger.debug(expected_dis,obstacle_veh_loc,obstacle_veh_spd)
            # logger.debug(self._ego_pos.location, obstacle_veh_loc)
            # logger.debug(acc)
        elif frontal_vehicle_manager.agent.v2x_manager.get_platoon_status() in [FSM.EMERGENCY_LANE_CHANGING,
                                                                                 FSM.LEADER_LANE_CHANGING]:
            # 伪头车，前车正在换道
            logger.debug("伪头车",frontal_vehicle_manager.agent.v2x_manager.get_platoon_status())
            if self.vehicle_manager.informed:
                stopping_vehicle_loc, stopping_vehicle_spd,stopping_veh_box = \
                            self.vehicle_manager.obstacle_veh_loc,\
                            self.vehicle_manager.obstacle_veh_spd,\
                            self.vehicle_manager.obstacle_veh_box
                have_harzerd_veh = True
                self._remember_emergency_obstacle(
                    stopping_vehicle_loc, stopping_vehicle_spd,
                    stopping_veh_box)
            else:
                have_harzerd_veh, \
                stopping_vehicle_loc, \
                stopping_vehicle_spd,\
                stopping_veh_box= self.check_stopping_vehicle()
                if have_harzerd_veh:
                    self._remember_emergency_obstacle(
                        stopping_vehicle_loc, stopping_vehicle_spd,
                        stopping_veh_box)
                else:
                    have_harzerd_veh, \
                    stopping_vehicle_loc, \
                    stopping_vehicle_spd, \
                    stopping_veh_box = \
                        self._consume_emergency_obstacle_memory()
            if not have_harzerd_veh:
                super().set_dece(0)
                super().set_next_spd(self._ego_speed)
                # evaluation
                self.calculate_gap(compute_distance(self._ego_pos.location, stopping_vehicle_loc))
                # 此时还在减速，但是已经和前车没有冲突了，就保持速度
                logger.debug("已经和前车没有冲突了，保持速度")
                self._ego_state = False
                trace_stage_start = self._perf_start()
                result = super().run_step(self._ego_speed)
                self._perf_add_elapsed(
                    'idm_super_run_step_ms', trace_stage_start)
                self._perf_add_elapsed(
                    'idm_deceleration_ms', trace_idm_start)
                return result
            else:
                if abs(self._ego_speed) < 0.1:
                    # 此时已经静止
                    logger.debug("伪头车静止",self._ego_speed)
                    return self._finish_stopped_emergency_deceleration(
                        trace_idm_start)
                delta_v = abs(self._ego_speed/3.6-stopping_vehicle_spd)
                expected_dis = compute_distance(self._ego_pos.location, stopping_vehicle_loc) - self.emergency_safey_gap
                expected_dis = expected_dis - max(
                                stopping_veh_box.extent.y,
                                stopping_veh_box.extent.x) - max(
                                self.vehicle.bounding_box.extent.y,
                                self.vehicle.bounding_box.extent.x)
                acc = abs((self._ego_speed/3.6 * delta_v / (2*expected_dis))**2/self.cftb_dece)
                acc = min(acc,self.accept_dece)
                acc = self._stabilize_tail_emergency_decel(
                    acc, stopping_vehicle_spd)
                super().set_dece(acc)
                if self._ego_speed/3.6-stopping_vehicle_spd < 0:
                #     self._ego_follow_state = True
                #     logger.debug('匀速')
                #     vehicle_manager_list = self.v2x_manager.get_platoon_manager()[0].vehicle_manager_list
                #     if len(vehicle_manager_list) != 1:
                #         rear_vm = vehicle_manager_list[-1]
                #         if rear_vm and rear_vm.agent._ego_state:
                #             logger.debug("稳定")
                #             self._ego_state = True
                    trace_stage_start = self._perf_start()
                    result = super().run_step(
                        min(target_speed, stopping_vehicle_spd * 3.6),
                        True,
                        lane_change_allowed=False)
                    self._perf_add_elapsed(
                        'idm_super_run_step_ms', trace_stage_start)
                    self._perf_add_elapsed(
                        'idm_deceleration_ms', trace_idm_start)
                    return result
                # self._ego_state = False
                # logger.debug("-------------->",self._ego_speed,
                #   compute_distance(self._ego_pos.location, obstacle_veh_loc),
                #   expected_dis,
                #   acc)
                # logger.debug(expected_dis,stopping_vehicle_loc.x, stopping_vehicle_spd)
                  
        else:
            logger.debug("非头车")
            # 非头车，需要找到obstacle veh
            obstacle_veh_loc = frontal_vehicle_manager.v2x_manager.get_ego_pos().location
            obstacle_veh_spd = frontal_vehicle_manager.v2x_manager.get_ego_speed()
            obstacle_veh_box = frontal_vehicle_manager.vehicle.bounding_box
            distance = compute_distance(self._ego_pos.location, obstacle_veh_loc)
            dis_inter_gap = self.inter_gap*self._ego_speed/3.6
            # evaluation
            self.calculate_gap(compute_distance(self._ego_pos.location, obstacle_veh_loc))
            distance = distance - max(
                obstacle_veh_box.extent.y,
                obstacle_veh_box.extent.x) - max(
                self.vehicle.bounding_box.extent.y,
                self.vehicle.bounding_box.extent.x)
            dis_inter_gap = dis_inter_gap- max(
                obstacle_veh_box.extent.y,
                obstacle_veh_box.extent.x) - max(
                self.vehicle.bounding_box.extent.y,
                self.vehicle.bounding_box.extent.x)
            if dis_inter_gap <= self.emergency_safey_gap:
                dis_inter_gap = self.emergency_safey_gap
            acc = self.accept_dece
            frontal_trajectory = frontal_vehicle_manager. \
                agent.get_local_planner().get_trajectory()
            # Use the measured front speed rather than the front vehicle's
            # planned _next_spd; _next_spd can jump during emergency planning
            # and causes followers to brake too aggressively.
            front_spd = obstacle_veh_spd
            expected_gap = (dis_inter_gap-self.emergency_safey_gap)*front_spd/(110) + self.emergency_safey_gap
            # logger.debug(obstacle_veh_loc)
            # logger.debug(self._ego_speed,front_spd,self._ego_speed,distance,expected_gap,self.cftb_dece)
            # logger.debug("----->",dis_inter_gap,front_spd,distance,expected_gap)
            ego_speed_ms = self._ego_speed / 3.6
            front_speed_ms = front_spd / 3.6
            available_gap = max(distance - expected_gap, 0.1)
            closing_speed = max(ego_speed_ms - front_speed_ms, 0.0)
            acc = (ego_speed_ms * closing_speed /
                   (2 * available_gap)) ** 2 / self.cftb_dece
            acc_raw = acc
            # logger.debug(self._ego_speed,front_spd,self._ego_speed,distance,expected_gap,self.cftb_dece)
            # logger.debug(acc)
            acc = min(acc,self.accept_dece)
            acc = self._stabilize_tail_emergency_decel(acc, front_speed_ms)
            if self._should_freeze_emergency_decel(front_speed_ms):
                acc = self._frozen_emergency_decel()
            preview_next_speed = max(
                0.0,
                self._ego_speed / 3.6 - acc * self.get_local_planner().dt)
            self._set_emergency_debug(
                branch='idm_follow_front_vehicle',
                obstacle_loc=obstacle_veh_loc,
                obstacle_spd=obstacle_veh_spd,
                expected_dis=available_gap,
                acc_raw=acc_raw,
                acc_final=acc,
                next_speed=preview_next_speed)
            self._perf_add_elapsed(
                'idm_follow_front_calc_ms', trace_stage_start)
            # logger.debug('f_v',front_spd,'v',self._ego_speed,'dis',frontal_vehicle_manager.agent._ego_pos.location.x- self._ego_pos.location.x)
            vehicle_manager_list = self.v2x_manager.get_platoon_manager()[0].vehicle_manager_list
            # if front_spd>self._ego_speed :
            #     return super().run_step(min(target_speed,front_spd), True,lane_change_allowed=False)
            if len(vehicle_manager_list) != 1:
                first_vm = vehicle_manager_list[0]
                if front_spd>self._ego_speed :
                    # if frontal_vehicle_manager.agent._ego_pos.location.x - self._ego_pos.location.x > front_spd/3.6*0.6:
                    self._ego_state = True
                    if first_vm.agent._ego_state:
                        logger.debug("跟车")                   
                        trace_stage_start = self._perf_start()
                        result = self.run_step_maintaining(
                            target_spd=self._normalize_stop_speed(front_spd))
                        self._perf_add_elapsed(
                            'idm_follow_maintaining_ms', trace_stage_start)
                        self._perf_add_elapsed(
                            'idm_deceleration_ms', trace_idm_start)
                        return result
                    logger.debug("匀速")
                    trace_stage_start = self._perf_start()
                    result = super().run_step(
                        self._normalize_stop_speed(
                            min(target_speed, front_spd)),
                        True,
                        lane_change_allowed=False)
                    self._perf_add_elapsed(
                        'idm_super_run_step_ms', trace_stage_start)
                    self._perf_add_elapsed(
                        'idm_deceleration_ms', trace_idm_start)
                    return result

                if first_vm.agent._ego_state:
                    logger.debug("跟车")                   
                    trace_stage_start = self._perf_start()
                    result = self.run_step_maintaining(
                        target_spd=self._normalize_stop_speed(
                            first_vm.agent._ego_speed))
                    self._perf_add_elapsed(
                        'idm_follow_maintaining_ms', trace_stage_start)
                    self._perf_add_elapsed(
                        'idm_deceleration_ms', trace_idm_start)
                    return result
            self._ego_state = False
            super().set_dece(acc)
            # get front speed
            frontal_speed = obstacle_veh_spd

            # compare speed with frontal veh
            frontal_speed_diff = ego_speed - frontal_speed
        
        self._local_planner.get_trajectory().clear()
        ego_trajetory = deque(maxlen=30)
        ego_loc = self._ego_pos.location
        base_wpt = self.get_ego_waypoint()

        # get ego speed
        
        ego_trajetory.append([self._current_emergency_transform(),
                                ego_speed])


        delta_t = self.get_local_planner().dt
        sample_num = int(2.0 // delta_t)
        braking_dece = max(acc, 0.0)
        t_to_v0 = float('inf') if braking_dece <= 0.0 else \
            self._ego_speed / 3.6 / braking_dece
        for i in range(sample_num):
            t = delta_t*(i+1)
            if t <= t_to_v0:
                delta_x = ego_speed / 3.6 * t + \
                    1 / 2 * (-braking_dece) * (t ** 2)
            else:
                delta_x = (ego_speed / 3.6) ** 2 / (2 * braking_dece)
            if  frontal_vehicle_manager and not frontal_vehicle_manager.agent.v2x_manager.get_platoon_status() in [FSM.EMERGENCY_LANE_CHANGING,
                                                                             FSM.LEADER_LANE_CHANGING]:
                if delta_x <0:

                    delta_x = 0
                # if i == 0:
                #     logger.debug(t_to_v0,delta_t,ego_speed,delta_x,max(0,ego_speed - t*acc))
                # if not frontal_vehicle_manager:
                #     logger.debug(ego_loc_x, ego_loc_x+delta_x)
                # if i == 0:
                #     logger.debug("ego_speed",ego_speed,"traget speed",max(0,ego_speed - t*acc*3.6))
                #     logger.debug(compute_distance(self._ego_pos.location, obstacle_veh_loc)-(max(
                #         obstacle_veh_box.extent.y,
                #         obstacle_veh_box.extent.x) + max(
                #         self.vehicle.bounding_box.extent.y,
                #         self.vehicle.bounding_box.extent.x)),"ego_x",ego_loc_x,"target x", ego_loc_x+delta_x)
            next_speed = self._normalize_stop_speed(
                max(0, ego_speed - (t * braking_dece) * 3.6))
            ego_trajetory.append([
                self._lane_follow_transform(base_wpt, delta_x, ego_loc),
                next_speed])
            if i == 0:
                super().set_next_spd(next_speed)
            # if i == 0:
            #         logger.debug("ego_speed",ego_speed,"traget speed",max(0,ego_speed - t*acc*3.6))
            #         logger.debug(compute_distance(self._ego_pos.location, obstacle_veh_loc)-(max(
            #             obstacle_veh_box.extent.y,
            #             obstacle_veh_box.extent.x) + max(
            #             self.vehicle.bounding_box.extent.y,
            #             self.vehicle.bounding_box.extent.x)),"ego_x",ego_loc_x,"target x", ego_loc_x+delta_x)
        return self._local_planner.run_step(
            [], [], [], trajectory=ego_trajetory)
        

    def calcu_decele(self,front_loc,front_spd,front_box):
        # Emergency braking only considers the front obstacle.
        v_diff = max(0, self._ego_speed / 3.6 - front_spd)
        ego_pos = self._ego_pos.location
        x_diff = compute_distance(ego_pos,front_loc) - self.emergency_safey_gap
        x_diff -= max(front_box.extent.y,front_box.extent.x) + max(
            self.vehicle_manager.vehicle.bounding_box.extent.y,
            self.vehicle_manager.vehicle.bounding_box.extent.x)
        x_diff -= self._ego_speed / 3.6 * self.inter_gap

        # Subtract space occupied by intermediate platoon vehicles that are also
        # emergency braking (still in lane). Each such vehicle blocks an additional
        # vehicle-length + minimum safety gap that ego cannot use for braking.
        if self.v2x_manager.in_platoon():
            platoon_obj, ego_id = self.v2x_manager.get_platoon_manager()
            if platoon_obj is not None and ego_id is not None and ego_id > 0:
                em_states = {FSM.EMERGENCY_DECELERATING, FSM.WAITING_LANE_CHANGING}
                for k in range(ego_id):
                    vm_k = platoon_obj.vehicle_manager_list[k]
                    if vm_k.v2x_manager.get_platoon_status() in em_states:
                        box_k = vm_k.vehicle.bounding_box
                        x_diff -= (2 * max(box_k.extent.x, box_k.extent.y)
                                   + self.emergency_safey_gap)

        if x_diff <= 0:
            return float('inf')
        return v_diff**2/(2*(x_diff))

    def _deceleration_is_enough(self, dece_needed):
        """
        Keep margin between the strategy decision and the physical limit.
        """
        if self.force_no_lane_change:
            return True
        if self.force_full_dissolution:
            return False
        return dece_needed <= self.accept_dece

    def _scan_front_vehicle(self, exclude_platoon=False, exclude_cav=False):
        """
        [OPT#10] Single unified scan of obstacle_vehicles to find the nearest vehicle ahead
        within the lateral threshold. Replaces the four near-identical loops that existed in
        check_stopping_vehicle / check_dis / find_front / find_front_speed.

        Parameters
        ----------
        exclude_platoon : bool
            When True, platoon members are skipped (same logic as original check_stopping_vehicle).
        exclude_cav : bool
            When True, all known CAVs are skipped, including platoon members and SINGLE CAVs.

        Returns
        -------
        vehicle : carla.Vehicle or None
        dist_x : float   (1e6 when no vehicle found)
        speed  : float   (m/s, 0 when no vehicle found)
        box    : carla.BoundingBox or None
        loc    : carla.Location or None
        """
        trace_start = self._perf_start()
        cache_key = (bool(exclude_platoon), bool(exclude_cav))
        if cache_key in self._front_scan_cache:
            nearest_veh, nearest_diff_x, nearest_spd, nearest_box, \
                nearest_loc = self._front_scan_cache[cache_key]
        else:
            ego_pos = self._ego_pos.location
            nearest_diff_x = 1000000
            nearest_veh = None
            nearest_spd = 0
            nearest_box = None
            nearest_loc = None

            for veh in self.obstacle_vehicles:
                pos = veh.get_location()
                if exclude_platoon and self.v2x_manager.check_in_platoon(
                        pos, self.vehicle_manager):
                    continue
                if exclude_cav and self._is_cav_vehicle(veh):
                    continue
                if abs(ego_pos.y - pos.y) <= self.lat_thresh:
                    diff_x = pos.x - ego_pos.x
                    if diff_x > 0 and diff_x < nearest_diff_x:
                        nearest_diff_x = diff_x
                        nearest_veh = veh
                        nearest_spd = veh.get_velocity().x
                        nearest_box = veh.get_bounding_box()
                        nearest_loc = pos
            self._front_scan_cache[cache_key] = (
                nearest_veh, nearest_diff_x, nearest_spd, nearest_box,
                nearest_loc)

        self.vehicle_manager.debug_selected_front_exclude_platoon = \
            exclude_platoon
        self.vehicle_manager.debug_selected_front_source = 'scan'
        if nearest_veh is not None:
            nearest_gap = max(nearest_diff_x, 0.0)
            nearest_lane_id = self.get_cached_waypoint(nearest_loc).lane_id
            nearest_is_platoon = self.v2x_manager.check_in_platoon(
                nearest_loc, self.vehicle_manager)
            self.vehicle_manager.debug_selected_front_actor_id = \
                self._get_debug_actor_id(nearest_veh)
            self.vehicle_manager.debug_selected_front_speed = nearest_spd
            self.vehicle_manager.debug_selected_front_gap = nearest_gap
            self.vehicle_manager.debug_selected_front_lane_id = \
                nearest_lane_id
            self.vehicle_manager.debug_selected_front_is_platoon = \
                nearest_is_platoon
        else:
            self.vehicle_manager.debug_selected_front_actor_id = None
            self.vehicle_manager.debug_selected_front_speed = None
            self.vehicle_manager.debug_selected_front_gap = None
            self.vehicle_manager.debug_selected_front_lane_id = None
            self.vehicle_manager.debug_selected_front_is_platoon = None

        self._perf_add_elapsed('front_scan_ms', trace_start)
        return nearest_veh, nearest_diff_x, nearest_spd, nearest_box, nearest_loc

    def check_stopping_vehicle(self, exclude_cav=True):
        trace_start = self._perf_start()
        # 用于检查检测中的哪一辆才是那辆危险静止的车辆
        # [OPT#11] Fast path: EmergencyDetector (safety_manager) already scanned the same
        # obstacle list and computed nearest-front-vehicle + TTC every step. Reuse that
        # result when available to avoid a second full scan.
        # Caveat: EmergencyDetector does NOT exclude platoon members. We therefore verify
        # the cached vehicle is not a platoon member before accepting it; if it is, we fall
        # back to the full _scan_front_vehicle scan.
        em_status = self.vehicle_manager.emergency_collision_status
        nearest_veh_info = em_status.get('nearest_veh_info', {})
        cached_pos = nearest_veh_info.get('pos', None)
        if cached_pos is not None:
            if self._is_longitudinal_emergency_hazard(cached_pos) and \
                    (not exclude_cav or
                     not self._is_cav_at_location(cached_pos)):
                cached_spd = nearest_veh_info['spd']
                cached_box = nearest_veh_info['bounding_box']
                self.front_collision = em_status.get('front_collision', False)
                cached_gap = compute_distance(self._ego_pos.location, cached_pos)
                cached_lane_id = self.get_cached_waypoint(cached_pos).lane_id
                self.vehicle_manager.debug_hazard_actor_id = None
                self.vehicle_manager.debug_hazard_speed = cached_spd
                self.vehicle_manager.debug_hazard_gap = cached_gap
                self.vehicle_manager.debug_hazard_lane_id = cached_lane_id
                self.vehicle_manager.debug_hazard_is_platoon = False
                self.vehicle_manager.debug_hazard_source = 'safety_cache'
                self._perf_add_elapsed('front_select_ms', trace_start)
                if self.front_collision:
                    return True, cached_pos, cached_spd, cached_box

        # [OPT#10] Fallback: full scan via unified _scan_front_vehicle.
        ego_speed = self._ego_speed
        nearest_veh, nearest_diff_x, nearest_spd, nearest_box, nearest_loc = \
            self._scan_front_vehicle(
                exclude_platoon=True,
                exclude_cav=exclude_cav)

        if nearest_veh is None:
            self.vehicle_manager.debug_hazard_actor_id = None
            self.vehicle_manager.debug_hazard_speed = None
            self.vehicle_manager.debug_hazard_gap = None
            self.vehicle_manager.debug_hazard_lane_id = None
            self.vehicle_manager.debug_hazard_is_platoon = None
            self.vehicle_manager.debug_hazard_source = 'none'
            self._perf_add_elapsed('front_select_ms', trace_start)
            return False, None, None, None

        nearest_lane_id = self.get_cached_waypoint(nearest_loc).lane_id
        self.vehicle_manager.debug_hazard_actor_id = \
            self._get_debug_actor_id(nearest_veh)
        self.vehicle_manager.debug_hazard_speed = nearest_spd
        self.vehicle_manager.debug_hazard_gap = max(nearest_diff_x, 0.0)
        self.vehicle_manager.debug_hazard_lane_id = nearest_lane_id
        self.vehicle_manager.debug_hazard_is_platoon = False
        self.vehicle_manager.debug_hazard_source = 'scan'

        # 检查 ttc 阈值
        ttc = nearest_diff_x / ((ego_speed - nearest_spd) / 3.6) \
            if ego_speed - nearest_spd != 0 else 1000
        if 0 < ttc <= self.ttc_threshold:
            self.front_collision = True
            self._perf_add_elapsed('front_select_ms', trace_start)
            return True, nearest_loc, nearest_spd, nearest_box

        self.front_collision = False
        self.vehicle_manager.debug_hazard_source = 'scan_safe'
        self._perf_add_elapsed('front_select_ms', trace_start)
        return False, None, None, None

    def check_dis(self, exclude_cav=False):
        # [OPT#10] Delegates to _scan_front_vehicle.
        _, nearest_diff_x, _, _, _ = self._scan_front_vehicle(
            exclude_platoon=False,
            exclude_cav=exclude_cav)
        return nearest_diff_x

    def find_front(self, exclude_platoon=False, exclude_cav=False):
        # [OPT#10] Delegates to _scan_front_vehicle.
        nearest_veh, _, _, _, _ = self._scan_front_vehicle(
            exclude_platoon=exclude_platoon,
            exclude_cav=exclude_cav)
        return nearest_veh

    def find_front_speed(self, exclude_platoon=False, exclude_cav=False):
        # [OPT#10] Delegates to _scan_front_vehicle.
        nearest_veh, nearest_diff_x, nearest_spd, _, _ = \
            self._scan_front_vehicle(
                exclude_platoon=exclude_platoon,
                exclude_cav=exclude_cav)
        return nearest_veh, nearest_diff_x, nearest_spd

    def _dynamic_switch_ready(self):
        return self._sim_time - self._last_dynamic_switch_time >= \
            max(self.fsm_dynamic_switch_cooldown, 0.0)

    def _remember_dynamic_switch(self):
        self._last_dynamic_switch_time = self._sim_time

    def _lane_change_state_for_role(self):
        front_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        return FSM.EMERGENCY_LANE_CHANGING if front_vehicle_manager else \
            FSM.LEADER_LANE_CHANGING

    def _clear_waiting_lane_preference(self):
        self._waiting_preferred_direction = None
        self._waiting_preferred_since = None

    def _reset_lane_change_session_for_dynamic_switch(self,
                                                      clear_preference=False):
        self.vehicle_manager.set_lane_choice(None)
        self._lc_destination_set = False
        self._lc_finish_stable_count = 0
        self._lc_target_lane_id = None
        self._lc_target_lane_locked = False
        self._lc_committed_latched = False
        self._lc_tail_origin_lane_id = None
        self._dynamic_lc_time_override = None
        if clear_preference:
            self._clear_waiting_lane_preference()
        try:
            self._local_planner.get_trajectory().clear()
        except AttributeError:
            pass

    def _lane_change_time(self):
        if self.fsm_dynamic_switch_enabled and \
                self._dynamic_lc_time_override is not None:
            lane_change_time = max(
                self._dynamic_lc_time_override,
                self.fsm_committed_lc_min_time)
        else:
            lane_change_time = self.emgc_lc_time
        self.vehicle_manager.debug_lane_change_time = lane_change_time
        return lane_change_time

    def _candidate_lane_waypoint_at_time(self, direction, lane_change_t):
        next_wpts = self.get_ego_next_waypoints(
            max(lane_change_t * self._ego_speed / 3.6, 5))
        if not next_wpts:
            return None
        base_wpt = next_wpts[0]
        target_lane_id = self._lc_target_lane_id \
            if direction == self.vehicle_manager.lane_choice else None
        if target_lane_id is not None:
            if base_wpt.lane_id == target_lane_id:
                return base_wpt
            wpt = base_wpt
            for _ in range(4):
                if direction == 'left':
                    wpt = wpt.get_left_lane()
                elif direction == 'right':
                    wpt = wpt.get_right_lane()
                else:
                    return None
                if wpt is None:
                    return None
                if wpt.lane_id == target_lane_id:
                    return wpt
            return None
        if direction == 'left':
            return base_wpt.get_left_lane()
        if direction == 'right':
            return base_wpt.get_right_lane()
        return None

    def _lane_change_feasible_at_time(
            self, direction, lane_change_t, obstacle_lane_cache=None):
        target_wpt = self._candidate_lane_waypoint_at_time(
            direction, lane_change_t)
        if target_wpt is None:
            return False

        wpt_lane = target_wpt.lane_id
        ego_x = self._ego_pos.location.x
        block_threshold = self._ego_speed / 3.6 * self.inter_gap
        if obstacle_lane_cache is None:
            candidates = getattr(self, 'obstacle_vehicles', [])
        else:
            candidates = obstacle_lane_cache.get(wpt_lane, [])

        for vehicle in candidates:
            ob_pos = vehicle.get_location()
            if obstacle_lane_cache is None and \
                    self.get_obstacle_lane_id(vehicle) != wpt_lane:
                continue
            projected_x = ob_pos.x + lane_change_t * \
                vehicle.get_velocity().x - 5
            if ob_pos.x > ego_x - 8 and \
                    projected_x - target_wpt.transform.location.x < \
                    block_threshold:
                return False
        return True

    def _score_waiting_lane_candidates(self, lane_options):
        platooning_manager = self._get_platoon_manager()
        preferred_by_platoon = getattr(platooning_manager, 'lane_choice', None)
        scores = {}
        for direction, feasible in lane_options.items():
            if not feasible:
                scores[direction] = None
                continue
            score = 1.0
            if direction == preferred_by_platoon:
                score += 0.1
            if direction == self._waiting_preferred_direction:
                score += 0.05
            scores[direction] = score
        return scores

    def _choose_waiting_lane_direction(self, lane_options):
        scores = self._score_waiting_lane_candidates(lane_options)
        feasible = [
            direction for direction, score in scores.items()
            if score is not None
        ]
        if not feasible:
            self._clear_waiting_lane_preference()
            return None

        best_direction = max(feasible, key=lambda item: scores[item])
        if self._waiting_preferred_direction in feasible:
            current_score = scores[self._waiting_preferred_direction]
            best_score = scores[best_direction]
            if best_direction != self._waiting_preferred_direction and \
                    best_score - current_score < \
                    self.fsm_waiting_direction_switch_margin:
                best_direction = self._waiting_preferred_direction

        if best_direction != self._waiting_preferred_direction:
            self._waiting_preferred_direction = best_direction
            self._waiting_preferred_since = self._sim_time
            return None

        if self._waiting_preferred_since is None:
            self._waiting_preferred_since = self._sim_time

        if self._sim_time - self._waiting_preferred_since >= \
                max(self.fsm_waiting_direction_confirm_time, 0.0):
            return best_direction
        return None

    def _evaluate_lane_options(self):
        lane_cache = self._build_obstacle_lane_cache()
        options = {}
        for direction in ('left', 'right'):
            target_wpt = self._candidate_lane_waypoint(direction)
            options[direction] = self.lane_change_feasible(
                direction, lane_cache, target_wpt=target_wpt) \
                if target_wpt is not None else False
        self.vehicle_manager.left_block = not options['left']
        self.vehicle_manager.right_block = not options['right']
        return options

    def _lane_change_committed(self):
        if self._lc_committed_latched:
            return True
        if self._lc_target_lane_locked:
            self._lc_committed_latched = True
            return True
        ego_wpt = self.get_ego_waypoint()
        origin_lane_id = self._lc_tail_origin_lane_id
        if origin_lane_id is not None and ego_wpt.lane_id != origin_lane_id:
            self._lc_committed_latched = True
            return True
        lane_center_offset = abs(
            self._ego_pos.location.y - ego_wpt.transform.location.y)
        committed = lane_center_offset >= self.fsm_lane_change_commit_offset
        if committed:
            self._lc_committed_latched = True
        return committed

    def _lane_change_abort_allowed(self):
        if not self.fsm_dynamic_abort_lane_change_enabled:
            return False
        if self._lane_change_committed():
            return False
        ego_wpt = self.get_ego_waypoint()
        lane_center_offset = abs(
            self._ego_pos.location.y - ego_wpt.transform.location.y)
        return lane_center_offset <= self.fsm_lane_change_abort_offset

    def _lane_change_motion_started(self):
        if self.vehicle_manager.lane_choice in ('left', 'right'):
            return True
        if self._lc_destination_set or self._lc_target_lane_id is not None:
            return True
        ego_wpt = self.get_ego_waypoint()
        lane_center_offset = abs(
            self._ego_pos.location.y - ego_wpt.transform.location.y)
        return lane_center_offset > max(self.fsm_lane_change_abort_offset, 0.25)

    def _restore_lane_change_context_snapshot(self, snapshot):
        direction = snapshot.get('lane_choice', None)
        if direction in ('left', 'right'):
            self.vehicle_manager.set_lane_choice(direction)
        if snapshot.get('target_lane_id', None) is not None:
            self._lc_target_lane_id = snapshot['target_lane_id']
        if snapshot.get('origin_lane_id', None) is not None:
            self._lc_tail_origin_lane_id = snapshot['origin_lane_id']
        if snapshot.get('destination_set', False):
            self._lc_destination_set = True
        self._lc_committed_latched = True
        self._dynamic_lc_time_override = snapshot.get(
            'dynamic_lc_time_override', self._dynamic_lc_time_override)

    def _lane_change_context_snapshot(self):
        return {
            'lane_choice': self.vehicle_manager.lane_choice,
            'target_lane_id': self._lc_target_lane_id,
            'origin_lane_id': self._lc_tail_origin_lane_id,
            'destination_set': self._lc_destination_set,
            'dynamic_lc_time_override': self._dynamic_lc_time_override,
        }

    @staticmethod
    def _infer_lane_change_direction(origin_lane_id, target_lane_id):
        if origin_lane_id is None or target_lane_id is None or \
                origin_lane_id == target_lane_id:
            return None
        return 'left' if target_lane_id > origin_lane_id else 'right'

    @staticmethod
    def _angle_diff_deg(angle, reference):
        return (angle - reference + 180.0) % 360.0 - 180.0

    def _restore_committed_lane_change_session(
            self, ego_vehicle_lane=None, origin_lane_id=None):
        if ego_vehicle_lane is None:
            ego_vehicle_lane = self.get_ego_waypoint().lane_id
        if origin_lane_id is None:
            origin_lane_id = self._lc_tail_origin_lane_id
        if origin_lane_id is None or ego_vehicle_lane == origin_lane_id:
            return False

        direction = self.vehicle_manager.lane_choice
        if direction not in ('left', 'right'):
            direction = self._infer_lane_change_direction(
                origin_lane_id, ego_vehicle_lane)
        if direction not in ('left', 'right'):
            return False

        self._lc_tail_origin_lane_id = origin_lane_id
        if self._lc_target_lane_id is None:
            self._lc_target_lane_id = ego_vehicle_lane
        self._lc_committed_latched = True
        self.vehicle_manager.set_lane_choice(direction)
        platooning_manager = self._get_platoon_manager()
        if platooning_manager is not None:
            platooning_manager.set_lane_choice(
                'left' if direction == 'right' else 'right')
        self.vehicle_manager.debug_selected_lane_id = self._lc_target_lane_id
        self.vehicle_manager.debug_finish_ref_lane = origin_lane_id
        return True

    def _find_committed_replan_time(
            self, direction, obstacle_lane_cache=None, failed_time=None):
        if not self.fsm_committed_lc_replan_enabled or direction is None:
            return None
        nominal_time = max(self.emgc_lc_time, self.fsm_committed_lc_min_time)
        min_time = max(self.fsm_committed_lc_min_time, 1.0)
        step = max(self.fsm_committed_lc_time_step, 1e-3)
        if failed_time is not None:
            if failed_time <= min_time + 1e-9:
                return None
            candidate = max(min(failed_time - step, nominal_time), min_time)
        else:
            candidate = nominal_time
        if obstacle_lane_cache is None:
            obstacle_lane_cache = self._build_obstacle_lane_cache()
        while candidate >= min_time - 1e-9:
            if self._lane_change_feasible_at_time(
                    direction, candidate, obstacle_lane_cache):
                return max(candidate, min_time)
            candidate -= step
        return None

    def _update_current_lane_change_time(
            self, direction, obstacle_lane_cache=None, failed_time=None,
            reason_prefix='dynamic_lane_change_replan'):
        replan_time = self._find_committed_replan_time(
            direction, obstacle_lane_cache, failed_time=failed_time)
        if replan_time is None:
            replan_time = max(self.fsm_committed_lc_min_time, 1.0)
        self._dynamic_lc_time_override = replan_time
        self.vehicle_manager.debug_lane_change_time = replan_time
        self.vehicle_manager.debug_reason = \
            f'{reason_prefix}_{replan_time:.2f}s'
        return replan_time

    def _apply_dynamic_lane_choice(self, direction):
        if direction not in ('left', 'right'):
            return False
        self.vehicle_manager.set_lane_choice(direction)
        platooning_manager = self._get_platoon_manager()
        if platooning_manager is not None:
            platooning_manager.set_lane_choice(
                'left' if direction == 'right' else 'right')
        self._lc_destination_set = False
        self._lc_target_lane_id = None
        self._lc_target_lane_locked = False
        self._lc_finish_stable_count = 0
        self._lc_committed_latched = False
        self._dynamic_lc_time_override = None
        try:
            self._local_planner.get_trajectory().clear()
        except AttributeError:
            pass
        return True

    def _dynamic_reconsider_emergency_state(
            self, status, leader_front_collision, obstacle_loc,
            obstacle_spd, obstacle_box):
        if not self.fsm_dynamic_switch_enabled:
            return status
        if status not in [FSM.EMERGENCY_DECELERATING,
                          FSM.WAITING_LANE_CHANGING,
                          FSM.LEADER_LANE_CHANGING,
                          FSM.EMERGENCY_LANE_CHANGING]:
            return status

        has_hazard, hazard_loc, hazard_spd, hazard_box, hazard_source = \
            self._select_active_gfs_hazard(leader_front_collision)
        if not has_hazard and obstacle_loc is not None and \
                obstacle_box is not None and \
                self._is_longitudinal_emergency_hazard(obstacle_loc):
            has_hazard = True
            hazard_loc = obstacle_loc
            hazard_spd = obstacle_spd
            hazard_box = obstacle_box
            hazard_source = 'current'
        if not has_hazard:
            return status

        self.vehicle_manager.debug_dynamic_hazard_source = hazard_source
        self.vehicle_manager.debug_dynamic_hazard_x = \
            None if hazard_loc is None else hazard_loc.x
        self.vehicle_manager.debug_dynamic_hazard_gap = \
            None if hazard_loc is None else compute_distance(
                self._ego_pos.location, hazard_loc)
        self._refresh_gfs_event_if_due(
            f'dynamic_{hazard_source}', hazard_loc, hazard_spd, hazard_box)
        dece_needed = self.calcu_decele(hazard_loc, hazard_spd, hazard_box)
        self.vehicle_manager.debug_dece_needed = dece_needed
        self.vehicle_manager.debug_dynamic_dece_needed = dece_needed
        lower_bound = self.accept_dece - self.fsm_dynamic_decel_hysteresis
        upper_bound = self.accept_dece + self.fsm_dynamic_decel_hysteresis

        if status == FSM.EMERGENCY_DECELERATING:
            if dece_needed <= upper_bound:
                return status
            lane_options = self._evaluate_lane_options()
            if any(lane_options.values()):
                direction = self._choose_waiting_lane_direction(lane_options)
                if direction is None:
                    return status
                if self._dynamic_switch_ready():
                    self._apply_dynamic_lane_choice(direction)
                    new_status = self._lane_change_state_for_role()
                    self._set_platoon_status_debug(
                        new_status,
                        f'dynamic_decel_to_lane_change_{direction}',
                        dece_needed)
                    self._remember_dynamic_switch()
                    return new_status
            elif self._dynamic_switch_ready():
                self._reset_lane_change_session_for_dynamic_switch()
                self._set_platoon_status_debug(
                    FSM.WAITING_LANE_CHANGING,
                    'dynamic_decel_to_waiting_blocked',
                    dece_needed)
                self._remember_dynamic_switch()
                return FSM.WAITING_LANE_CHANGING
            return status

        if status == FSM.WAITING_LANE_CHANGING:
            if self._restore_committed_lane_change_session():
                new_status = self._lane_change_state_for_role()
                self._set_platoon_status_debug(
                    new_status,
                    'dynamic_waiting_restore_committed_lane_change',
                    dece_needed)
                return new_status
            if dece_needed <= lower_bound and self._dynamic_switch_ready():
                self._reset_lane_change_session_for_dynamic_switch(
                    clear_preference=True)
                self._set_platoon_status_debug(
                    FSM.EMERGENCY_DECELERATING,
                    'dynamic_waiting_to_decelerating',
                    dece_needed)
                self._remember_dynamic_switch()
                return FSM.EMERGENCY_DECELERATING
            self.vehicle_manager.set_lane_choice(None)
            lane_options = self._evaluate_lane_options()
            direction = self._choose_waiting_lane_direction(lane_options)
            if direction is None:
                return status
            if self._dynamic_switch_ready():
                self._apply_dynamic_lane_choice(direction)
                new_status = self._lane_change_state_for_role()
                self._set_platoon_status_debug(
                    new_status,
                    f'dynamic_waiting_to_lane_change_{direction}',
                    dece_needed)
                self._remember_dynamic_switch()
                return new_status
            return status

        direction = self.vehicle_manager.lane_choice
        if direction is None:
            if self._restore_committed_lane_change_session():
                direction = self.vehicle_manager.lane_choice
            if direction is None:
                return status
        target_lane_id = self._lc_target_lane_id
        if direction and target_lane_id is not None and \
                self.get_ego_waypoint().lane_id == target_lane_id:
            return status

        obstacle_lane_cache = self._build_obstacle_lane_cache()
        lane_change_time = self._lane_change_time()
        if direction and not self._lane_change_feasible_at_time(
                direction, lane_change_time, obstacle_lane_cache):
            self._update_current_lane_change_time(
                direction, obstacle_lane_cache, failed_time=lane_change_time,
                reason_prefix='dynamic_current_lane_change_replan')
            return status
        return status

    def _front_clear_lane_wait_needed(
            self, front_vehicle_manager, front_status, ego_vehicle_lane,
            planned_direction):
        if front_status not in [FSM.LEADER_LANE_CHANGING,
                                FSM.EMERGENCY_LANE_CHANGING]:
            return False

        front_direction = getattr(front_vehicle_manager, 'lane_choice', None)
        if front_direction in ('left', 'right') and \
                planned_direction in ('left', 'right') and \
                front_direction != planned_direction:
            return False

        front_pose = front_vehicle_manager.v2x_manager.get_ego_pos()
        front_lane_id = self.get_cached_waypoint(
            front_pose.location).lane_id
        front_yaw_abs = abs(front_pose.rotation.yaw)
        front_center_offset = abs(
            front_pose.location.y -
            self.get_cached_waypoint(
                front_pose.location).transform.location.y)
        return front_lane_id == ego_vehicle_lane and \
            front_center_offset < 0.35 and \
            front_yaw_abs < 3.0
    
    def run_step_emergency_changing(self):
        # 设置紧急换道时间，如3s
        # 计算3s后的同车道位置，位移至左右车道位置
        # todo 查看左右车道位置之间是否有车，有车则不选择
        # 一开始选右，接下来选左，如此交替
        # 设置目的地
        # 开始换道
        # 分离cav独立

        # 设置紧急换道时间，如2s
        lane_change_t = self._lane_change_time()
        # 计算2s后的同车道位置，位移至左右车道位置
        ego_vehicle_loc = self._ego_pos.location
        ego_wpt = self.get_ego_waypoint()
        ego_vehicle_lane = ego_wpt.lane_id
        ego_vehicle_yaw = self._ego_pos.rotation.yaw
        self.vehicle_manager.debug_ego_lane_id = ego_vehicle_lane
        self.vehicle_manager.debug_ego_yaw = ego_vehicle_yaw

        # Build this lazily. Once a lane-change session has already selected a
        # lane, most ticks do not need obstacle lane buckets at all.
        obstacle_lane_cache = None

        def get_obstacle_lane_cache():
            nonlocal obstacle_lane_cache
            if obstacle_lane_cache is None:
                obstacle_lane_cache = self._build_obstacle_lane_cache()
            return obstacle_lane_cache

        platooning_manager, _ = self.vehicle_manager.v2x_manager.get_platoon_manager()
        platoon_destination = platooning_manager.destination
        last_member_vm = platooning_manager.vehicle_manager_list[-1]
        front_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()

        last_member_lane_id = self.get_cached_waypoint(
            last_member_vm.v2x_manager.get_ego_pos().location).lane_id
        
        last_member_lane_id = last_member_vm.used_lane_id
        finish_ref_lane = self._lc_tail_origin_lane_id \
            if self._lc_tail_origin_lane_id is not None else last_member_lane_id
        non_dynamic_left_last_member_lane = (
            not self.fsm_dynamic_switch_enabled and
            ego_vehicle_lane != last_member_lane_id)
        restored_committed_lane_change = \
            self._restore_committed_lane_change_session(
                ego_vehicle_lane, finish_ref_lane)
        
        if self.vehicle_manager.informed:
            self.v2x_manager.inform_rear_veh_collision(
                                self.vehicle_manager.obstacle_veh_loc,\
                            self.vehicle_manager.obstacle_veh_spd,\
                            self.vehicle_manager.obstacle_veh_box)
        else:
            # P1/P2: rate-limit obstacle waypoint RPC scan to every _obs_scan_interval ticks
            self._obs_scan_tick += 1
            if self._obs_scan_tick >= self._obs_scan_interval:
                self._obs_scan_tick = 0
                nearest_dis = 10000
                nearest_vm = None
                # [P6] Use bucketed cache — no RPC needed, only iterate target lane
                for ov_vm in get_obstacle_lane_cache().get(
                        last_member_lane_id, []):
                    ov_loc = ov_vm.get_location()
                    if ov_loc.x > ego_vehicle_loc.x:
                        dist = ov_loc.x - ego_vehicle_loc.x
                        if nearest_dis > dist:
                            nearest_dis = dist
                            nearest_vm = ov_vm
                self._cached_nearest_vm = nearest_vm
            nearest_vm = self._cached_nearest_vm
            if nearest_vm:
                self.v2x_manager.inform_rear_veh_collision(
                                    nearest_vm.get_location(),
                                    nearest_vm.get_velocity().x,
                                    nearest_vm.get_bounding_box())


        if self.vehicle_manager.lane_choice:
            # Fix3: use the snapshotted origin lane_id (captured at session start)
            # instead of the live used_lane_id which may be stale or updated mid-maneuver.
            target_lane_id = self._lc_target_lane_id
            self.vehicle_manager.debug_finish_ref_lane = finish_ref_lane
            if restored_committed_lane_change:
                self.vehicle_manager.debug_reason = \
                    'lane_change_restore_committed_target_lane'
            # logger.debug(ego_vehicle_lane, finish_ref_lane)
            if target_lane_id is not None and ego_vehicle_lane == target_lane_id:
                if self.fsm_dynamic_switch_enabled and \
                        not self._lc_target_lane_locked:
                    next_same_lane = [
                        candidate for candidate in self.get_ego_next_waypoints(
                            max(lane_change_t * self._ego_speed / 3.6, 5))
                        if candidate.lane_id == target_lane_id
                    ]
                    same_lane_destination = \
                        self._project_destination_to_current_lane(
                            platoon_destination)
                    anchor_wpt = next_same_lane[0] if next_same_lane else ego_wpt
                    self.set_destination(
                        anchor_wpt.transform.location,
                        same_lane_destination,
                        clean=True,
                        clean_history=True)
                    self._lc_target_lane_locked = True
                    self.vehicle_manager.debug_reason = \
                        'lane_change_lock_target_lane'
                # 说明已经到另一个车道
                # logger.debug("说明已经到另一个车道")
                lane_center_offset = abs(
                    ego_vehicle_loc.y - ego_wpt.transform.location.y)
                lane_yaw = ego_wpt.transform.rotation.yaw
                yaw_abs = abs(
                    self._angle_diff_deg(ego_vehicle_yaw, lane_yaw))
                if yaw_abs < 2.5 and lane_center_offset < 0.25:
                    self._lc_finish_stable_count += 1
                else:
                    self._lc_finish_stable_count = 0
                    self.vehicle_manager.debug_reason = \
                        'lane_change_settling'
                if self._lc_finish_stable_count >= 3:
                    self.v2x_manager.inform_rear_veh_collision(
                                None,
                                None,
                                None)
                    logger.debug("finish lane changing")
                    self.vehicle_manager.debug_reason = 'lane_change_finish_detected'
                    return (
                        *self._run_scoped_behavior_step(
                            'emergency_changing', self.tailgate_speed),
                        FSM.LANE_CHANGING_FINISH)
            elif ego_vehicle_lane != finish_ref_lane:
                self._lc_finish_stable_count = 0
                self.vehicle_manager.debug_reason = \
                    'lane_change_correct_target_lane'
            else:
                self._lc_finish_stable_count = 0
                # 说明还没到另一个车道
                # logger.debug("说明还没到另一个车道")
                # P0: only call set_destination once per lane-change session
                refresh_destination = not self._lc_destination_set or \
                    (self.fsm_dynamic_switch_enabled and
                     not self._lc_target_lane_locked)
                if non_dynamic_left_last_member_lane:
                    refresh_destination = False
                    self.vehicle_manager.debug_reason = \
                        'lane_change_keep_destination_after_lane_entry'
                if refresh_destination:
                    lane_wpt = self._candidate_lane_waypoint_at_time(
                        self.vehicle_manager.lane_choice, lane_change_t)
                    if lane_wpt is None:
                        self._reset_lane_change_session_for_dynamic_switch()
                        self.vehicle_manager.debug_reason = \
                            'lane_change_wait_no_target_lane'
                        return (
                            *self._run_scoped_behavior_step(
                                'emergency_changing',
                                max(1 * self._ego_speed, 5)),
                            FSM.WAITING_LANE_CHANGING)
                    self.set_destination(
                            lane_wpt.transform.location,
                            self._project_destination_to_waypoint_lane(
                                lane_wpt, platoon_destination),
                            clean=True,
                            clean_history=True)
                    self._lc_target_lane_id = lane_wpt.lane_id
                    self.vehicle_manager.debug_selected_lane_id = lane_wpt.lane_id
                    reason_prefix = 'lane_change_refresh' \
                        if self._lc_destination_set else 'lane_change_continue'
                    self.vehicle_manager.debug_reason = \
                        f'{reason_prefix}_{self.vehicle_manager.lane_choice}'
                    self._lc_destination_set = True

        else:
            if non_dynamic_left_last_member_lane:
                self._lc_finish_stable_count = 0
                self.vehicle_manager.debug_reason = \
                    'lane_change_skip_rechoose_after_lane_entry'
                return (
                    *self._run_scoped_behavior_step(
                        'emergency_changing',
                        max(1.3 * self._ego_speed, 5)),
                    FSM.EMERGENCY_LANE_CHANGING)

            self._lc_finish_stable_count = 0
            self._lc_target_lane_locked = False
            self._lc_committed_latched = False
            # below：第一次选择车道
            # Snapshot this vehicle's origin lane as the baseline for finish
            # detection; the target lane is locked after lane_choice is set.
            self._lc_tail_origin_lane_id = ego_vehicle_lane
            self._lc_committed_latched = False
            self.vehicle_manager.debug_finish_ref_lane = ego_vehicle_lane

            # distance, angle = \
            #     cal_distance_angle(
            #         frontal_vehicle_manager.v2x_manager.get_ego_pos().location,
            #         ego_vehicle_loc, ego_vehicle_yaw)
            lane_query_distance = max(
                lane_change_t * self._ego_speed / 3.6, 5)
            next_lane_wpts = self.get_ego_next_waypoints(lane_query_distance)
            base_lane_wpt = next_lane_wpts[0] if next_lane_wpts else None
            left_wpt = base_lane_wpt.get_left_lane() \
                if base_lane_wpt is not None else None
            right_wpt = base_lane_wpt.get_right_lane() \
                if base_lane_wpt is not None else None

            if not left_wpt and not right_wpt:
                logger.debug('pass')
                pass

            wp = None
            plt_lane_choice = None
            veh_lane_choice = None

            # 一开始选右，接下来选左，如此交替
            # if no right lane
            if not right_wpt:
                if left_wpt:
                    wp = left_wpt
                    plt_lane_choice = "right"
                    veh_lane_choice = "left"
            # if no left lane available
            elif not left_wpt:
                # logger.debug('take right lane')
                wp = right_wpt
                plt_lane_choice = "left"
                veh_lane_choice = "right"
            else:
                lane_cache = get_obstacle_lane_cache()
                left_blocking_status = not self.lane_change_feasible(
                    'left', lane_cache, target_wpt=left_wpt)
                right_blocking_status = not self.lane_change_feasible(
                    'right', lane_cache, target_wpt=right_wpt)
                self.vehicle_manager.left_block = left_blocking_status
                self.vehicle_manager.right_block = right_blocking_status
                if platooning_manager.lane_choice == "right" :
                    if not right_blocking_status:
                        # logger.debug('take right lane')
                        wp = right_wpt
                        plt_lane_choice = "left"
                        veh_lane_choice = "right"
                    else:
                        if not left_blocking_status:
                            # logger.debug('take left lane')
                            wp = left_wpt
                            plt_lane_choice = "right"
                            veh_lane_choice = "left"
                        else:
                            # logger.debug("deceleration")
                            wp = None
                else:
                    if not left_blocking_status:
                            # logger.debug('take left lane')
                            wp = left_wpt
                            plt_lane_choice = "right"
                            veh_lane_choice = "left"
                    else:
                        if not right_blocking_status:
                            # logger.debug('take right lane')
                            wp = right_wpt
                            plt_lane_choice = "left"
                            veh_lane_choice = "right"
                        else:
                            # logger.debug("deceleration")
                            wp = None
            if not wp:
                logger.debug("deceleration")
                self.vehicle_manager.debug_reason = 'lane_change_wait_blocked'
                return (
                    *self._run_scoped_behavior_step(
                        'emergency_changing',
                        max(1 * self._ego_speed, 5)),
                    FSM.WAITING_LANE_CHANGING)

            if front_vehicle_manager and \
                    not self.v2x_manager.get_whether_platoon_first():
                front_status = \
                    front_vehicle_manager.v2x_manager.get_platoon_status()
                if front_status not in [FSM.LEADER_LANE_CHANGING,
                                        FSM.EMERGENCY_LANE_CHANGING,
                                        FSM.SINGLE]:
                    self.vehicle_manager.debug_waiting_order_hold = True
                    self.vehicle_manager.debug_reason = \
                        'lane_change_wait_front_status'
                    return (
                        *self._run_scoped_behavior_step(
                            'emergency_changing',
                            max(1 * self._ego_speed, 5)),
                        FSM.WAITING_LANE_CHANGING)
                if self._front_clear_lane_wait_needed(
                        front_vehicle_manager, front_status,
                        ego_vehicle_lane, veh_lane_choice):
                    self.vehicle_manager.debug_waiting_order_hold = True
                    self.vehicle_manager.debug_reason = \
                        'lane_change_wait_front_clear_lane'
                    return (
                        *self._run_scoped_behavior_step(
                            'emergency_changing',
                            max(1 * self._ego_speed, 5)),
                        FSM.WAITING_LANE_CHANGING)

            logger.debug('take {} lane'.format(veh_lane_choice))
            self.set_destination(
                    wp.transform.location,
                    self._project_destination_to_waypoint_lane(
                        wp, platoon_destination),
                    clean=True,
                    clean_history=True)
            platooning_manager.set_lane_choice(plt_lane_choice)
            self.vehicle_manager.set_lane_choice(veh_lane_choice)
            self._lc_target_lane_id = wp.lane_id
            self.vehicle_manager.debug_selected_lane_id = wp.lane_id
            self.vehicle_manager.debug_reason = \
                f'lane_change_choose_{veh_lane_choice}'


        return (
            *self._run_scoped_behavior_step(
                'emergency_changing', max(1.3 * self._ego_speed, 5)),
            FSM.EMERGENCY_LANE_CHANGING)

    def lane_changing_finish_manager(self):
        """
        Called when a joining is finish to update the platoon manager list.

        Parameters
        ----------
        insert_vehicle : string
            indicate use the front or rear vehicle index to update
            the platoon manager list.
        """
        platoon_manger, index = \
                self.vehicle_manager.v2x_manager.get_platoon_manager()

        same_lane_destination = self._project_destination_to_current_lane(
            platoon_manger.destination)

        active_context = dict(self._get_gfs_context())
        if active_context.get('active', False):
            self._gfs_local_context = active_context
        self._single_lane_change_allowed = False
        self.v2x_manager.set_platoon_status(FSM.SINGLE)
        self._single_mode_start_time = self._sim_time
        self.vehicle_manager.debug_reason = 'lane_change_finish_manager'
        self.set_destination(
            self._ego_pos.location,
            same_lane_destination,
            clean=True,
            end_reset=True,
            clean_history=True)
        # P0: reset destination flag so next lane-change can call set_destination again
        self._lc_destination_set = False
        self._lc_finish_stable_count = 0
        self._lc_target_lane_id = None
        self._lc_target_lane_locked = False
        self._lc_committed_latched = False
        self._dynamic_lc_time_override = None
        # Fix1: clear lane_choice so a residual direction cannot drive a second lane change
        self.vehicle_manager.set_lane_choice(None)
        # Fix3: clear tail lane snapshot so next session captures a fresh baseline
        self._lc_tail_origin_lane_id = None

        # logger.debug("--------------->")
        platoon_manger.split_vehicle_manager_list.append(
            [index, self.vehicle_manager])

        # leader =True if index == 0 else False
        # platoon_manger.del_member(self.vehicle_manager,index,lead =leader)

        # platoon_manger.update_member_order()

    def _project_destination_to_current_lane(self, destination):
        """
        Return a reachable destination that stays on the vehicle's current lane.

        After emergency split the original platoon destination can map to a
        different lane, so keeping it as the single-vehicle destination may
        trigger a second lane change.  This walks forward on the current lane
        until it reaches the destination's longitudinal position.
        """
        return self._project_destination_to_waypoint_lane(
            self.get_ego_waypoint(), destination)

    def _project_destination_to_waypoint_lane(self, lane_wpt, destination):
        """
        Return a reachable destination that stays on lane_wpt's lane.
        """
        current_wpt = lane_wpt
        target_x = destination.x
        target_z = destination.z

        wpt = current_wpt
        origin_lane_id = current_wpt.lane_id
        max_steps = 500

        for _ in range(max_steps):
            if wpt.transform.location.x >= target_x:
                break

            next_wpts = wpt.next(5.0)
            if not next_wpts:
                break

            same_lane_wpts = [
                candidate for candidate in next_wpts
                if candidate.lane_id == origin_lane_id
            ]
            wpt = same_lane_wpts[0] if same_lane_wpts else next_wpts[0]

        projected_loc = wpt.transform.location
        return carla.Location(
            x=projected_loc.x,
            y=projected_loc.y,
            z=target_z if target_z is not None else projected_loc.z)

    def _build_obstacle_lane_cache(self, target_wpts=None):
        """
        [OPT#13/P4] Pre-compute lane_id for every obstacle vehicle in a single pass and
        bucket them by lane_id.  Returns a dict {lane_id: [vehicle, ...]} so that
        check_block() only iterates vehicles that are actually in the target lane (O(k)
        instead of O(n)).  When called for both left and right lanes the RPC cost is
        still paid only once.
        """
        trace_start = self._perf_start()
        use_target_filter = target_wpts is not None
        if not use_target_filter and self._tick_obstacle_lane_cache is not None:
            self._perf_add_elapsed('lane_cache_ms', trace_start)
            return self._tick_obstacle_lane_cache

        if use_target_filter:
            target_wpts = [wpt for wpt in target_wpts if wpt is not None]
            target_x_values = [
                wpt.transform.location.x for wpt in target_wpts]
            ego_x = self._ego_pos.location.x
            block_threshold = self._ego_speed / 3.6 * self.inter_gap
        else:
            target_x_values = []
            ego_x = None
            block_threshold = None

        cache = {}
        for veh in self.obstacle_vehicles:
            if use_target_filter:
                ob_pos = veh.get_location()
                if ob_pos.x <= ego_x - 8:
                    continue
                projected_x = ob_pos.x + \
                    self.emgc_lc_time * veh.get_velocity().x - 5
                if not any(projected_x - target_x < block_threshold
                           for target_x in target_x_values):
                    continue
            lane_id = self.get_obstacle_lane_id(veh)
            cache.setdefault(lane_id, []).append(veh)
        if not use_target_filter:
            self._tick_obstacle_lane_cache = cache
        self._perf_add_elapsed('lane_cache_ms', trace_start)
        return cache

    def check_block(self, wpt, obstacle_lane_cache=None):
        # [OPT#13/P4] obstacle_lane_cache is now {lane_id: [vehicles]} (bucketed).
        # Only vehicles already in the target lane are iterated — O(k) not O(n).
        # Falls back to on-demand RPC when cache is not provided (backward compatible).
        wpt_lane = wpt.lane_id
        nearest_dis = 1000
        nearst_ob = None
        ego_x = self._ego_pos.location.x

        if obstacle_lane_cache is not None:
            candidates = obstacle_lane_cache.get(wpt_lane, [])
        else:
            # fallback: filter manually via RPC (original behaviour)
            candidates = [v for v in self.obstacle_vehicles
                          if self.get_cached_waypoint(v.get_location()).lane_id == wpt_lane]

        for vehicle in candidates:
            ob_pos = vehicle.get_location()
            if ob_pos.x > ego_x - 8 and \
                    (ob_pos.x + self.emgc_lc_time * vehicle.get_velocity().x - 5) - wpt.transform.location.x < \
                        self._ego_speed / 3.6 * self.inter_gap:
                if nearest_dis > abs(ob_pos.x - ego_x):
                    nearst_ob = vehicle
                    nearest_dis = abs(ob_pos.x - ego_x)
        return nearst_ob is not None

    def data_collect_check_block(self):
        # [OPT#14] Skip entirely when the vehicle is already lane-changing or detached —
        # block info is only meaningful in LEADING_MODE / MAINTINING / EMERGENCY_DECELERATING.
        status = self.v2x_manager.get_platoon_status()
        if status in [FSM.EMERGENCY_LANE_CHANGING, FSM.LEADER_LANE_CHANGING,
                      FSM.WAITING_LANE_CHANGING, FSM.SINGLE]:
            return self.vehicle_manager.left_block, self.vehicle_manager.right_block
        if status == FSM.EMERGENCY_DECELERATING and \
                abs(self._ego_speed) <= self.emergency_stop_speed_epsilon:
            return self.vehicle_manager.left_block, self.vehicle_manager.right_block

        # 设置紧急换道时间，如2s
        lane_change_t = self.emgc_lc_time
        ego_vehicle_loc = self._ego_pos.location
        ego_wpt = self.get_ego_waypoint()

        # [OPT#13] Build lane cache once; shared by both check_block() calls below.
        next_wpts = self.get_ego_next_waypoints(
            max(lane_change_t * self._ego_speed / 3.6, 5))
        if next_wpts:
            left_wpt  = next_wpts[0].get_left_lane()
            right_wpt = next_wpts[0].get_right_lane()
        else:
            left_wpt = right_wpt = None

        # Build a block-check-specific lane cache after the target lanes are
        # known so distant obstacles can be skipped before waypoint lookup.
        obstacle_lane_cache = self._build_obstacle_lane_cache(
            target_wpts=[left_wpt, right_wpt])

        left_block = not self.lane_change_feasible(
            'left', obstacle_lane_cache, target_wpt=left_wpt) \
            if left_wpt else True
        right_block = not self.lane_change_feasible(
            'right', obstacle_lane_cache, target_wpt=right_wpt) \
            if right_wpt else True
        return left_block, right_block


       
