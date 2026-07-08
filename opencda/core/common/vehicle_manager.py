# -*- coding: utf-8 -*-
"""
Basic class of CAV
"""
# Author: Runsheng Xu <rxx3386@ucla.edu>
# License: TDG-Attribution-NonCommercial-NoDistrib

import os
import time
import uuid

from opencda.core.actuation.control_manager \
    import ControlManager
from opencda.core.application.platooning.platoon_behavior_agent\
    import PlatooningBehaviorAgent
from opencda.core.application.platooning.fsm import FSM
from opencda.core.common.v2x_manager \
    import V2XManager
from opencda.core.sensing.localization.localization_manager \
    import LocalizationManager
from opencda.core.sensing.perception.perception_manager \
    import PerceptionManager
from opencda.core.safety.safety_manager import SafetyManager
from opencda.core.plan.behavior_agent \
    import BehaviorAgent
from opencda.core.map.map_manager import MapManager
from opencda.core.common.data_dumper import DataDumper

RUNTIME_DEBUG = os.environ.get(
    "OPENCDA_RUNTIME_DEBUG", "").lower() in {"1", "true", "yes", "on"}
PERF_TRACE = bool(os.environ.get("OPENCDA_TICK_TRACE_PATH", "").strip())


class VehicleManager(object):
    """
    A class manager to embed different modules with vehicle together.

    Parameters
    ----------
    vehicle : carla.Vehicle
        The carla.Vehicle. We need this class to spawn our gnss and imu sensor.

    config_yaml : dict
        The configuration dictionary of this CAV.

    application : list
        The application category, currently support:['single','platoon'].

    carla_map : carla.Map
        The CARLA simulation map.

    cav_world : opencda object
        CAV World. This is used for V2X communication simulation.

    current_time : str
        Timestamp of the simulation beginning, used for data dumping.

    data_dumping : bool
        Indicates whether to dump sensor data during simulation.

    Attributes
    ----------
    v2x_manager : opencda object
        The current V2X manager.

    localizer : opencda object
        The current localization manager.

    perception_manager : opencda object
        The current V2X perception manager.

    agent : opencda object
        The current carla agent that handles the basic behavior
         planning of ego vehicle.

    controller : opencda object
        The current control manager.

    data_dumper : opencda object
        Used for dumping sensor data.
    """

    def __init__(
            self,
            vehicle,
            config_yaml,
            application,
            carla_map,
            cav_world,
            current_time='',
            data_dumping=False):

        # an unique uuid for this vehicle
        self.vid = str(uuid.uuid1())
        self.vehicle = vehicle
        self.carla_map = carla_map

        # retrieve the configure for different modules
        sensing_config = config_yaml['sensing']
        map_config = config_yaml['map_manager']
        behavior_config = config_yaml['behavior']
        control_config = config_yaml['controller']
        v2x_config = config_yaml['v2x']

        self.lane_choice = None
        self.obstacle_veh_loc = None
        self.obstacle_veh_spd = None
        self.obstacle_veh_box = None
        self.informed = False
        self.used_lane_id = None
        self.left_block = False
        self.right_block = False
        self.debug_reason = ''
        self.debug_dece_needed = None
        self.debug_status_before = None
        self.debug_status_after = None
        self.debug_front_actor_id = None
        self.debug_front_status = None
        self.debug_selected_lane_id = None
        self.debug_finish_ref_lane = None
        self.debug_ego_lane_id = None
        self.debug_ego_yaw = None
        self.debug_lane_change_time = None
        self.debug_waiting_order_hold = False
        self.debug_selected_front_actor_id = None
        self.debug_selected_front_speed = None
        self.debug_selected_front_gap = None
        self.debug_selected_front_lane_id = None
        self.debug_selected_front_is_platoon = None
        self.debug_selected_front_source = ''
        self.debug_selected_front_exclude_platoon = False
        self.debug_hazard_actor_id = None
        self.debug_hazard_speed = None
        self.debug_hazard_gap = None
        self.debug_hazard_lane_id = None
        self.debug_hazard_is_platoon = None
        self.debug_hazard_source = ''
        self.debug_emergency_branch = ''
        self.debug_emergency_obstacle_x = None
        self.debug_emergency_obstacle_y = None
        self.debug_emergency_obstacle_speed = None
        self.debug_emergency_expected_dis = None
        self.debug_emergency_acc_raw = None
        self.debug_emergency_acc_final = None
        self.debug_emergency_next_speed = None
        self.debug_dynamic_hazard_source = ''
        self.debug_dynamic_hazard_x = None
        self.debug_dynamic_hazard_gap = None
        self.debug_dynamic_dece_needed = None
        self.debug_gfs_event_id = None
        self.debug_gfs_event_active = False
        self.debug_gfs_threshold = None
        self.debug_gfs_normalized_output = None
        self.debug_gfs_trigger_ttc = None
        self.debug_gfs_event_source = ''
        self.debug_gfs_r_lon = None
        self.debug_gfs_h_risk = None
        self.debug_gfs_c_lon = None
        self.debug_gfs_c_space = None
        self.debug_gfs_g_cap = None
        self.debug_gfs_rule_set_id = ''
        self.debug_gfs_rule_activations_json = ''
        self.debug_gfs_rule_contributions_json = ''
        self.debug_gfs_cost_active = True
        self.debug_gfs_single_start_time = None

        # v2x module
        self.v2x_manager = V2XManager(cav_world, v2x_config, self.vid)
        # localization module
        self.localizer = LocalizationManager(
            vehicle, sensing_config['localization'], carla_map)
        # perception module
        self.perception_manager = PerceptionManager(
            vehicle, sensing_config['perception'], cav_world,
            data_dumping)
        # map manager
        self.map_manager = MapManager(vehicle,
                                      carla_map,
                                      map_config)
        # safety manager
        self.safety_manager = SafetyManager(vehicle=vehicle,
                                            params=config_yaml['safety_manager'])
        # behavior agent
        self.agent = None
        if 'platooning' in application:
            platoon_config = config_yaml['platoon']
            self.agent = PlatooningBehaviorAgent(
                vehicle,
                self,
                self.v2x_manager,
                behavior_config,
                platoon_config,
                carla_map)
        else:
            self.agent = BehaviorAgent(vehicle, carla_map, behavior_config)

        # Control module
        self.controller = ControlManager(control_config)
        if hasattr(self.agent, 'debug_helper') and \
                hasattr(self.agent.debug_helper, 'set_dt'):
            self.agent.debug_helper.set_dt(control_config['args']['dt'])

        if data_dumping:
            self.data_dumper = DataDumper(self.perception_manager,
                                          vehicle.id,
                                          save_time=current_time)
        else:
            self.data_dumper = None

        cav_world.update_vehicle_manager(self)

        self.emergency_collision_status = {}
        self.collect_label = False

        self.safety_input = {'ego_pos': None,
                        'ego_speed': None,
                        'objects': None,
                        'carla_map': None,
                        'world': None,
                        'static_bev': None}
        self.target_speed = 0
        self.collision_flag = False
        self.last_control = None
        self.last_brake = 0.0
        self.perf_last_update = {}
        self.perf_last_run = {}

    
    def set_lane_choice(self,lane_choice):
        self.lane_choice = lane_choice
    
    def set_destination(
            self,
            start_location,
            end_location,
            clean=False,
            end_reset=True):
        """
        Set global route.

        Parameters
        ----------
        start_location : carla.location
            The CAV start location.

        end_location : carla.location
            The CAV destination.

        clean : bool
             Indicator of whether clean waypoint queue.

        end_reset : bool
            Indicator of whether reset the end location.

        Returns
        -------
        """

        self.agent.set_destination(
            start_location, end_location, clean, end_reset)


    def check_collision(self,ego_vehicle_loc):
        collision_flag = False
        ego_lane_id = self.agent.get_cached_waypoint(ego_vehicle_loc).lane_id
        ego_extent = max(
            self.agent.vehicle.bounding_box.extent.y,
            self.agent.vehicle.bounding_box.extent.x)
        for o in self.agent.obstacle_vehicles:
            o_x = o.get_location().x
            if ego_vehicle_loc.x >= o_x:
                continue

            obstacle_extent = max(
                o.get_bounding_box().extent.y,
                o.get_bounding_box().extent.x)
            if o_x - ego_vehicle_loc.x - obstacle_extent - ego_extent > 1:
                continue

            if hasattr(self.agent, "get_obstacle_lane_id"):
                o_lane_id = self.agent.get_obstacle_lane_id(o)
            else:
                o_waypoint = self.agent.get_cached_waypoint(o.get_location())
                o_lane_id = o_waypoint.lane_id
            if o_lane_id == ego_lane_id:
                collision_flag = True
            if collision_flag:
                break
        return collision_flag

    def update_info(self):
        """
        Call perception and localization module to
        retrieve surrounding info an ego position.
        """
        trace_enabled = PERF_TRACE
        perf = {}
        stage_start = time.perf_counter() if trace_enabled else 0.0
        # localization
        self.localizer.localize()
        if trace_enabled:
            perf["localize_ms"] = (
                time.perf_counter() - stage_start) * 1000.0

        stage_start = time.perf_counter() if trace_enabled else 0.0
        ego_pos = self.localizer.get_ego_pos()
        ego_spd = self.localizer.get_ego_spd()
        if trace_enabled:
            perf["localizer_read_ms"] = (
                time.perf_counter() - stage_start) * 1000.0

        stage_start = time.perf_counter() if trace_enabled else 0.0
        # object detection
        objects = self.perception_manager.detect(ego_pos)
        if trace_enabled:
            perf["perception_ms"] = (
                time.perf_counter() - stage_start) * 1000.0
            for key, value in getattr(
                    self.perception_manager, "perf_last_detect", {}).items():
                perf[f"perception_sub_{key}"] = float(value)

        stage_start = time.perf_counter() if trace_enabled else 0.0
        # update the ego pose for map manager
        self.map_manager.update_information(ego_pos)
        if trace_enabled:
            perf["map_update_ms"] = (
                time.perf_counter() - stage_start) * 1000.0

        stage_start = time.perf_counter() if trace_enabled else 0.0
        # this is required by safety manager
        self.safety_input = {'ego_pos': ego_pos,
                        'ego_speed': ego_spd,
                        'objects': objects,
                        'carla_map': self.carla_map,
                        'world': self.vehicle.get_world(),
                        'static_bev': self.map_manager.static_bev}
        if trace_enabled:
            perf["safety_input_ms"] = (
                time.perf_counter() - stage_start) * 1000.0

        stage_start = time.perf_counter() if trace_enabled else 0.0
        self.safety_manager.update_info(self.safety_input)
        self.emergency_collision_status = {"front_collision":self.safety_manager.get_status()["front_collision"],'nearest_veh_info':self.safety_manager.get_status()['nearest_veh_info']}
        if self.safety_manager.get_status()["collect_label"]:
            self.collect_label = self.safety_manager.get_status()["collect_label"]
        if trace_enabled:
            perf["safety_ms"] = (
                time.perf_counter() - stage_start) * 1000.0

        stage_start = time.perf_counter() if trace_enabled else 0.0
        # update ego position and speed to v2x manager,
        # and then v2x manager will search the nearby cavs
        # self.lane_id = self._map()
        self.v2x_manager.update_info(ego_pos, ego_spd)
        if trace_enabled:
            perf["v2x_ms"] = (
                time.perf_counter() - stage_start) * 1000.0

        stage_start = time.perf_counter() if trace_enabled else 0.0
        self.agent.update_information(ego_pos, ego_spd, objects)
        if trace_enabled:
            perf["agent_update_ms"] = (
                time.perf_counter() - stage_start) * 1000.0

        stage_start = time.perf_counter() if trace_enabled else 0.0
        # pass position and speed info to controller
        self.controller.update_info(ego_pos, ego_spd)
        if trace_enabled:
            perf["controller_update_ms"] = (
                time.perf_counter() - stage_start) * 1000.0
            self.perf_last_update = perf

    def run_step(self, target_speed=None,front_collision=None):
        """
        Execute one step of navigation.
        """
        trace_enabled = PERF_TRACE
        perf = {}
        # visualize the bev map if needed
        if not front_collision:
            front_collision = {'front_collision': False ,
                                'nearest_veh_info':
                                {'spd': None, 
                                 'pos': None, 
                                 'bounding_box': None}}
        stage_start = time.perf_counter() if trace_enabled else 0.0
        self.map_manager.run_step()
        if trace_enabled:
            perf["map_step_ms"] = (
                time.perf_counter() - stage_start) * 1000.0

        stage_start = time.perf_counter() if trace_enabled else 0.0
        target_speed, target_pos = self.agent.run_step(target_speed,front_collision)  
        if trace_enabled:
            perf["agent_run_ms"] = (
                time.perf_counter() - stage_start) * 1000.0
            for key, value in getattr(
                    self.agent, "perf_last_agent_run", {}).items():
                perf[f"agent_sub_{key}"] = float(value)
        if target_speed == -1000:
            if trace_enabled:
                self.perf_last_run = perf
            return -1000

        stage_start = time.perf_counter() if trace_enabled else 0.0
        self.left_block,self.right_block = self.agent.data_collect_check_block() 
        if trace_enabled:
            perf["block_check_ms"] = (
                time.perf_counter() - stage_start) * 1000.0

        stage_start = time.perf_counter() if trace_enabled else 0.0
        self.collision_flag = self.check_collision(self.localizer.get_ego_pos().location)
        if trace_enabled:
            perf["collision_check_ms"] = (
                time.perf_counter() - stage_start) * 1000.0
        if isinstance(self.agent, PlatooningBehaviorAgent):
            self.controller.controller.emergency_brake_smooth = False
        stage_start = time.perf_counter() if trace_enabled else 0.0
        control = self.controller.run_step(target_speed, target_pos)
        if trace_enabled:
            perf["controller_run_ms"] = (
                time.perf_counter() - stage_start) * 1000.0
        # print("current_speed",round(self.vehicle.get_velocity().x*3.6,3),"target_speed",round(target_speed,3),"brake",round(control.brake,3))
        # print("location",self.localizer.get_ego_pos().location.x)
        self.target_speed = target_speed
        self.last_control = control
        self.last_brake = control.brake
        if RUNTIME_DEBUG:
            print(
                f"[VM id={self.vehicle.id}] "
                f"spd={self.controller.controller.current_speed:.2f} "
                f"target={target_speed:.2f} brake={self.last_brake:.3f}")
        # dump data
        if self.data_dumper:
            stage_start = time.perf_counter() if trace_enabled else 0.0
            self.data_dumper.run_step(self.perception_manager,
                                      self.localizer,
                                      self.agent)
            if trace_enabled:
                perf["data_dump_ms"] = (
                    time.perf_counter() - stage_start) * 1000.0

        if trace_enabled:
            self.perf_last_run = perf

        return control

    def run_step_centralized_avoidance(self, command):
        """
        Execute a centralized collision-avoidance command.
        """
        self.map_manager.run_step()
        target_speed, target_pos = self.agent.run_step_centralized_deceleration(
            command['decel'], command.get('target_speed', 0.0))
        if target_speed == -1000:
            return -1000
        self.left_block, self.right_block = self.agent.data_collect_check_block()
        self.collision_flag = self.check_collision(
            self.localizer.get_ego_pos().location)
        control = self.controller.run_step(target_speed, target_pos)
        self.target_speed = target_speed
        self.last_control = control
        self.last_brake = control.brake

        if self.data_dumper:
            self.data_dumper.run_step(self.perception_manager,
                                      self.localizer,
                                      self.agent)

        return control

    def destroy(self):
        """
        Destroy the actor vehicle
        """
        self.perception_manager.destroy()
        self.localizer.destroy()
        self.vehicle.destroy()
        self.map_manager.destroy()
