# -*- coding: utf-8 -*-

"""Behavior manager for platooning specifically
"""
# Author: Runsheng Xu <rxx3386@ucla.edu>
# License: TDG-Attribution-NonCommercial-NoDistrib

import weakref
from collections import deque

import carla
import numpy as np

from opencda.core.application.platooning.fsm import FSM
from opencda.core.application.platooning.platoon_debug_helper import \
    PlatoonDebugHelper
from opencda.core.common.misc import \
    compute_distance, get_speed, cal_distance_angle
from opencda.core.plan.behavior_agent import BehaviorAgent

import math
def calculate_velocity_components(v, theta_degrees):
    # 将角度从度转换为弧度
    theta_radians = math.radians(theta_degrees)
    
    # 计算水平和垂直分量
    v_x = v * math.cos(theta_radians)
    v_y = v * math.sin(theta_radians)
    
    return v_x, v_y


def calculate_angle(x1, y1, x2, y2):
    # 计算两点差值
    dx = x2 - x1
    dy = y2 - y1
    
    # 使用atan2计算角度（弧度）
    radians = math.atan2(dy, dx)
    
    # 将弧度转换为度
    degrees = math.degrees(radians)

    degrees = -degrees
    
    # 调整角度范围从0到360度
    if degrees < 0:
        degrees += 360
    
    return degrees
class PlatooningBehaviorAgent(BehaviorAgent):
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
        self.max_speed = behavior_yaml['max_speed']
        # used for gap keeping
        self.inter_gap = platoon_yaml['inter_gap']
        # used when open a gap
        self.open_gap = platoon_yaml['open_gap']
        # this is used to control gap opening during cooperative joining
        self.current_gap = self.inter_gap

        self.emergency_safey_gap = platoon_yaml['emergency_safey_gap']
        # 车队能稳定连续减速的减速度
        self.accept_dece = platoon_yaml['accept_dece']
        self.max_dece = platoon_yaml['max_dece']
        

        self.lat_thresh = platoon_yaml['lat_thresh']
        self.ttc_threshold = platoon_yaml['ttc_threshold']

        self.dec_algo = platoon_yaml['dec_algo']
        self.cftb_dece = platoon_yaml['cftb_dece']

        self.emgc_lc_time = platoon_yaml['emgc_lc_time']

        self.lane_choice = "right"


        # self.last_platoon = self.v2x_manager.get_platoon_last()
        # self.last_platoon_speed = self.last_platoon.agent._ego_speed

        # self.average_platoon_dis = self.last_platoon_speed/3.6*self.inter_gap

        # used for merging vehicle
        self.destination_changed = False

        # merging vehicle needs to reach this speed before cooperative merge
        self.warm_up_speed = platoon_yaml['warm_up_speed']

        # used to calculate performance
        self.debug_helper = PlatoonDebugHelper(self.vehicle.id)
        self.time_gap = 100.0
        self.dist_gap = 100.0

    def run_step(
            self,
            target_speed=None,
            leader_front_collision=None,
            vr_vehicle=None,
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
        self.time_gap = 100.0
        self.dist_gap = 100.0

        status = self.v2x_manager.get_platoon_status()
        emergency_collision_status = leader_front_collision["front_collision"]
        obstacle_veh_spd = leader_front_collision['nearest_veh_info']['spd']
        obstacle_veh_loc = leader_front_collision['nearest_veh_info']['pos']
        obstacle_veh_box = leader_front_collision['nearest_veh_info']['bounding_box']
        stop_flag = False
        # print("before------------->",status,emergency_collision_status,obstacle_veh_spd,obstacle_veh_loc)
        """首次出现collision风险的情况讨论"""
        self.vr_vehicle = vr_vehicle
        # 如果头车前有碰撞
        if status == FSM.LEADING_MODE and emergency_collision_status:
            dece_needed = self.calcu_decele(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
            # print("---------->",dece_needed)
            # print("---------->",leader_front_collision,obstacle_veh_spd,self._ego_speed,dece_needed,obstacle_veh_loc.x,self._ego_pos.location.x)
            if dece_needed > self.accept_dece: # 如果减速度不够用就换道
                self.v2x_manager.set_platoon_status(FSM.LEADER_LANE_CHANGING)
                self.v2x_manager.inform_rear_veh_collision(
                    obstacle_veh_loc,
                    obstacle_veh_spd,
                    obstacle_veh_box)
                print("collision warning! need emergency split contonl!")
            else: # 如果减速度够用就减速
                self.v2x_manager.set_platoon_status(FSM.EMERGENCY_DECELERATING)
                print("collision warning! need emergency deceleration contonl!")
            stop_flag = True
        if status == FSM.LEADING_MODE:
            _, rear_vehicle_manager = self.v2x_manager.get_platoon_front_rear()
            if rear_vehicle_manager:
                if rear_vehicle_manager.v2x_manager.get_platoon_status() == FSM.EMERGENCY_DECELERATING:
                    have_harzerd_veh, obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box= self.check_stopping_vehicle()
                    if have_harzerd_veh: # 如果有将要碰撞车辆ttc过小
                        dece_needed = self.calcu_decele(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                        if dece_needed > self.accept_dece: # 如果减速度不够用就换道
                            self.v2x_manager.set_platoon_status(FSM.LEADER_LANE_CHANGING)
                        else: # 如果减速度够用就减速
                            self.v2x_manager.set_platoon_status(FSM.EMERGENCY_DECELERATING)
                elif rear_vehicle_manager.v2x_manager.get_platoon_status() == FSM.EMERGENCY_LANE_CHANGING:
                    self.v2x_manager.set_platoon_status(FSM.LEADER_LANE_CHANGING)
        # 如果头车前有碰撞，车队紧急状态，后续分为减速和离队
        if status == FSM.MAINTINING:
            front_vehicle_manager, _=self.v2x_manager.get_platoon_front_rear()
            if vr_vehicle:
                front_x_1 = front_vehicle_manager.vehicle.get_location().x 
                ego_x_1 = self._ego_pos.location.x
                max_x = max(front_x_1,ego_x_1)
                min_x = min(front_x_1,ego_x_1)
                dis_y = abs(vr_vehicle.get_location().y - self._ego_pos.location.y)
                y_threshold = 2.0
                if (min_x < vr_vehicle.get_location().x < max_x):
                    # print(self._map.get_waypoint(self._ego_pos.location).lane_id == self._map.get_waypoint(vr_vehicle.get_location()).lane_id,dis_y)
                    if self._map.get_waypoint(self._ego_pos.location).lane_id == self._map.get_waypoint(vr_vehicle.get_location()).lane_id:
                        self.v2x_manager.set_platoon_status(FSM.CUT_IN_SINGLE)
                    elif dis_y < y_threshold:
                        self.v2x_manager.set_platoon_status(FSM.CUT_IN_SINGLE)
                        #要跟跟驰算法中的碰撞检查横向检查保持一致
            elif front_vehicle_manager.v2x_manager.get_platoon_status() in [FSM.CUT_IN_SINGLE]:
                self.v2x_manager.set_platoon_status(FSM.CUT_IN_SINGLE)

            elif front_vehicle_manager.v2x_manager.get_platoon_status() in [FSM.EMERGENCY_LANE_CHANGING, FSM.LEADER_LANE_CHANGING]:
                if self.vehicle_manager.informed:
                        obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box = \
                            self.vehicle_manager.obstacle_veh_loc,\
                            self.vehicle_manager.obstacle_veh_spd,\
                            self.vehicle_manager.obstacle_veh_box
                        dece_needed = self.calcu_decele(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                        if dece_needed > self.accept_dece: # 如果减速度不够用就换道
                            self.v2x_manager.set_platoon_status(FSM.EMERGENCY_LANE_CHANGING)
                        else: # 如果减速度够用就减速
                            self.v2x_manager.set_platoon_status(FSM.EMERGENCY_DECELERATING)
                else:
                    have_harzerd_veh, obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box= self.check_stopping_vehicle()
                    if have_harzerd_veh: # 如果有将要碰撞车辆ttc过小
                        dece_needed = self.calcu_decele(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                        if dece_needed > self.accept_dece: # 如果减速度不够用就换道
                            self.v2x_manager.set_platoon_status(FSM.EMERGENCY_LANE_CHANGING)
                        else: # 如果减速度够用就减速
                            self.v2x_manager.set_platoon_status(FSM.EMERGENCY_DECELERATING)
                    else:  # 如果没有碰撞
                        self.v2x_manager.set_platoon_status(FSM.MAINTINING)
                        # print("here_3")
            elif front_vehicle_manager.v2x_manager.get_platoon_status() in [FSM.EMERGENCY_DECELERATING,FSM.WAITING_LANE_CHANGING]:
                    self.v2x_manager.set_platoon_status(FSM.EMERGENCY_DECELERATING) 

        """接着出现collision风险的情况讨论"""
        # 如果头车前车无碰撞，头车恢复领队
        if not stop_flag:
            if self.v2x_manager.get_whether_platoon_first():
                # print("here___________________________________",emergency_collision_status,status)
                if status == FSM.EMERGENCY_DECELERATING and not emergency_collision_status and self.check_dis()>150:
                    # print("------------------------------------------------------>",self.check_dis())
                    self.v2x_manager.set_platoon_status(FSM.LEADING_MODE)
                elif status == FSM.EMERGENCY_DECELERATING :
                    front_veh = self.find_front()
                    obstacle_veh_loc = front_veh.get_location()
                    obstacle_veh_box = front_veh.get_bounding_box()
                    obstacle_veh_spd = front_veh.get_velocity().x
                    self.v2x_manager.inform_rear_veh_collision(
                    obstacle_veh_loc,
                    obstacle_veh_spd,
                    obstacle_veh_box)
                    # print("here too")
            # 如果不是头车
            elif status == FSM.EMERGENCY_DECELERATING:
                # 如果前车是换道，他是首辆车，需要找到真实的危险车辆位置
                front_vehicle_manager, _=self.v2x_manager.get_platoon_front_rear()
                if front_vehicle_manager.v2x_manager.get_platoon_status() in [FSM.EMERGENCY_LANE_CHANGING, FSM.LEADER_LANE_CHANGING,FSM.WAITING_LANE_CHANGING]:
                    if self.vehicle_manager.informed:
                        obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box = \
                            self.vehicle_manager.obstacle_veh_loc,\
                            self.vehicle_manager.obstacle_veh_spd,\
                            self.vehicle_manager.obstacle_veh_box
                        dece_needed = self.calcu_decele(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                        if dece_needed > self.accept_dece: # 如果减速度不够用就换道
                            self.v2x_manager.set_platoon_status(FSM.EMERGENCY_LANE_CHANGING)
                        else: # 如果减速度够用就减速
                            self.v2x_manager.set_platoon_status(FSM.EMERGENCY_DECELERATING)
                    else:
                        have_harzerd_veh, obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box= self.check_stopping_vehicle()
                        if have_harzerd_veh: # 如果有将要碰撞车辆ttc过小
                            dece_needed = self.calcu_decele(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                            if dece_needed > self.accept_dece: # 如果减速度不够用就换道
                                self.v2x_manager.set_platoon_status(FSM.EMERGENCY_LANE_CHANGING)
                            else: # 如果减速度够用就减速
                                self.v2x_manager.set_platoon_status(FSM.EMERGENCY_DECELERATING)
                        else:  # 如果没有碰撞
                            self.v2x_manager.set_platoon_status(FSM.MAINTINING)
                            # print("here_1")
                    
                else: # 如果前车已经恢复maintain，本车也恢复
                    if front_vehicle_manager.v2x_manager.get_platoon_status() in [FSM.MAINTINING,FSM.LEADING_MODE ]:
                        # print("here_2")
                        self.v2x_manager.set_platoon_status(FSM.MAINTINING)
            elif  status in [FSM.EMERGENCY_LANE_CHANGING,FSM.WAITING_LANE_CHANGING]:
                if self.vehicle_manager.informed:
                    self.v2x_manager.inform_rear_veh_collision(
                                self.vehicle_manager.obstacle_veh_loc,
                                self.vehicle_manager.obstacle_veh_spd,
                                self.vehicle_manager.obstacle_veh_box)
        status = self.v2x_manager.get_platoon_status()
        if self.v2x_manager.in_platoon() and status not in [FSM.LEADER_LANE_CHANGING,FSM.EMERGENCY_LANE_CHANGING,FSM.WAITING_LANE_CHANGING]:
            platooning_manager, platoon_id = self.vehicle_manager.v2x_manager.get_platoon_manager()
            if platoon_id == len(platooning_manager.vehicle_manager_list)-1:
                self.vehicle_manager.used_lane_id = self._map.get_waypoint(
                    self.vehicle_manager.v2x_manager.get_ego_pos().location).lane_id
        # print("after------------->",status)
        # front_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        # if status in [FSM.EMERGENCY_DECELERATING] and not front_vehicle_manager:
        #     if self._ego_state and self.v2x_manager.get_platoon_last().__ego_state:
        #         print("-------------------------------------------------")
        #         self.v2x_manager.set_platoon_status(FSM.LEADING_MODE)
        # case9: 前方紧急，头车需减速停车
        if status in [FSM.LEADER_LANE_CHANGING, FSM.EMERGENCY_LANE_CHANGING,FSM.WAITING_LANE_CHANGING]:
            target_speed, target_waypoint, new_status = \
                  self.run_step_emergency_changing()
            # print("-->new_status",new_status)
            if new_status == FSM.LANE_CHANGING_FINISH:
                self.lane_changing_finish_manager()
                return target_speed, target_waypoint
            if new_status == FSM.WAITING_LANE_CHANGING:
                self.v2x_manager.set_platoon_status(FSM.WAITING_LANE_CHANGING)
                target_speed, target_waypoint = self.run_step_emergency_deceleration(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box,target_speed)
                # target_speed, target_waypoint = self.hard_code_deceleration(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box)
                return target_speed, target_waypoint
            else:
                front_vehicle_manager, _=self.v2x_manager.get_platoon_front_rear()
                if front_vehicle_manager:
                    self.v2x_manager.set_platoon_status(FSM.EMERGENCY_LANE_CHANGING)
                else:
                    self.v2x_manager.set_platoon_status(FSM.LEADER_LANE_CHANGING)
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
                print('merging vehicle chooses frontal joining')
                self.v2x_manager.set_platoon_status(FSM.FRONT_JOINING)
            # if front vehicle and rear vehicle both exist
            if front_vehicle and rear_vehicle:
                print("merging vehicle chooses cut-in joining")
                self.v2x_manager.set_platoon_status(FSM.MOVE_TO_POINT)
            # if only front vehicle exits
            if front_vehicle and not rear_vehicle:
                print("merging vehicle chooses back joining")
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
            # print('LEADING_MODE')
            return super().run_step(target_speed, collision_detector_enabled,lane_change_allowed=False)

        # case7: maintaining status
        if status == FSM.MAINTINING:
            # print('MAINTINING')
            return self.run_step_maintaining()

        # case8: Open Gap status
        if status == FSM.OPEN_GAP:
            return self.run_step_open_gap()
        
        # case9: 前方紧急，头车需减速停车
        if status == FSM.EMERGENCY_DECELERATING:
            return self.run_step_emergency_deceleration(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box,target_speed)

        if status == FSM.SINGLE:
            return super().run_step(target_speed, collision_detector_enabled,lane_change_allowed=False)
        
        if status == FSM.CUT_IN_SINGLE:
            return super().run_step(target_speed, collision_detector_enabled,lane_change_allowed=False)
        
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
        self.break_distance = self._ego_speed / 3.6 * self.emergency_param
        # update the localization info to trajectory planner
        self.get_local_planner().update_information(ego_pos, ego_speed)

        # current version only consider about vehicles
        self.objects = objects
        obstacle_vehicles = objects['vehicles']
        self.obstacle_vehicles = self.white_list_match(obstacle_vehicles)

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
        # print(len(self._local_planner.get_trajectory()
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
            frontal_y = frontal_vehicle_manager.agent._ego_pos.location.y

            ego_trajetory = deque(maxlen=30)
            # ego_heading= deque(maxlen=30)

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
            # print(tracked_length,frontal_trajectory)

            # todo: current not working well on curve
            for i in range(tracked_length):
                delta_t = self.get_local_planner().dt
                # if leader is slowing down(leader target speed is smaller than
                # current speed), use a bigger dt.
                # spd diff max at 15. If diff greater than 8, increase dt
                # first_spd = self.v2x_manager.get_platoon_manager()[0].vehicle_manager_list[0].agent._ego_speed
                # delta_t = (delta_t-4)*target_spd/90+4
                delta_t = delta_t + (90-target_spd)*0.0125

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
                    pos_x = (frontal_trajectory[i][0].location.x +
                             inter_gap / delta_t * ego_loc_x) / (
                                    1 + inter_gap / delta_t)
                    pos_y = (frontal_trajectory[i][0].location.y +
                             inter_gap / delta_t * ego_loc_y) / (
                                    1 + inter_gap / delta_t)
                    # print("delta_t,dis,spd","frontal_x,","ego_loc_x",delta_t,np.sqrt((pos_x - ego_loc_x) **
                    #                2 + (pos_y - ego_loc_y) ** 2),np.sqrt((pos_x - ego_loc_x) **
                    #                2 + (pos_y - ego_loc_y) ** 2)/delta_t * 3.6,frontal_trajectory[i][0].location.x,ego_loc_x)
                else:
                    pos_x = (frontal_trajectory[i][0].location.x +
                             inter_gap / delta_t *
                             ego_trajetory[i - 1][0].location.x) / \
                            (1 + inter_gap / delta_t)
                    pos_y = (frontal_trajectory[i][0].location.y +
                             inter_gap / delta_t *
                             ego_trajetory[i - 1][0].location.y) / \
                            (1 + inter_gap / delta_t)
                    # if i == 1:
                        # print("delta_t,dis,spd","frontal_x,","ego_loc_x",delta_t,np.sqrt((pos_x - ego_loc_x) **
                        #            2 + (pos_y - ego_loc_y) ** 2),np.sqrt((pos_x - ego_loc_x) **
                        #            2 + (pos_y - ego_loc_y) ** 2)/delta_t * 3.6,frontal_trajectory[i][0].location.x,ego_trajetory[i - 1][0].location.x)

                distance = np.sqrt((pos_x - ego_loc_x) **
                                   2 + (pos_y - ego_loc_y) ** 2)
                velocity = distance / delta_t * 3.6
                # ego_heading.append(calculate_angle(ego_loc_x,ego_loc_y,pos_x,pos_y))
                # print("----------------------",velocity)

                ego_trajetory.append([carla.Transform(
                    carla.Location(pos_x,
                                   pos_y,
                                   ego_loc_z)), velocity])

                ego_loc_x = pos_x
                ego_loc_y = pos_y

            if not ego_trajetory:
                wpt = self._map.get_waypoint(self._ego_pos.location)
                print('---------------------------------------',wpt,wpt.next(max(2, int(self._ego_speed / 3.6 * 1))))
                next_wpt = wpt.next(max(2, int(self._ego_speed / 3.6 * 1)))[0]
                ego_trajetory.append((next_wpt.transform,
                                      self._ego_speed))
            else:
                
                tracked_length = len(frontal_trajectory) - 1 \
                if not frontal_front_vehicle_manger \
                else len(frontal_trajectory)
                # print(tracked_length,ego_trajetory)
                if tracked_length <=1:
                    velocity = max(ego_trajetory[0][1],0)
                else: velocity = max(ego_trajetory[1][1],0)
                ego_loc_x, ego_loc_y, ego_loc_z = \
                    self._ego_pos.location.x, \
                    self._ego_pos.location.y, \
                    self._ego_pos.location.z
                # print(ego_trajetory[0][1],ego_trajetory[1][1],ego_trajetory[2][1],ego_trajetory[3][1])
                ego_trajetory = deque(maxlen=30)
                yaw = self.vehicle.get_transform().rotation.yaw
                dir = 1 if -90 < yaw < 90 else -1
                # print('yaw---------->',yaw,dir)
                # print(ego_heading)
                
                for i in range(tracked_length):
                    delta_t = self.get_local_planner().dt
                    # if leader is slowing down(leader target speed is smaller than
                    # current speed), use a bigger dt.
                    # spd diff max at 15. If diff greater than 8, increase dt
                    # first_spd = self.v2x_manager.get_platoon_manager()[0].vehicle_manager_list[0].agent._ego_speed
                    # delta_t = (delta_t-4)*target_spd/90+4
                    # delta_t = delta_t + (90-target_spd)*0.0125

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
                    # v_x,v_y = calculate_velocity_components(velocity,360-ego_heading[i])
                    # print('v_x,y-------------->',v_x,v_y,360-ego_heading[i])
                    if i == 0:
                        pos_x = ego_loc_x + dir*velocity/3.6*delta_t
                        # pos_x = ego_loc_x + v_x/3.6*delta_t
                        pos_y = frontal_y
                        # print("new posx",ego_loc_x,pos_x)
                    else:
                        pos_x = ego_trajetory[i - 1][0].location.x + dir*velocity/3.6*delta_t
                        # pos_x = ego_trajetory[i - 1][0].location.x + v_x/3.6*delta_t
                        pos_y = frontal_y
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
        print("start merging !")
        self.lane_change_allowed = True
        frontal_vehicle_loc = \
            frontal_vehicle_vm.v2x_manager.get_ego_pos().location
        frontal_vehicle_speed = \
            frontal_vehicle_vm.v2x_manager.get_ego_speed()

        # we choose next waypoint of the frontal vehicle as starting point to
        # have smooth speed
        frontal_vehicle_waypoint = frontal_vehicle_vm.agent._map.get_waypoint(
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
            print("emergency stop!")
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
            print('switch to back joining!')
            # slow down to join back
            return (*super().run_step(self.max_speed / 2), FSM.BACK_JOINING)

        # the vehicle needs to warm up first. But if the platooning is in car
        # following state, then we should ignore
        if self._ego_speed <= self.warm_up_speed and not \
                frontal_vehicle_manager.agent.car_following_flag:
            print("warming up speed")
            return (*super().run_step(self.tailgate_speed), FSM.MOVE_TO_POINT)

        # if the ego vehicle is still too far away from the front vehicle
        if distance > self._ego_speed / 3.6 * \
                (self.inter_gap + 0.5) and angle <= 80:
            print('trying to get the vehicle')
            return (
                *
                super().run_step(
                    2.0 *
                    frontal_vehicle_speed),
                FSM.MOVE_TO_POINT)

        # if the ego vehicle is too close or exceed the frontal vehicle
        if distance < self._ego_speed / 3.6 * self.inter_gap / 1.5 or \
                angle >= 70:
            print('too close, step back!')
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
            print("too close to rear vehicle!")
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
        print("merging speed %d" % self._ego_speed)

        frontal_vehicle_manager, rear_vehicle_vm = \
            self.v2x_manager.get_platoon_front_rear()

        frontal_vehicle = frontal_vehicle_manager.vehicle
        frontal_vehicle_speed = \
            frontal_vehicle_manager.v2x_manager.get_ego_speed()
        frontal_lane = self._map.get_waypoint(
            frontal_vehicle_manager.v2x_manager.get_ego_pos().location).lane_id

        ego_vehicle_loc = self._ego_pos.location
        ego_vehicle_lane = self._map.get_waypoint(ego_vehicle_loc).lane_id
        ego_vehicle_yaw = self._ego_pos.rotation.yaw

        distance, angle = cal_distance_angle(frontal_vehicle.get_location(),
                                             ego_vehicle_loc, ego_vehicle_yaw)
        # calculate the time gap with the frontal vehicle
        self.calculate_gap(distance)

        if frontal_lane == ego_vehicle_lane and angle <= 5:
            print('merge finished')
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
        # print('current gap is %f' % self.current_gap)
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
        frontal_lane = self._map.get_waypoint(
            frontal_vehicle_manager.v2x_manager.get_ego_pos().location).lane_id

        # retrieve the platooning's destination
        platooning_manager, _ = \
            frontal_vehicle_manager.v2x_manager.get_platoon_manager()
        frontal_destination = platooning_manager.destination

        # retrieve ego vehicle info todo: remove this later
        ego_vehicle_loc = self._ego_pos.location
        ego_wpt = self._map.get_waypoint(ego_vehicle_loc)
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
            print("angle is too large, wait")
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
            print('warm up speed')
            return (*super().run_step(self.tailgate_speed), FSM.BACK_JOINING)

        if not self.destination_changed:
            print('destination reset!!!!')
            self.destination_changed = True
            self.set_destination(
                ego_wpt.next(4.5)[0].transform.location,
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
            print('joining finished !')
            return (*self.run_step_maintaining(), FSM.JOINING_FINISHED)

        # 4. If vehicle is not blocked, make ego back to the frontal vehicle's
        # lane
        if not vehicle_blocking_status:
            print('no vehicle is blocking!!!')
            if frontal_lane != ego_vehicle_lane:
                left_wpt = ego_wpt.next(
                    max(1.2 * self._ego_speed / 3.6, 5))[0].get_left_lane()
                right_wpt = ego_wpt.next(
                    max(1.2 * self._ego_speed / 3.6, 5))[0].get_right_lane()

                if not left_wpt and not right_wpt:
                    pass
                # if no right lane
                elif not right_wpt:
                    print('take left lane')
                    self.set_destination(
                        left_wpt.transform.location,
                        frontal_destination,
                        clean=True,
                        clean_history=True)
                # if no left lane available
                elif not left_wpt:
                    print('take right lane')
                    self.set_destination(
                        right_wpt.transform.location,
                        frontal_destination,
                        clean=True,
                        clean_history=True)
                # check which lane is closer to the platooning
                elif abs(left_wpt.lane_id - frontal_lane) < \
                        abs(right_wpt.lane_id - frontal_lane):
                    print('take left lane')
                    self.set_destination(
                        left_wpt.transform.location,
                        frontal_destination,
                        clean=True,
                        clean_history=True)
                else:
                    print('take right lane')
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
            self._map.get_waypoint(rear_vehicle_manager.v2x_manager.
                                   get_ego_pos().location).lane_id

        # retrieve the platooning's destination
        platooning_manager, _ = \
            rear_vehicle_manager.v2x_manager.get_platoon_manager()
        rear_destination = platooning_manager.destination

        # retrieve ego vehicle info
        ego_vehicle_loc = self._ego_pos.location
        ego_wpt = self._map.get_waypoint(ego_vehicle_loc)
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
            print('abandon front joining')
            return (
                *
                super().run_step(
                    self.max_speed -
                    self.speed_lim_dist),
                FSM.ABONDON)

        # if the ego vehilce is already behind the platooning
        if angle <= 90:
            print('transition to other joining')
            return (*super().run_step(self.tailgate_speed), FSM.SEARCHING)

        # if vehicle is already in the same lane with the platooning
        if ego_vehicle_lane == rear_lane:
            # after in the same lane, no overtake is allowed anymore
            self.overtake_allowed = False

            if not self.destination_changed:
                self.set_destination(
                    ego_wpt.next(4.5)[0].transform.location,
                    rear_destination)
            if distance < self._ego_speed / 3.6 * self.inter_gap * 1.5:
                print('joining finished')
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
            print('need to speed up before change lane')
            return (*super().run_step(self.tailgate_speed), FSM.FRONT_JOINING)

        # set destination same as platooning
        if not self.destination_changed:
            print('destination reset!!!!')
            self.destination_changed = True
            self.set_destination(
                ego_wpt.next(4.5)[0].transform.location,
                rear_destination,
                clean=True,
                clean_history=True)

        # check which lane is closer to operate lane change
        left_wpt = ego_wpt.next(
            max(1.2 * self._ego_speed / 3.6, 5))[0].get_left_lane()
        right_wpt = ego_wpt.next(
            max(1.2 * self._ego_speed / 3.6, 5))[0].get_right_lane()
        # check which lane is closer to the platooning
        if not left_wpt and not right_wpt:
            pass
        # check which lane is closer to the platooning
        elif not right_wpt or \
                abs(left_wpt.lane_id - rear_lane) < \
                abs(right_wpt.lane_id - rear_lane):
            print('take left lane')
            self.set_destination(
                left_wpt.transform.location,
                rear_destination,
                clean=True)
        else:
            print('take right lane')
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

        return getattr(self,"{}_deceleration".format(self.dec_algo))(obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box,target_speed)
        
    
    def hard_code_deceleration(self,obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box,target_speed):
        frontal_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        if frontal_vehicle_manager:
            # 头车，需要找到obstacle veh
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
        
        if len(self._local_planner.get_trajectory()) > self.get_local_planner().trajectory_update_freq - 2:
            return self._local_planner.run_step([], [], [], following=True)
        else:
            ego_trajetory = deque(maxlen=30)
            ego_loc_x, ego_loc_y, ego_loc_z = \
                self._ego_pos.location.x, \
                self._ego_pos.location.y, \
                self._ego_pos.location.z

            # get ego speed
            ego_speed = self._ego_speed
            ego_trajetory.append([carla.Transform(carla.Location(ego_loc_x,ego_loc_y,ego_loc_z)),
                                    ego_speed])
            # # get front speed
            # frontal_speed = obstacle_veh_spd

            # # compare speed with frontal veh
            # frontal_speedd_diff = ego_speed - frontal_speed

            delta_t = self.get_local_planner().dt
            sample_num = int(2.0 // delta_t)
            t_to_v0 = self._ego_speed/3.6/self.max_dece
            for i in range(sample_num):

                t = delta_t*(i+1)
                if t <= t_to_v0:
                    delta_x = ego_speed/3.6 * t + 1/2 * (-self.max_dece) * (t**2)
                else:
                    # delta_x = ego_speed/3.6 * t + 1/2 * (-self.max_dece) * (t**2)
                    delta_x = (ego_speed/3.6)**2/(2*self.max_dece)
                # if i == 0 and not frontal_vehicle_manager:
                #     print(t_to_v0,delta_t,ego_speed,delta_x,max(0,ego_speed - t*self.max_dece))
                # if not frontal_vehicle_manager:
                #     print(ego_loc_x, ego_loc_x+delta_x)
                ego_trajetory.append([carla.Transform(carla.Location(ego_loc_x+delta_x,ego_loc_y,ego_loc_z)),
                                        max(0,ego_speed - (t*self.max_dece)*3.6)])
            # if not frontal_vehicle_manager:
            #     print(ego_trajetory)
            return self._local_planner.run_step(
                [], [], [], trajectory=ego_trajetory)

    def idm_deceleration(self,obstacle_veh_loc,obstacle_veh_spd,obstacle_veh_box,target_speed):
        # 如果是头车就按idm模型算，如果不是头车就按照maintianing算，但是间距要更改，自适应
        # 间距自适应规则：间距随减速度的增大而减小，在减速度0-max之间均匀从期望间距减小至安全间距
        ego_speed = self._ego_speed
        frontal_vehicle_manager, _ = self.v2x_manager.get_platoon_front_rear()
        if not frontal_vehicle_manager or frontal_vehicle_manager.agent.v2x_manager.get_platoon_status() == FSM.SINGLE:
            # 头车
            print("----------------------------------")
            print("头车")
            if abs(self._ego_speed) < 0.1:
                # 此时已经静止
                print("静止",self._ego_speed)
                front_veh = self.find_front()
                super().set_dece(0)
                super().set_next_spd(0)
                # evaluation
                self.calculate_gap(compute_distance(self._ego_pos.location, front_veh.get_location()))
                self._ego_state = False
                return 0,None
            if not obstacle_veh_loc:
                # print(self.vehicle_manager.informed)
                front_veh = self.find_front()
                if front_veh:
                    obstacle_veh_loc = front_veh.get_location()
                    obstacle_veh_box = front_veh.get_bounding_box()
                    obstacle_veh_spd = front_veh.get_velocity().x
                    # print(obstacle_veh_spd)
                    if front_veh.get_velocity().x > 0.1:
                        super().set_dece(0)
                        super().set_next_spd(front_veh.get_velocity().x)
                        # evaluation
                        self.calculate_gap(compute_distance(self._ego_pos.location, front_veh.get_location()))
                        # 此时还在减速，但是已经和前车没有冲突了，就保持速度
                        self._ego_state = False
                        return super().run_step(obstacle_veh_spd,collision_detector_enabled=False)
                else:
                    super().set_dece(0)
                    super().set_next_spd(self._ego_speed)
                    self.v2x_manager.set_platoon_status(FSM.LEADING_MODE)
                    self._ego_state = False
                    return super().run_step(self._ego_speed,collision_detector_enabled=False)
            # use idm deceleration model
            delta_v = abs(self._ego_speed/3.6-obstacle_veh_spd)
            
            expected_dis = compute_distance(self._ego_pos.location, obstacle_veh_loc) - self.emergency_safey_gap 
            # print("---->",self._ego_speed,delta_v, self._ego_pos.location.x, obstacle_veh_loc.x,expected_dis)
            expected_dis -= max(
                            obstacle_veh_box.extent.y,
                            obstacle_veh_box.extent.x) + max(
                            self.vehicle.bounding_box.extent.y,
                            self.vehicle.bounding_box.extent.x)
            
            acc = abs((self._ego_speed/3.6 * delta_v / (2*expected_dis))**2/self.cftb_dece)
            # print("------------>",acc)
            acc = min(acc,self.accept_dece)
            print(self._ego_speed/3.6,obstacle_veh_spd,min(target_speed,obstacle_veh_spd*3.6)/3.6)
            if self._ego_speed/3.6-obstacle_veh_spd < 0:
                self._ego_follow_state = True
                exp_spd = min(target_speed,obstacle_veh_spd*3.6)
                print('匀速')
                vehicle_manager_list = self.v2x_manager.get_platoon_manager()[0].vehicle_manager_list
                if len(vehicle_manager_list) != 1:
                    all_avg = True
                    for i in range(len(vehicle_manager_list)):
                        if i == 0:
                            continue
                        rear_vm = vehicle_manager_list[i]
                        # print("rear_vm.agent._ego_state",rear_vm.agent._ego_state)
                        if not rear_vm.agent._ego_state:
                            all_avg= False
                            # print("-------------------------------------------------")
                            # self.v2x_manager.set_platoon_status(FSM.LEADING_MODE)
                            # self._ego_state = True
                    if all_avg:                       
                        self._ego_state = True
                print("开始跟车")
                return super().run_step(exp_spd, True,lane_change_allowed=False)
            # self._ego_state = False
            # print("-------------->",self._ego_speed,
            #       compute_distance(self._ego_pos.location, obstacle_veh_loc),
            #       expected_dis,
            #       acc)
            # print(expected_dis,obstacle_veh_loc,obstacle_veh_spd)
            # print(self._ego_pos.location, obstacle_veh_loc)
            # print(acc)
        elif frontal_vehicle_manager.agent.v2x_manager.get_platoon_status() in [FSM.EMERGENCY_LANE_CHANGING,
                                                                                 FSM.LEADER_LANE_CHANGING]:
            # 伪头车，前车正在换道
            print("伪头车",frontal_vehicle_manager.agent.v2x_manager.get_platoon_status())
            if self.vehicle_manager.informed:
                stopping_vehicle_loc, stopping_vehicle_spd,stopping_veh_box = \
                            self.vehicle_manager.obstacle_veh_loc,\
                            self.vehicle_manager.obstacle_veh_spd,\
                            self.vehicle_manager.obstacle_veh_box
                have_harzerd_veh = True
            else:
                have_harzerd_veh, \
                stopping_vehicle_loc, \
                stopping_vehicle_spd,\
                stopping_veh_box= self.check_stopping_vehicle()
            if not have_harzerd_veh:
                super().set_dece(0)
                super().set_next_spd(self._ego_speed)
                # evaluation
                self.calculate_gap(compute_distance(self._ego_pos.location, stopping_vehicle_loc))
                # 此时还在减速，但是已经和前车没有冲突了，就保持速度
                print("已经和前车没有冲突了，保持速度")
                self._ego_state = False
                return super().run_step(self._ego_speed)
            else:
                if abs(self._ego_speed) < 0.1:
                    # 此时已经静止
                    print("伪头车静止",self._ego_speed)
                    front_veh = self.find_front()
                    super().set_dece(0)
                    super().set_next_spd(0)
                    # evaluation
                    self.calculate_gap(compute_distance(self._ego_pos.location, front_veh.get_location()))
                    return 0,None
                delta_v = abs(self._ego_speed/3.6-stopping_vehicle_spd)
                expected_dis = compute_distance(self._ego_pos.location, stopping_vehicle_loc) - self.emergency_safey_gap
                expected_dis = expected_dis - max(
                                stopping_veh_box.extent.y,
                                stopping_veh_box.extent.x) - max(
                                self.vehicle.bounding_box.extent.y,
                                self.vehicle.bounding_box.extent.x)
                acc = abs((self._ego_speed/3.6 * delta_v / (2*expected_dis))**2/self.cftb_dece)
                acc = min(acc,self.accept_dece)
                super().set_dece(acc)
                if self._ego_speed/3.6-stopping_vehicle_spd < 0:
                #     self._ego_follow_state = True
                #     print('匀速')
                #     vehicle_manager_list = self.v2x_manager.get_platoon_manager()[0].vehicle_manager_list
                #     if len(vehicle_manager_list) != 1:
                #         rear_vm = vehicle_manager_list[-1]
                #         if rear_vm and rear_vm.agent._ego_state:
                #             print("稳定")
                #             self._ego_state = True
                    return super().run_step(min(target_speed,stopping_vehicle_spd*3.6), True,lane_change_allowed=False)
                # self._ego_state = False
                # print("-------------->",self._ego_speed,
                #   compute_distance(self._ego_pos.location, obstacle_veh_loc),
                #   expected_dis,
                #   acc)
                # print(expected_dis,stopping_vehicle_loc.x, stopping_vehicle_spd)
                  
        else:
            print("非头车")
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
            front_spd = frontal_vehicle_manager.agent._next_spd
            expected_gap = (dis_inter_gap-self.emergency_safey_gap)*front_spd/(110) + self.emergency_safey_gap
            # print(obstacle_veh_loc)
            # print(self._ego_speed,front_spd,self._ego_speed,distance,expected_gap,self.cftb_dece)
            # print("----->",dis_inter_gap,front_spd,distance,expected_gap)
            # acc = (self._ego_speed/3.6-front_spd/3.6)**2/(2*(distance-expected_gap))
            acc = (self._ego_speed/3.6*(front_spd-self._ego_speed)/3.6/(2*(distance-expected_gap)))**2/self.cftb_dece
            # print(self._ego_speed,front_spd,self._ego_speed,distance,expected_gap,self.cftb_dece)
            # print(acc)
            acc = min(acc,self.accept_dece)
            # print('f_v',front_spd,'v',self._ego_speed,'dis',frontal_vehicle_manager.agent._ego_pos.location.x- self._ego_pos.location.x)
            vehicle_manager_list = self.v2x_manager.get_platoon_manager()[0].vehicle_manager_list
            # if front_spd>self._ego_speed :
            #     return super().run_step(min(target_speed,front_spd), True,lane_change_allowed=False)
            if len(vehicle_manager_list) != 1:
                first_vm = vehicle_manager_list[0]
                if front_spd>self._ego_speed :
                    # if frontal_vehicle_manager.agent._ego_pos.location.x - self._ego_pos.location.x > front_spd/3.6*0.6:
                    self._ego_state = True
                    if first_vm.agent._ego_state:
                        print("跟车")                   
                        return self.run_step_maintaining(target_spd = front_spd)
                    print("匀速")
                    return super().run_step(min(target_speed,front_spd), True,lane_change_allowed=False)

                if first_vm.agent._ego_state:
                    print("跟车")                   
                    return self.run_step_maintaining(target_spd = first_vm.agent._ego_speed)
            self._ego_state = False
            super().set_dece(acc)
            # get front speed
            frontal_speed = obstacle_veh_spd

            # compare speed with frontal veh
            frontal_speed_diff = ego_speed - frontal_speed
        
        if len(self._local_planner.get_trajectory()) > self.get_local_planner().trajectory_update_freq - 2:
            return self._local_planner.run_step([], [], [], following=True)
        else:
            ego_trajetory = deque(maxlen=30)
            ego_loc_x, ego_loc_y, ego_loc_z = \
                self._ego_pos.location.x, \
                self._ego_pos.location.y, \
                self._ego_pos.location.z

            # get ego speed
            
            ego_trajetory.append([carla.Transform(carla.Location(ego_loc_x,ego_loc_y,ego_loc_z)),
                                    ego_speed])


            delta_t = self.get_local_planner().dt
            sample_num = int(2.0 // delta_t)
            t_to_v0 = self._ego_speed/3.6/acc 
            for i in range(sample_num):
                t = delta_t*(i+1)
                if t <= t_to_v0:
                    delta_x = ego_speed/3.6 * t + 1/2 * (-acc) * (t**2)
                else:
                    delta_x = (ego_speed/3.6)**2/(2*acc)
                if  frontal_vehicle_manager and not frontal_vehicle_manager.agent.v2x_manager.get_platoon_status() in [FSM.EMERGENCY_LANE_CHANGING,
                                                                                 FSM.LEADER_LANE_CHANGING]:
                    if delta_x <0:

                        delta_x = 0
                    # if i == 0:
                    #     print(t_to_v0,delta_t,ego_speed,delta_x,max(0,ego_speed - t*acc))
                    # if not frontal_vehicle_manager:
                    #     print(ego_loc_x, ego_loc_x+delta_x)
                    # if i == 0:
                    #     print("ego_speed",ego_speed,"traget speed",max(0,ego_speed - t*acc*3.6))
                    #     print(compute_distance(self._ego_pos.location, obstacle_veh_loc)-(max(
                    #         obstacle_veh_box.extent.y,
                    #         obstacle_veh_box.extent.x) + max(
                    #         self.vehicle.bounding_box.extent.y,
                    #         self.vehicle.bounding_box.extent.x)),"ego_x",ego_loc_x,"target x", ego_loc_x+delta_x)
                ego_trajetory.append([carla.Transform(carla.Location(ego_loc_x+delta_x,ego_loc_y,ego_loc_z)),
                                        max(0,ego_speed - (t*acc)*3.6)])
                if i == 0:
                    super().set_next_spd(max(0,ego_speed - (t*acc)*3.6))
                # if i == 0:
                #         print("ego_speed",ego_speed,"traget speed",max(0,ego_speed - t*acc*3.6))
                #         print(compute_distance(self._ego_pos.location, obstacle_veh_loc)-(max(
                #             obstacle_veh_box.extent.y,
                #             obstacle_veh_box.extent.x) + max(
                #             self.vehicle.bounding_box.extent.y,
                #             self.vehicle.bounding_box.extent.x)),"ego_x",ego_loc_x,"target x", ego_loc_x+delta_x)
            return self._local_planner.run_step(
                [], [], [], trajectory=ego_trajetory)
        

    def calcu_decele(self,front_loc,front_spd,front_box):
        # 用于紧急情况刹车，因此不考虑后车，只考虑不碰撞
        v_diff = (self._ego_speed - front_spd)/3.6
        ego_pos = self._ego_pos.location
        x_diff = compute_distance(ego_pos,front_loc) - self.emergency_safey_gap
        x_diff -= max(front_box.extent.y,front_box.extent.x) + max(
            self.vehicle_manager.vehicle.bounding_box.extent.y,
            self.vehicle_manager.vehicle.bounding_box.extent.x)
        # print(v_diff,x_diff,v_diff**2/(2*(x_diff)))
        return v_diff**2/(2*(x_diff))

    def check_stopping_vehicle(self):
        # 用于检查检测中的哪一辆才是那辆危险静止的车辆
        # objected_vehicles = self.vehicle_manager.safety_input['objects']['vehicles']
        obstacle_vehicles = self.obstacle_vehicles
        ego_pos = self._ego_pos.location
        ego_speed = self._ego_speed
        have_flag = False
        nearest_veh_diff_x = 1000000
        stopping_vehicle_loc = []
        stopping_vehicle_spd = -1
        stopping_vehicle_box = []
        for i in obstacle_vehicles:
            pos = i.get_location()
            o_waypoint = self._map.get_waypoint(pos)
            o_lane_id = o_waypoint.lane_id
            # 寻找不是车队内车辆的前方危险车辆
            # print("ego",ego_pos.x,ego_pos.y,"other",pos.x,pos.y)
            if self.v2x_manager.check_in_platoon(pos,self.vehicle_manager):
                # print("in platoon")
                continue
            # todo 如果横向距离足够近说明在正前方（只有在特定直线场景下成立，后续需改进）
            if abs(ego_pos.y-pos.y) <=  self.lat_thresh:
                # print("ego",ego_pos.x,ego_pos.y,"other",pos.x,pos.y)
                if pos.x > ego_pos.x and nearest_veh_diff_x >= pos.x-ego_pos.x:
                    # print(print("ego",ego_pos.x,ego_pos.y,"other",pos.x,pos.y))
                    nearest_veh_diff_x = pos.x-ego_pos.x
                    nearest_spd = i.get_velocity().x
                    nearest_loc = pos
                    nearest_box = i.get_bounding_box()
                    have_flag = True
        if have_flag:
            #检查ttc阈值
            ttc = nearest_veh_diff_x/((ego_speed - nearest_spd)/3.6) if ego_speed - nearest_spd != 0 else 1000
            # print(ttc)
            if ttc <= self.ttc_threshold:
                self.front_collision = True
                stopping_vehicle_loc = nearest_loc
                stopping_vehicle_spd = nearest_spd
                stopping_vehicle_box = nearest_box
                return have_flag, stopping_vehicle_loc, stopping_vehicle_spd,stopping_vehicle_box
            return have_flag, nearest_loc, nearest_spd,nearest_box
        return False, stopping_vehicle_loc, stopping_vehicle_spd,stopping_vehicle_box
    

    def check_dis(self):
        obstacle_vehicles = self.obstacle_vehicles
        nearest_veh_diff_x = 1000000
        ego_pos = self._ego_pos.location
        for i in obstacle_vehicles:
            pos = i.get_location()
            # print("ego",ego_pos.x,ego_pos.y,"other",pos.x,pos.y)
            if abs(ego_pos.y-pos.y) <=  self.lat_thresh:
                if pos.x > ego_pos.x and nearest_veh_diff_x >= pos.x-ego_pos.x:
                    nearest_veh_diff_x = pos.x-ego_pos.x
        return nearest_veh_diff_x
    
    def find_front(self):
        obstacle_vehicles = self.obstacle_vehicles
        nearest_veh_diff_x = 1000000
        ego_pos = self._ego_pos.location
        flag = None
        for i in obstacle_vehicles:
            pos = i.get_location()
            # print("ego",ego_pos.x,ego_pos.y,"other",pos.x,pos.y)
            if abs(ego_pos.y-pos.y) <=  self.lat_thresh:
                if pos.x > ego_pos.x and nearest_veh_diff_x >= pos.x-ego_pos.x:
                    nearest_veh_diff_x = pos.x-ego_pos.x
                    flag = i
        return flag
    
    def find_front_speed(self):
        obstacle_vehicles = self.obstacle_vehicles
        nearest_veh_diff_x = 1000000
        ego_pos = self._ego_pos.location
        nearest_veh_speed = 0
        flag = None
        for i in obstacle_vehicles:
            pos = i.get_location()
            # print("ego",ego_pos.x,ego_pos.y,"other",pos.x,pos.y)
            if abs(ego_pos.y-pos.y) <=  self.lat_thresh:
                if pos.x > ego_pos.x and nearest_veh_diff_x >= pos.x-ego_pos.x:
                    nearest_veh_diff_x = pos.x-ego_pos.x
                    nearest_veh_speed = i.get_velocity().x
                    flag = i
        return flag,nearest_veh_diff_x, nearest_veh_speed
    
    def run_step_emergency_changing(self):
        # 设置紧急换道时间，如3s
        # 计算3s后的同车道位置，位移至左右车道位置
        # todo 查看左右车道位置之间是否有车，有车则不选择
        # 一开始选右，接下来选左，如此交替
        # 设置目的地
        # 开始换道
        # 分离cav独立

        # 设置紧急换道时间，如2s
        lane_change_t = self.emgc_lc_time
        # 计算2s后的同车道位置，位移至左右车道位置
        ego_vehicle_loc = self._ego_pos.location
        ego_wpt = self._map.get_waypoint(ego_vehicle_loc)
        ego_vehicle_lane = ego_wpt.lane_id
        ego_vehicle_yaw = self._ego_pos.rotation.yaw

        platooning_manager, _ = self.vehicle_manager.v2x_manager.get_platoon_manager()
        platoon_destination = platooning_manager.destination
        last_member_vm = platooning_manager.vehicle_manager_list[-1]

        last_member_lane_id = self._map.get_waypoint(
            last_member_vm.v2x_manager.get_ego_pos().location).lane_id
        
        last_member_lane_id = last_member_vm.used_lane_id
        
        if self.vehicle_manager.informed:
            self.v2x_manager.inform_rear_veh_collision(
                                self.vehicle_manager.obstacle_veh_loc,\
                            self.vehicle_manager.obstacle_veh_spd,\
                            self.vehicle_manager.obstacle_veh_box)
        else:
            nearest_dis = 10000
            nearest_vm = None
            for ov_vm in self.obstacle_vehicles:
                if ov_vm.get_location().x > ego_vehicle_loc.x:
                    if self._map.get_waypoint(ov_vm.get_location()).lane_id == last_member_lane_id:
                        if nearest_dis > ov_vm.get_location().x - ego_vehicle_loc.x:
                            nearest_dis = ov_vm.get_location().x - ego_vehicle_loc.x
                            nearest_vm = ov_vm
            if nearest_vm:
                self.v2x_manager.inform_rear_veh_collision(
                                    nearest_vm.get_location(),
                                    nearest_vm.get_velocity().x,
                                    nearest_vm.get_bounding_box())


        if self.vehicle_manager.lane_choice:
            # print(ego_vehicle_lane,last_member_lane_id)
            if ego_vehicle_lane != last_member_lane_id:
                # 说明已经到另一个车道
                # print("说明已经到另一个车道")
                if ego_vehicle_yaw <5:
                # if (self.vehicle_manager.lane_choice == "right" and ego_vehicle_yaw <6) or (self.vehicle_manager.lane_choice == "left" and ego_vehicle_yaw <1):
                    self.v2x_manager.inform_rear_veh_collision(
                                None,
                                None,
                                None)
                    print("finish lane changing")
                    return (*super().run_step(self.tailgate_speed), FSM.LANE_CHANGING_FINISH)
            else:
                # 说明还没到另一个车道
                # print("说明还没到另一个车道")
                if self.vehicle_manager.lane_choice == "right":
                    lane_wpt = ego_wpt.next(
                        max(lane_change_t * self._ego_speed / 3.6, 5))[0].get_right_lane()
                else:
                    lane_wpt = ego_wpt.next(
                        max(lane_change_t * self._ego_speed / 3.6, 5))[0].get_left_lane()
                self.set_destination(
                        lane_wpt.transform.location,
                        platoon_destination,
                        clean=True,
                        clean_history=True)

        else:
            # below：第一次选择车道

            # distance, angle = \
            #     cal_distance_angle(
            #         frontal_vehicle_manager.v2x_manager.get_ego_pos().location,
            #         ego_vehicle_loc, ego_vehicle_yaw)
            left_wpt = ego_wpt.next(
                max(lane_change_t * self._ego_speed / 3.6, 5))[0].get_left_lane()
            right_wpt = ego_wpt.next(
                max(lane_change_t * self._ego_speed / 3.6, 5))[0].get_right_lane()

            if not left_wpt and not right_wpt:
                print('pass')
                pass
            
            # 一开始选右，接下来选左，如此交替
            # if no right lane
            if not right_wpt:
                print('take left lane')
                self.set_destination(
                    left_wpt.transform.location,
                    platoon_destination,
                    clean=True,
                    clean_history=True)
                platooning_manager.set_lane_choice("right") 
                self.vehicle_manager.set_lane_choice("left")
            # if no left lane available
            elif not left_wpt:
                # print('take right lane')
                self.set_destination(
                    right_wpt.transform.location,
                    platoon_destination,
                    clean=True,
                    clean_history=True)
                platooning_manager.set_lane_choice("left") 
                self.vehicle_manager.set_lane_choice("right")
            else:
                left_blocking_status = self.check_block(left_wpt)
                right_blocking_status = self.check_block(right_wpt)
                if platooning_manager.lane_choice == "right" :
                    if not right_blocking_status:
                        # print('take right lane')
                        wp = right_wpt
                        plt_lane_choice = "left"
                        veh_lane_choice = "right"
                    else:
                        if not left_blocking_status:
                            # print('take left lane')
                            wp = left_wpt
                            plt_lane_choice = "right"
                            veh_lane_choice = "left"
                        else:
                            # print("deceleration")
                            wp = None
                else:
                    if not left_blocking_status:
                            # print('take left lane')
                            wp = left_wpt
                            plt_lane_choice = "right"
                            veh_lane_choice = "left"
                    else:
                        if not right_blocking_status:
                            # print('take right lane')
                            wp = right_wpt
                            plt_lane_choice = "left"
                            veh_lane_choice = "right"
                        else:
                            # print("deceleration")
                            wp = None
                if wp:
                    print('take {} lane'.format(veh_lane_choice))
                    self.set_destination(
                            wp.transform.location,
                            platoon_destination,
                            clean=True,
                            clean_history=True)
                    platooning_manager.set_lane_choice(plt_lane_choice) 
                    self.vehicle_manager.set_lane_choice(veh_lane_choice)
                else:
                    print("deceleration")
                    return (*super().run_step(max(1*self._ego_speed,5)), FSM.WAITING_LANE_CHANGING)

            
        return (*super().run_step(max(1.3*self._ego_speed,5)), FSM.EMERGENCY_LANE_CHANGING)

    def lane_changing_finish_manager(self):
        """
        Called when a joining is finish to update the platoon manager list.

        Parameters
        ----------
        insert_vehicle : string
            indicate use the front or rear vehicle index to update
            the platoon manager list.
        """
        self.v2x_manager.set_platoon_status(FSM.SINGLE)
        
        # print("--------------->")
        platoon_manger, index = \
                self.vehicle_manager.v2x_manager.get_platoon_manager()
        platoon_manger.split_vehicle_manager_list.append([index,self.vehicle_manager])

        # leader =True if index == 0 else False
        # platoon_manger.del_member(self.vehicle_manager,index,lead =leader)

        # platoon_manger.update_member_order()
    def check_block(self,wpt):
        wpt_lane = wpt.lane_id
        nearest_dis = 1000
        nearst_ob = None
        for vehicle in self.obstacle_vehicles:
            ob_pos = vehicle.get_location()
            if self._map.get_waypoint(ob_pos).lane_id == wpt_lane \
                and ob_pos.x > self._ego_pos.location.x - 8 and \
                    (ob_pos.x + self.emgc_lc_time * vehicle.get_velocity().x - 5)-wpt.transform.location.x < \
                        self._ego_speed/3.6 * self.inter_gap:
                if nearest_dis > abs(ob_pos.x-self._ego_pos.location.x):
                    print(ob_pos,self._ego_pos)
                    nearst_ob = vehicle
                    nearest_dis = abs(ob_pos.x-self._ego_pos.location.x)
        if  nearst_ob:
            return True
        else: return False
    

    def data_collect_check_block(self):
         # 设置紧急换道时间，如2s
        lane_change_t = self.emgc_lc_time
        # 计算2s后的同车道位置，位移至左右车道位置
        ego_vehicle_loc = self._ego_pos.location
        ego_wpt = self._map.get_waypoint(ego_vehicle_loc)
        
        left_wpt = ego_wpt.next(
                    max(lane_change_t * self._ego_speed / 3.6, 5))
        if len(left_wpt):
            left_wpt = left_wpt[0].get_left_lane()
        else:
            left_wpt = False

        right_wpt = ego_wpt.next(
            max(lane_change_t * self._ego_speed / 3.6, 5))
        if len(right_wpt):
            right_wpt = right_wpt[0].get_right_lane()
        else:
            right_wpt = False
        
        if not left_wpt:
            left_block =  True
        else:
            left_block  = self.check_block(left_wpt)
        
        
        if not right_wpt:
            right_block =  True
        else:
            right_block  = self.check_block(right_wpt)
        return left_block,right_block


       