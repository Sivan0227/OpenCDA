# -*- coding: utf-8 -*-

"""Platooning Manager
"""

# Author: Runsheng Xu <rxx3386@ucla.edu>
# License: TDG-Attribution-NonCommercial-NoDistrib

import os
import uuid
import weakref

import carla
import matplotlib.pyplot as plt
import numpy as np

import opencda.core.plan.drive_profile_plotting as open_plt

RUNTIME_DEBUG = os.environ.get(
    "OPENCDA_RUNTIME_DEBUG", "").lower() in {"1", "true", "yes", "on"}


class PlatooningManager(object):
    """
    Platoon manager. Used to manage all vehicle managers inside the platoon.

    Parameters
    ----------
    config_yaml : dict
        The configuration dictionary for platoon.

    cav_world : opencda object
        CAV world that stores all CAV information.

    Attributes
    ----------
    pmid : int
        The  platooning manager ID.
    vehicle_manager_list : list
        A list of all vehciel managers within the platoon.
    destination : carla.location
        The destiantion of the current plan.
    center_loc : carla.location
        The center location of the platoon.
    leader_target_speed : float
        The speed of the leader vehicle.
    origin_leader_target_speed : float
        The original planned target speed of the platoon leader.
    recover_speed_counter : int
        The counter that record the number of speed recovery attempts.
    """

    def __init__(self, config_yaml, cav_world):

        self.pmid = str(uuid.uuid1())

        self.vehicle_manager_list = []
        self.split_vehicle_manager_list = []
        self.maximum_capacity = config_yaml['max_capacity']

        self.destination = None
        self.center_loc = None

        # this is used to control platooning speed during joining
        self.leader_target_speed = 0
        self.origin_leader_target_speed = 0
        self.recover_speed_counter = 0

        # this is used to control platooning speed during split
        self.leader_dece_speed = 0
        self.origin_leader_dece_speed = 0
        self.recover_dece_speed_counter = 0

        self.lane_choice = "right"
        centralized_config = config_yaml.get(
            'centralized_collision_avoidance', {})
        self.centralized_avoidance_enabled = centralized_config.get(
            'enabled', False)
        self.centralized_avoidance_margin = centralized_config.get(
            'safety_margin', 0.2)
        self.centralized_avoidance_max_dece = centralized_config.get(
            'max_dece', config_yaml.get('cacc_emergency_dece',
                                        config_yaml.get('accept_dece', 2.0)))
        self.centralized_avoidance_min_speed = centralized_config.get(
            'min_target_speed', 0.0)
        self.centralized_avoidance_release_speed = centralized_config.get(
            'release_speed', 1.0)
        self.centralized_avoidance_active = False
        self.centralized_avoidance_plan = {}

        cav_world.update_platooning(self)
        self.cav_world = weakref.ref(cav_world)()

        self.front_collision = {'front_collision': False ,
                                'nearest_veh_info':
                                {'spd': None, 
                                 'pos': None, 
                                 'bounding_box': None}}
        self.gfs_output_min = config_yaml.get('gfs_output_min', 1.0)
        self.gfs_output_max = config_yaml.get('gfs_output_max', 9.0)
        self.gfs_event_duration = config_yaml.get('gfs_event_duration', 30.0)
        self.gfs_gap_eta = config_yaml.get('gfs_gap_eta', 0.6)
        self.gfs_event_counter = 0
        self.gfs_event_context = {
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

    def set_lane_choice(self,lane_choice):
        self.lane_choice = lane_choice

    def set_lead(self, vehicle_manager):
        """
        Set the leader of the platooning

        Parameters
        __________
        vehicle_manager : opencda object
            The vehicle manager class.
        """
        self.add_member(vehicle_manager, leader=True)

        # this variable is used to control leader speed
        self.origin_leader_target_speed = vehicle_manager.agent.max_speed - \
            vehicle_manager.agent.speed_lim_dist

    def add_member(self, vehicle_manager, leader=False):
        """
        Add memeber to the current platooning

        Parameters
        __________
        leader : boolean
            Indicator of whether this cav is a leader.

        vehicle_manager : opencda object
            The vehicle manager class.
        """
        self.vehicle_manager_list.append(vehicle_manager)
        vehicle_manager.v2x_manager.set_platoon(
            len(
                self.vehicle_manager_list) - 1,
            platooning_object=self,
            platooning_id=self.pmid,
            leader=leader)

    def set_member(self, vehicle_manager, index, lead=False):
        """
        Set member at specific index

        Parameters
        ----------
        lead : boolean
            Indicator of whether this cav is a leader.

        vehicle_manager : opencda object
            The vehicle manager class.

        index : int
            The platoon index of the current vehicle.
        """
        self.vehicle_manager_list.insert(index, vehicle_manager)
        vehicle_manager.v2x_manager.set_platoon(index,
                                                platooning_object=self,
                                                platooning_id=self.pmid,
                                                leader=lead)
    
    def del_member(self, vehicle_manager, index, lead=False):

        if lead:
            vehicle_manager.v2x_manager.platooning_plugin.set_leader(False)
            rear_vm = self.vehicle_manager_list[index+1]
            rear_vm.v2x_manager.platooning_plugin.set_leader(True)
        del self.vehicle_manager_list[index]
        vehicle_manager.v2x_manager.platooning_plugin.in_id = None
        # self.split_vehicle_manager_list.append(vehicle_manager)
        self.update_member_order()



    def cal_center_loc(self):
        """
        Calculate and update center location of the platoon.
        """
        v1_ego_transform = \
            self.vehicle_manager_list[0].v2x_manager.get_ego_pos()
        v2_ego_transform = \
            self.vehicle_manager_list[-1].v2x_manager.get_ego_pos()

        self.center_loc = carla.Location(x=(v1_ego_transform.location.x +
                                            v2_ego_transform.location.x) /
                                         2, y=(v1_ego_transform.location.y +
                                               v2_ego_transform.location.y) /
                                         2, z=(v1_ego_transform.location.z +
                                               v2_ego_transform.location.z) /
                                         2)

    def update_member_order(self):
        """
        Update the members' front and rear vehicle.
        This should be called whenever new member added to the platoon list.
        """
        # todo # 如果有人离队，这个逻辑不成立
        for i, vm in enumerate(self.vehicle_manager_list):
            if i != 0:
                vm.v2x_manager.set_platoon(i, leader=False)
                vm.v2x_manager.set_platoon_front(
                    self.vehicle_manager_list[i - 1])
            if i != len(self.vehicle_manager_list) - 1:
                leader = True if i == 0 else False
                vm.v2x_manager.set_platoon(i, leader=leader)
                vm.v2x_manager.set_platoon_rear(
                    self.vehicle_manager_list[i + 1])
            else:
                vm.v2x_manager.set_platoon(i)

    def reset_speed(self):
        """
        After joining request accepted for certain steps,
        the platoon will return to the origin speed.
        """
        if self.recover_speed_counter <= 0:
            self.leader_target_speed = self.origin_leader_target_speed
        else:
            self.recover_speed_counter -= 1

    def response_joining_request(self, request_loc):
        """
        Identify whether to accept the joining request based on capacity.

        Parameters
        ----------
        request_loc : carla.Location)
            Request vehicle location.

        Returns
        -------
        response : boolean
        Indicator of whether the joining request is accepted.

        """
        if len(self.vehicle_manager_list) >= self.maximum_capacity:
            return False
        else:
            # when the platoon accept a joining request,by default
            # it will decrease the speed so the merging vehicle
            # can better catch up with
            self.leader_target_speed = self.origin_leader_target_speed - 5
            self.recover_speed_counter = 200

            # find the corresponding vehicle manager and add it to the leader's
            # whitelist
            request_vm = self.cav_world.locate_vehicle_manager(request_loc)
            self.vehicle_manager_list[0].agent.add_white_list(request_vm)

            return True

    def set_destination(self, destination):
        """
        Set desination of the vehicle managers in the platoon.
        """
        self.destination = destination
        for i in range(len(self.vehicle_manager_list)):
            self.vehicle_manager_list[i].set_destination(
                self.vehicle_manager_list[i].vehicle.get_location(),
                destination, clean=True)

    def update_information(self):
        """
        Update CAV world information for every member in the list.
        """
        self.reset_speed()
        for i in range(len(self.vehicle_manager_list)):             
            self.vehicle_manager_list[i].update_info()
            if i == 0:
                self.front_collision = self.vehicle_manager_list[i].emergency_collision_status
        # update the center location of the platoon
        self.cal_center_loc()
        self._update_centralized_avoidance_plan()

    def _update_centralized_avoidance_plan(self):
        """
        Create or release the centralized one-shot braking plan.
        """
        if not self.centralized_avoidance_enabled:
            return

        if self.centralized_avoidance_active:
            if self._centralized_plan_finished():
                self.centralized_avoidance_active = False
                self.centralized_avoidance_plan = {}
            return

        hazard = self._find_first_hazard()
        if not hazard:
            return

        decel = self._compute_centralized_deceleration(hazard)
        decel = min(decel + self.centralized_avoidance_margin,
                    self.centralized_avoidance_max_dece)
        decel = max(0.0, decel)

        self.centralized_avoidance_plan = {}
        for vm in self.vehicle_manager_list:
            self.centralized_avoidance_plan[vm.vid] = {
                'decel': decel,
                'target_speed': self.centralized_avoidance_min_speed
            }
        self.centralized_avoidance_active = True

    def _find_first_hazard(self):
        """
        Return the first detected collision hazard in the platoon.
        """
        for vm in self.vehicle_manager_list:
            status = vm.emergency_collision_status
            if not status or not status.get('front_collision', False):
                continue
            nearest_veh_info = status.get('nearest_veh_info', {})
            if nearest_veh_info.get('pos', None) is None:
                continue
            return nearest_veh_info
        return None

    def _compute_centralized_deceleration(self, hazard):
        """
        Compute one fixed deceleration for the whole platoon.
        """
        required_decel = 0.0
        for i, vm in enumerate(self.vehicle_manager_list):
            if i == 0:
                front_loc = hazard.get('pos', None)
                front_spd = hazard.get('spd', 0.0)
                front_box = hazard.get('bounding_box', None)
            else:
                front_vm = self.vehicle_manager_list[i - 1]
                front_loc = front_vm.agent._ego_pos.location \
                    if front_vm.agent._ego_pos else None
                front_spd = front_vm.agent._ego_speed / 3.6
                front_box = front_vm.vehicle.bounding_box

            decel = self._required_deceleration(vm, front_loc, front_spd,
                                                front_box)
            required_decel = max(required_decel, decel)

        return required_decel

    def _required_deceleration(self, vm, front_loc, front_spd, front_box):
        """
        Required deceleration to avoid the selected front object.
        """
        if not front_loc or not vm.agent._ego_pos:
            return 0.0

        ego_speed = vm.agent._ego_speed / 3.6
        front_spd = front_spd if front_spd is not None else 0.0
        v_diff = max(0.0, ego_speed - front_spd)
        if v_diff <= 0.0:
            return 0.0

        gap = self._bumper_gap(vm, front_loc, front_box)
        safety_gap = getattr(vm.agent, 'emergency_safey_gap', 0.0)
        time_gap = getattr(vm.agent, 'inter_gap', 0.0)
        available_distance = gap - safety_gap - ego_speed * time_gap
        if available_distance <= 0.0:
            return self.centralized_avoidance_max_dece

        return v_diff ** 2 / (2.0 * available_distance)

    @staticmethod
    def _bumper_gap(vm, front_loc, front_box):
        gap = vm.agent._ego_pos.location.distance(front_loc)
        gap -= PlatooningManager._box_extent(front_box)
        gap -= PlatooningManager._box_extent(vm.vehicle.bounding_box)
        return max(gap, 0.0)

    @staticmethod
    def _box_extent(box):
        if box is None:
            return 0.0
        return max(box.extent.y, box.extent.x)

    def _centralized_plan_finished(self):
        """
        Release the one-shot plan after the platoon has nearly stopped.
        """
        for vm in self.vehicle_manager_list:
            if vm.agent._ego_speed > self.centralized_avoidance_release_speed:
                return False
        return True

    def run_step(self):
        """
        Run one control step for each vehicles.

        Returns
        -------
        control_list : list
            The control command list for all vehicles.
        """
        control_list = []
        for i in range(len(self.vehicle_manager_list)):
            vm = self.vehicle_manager_list[i]
            if self.centralized_avoidance_active:
                control = vm.run_step_centralized_avoidance(
                    self.centralized_avoidance_plan[vm.vid])
            else:
                control = vm.run_step(
                    self.leader_target_speed,self.front_collision)
            control_list.append(control)
        if control_list[0] == -1000:
            return control_list
        for (i, control) in enumerate(control_list):
            vm = self.vehicle_manager_list[i]
            if RUNTIME_DEBUG:
                print(
                    f"[APPLY id={vm.vehicle.id}] "
                    f"throttle={control.throttle:.3f} "
                    f"brake={control.brake:.3f} steer={control.steer:.3f}")
            self.vehicle_manager_list[i].vehicle.apply_control(control)

        return control_list

    def begin_gfs_event(self, snapshot, threshold, normalized_output,
                        trigger_ttc, source, start_time):
        """Create or refresh the shared platoon-level GFS event context."""

        self.gfs_event_counter += 1
        event_id = f"gfs_event_{self.gfs_event_counter}"
        self.gfs_event_context = {
            'active': True,
            'event_id': event_id,
            'threshold': threshold,
            'normalized_output': normalized_output,
            'trigger_ttc': trigger_ttc,
            'source': source,
            'start_time': start_time,
            'end_time': start_time + self.gfs_event_duration,
            'snapshot': snapshot,
            'update_seq': 0,
            'last_update_time': start_time,
            'last_threshold': None,
            'threshold_delta': 0.0,
            'refresh_source': source,
            'rolling_frozen': False,
        }
        if snapshot is not None:
            snapshot.event_id = event_id
            snapshot.output_threshold = threshold
        return self.gfs_event_context

    def should_refresh_gfs_event(self, current_time, refresh_period):
        """Return whether the active GFS event is due for a rolling update."""

        context = self.get_gfs_event_context(current_time)
        if not context.get('active', False):
            return False
        last_update_time = context.get('last_update_time', None)
        if last_update_time is None:
            return True
        return current_time - last_update_time >= max(refresh_period, 1e-6)

    def refresh_gfs_event(self, snapshot, threshold, normalized_output,
                          trigger_ttc, source, update_time):
        """Refresh an active GFS context without creating a new event id."""

        context = self.get_gfs_event_context(update_time)
        if not context.get('active', False):
            return self.begin_gfs_event(
                snapshot=snapshot,
                threshold=threshold,
                normalized_output=normalized_output,
                trigger_ttc=trigger_ttc,
                source=source,
                start_time=update_time)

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
            'last_update_time': update_time,
            'last_threshold': previous_threshold,
            'threshold_delta': threshold_delta,
            'refresh_source': source,
        })
        if snapshot is not None:
            snapshot.event_id = context.get('event_id', None)
            snapshot.output_threshold = threshold
        return context

    def clear_gfs_event(self):
        """Release the shared GFS event context."""

        self.gfs_event_context = {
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

    def get_gfs_event_context(self, current_time=None):
        """Return the active GFS event context, clearing expired events."""

        context = self.gfs_event_context
        if not context.get('active', False):
            return context
        end_time = context.get('end_time', None)
        if current_time is not None and end_time is not None and \
                current_time >= end_time:
            self.clear_gfs_event()
        return self.gfs_event_context

    def evaluate(self):
        """
        Used to save all members' statistics.

        Returns
        -------
        figure : matplotlib.figure
            The figure drawing performance curve passed back to save to
            the disk.

        perform_txt : str
            The string that contains all evaluation results to print out.
        """

        velocity_list = []
        acceleration_list = []
        time_gap_list = []
        distance_gap_list = []

        perform_txt = ''

        for i in range(len(self.vehicle_manager_list)):
            vm = self.vehicle_manager_list[i]
            debug_helper = vm.agent.debug_helper

            # we need to filter out the first 100 data points
            # since the vehicles spawn at the beginning have
            # no velocity and thus make the time gap close to infinite

            velocity_list += debug_helper.speed_list
            acceleration_list += debug_helper.acc_list
            time_gap_list += debug_helper.time_gap_list
            distance_gap_list += debug_helper.dist_gap_list

            time_gap_list_tmp = \
                np.array(debug_helper.time_gap_list)
            time_gap_list_tmp = \
                time_gap_list_tmp[time_gap_list_tmp < 100]
            distance_gap_list_tmp = \
                np.array(debug_helper.dist_gap_list)
            distance_gap_list_tmp = \
                distance_gap_list_tmp[distance_gap_list_tmp < 100]

            perform_txt += '\n Platoon member ID:%d, Actor ID:%d : \n' % (
                i, vm.vehicle.id)
            perform_txt += 'Time gap mean: %f, std: %f \n' % (
                np.mean(time_gap_list_tmp), np.std(time_gap_list_tmp))
            perform_txt += 'Distance gap mean: %f, std: %f \n' % (
                np.mean(distance_gap_list_tmp), np.std(distance_gap_list_tmp))

        figure = plt.figure()

        plt.subplot(411)
        open_plt.draw_velocity_profile_single_plot(velocity_list)

        plt.subplot(412)
        open_plt.draw_acceleration_profile_single_plot(acceleration_list)

        plt.subplot(413)
        open_plt.draw_time_gap_profile_singel_plot(time_gap_list)

        plt.subplot(414)
        open_plt.draw_dist_gap_profile_singel_plot(distance_gap_list)

        label = []
        for i in range(1, len(velocity_list) + 1):
            label.append('Leading Vehicle, id: %d' %
                         int(i - 1) if i == 1 else 'Platoon member, id: %d' %
                         int(i - 1))

        figure.legend(label, loc='upper right')

        return figure, perform_txt

    def destroy(self):
        """
        Destroy platoon vehicles actors inside simulation world.
        """
        for vm in self.vehicle_manager_list:
            vm.destroy()
