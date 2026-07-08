# -*- coding: utf-8 -*-
""" This module is used to check collision possibility """

# Author: Runsheng Xu <rxx3386@ucla.edu>
# License: TDG-Attribution-NonCommercial-NoDistrib
import math

import carla
import numpy as np

from opencda.core.common.misc import cal_distance_angle, draw_trajetory_points
from opencda.core.plan.spline import Spline2D


class CollisionChecker:
    """
    The default collision checker module.

    Parameters
    ----------
    time_ahead : float
        how many seconds we look ahead in advance for collision check.
    circle_radius : float
        The radius of the collision checking circle.
    circle_offsets : float
        The offset between collision checking circle and the trajectory point.
    """

    def __init__(self, time_ahead=1.2, circle_radius=1.0, circle_offsets=None):

        self.time_ahead = time_ahead
        self._circle_offsets = [-1.0,
                                0,
                                1.0] \
            if circle_offsets is None else circle_offsets
        self._circle_offsets_array = np.array(self._circle_offsets)
        self._circle_radius = circle_radius

    def is_in_range(
            self,
            ego_pos,
            target_vehicle,
            candidate_vehicle,
            carla_map):
        """
        Check whether there is a obstacle vehicle between target_vehicle
        and ego_vehicle during back_joining.

        Parameters
        ----------
        carla_map : carla.map
            Carla map  of the current simulation world.

        ego_pos : carla.transform
            Ego vehicle position.

        target_vehicle : carla.vehicle
            The target vehicle that ego vehicle trying to catch up with.

        candidate_vehicle : carla.vehicle
            The possible obstacle vehicle blocking the ego vehicle
            and target vehicle.

        Returns
        -------
        detection result : boolean
        Indicator of whether the target vehicle is in range.
        """
        ego_loc = ego_pos.location
        target_loc = target_vehicle.get_location()
        candidate_loc = candidate_vehicle.get_location()

        # set the checking rectangle
        min_x, max_x = min(
            ego_loc.x, target_loc.x), max(
            ego_loc.x, target_loc.x)
        min_y, max_y = min(
            ego_loc.y, target_loc.y), max(
            ego_loc.y, target_loc.y)

        # give a small buffer of 2 meters
        if candidate_loc.x <= min_x - 2 or candidate_loc.x >= max_x + 2 or \
                candidate_loc.y <= min_y - 2 or candidate_loc.y >= max_y + 2:
            return False

        candidate_wpt = carla_map.get_waypoint(candidate_loc)
        target_wpt = carla_map.get_waypoint(target_loc)

        # if the candidate vehicle is right behind the target vehicle, then it
        # is blocking
        if target_wpt.lane_id == candidate_wpt.lane_id:
            return True

        # in case they are in the same lane but section id is different which
        # changes their id
        if target_wpt.section_id == candidate_wpt.section_id:
            return False

        # check the angle
        distance, angle = cal_distance_angle(
            target_wpt.transform.location, candidate_wpt.transform.location,
            candidate_wpt.transform.rotation.yaw)

        return True if angle <= 3 else False

    def adjacent_lane_collision_check(
            self, ego_loc, target_wpt, overtake, carla_map, world):
        """
        Generate a straight line in the adjacent lane for collision detection
        during overtake/lane change.

        Args:
            -ego_loc (carla.Location): Ego Location.
            -target_wpt (carla.Waypoint): the check point in the adjacent
             at a far distance.
            -overtake (bool): indicate whether this is an overtake or normal
             lane change behavior.
            -world (carla.World): CARLA Simulation world,
             used to draw debug lines.

        Returns:
            -rx (list): the x coordinates of the collision check line in
             the adjacent lane
            -ry (list): the y coordinates of the collision check line in
             the adjacent lane
            -ryaw (list): the yaw angle of the the collision check line in
             the adjacent lane
        """
        # we first need to consider the vehicle on the other lane in front
        if overtake:
            target_wpt_next = target_wpt.next(6)[0]
        else:
            target_wpt_next = target_wpt

        # Next we consider the vehicle behind us
        diff_x = target_wpt_next.transform.location.x - ego_loc.x
        diff_y = target_wpt_next.transform.location.y - ego_loc.y
        diff_s = np.hypot(diff_x, diff_y) + 3

        target_wpt_previous = target_wpt.previous(diff_s)
        while len(target_wpt_previous) == 0:
            diff_s -= 2
            target_wpt_previous = target_wpt.previous(diff_s)

        target_wpt_previous = target_wpt_previous[0]
        target_wpt_middle = target_wpt_previous.next(diff_s/2)[0]

        x, y = [target_wpt_next.transform.location.x,
                target_wpt_middle.transform.location.x,
                target_wpt_previous.transform.location.x], \
               [target_wpt_next.transform.location.y,
                target_wpt_middle.transform.location.y,
                target_wpt_previous.transform.location.y]
        ds = 0.1

        sp = Spline2D(x, y)
        s = np.arange(sp.s[0], sp.s[-1], ds)

        # calculate interpolation points
        rx_array, ry_array, ryaw_array, _ = sp.calc_many(s)
        rx = rx_array.tolist()
        ry = ry_array.tolist()
        ryaw = ryaw_array.tolist()

        # draw yellow line for overtaking, white line for lane change
        # draw_trajetory_points(
        #     world,
        #     [carla.Transform(carla.Location(ix, iy, 0))
        #      for ix, iy in zip(rx, ry)],
        #     color=carla.Color(
        #         255, 255, 0) if overtake else carla.Color(
        #         255, 255, 255), size=0.05, lt=0.2)

        return rx, ry, ryaw

    def collision_circle_check(
            self,
            path_x,
            path_y,
            path_yaw,
            obstacle_vehicle,
            speed,
            carla_map,
            adjacent_check=False,
            obstacle_vehicle_loc=None,
            obstacle_vehicle_yaw=None,
            obstacle_bounding_box=None,
            path_collision_cache=None):
        """
        Use circled collision check to see whether potential hazard on
        the forwarding path.

        Args:
            -adjacent_check (boolean): Indicator of whether do adjacent check.
             Note: always give full path for adjacent lane check.
            -speed (float): ego vehicle speed in m/s.
            -path_yaw (float): a list of yaw angles
            -path_x (list): a list of x coordinates
            -path_y (list): a list of y coordinates
            -obstacle_vehicle (carla.vehicle): potention hazard vehicle
             on the way
        Returns:
            -collision_free (boolean): Flag indicate whether the
             current range is collision free.
        """
        collision_free = True
        if path_collision_cache is None:
            path_collision_cache = self.build_path_collision_cache(
                path_x, path_y, path_yaw, speed, adjacent_check)
        if path_collision_cache is None:
            return collision_free

        obstacle_vehicle_loc = obstacle_vehicle_loc \
            if obstacle_vehicle_loc is not None else \
            obstacle_vehicle.get_location()
        if obstacle_vehicle_yaw is None:
            obstacle_vehicle_yaw = \
                carla_map.get_waypoint(
                    obstacle_vehicle_loc).transform.rotation.yaw
        bounding_box = obstacle_bounding_box \
            if obstacle_bounding_box is not None else \
            obstacle_vehicle.bounding_box

        corrected_extent_x = bounding_box.extent.x * \
            math.cos(math.radians(obstacle_vehicle_yaw))
        corrected_extent_y = bounding_box.extent.y * \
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
        circle_locations, circle_min, circle_max = path_collision_cache
        obstacle_min = obstacle_vehicle_bbx_array.min(axis=0)
        obstacle_max = obstacle_vehicle_bbx_array.max(axis=0)
        if obstacle_max[0] < circle_min[0] or \
                obstacle_min[0] > circle_max[0] or \
                obstacle_max[1] < circle_min[1] or \
                obstacle_min[1] > circle_max[1]:
            return collision_free

        # compute whether the distance between the vehicle corners and
        # trajectory circles is within the collision radius.
        deltas = obstacle_vehicle_bbx_array[:, None, :] - \
            circle_locations[None, :, :]
        collision_dists_sq = np.einsum('ijk,ijk->ij', deltas, deltas)
        collision_free = collision_free and not np.any(
            collision_dists_sq < self._circle_radius ** 2)

        return collision_free

    def build_path_collision_cache(
            self, path_x, path_y, path_yaw, speed, adjacent_check=False):
        """
        Precompute trajectory collision circles shared by all obstacles.
        """
        distance_check = min(max(int(self.time_ahead * speed / 0.1), 90),
                             len(path_x)) \
            if not adjacent_check else len(path_x)
        sample_indices = np.arange(0, distance_check, 10, dtype=int)
        if sample_indices.size == 0:
            return None

        path_x_sample = np.asarray(path_x)[sample_indices]
        path_y_sample = np.asarray(path_y)[sample_indices]
        path_yaw_sample = np.asarray(path_yaw)[sample_indices]
        cos_yaw = np.cos(path_yaw_sample)
        sin_yaw = np.sin(path_yaw_sample)

        circle_x = path_x_sample[:, None] + \
            cos_yaw[:, None] * self._circle_offsets_array[None, :]
        circle_y = path_y_sample[:, None] + \
            sin_yaw[:, None] * self._circle_offsets_array[None, :]
        circle_locations = np.column_stack(
            (circle_x.reshape(-1), circle_y.reshape(-1)))
        circle_min = circle_locations.min(axis=0) - self._circle_radius
        circle_max = circle_locations.max(axis=0) + self._circle_radius
        return circle_locations, circle_min, circle_max
