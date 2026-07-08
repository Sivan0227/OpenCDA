# -*- coding: utf-8 -*-
"""
PID Control Class
"""

# Copyright (c) # Copyright (c) 2018-2020 CVC.
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.


from collections import deque

import math
import os
import numpy as np

import carla

RUNTIME_DEBUG = os.environ.get(
    "OPENCDA_RUNTIME_DEBUG", "").lower() in {"1", "true", "yes", "on"}


class Controller:
    """
    PID Controller implementation.

    Parameters
    ----------
    args : dict
        The configuration dictionary parsed from yaml file.

    Attributes
    ----------
    _lon_ebuffer : deque
        A deque buffer that stores longitudinal control errors.

    _lat_ebuffer : deque
        A deque buffer that stores latitudinal control errors.

    current_transform : carla.transform
        Current ego vehicle transformation in CARLA world.

    current_speed : float
        Current ego vehicle speed.

    past_steering : float
        Sterring angle from previous control step.

    """

    def __init__(self, args):

        # longitudinal related
        self.max_brake = args['max_brake']
        self.max_throttle = args['max_throttle']
        self.max_dece = args.get('max_dece', 9)  # max deceleration in m/s^2

        self._lon_k_p = args['lon']['k_p']
        self._lon_k_d = args['lon']['k_d']
        self._lon_k_i = args['lon']['k_i']

        self._lon_ebuffer = deque(maxlen=10)

        # lateral related
        self.max_steering = args['max_steering']

        self._lat_k_p = args['lat']['k_p']
        self._lat_k_d = args['lat']['k_d']
        self._lat_k_i = args['lat']['k_i']

        self._lat_ebuffer = deque(maxlen=10)

        # simulation time-step
        self.dt = args['dt']

        # current speed and localization retrieved from sensing layer
        self.current_transform = None
        self.current_speed = 0.
        self.previous_speed = None
        self.current_acc = 0.
        self.previous_brake = 0.
        self.brake_apply_rate = args.get('brake_apply_rate', 0.08)
        self.brake_release_rate = args.get('brake_release_rate', 0.20)
        # emergency brake smoothing: rate-limit brake release in low-speed emergency decel
        self.emergency_brake_smooth = True
        self.brake_smooth_speed_threshold = args.get('brake_smooth_speed_threshold', 90.0)  # km/h (= 10 m/s)
        self.brake_smooth_exit_speed = args.get('brake_smooth_exit_speed', 1.0)  # km/h (≈ 0.3 m/s)
        self.brake_smooth_rate_per_sec = args.get('brake_smooth_rate_per_sec', 0.10)  # brake units/s
        self.stop_brake_time_horizon = args.get(
            'stop_brake_time_horizon', 0.35)  # seconds to settle into a stop
        self.stop_brake_min = args.get(
            'stop_brake_min', 0.001)  # holding brake near standstill
        # past steering
        self.past_steering = 0.

        self.dynamic = args['dynamic']

    def dynamic_pid(self):
        """
        Compute kp, kd, ki based on current speed.
        """
        pass

    def update_info(self, ego_pos, ego_spd):
        """
        Update ego position and speed to controller.

        Parameters
        ----------
        ego_pos : carla.location
            Position of the ego vehicle.

        ego_spd : float
            Speed of the ego vehicle

        Returns
        -------

        """

        if self.previous_speed is None:
            self.current_acc = 0.
        else:
            self.current_acc = (
                ego_spd / 3.6 - self.previous_speed / 3.6) / self.dt
        self.previous_speed = ego_spd

        self.current_transform = ego_pos
        self.current_speed = ego_spd
        if self.dynamic:
            self.dynamic_pid()

    def lon_run_step(self, target_speed):
        """

        Parameters
        ----------
        target_speed : float
            Target speed of the ego vehicle.

        Returns
        -------
        acceleration : float
            Desired acceleration value for the current step
            to achieve target sped.

        """
        error =( target_speed - self.current_speed)/4
        self._lat_ebuffer.append(error)

        if len(self._lat_ebuffer) >= 2:
            _de = (self._lat_ebuffer[-1] - self._lat_ebuffer[-2]) / self.dt
            _ie = sum(self._lat_ebuffer) * self.dt
        else:
            _de = 0.0
            _ie = 0.0
        # print(error,(self._lat_k_p * error) +
        #                (self._lat_k_d * _de) +
        #                (self._lat_k_i * _ie))
        return np.clip((self._lat_k_p * error) +
                       (self._lat_k_d * _de) +
                       (self._lat_k_i * _ie),
                       -1.0, 1.0)

    def lat_run_step(self, target_location):
        """
        Generate the throttle command based on current speed and target speed

        Parameters
        ----------
        target_location : carla.location
            Target location.

        Returns
        -------
        current_steering : float
        Desired steering angle value for the current step to
        achieve target location.

        """
        v_begin = self.current_transform.location
        v_end = v_begin + carla.Location(
            x=math.cos(
                math.radians(
                    self.current_transform.rotation.yaw)), y=math.sin(
                math.radians(
                    self.current_transform.rotation.yaw)))
        v_vec = np.array([v_end.x - v_begin.x, v_end.y - v_begin.y, 0.0])
        w_vec = np.array([target_location.x -
                          v_begin.x, target_location.y -
                          v_begin.y, 0.0])
        _dot = math.acos(np.clip(np.dot(
            w_vec, v_vec) / (np.linalg.norm(w_vec) * np.linalg.norm(v_vec)),
                                 -1.0, 1.0))
        _cross = np.cross(v_vec, w_vec)

        if _cross[2] < 0:
            _dot *= -1.0

        self._lon_ebuffer.append(_dot/3.6)
        if len(self._lon_ebuffer) >= 2:
            _de = (self._lon_ebuffer[-1] - self._lon_ebuffer[-2]) / self.dt
            _ie = sum(self._lon_ebuffer) * self.dt
        else:
            _de = 0.0
            _ie = 0.0

        return np.clip((self._lat_k_p * _dot) + (self._lat_k_d *
                       _de) + (self._lat_k_i * _ie), -1.0, 1.0)

    def _limited_brake(self, requested_brake, slow_release=False):
        """
        Limit braking based on the measured deceleration from the last tick.
        """
        requested_brake = min(max(requested_brake, 0.0), self.max_brake)
        brake_delta = requested_brake - self.previous_brake
        if brake_delta > self.brake_apply_rate:
            requested_brake = self.previous_brake + self.brake_apply_rate

        self.previous_brake = requested_brake
        return requested_brake

    def _apply_longitudinal_control(self, control, acceleration):
        """
        Convert PID acceleration command to throttle/brake with decel limiting.
        """
        if acceleration >= 0.0:
            control.throttle = min(acceleration, self.max_throttle)
            control.brake = 0.0
            self.previous_brake = 0.0
        else:
            control.throttle = 0.0
            control.brake = self._limited_brake(abs(acceleration))

    def run_step(self, target_speed, waypoint):
        """
        Execute one step of control invoking both lateral and longitudinal
        PID controllers to reach a target waypoint at a given target_speed.

        Parameters
        ----------
        target_speed : float
            Target speed of the ego vehicle.

        waypoint : carla.loaction
            Target location.

        Returns
        -------
        control : carla.VehicleControl
            Desired vehicle control command for the current step.

        """
        # control class for carla vehicle
        control = carla.VehicleControl()
        raw_target_speed = target_speed


        zero_target_requested = target_speed == 0
        if not zero_target_requested:
            # Clamp target_speed so deceleration never exceeds max_dece
            min_allowed_speed = max(
                0, self.current_speed - self.max_dece * self.dt * 3.6)
            target_speed = max(target_speed, min_allowed_speed)

        if zero_target_requested:
            current_steering = 0.0 if waypoint is None else \
                self.lat_run_step(waypoint)
            control.throttle = 0.0
            if self.current_speed <= 0.0:
                control.brake = 0.0
                self.previous_brake = 0.0
            elif self.current_speed <= self.brake_smooth_exit_speed:
                # vehicle nearly stopped: slowly release to a small holding brake
                control.brake = self._limited_brake(
                    self.stop_brake_min, slow_release=True)
            else:
                speed_ms = self.current_speed / 3.6
                desired_stop_dece = min(
                    self.max_dece,
                    speed_ms / max(self.stop_brake_time_horizon, self.dt))
                requested_brake = max(
                    self.stop_brake_min,
                    desired_stop_dece / max(self.max_dece, 1e-6) *
                    self.max_brake)
                control.brake = self._limited_brake(
                    min(requested_brake, self.max_brake))
            control.hand_brake = False
            if RUNTIME_DEBUG:
                print(
                    f"[PID] spd={self.current_speed:.2f} raw_target={raw_target_speed:.2f} "
                    f"clamped_target={target_speed:.2f} zero_target=True "
                    f"brake={control.brake:.3f} throttle={control.throttle:.3f}")
            if current_steering > self.past_steering + 0.2:
                current_steering = self.past_steering + 0.2
            elif current_steering < self.past_steering - 0.2:
                current_steering = self.past_steering - 0.2
            if current_steering >= 0:
                control.steer = min(self.max_steering, current_steering)
            else:
                control.steer = max(-self.max_steering, current_steering)
            control.manual_gear_shift = False
            self.past_steering = control.steer
            return control

        acceleration = self.lon_run_step(target_speed)
        current_steering = 0.0 if waypoint is None else \
            self.lat_run_step(waypoint)
        self._apply_longitudinal_control(control, acceleration)
        if RUNTIME_DEBUG:
            print(
                f"[PID] spd={self.current_speed:.2f} raw_target={raw_target_speed:.2f} "
                f"clamped_target={target_speed:.2f} zero_target=False "
                f"accel_cmd={acceleration:.3f} brake={control.brake:.3f} "
                f"throttle={control.throttle:.3f}")
        # print("break----->",)
        # print(self.current_speed,"acc =",acceleration,"break=",control.brake)
        # Steering regulation: changes cannot happen abruptly, can't steer too
        # much.
        if current_steering > self.past_steering + 0.2:
            current_steering = self.past_steering + 0.2
        elif current_steering < self.past_steering - 0.2:
            current_steering = self.past_steering - 0.2

        if current_steering >= 0:
            steering = min(self.max_steering, current_steering)
        else:
            steering = max(-self.max_steering, current_steering)

        control.steer = steering
        control.hand_brake = False
        control.manual_gear_shift = False
        self.past_steering = steering
        return control
