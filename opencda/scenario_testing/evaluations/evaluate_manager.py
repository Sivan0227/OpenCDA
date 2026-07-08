# -*- coding: utf-8 -*-
"""
Evaluation manager.
"""

# Author: Runsheng Xu <rxx3386@ucla.edu>
# License: TDG-Attribution-NonCommercial-NoDistrib

import os
import csv
from datetime import datetime
from opencda.scenario_testing.evaluations.utils import lprint
import matplotlib.pyplot as plt
import math
import numpy as np
from opencda.core.application.platooning.fsm import FSM

class EvaluationManager(object):
    """
    Evaluation manager to manage the analysis of the
    results for different modules.

    Parameters
    ----------
    cav_world : opencda object
        The CavWorld object that contains all CAVs' information.

    script_name : str
        The current scenario testing name. E.g, single_town06_carla

    current_time : str
        Current timestamp, used to name the output folder.

    Attributes
    ----------
    eval_save_path : str
        The final output folder name.

    """

    def __init__(self, cav_world, script_name, current_time):
        self.cav_world = cav_world

        current_path = os.path.dirname(os.path.realpath(__file__))

        self.eval_save_path = os.path.abspath(os.path.join(
            current_path, '../../../evaluation_outputs',
            script_name + '_' + current_time))
        self._ensure_eval_dir()

    def _ensure_eval_dir(self):
        """Create the evaluation output folder before any file write."""

        os.makedirs(self.eval_save_path, exist_ok=True)

    def _save_figure(self, figure, figure_save_path, dpi):
        """Save a figure with normalized paths to avoid Windows path issues."""

        figure_save_path = os.path.abspath(figure_save_path)
        os.makedirs(os.path.dirname(figure_save_path), exist_ok=True)
        figure.savefig(figure_save_path, dpi=dpi)

    def save_trajectory_csv(self, veh_info, sumo_veh_info):
        """
        将 CAV（all_info）和 SUMO HDV（sumo_veh_info）的轨迹数据合并写入单个 CSV。

        CSV 列：vehicle_type, vehicle_id, frame, x, y, lane_id, road_id, spd, tgt_spd, status
        - vehicle_type: 'CAV' 或 'HDV'
        - vehicle_id  : CAV 用 carla_actor_id（整数），HDV 用 carla_actor_id（整数）
        - frame       : 数据帧序号（从 0 开始，对应采集时的第几帧）
        - spd/tgt_spd/status 仅 CAV 有值，HDV 填空字符串
        """
        csv_path = os.path.join(self.eval_save_path, 'trajectory.csv')
        self._ensure_eval_dir()
        fieldnames = ['vehicle_type', 'vehicle_id', 'frame', 'time',
                      'x', 'y', 'lane_id', 'road_id',
                      'spd', 'tgt_spd', 'brake', 'fsm', 'status',
                      'platoon_id', 'platoon_index',
                      'front_actor_id', 'front_status',
                      'lane_choice', 'used_lane_id',
                      'left_block', 'right_block', 'informed',
                      'debug_reason', 'debug_dece_needed',
                      'debug_status_before', 'debug_status_after',
                      'debug_front_actor_id', 'debug_front_status',
                      'debug_selected_lane_id', 'debug_finish_ref_lane',
                      'debug_ego_lane_id', 'debug_ego_yaw',
                      'debug_lane_change_time',
                      'debug_waiting_order_hold',
                      'debug_selected_front_actor_id',
                      'debug_selected_front_speed',
                      'debug_selected_front_gap',
                      'debug_selected_front_lane_id',
                      'debug_selected_front_is_platoon',
                      'debug_selected_front_source',
                      'debug_selected_front_exclude_platoon',
                      'debug_hazard_actor_id',
                       'debug_hazard_speed',
                       'debug_hazard_gap',
                       'debug_hazard_lane_id',
                       'debug_hazard_is_platoon',
                       'debug_hazard_source',
                       'debug_emergency_branch',
                       'debug_emergency_obstacle_x',
                       'debug_emergency_obstacle_y',
                       'debug_emergency_obstacle_speed',
                       'debug_emergency_expected_dis',
                       'debug_emergency_acc_raw',
                       'debug_emergency_acc_final',
                       'debug_emergency_next_speed',
                       'debug_dynamic_hazard_source',
                       'debug_dynamic_hazard_x',
                       'debug_dynamic_hazard_gap',
                       'debug_dynamic_dece_needed',
                       'debug_gfs_event_id',
                       'debug_gfs_event_active',
                       'debug_gfs_threshold',
                       'debug_gfs_normalized_output',
                       'debug_gfs_trigger_ttc',
                       'debug_gfs_event_source',
                       'debug_gfs_r_lon',
                       'debug_gfs_h_risk',
                       'debug_gfs_c_lon',
                       'debug_gfs_c_space',
                       'debug_gfs_g_cap',
                       'debug_gfs_rule_set_id',
                       'debug_gfs_rule_activations_json',
                       'debug_gfs_rule_contributions_json',
                       'debug_gfs_cost_active',
                       'debug_gfs_single_start_time']
        with open(csv_path, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()

            # CAV 行
            for idx, info in enumerate(veh_info):
                n_frames = len(info.get('x', []))
                actor_id = info['carla_actor_id'][0] if info.get('carla_actor_id') else idx
                for frame in range(n_frames):
                    writer.writerow({
                        'vehicle_type': 'CAV',
                        'vehicle_id':   actor_id,
                        'frame':        frame,
                        'time':         info['time'][frame] if info.get('time') else frame,
                        'x':            info['x'][frame],
                        'y':            info['y'][frame],
                        'lane_id':      info['lane_id'][frame] if info.get('lane_id') else '',
                        'road_id':      info['road_id'][frame] if info.get('road_id') else '',
                        'spd':          info['spd'][frame],
                        'tgt_spd':      info['tgt_spd'][frame],
                        'brake':        info['brake'][frame] if info.get('brake') else '',
                        'fsm':          info['fsm'][frame] if info.get('fsm') else '',
                        'status':       info['status'][frame].name if info.get('status') else '',
                        'platoon_id':   info['platoon_id'][frame] if info.get('platoon_id') else '',
                        'platoon_index': info['platoon_index'][frame] if info.get('platoon_index') else '',
                        'front_actor_id': info['front_actor_id'][frame] if info.get('front_actor_id') else '',
                        'front_status': info['front_status'][frame] if info.get('front_status') else '',
                        'lane_choice':  info['lane_choice'][frame] if info.get('lane_choice') else '',
                        'used_lane_id': info['used_lane_id'][frame] if info.get('used_lane_id') else '',
                        'left_block':   info['left_block'][frame] if info.get('left_block') else '',
                        'right_block':  info['right_block'][frame] if info.get('right_block') else '',
                        'informed':     info['informed'][frame] if info.get('informed') else '',
                        'debug_reason': info['debug_reason'][frame] if info.get('debug_reason') else '',
                        'debug_dece_needed': info['debug_dece_needed'][frame] if info.get('debug_dece_needed') else '',
                        'debug_status_before': info['debug_status_before'][frame] if info.get('debug_status_before') else '',
                        'debug_status_after': info['debug_status_after'][frame] if info.get('debug_status_after') else '',
                        'debug_front_actor_id': info['debug_front_actor_id'][frame] if info.get('debug_front_actor_id') else '',
                        'debug_front_status': info['debug_front_status'][frame] if info.get('debug_front_status') else '',
                        'debug_selected_lane_id': info['debug_selected_lane_id'][frame] if info.get('debug_selected_lane_id') else '',
                        'debug_finish_ref_lane': info['debug_finish_ref_lane'][frame] if info.get('debug_finish_ref_lane') else '',
                        'debug_ego_lane_id': info['debug_ego_lane_id'][frame] if info.get('debug_ego_lane_id') else '',
                        'debug_ego_yaw': info['debug_ego_yaw'][frame] if info.get('debug_ego_yaw') else '',
                        'debug_lane_change_time': info['debug_lane_change_time'][frame] if info.get('debug_lane_change_time') else '',
                        'debug_waiting_order_hold': info['debug_waiting_order_hold'][frame] if info.get('debug_waiting_order_hold') else '',
                        'debug_selected_front_actor_id': info['debug_selected_front_actor_id'][frame] if info.get('debug_selected_front_actor_id') else '',
                        'debug_selected_front_speed': info['debug_selected_front_speed'][frame] if info.get('debug_selected_front_speed') else '',
                        'debug_selected_front_gap': info['debug_selected_front_gap'][frame] if info.get('debug_selected_front_gap') else '',
                        'debug_selected_front_lane_id': info['debug_selected_front_lane_id'][frame] if info.get('debug_selected_front_lane_id') else '',
                        'debug_selected_front_is_platoon': info['debug_selected_front_is_platoon'][frame] if info.get('debug_selected_front_is_platoon') else '',
                        'debug_selected_front_source': info['debug_selected_front_source'][frame] if info.get('debug_selected_front_source') else '',
                        'debug_selected_front_exclude_platoon': info['debug_selected_front_exclude_platoon'][frame] if info.get('debug_selected_front_exclude_platoon') else '',
                        'debug_hazard_actor_id': info['debug_hazard_actor_id'][frame] if info.get('debug_hazard_actor_id') else '',
                        'debug_hazard_speed': info['debug_hazard_speed'][frame] if info.get('debug_hazard_speed') else '',
                        'debug_hazard_gap': info['debug_hazard_gap'][frame] if info.get('debug_hazard_gap') else '',
                        'debug_hazard_lane_id': info['debug_hazard_lane_id'][frame] if info.get('debug_hazard_lane_id') else '',
                        'debug_hazard_is_platoon': info['debug_hazard_is_platoon'][frame] if info.get('debug_hazard_is_platoon') else '',
                        'debug_hazard_source': info['debug_hazard_source'][frame] if info.get('debug_hazard_source') else '',
                        'debug_emergency_branch': info['debug_emergency_branch'][frame] if info.get('debug_emergency_branch') else '',
                        'debug_emergency_obstacle_x': info['debug_emergency_obstacle_x'][frame] if info.get('debug_emergency_obstacle_x') else '',
                        'debug_emergency_obstacle_y': info['debug_emergency_obstacle_y'][frame] if info.get('debug_emergency_obstacle_y') else '',
                        'debug_emergency_obstacle_speed': info['debug_emergency_obstacle_speed'][frame] if info.get('debug_emergency_obstacle_speed') else '',
                        'debug_emergency_expected_dis': info['debug_emergency_expected_dis'][frame] if info.get('debug_emergency_expected_dis') else '',
                        'debug_emergency_acc_raw': info['debug_emergency_acc_raw'][frame] if info.get('debug_emergency_acc_raw') else '',
                        'debug_emergency_acc_final': info['debug_emergency_acc_final'][frame] if info.get('debug_emergency_acc_final') else '',
                        'debug_emergency_next_speed': info['debug_emergency_next_speed'][frame] if info.get('debug_emergency_next_speed') else '',
                        'debug_dynamic_hazard_source': info['debug_dynamic_hazard_source'][frame] if info.get('debug_dynamic_hazard_source') else '',
                        'debug_dynamic_hazard_x': info['debug_dynamic_hazard_x'][frame] if info.get('debug_dynamic_hazard_x') else '',
                        'debug_dynamic_hazard_gap': info['debug_dynamic_hazard_gap'][frame] if info.get('debug_dynamic_hazard_gap') else '',
                        'debug_dynamic_dece_needed': info['debug_dynamic_dece_needed'][frame] if info.get('debug_dynamic_dece_needed') else '',
                        'debug_gfs_event_id': info['debug_gfs_event_id'][frame] if info.get('debug_gfs_event_id') else '',
                        'debug_gfs_event_active': info['debug_gfs_event_active'][frame] if info.get('debug_gfs_event_active') else '',
                        'debug_gfs_threshold': info['debug_gfs_threshold'][frame] if info.get('debug_gfs_threshold') else '',
                        'debug_gfs_normalized_output': info['debug_gfs_normalized_output'][frame] if info.get('debug_gfs_normalized_output') else '',
                        'debug_gfs_trigger_ttc': info['debug_gfs_trigger_ttc'][frame] if info.get('debug_gfs_trigger_ttc') else '',
                        'debug_gfs_event_source': info['debug_gfs_event_source'][frame] if info.get('debug_gfs_event_source') else '',
                        'debug_gfs_r_lon': info['debug_gfs_r_lon'][frame] if info.get('debug_gfs_r_lon') else '',
                        'debug_gfs_h_risk': info['debug_gfs_h_risk'][frame] if info.get('debug_gfs_h_risk') else '',
                        'debug_gfs_c_lon': info['debug_gfs_c_lon'][frame] if info.get('debug_gfs_c_lon') else '',
                        'debug_gfs_c_space': info['debug_gfs_c_space'][frame] if info.get('debug_gfs_c_space') else '',
                        'debug_gfs_g_cap': info['debug_gfs_g_cap'][frame] if info.get('debug_gfs_g_cap') else '',
                        'debug_gfs_rule_set_id': info['debug_gfs_rule_set_id'][frame] if info.get('debug_gfs_rule_set_id') else '',
                        'debug_gfs_rule_activations_json': info['debug_gfs_rule_activations_json'][frame] if info.get('debug_gfs_rule_activations_json') else '',
                        'debug_gfs_rule_contributions_json': info['debug_gfs_rule_contributions_json'][frame] if info.get('debug_gfs_rule_contributions_json') else '',
                        'debug_gfs_cost_active': info['debug_gfs_cost_active'][frame] if info.get('debug_gfs_cost_active') else '',
                        'debug_gfs_single_start_time': info['debug_gfs_single_start_time'][frame] if info.get('debug_gfs_single_start_time') else '',
                    })

            # HDV 行（SUMO 车辆）
            for carla_actor_id, info in (sumo_veh_info or {}).items():
                n_frames = len(info.get('x', []))
                for frame in range(n_frames):
                    writer.writerow({
                        'vehicle_type': 'HDV',
                        'vehicle_id':   carla_actor_id,
                        'frame':        frame,
                        'time':         info['time'][frame] if info.get('time') else frame,
                        'x':            info['x'][frame],
                        'y':            info['y'][frame],
                        'lane_id':      info['lane_id'][frame] if info.get('lane_id') else '',
                        'road_id':      info['road_id'][frame] if info.get('road_id') else '',
                        'spd':          '',
                        'tgt_spd':      '',
                        'brake':        '',
                        'fsm':          '',
                        'status':       '',
                        'platoon_id':   '',
                        'platoon_index': '',
                        'front_actor_id': '',
                        'front_status': '',
                        'lane_choice': '',
                        'used_lane_id': '',
                        'left_block': '',
                        'right_block': '',
                        'informed': '',
                        'debug_reason': '',
                        'debug_dece_needed': '',
                        'debug_status_before': '',
                        'debug_status_after': '',
                        'debug_front_actor_id': '',
                        'debug_front_status': '',
                        'debug_selected_lane_id': '',
                        'debug_finish_ref_lane': '',
                        'debug_ego_lane_id': '',
                        'debug_ego_yaw': info['yaw'][frame] if info.get('yaw') else '',
                        'debug_lane_change_time': '',
                        'debug_waiting_order_hold': '',
                        'debug_selected_front_actor_id': '',
                        'debug_selected_front_speed': '',
                        'debug_selected_front_gap': '',
                        'debug_selected_front_lane_id': '',
                        'debug_selected_front_is_platoon': '',
                        'debug_selected_front_source': '',
                        'debug_selected_front_exclude_platoon': '',
                        'debug_hazard_actor_id': '',
                        'debug_hazard_speed': '',
                        'debug_hazard_gap': '',
                        'debug_hazard_lane_id': '',
                        'debug_hazard_is_platoon': '',
                        'debug_hazard_source': '',
                        'debug_dynamic_hazard_source': '',
                        'debug_dynamic_hazard_x': '',
                        'debug_dynamic_hazard_gap': '',
                        'debug_dynamic_dece_needed': '',
                        'debug_gfs_event_id': '',
                        'debug_gfs_event_active': '',
                        'debug_gfs_threshold': '',
                        'debug_gfs_normalized_output': '',
                        'debug_gfs_trigger_ttc': '',
                        'debug_gfs_event_source': '',
                        'debug_gfs_r_lon': '',
                        'debug_gfs_h_risk': '',
                        'debug_gfs_c_lon': '',
                        'debug_gfs_c_space': '',
                        'debug_gfs_g_cap': '',
                        'debug_gfs_rule_set_id': '',
                        'debug_gfs_rule_activations_json': '',
                        'debug_gfs_rule_contributions_json': '',
                        'debug_gfs_cost_active': '',
                        'debug_gfs_single_start_time': '',
                    })
        print(f'[EvalManager] Trajectory CSV saved → {csv_path}')

        return csv_path

    def evaluate(self, veh_info=None, sumo_veh_info=None):
        """
        Evaluate performance of all modules by plotting and writing the
        statistics into the log file.
        """
        log_file = os.path.join(self.eval_save_path, 'log.txt')

        self.localization_eval(log_file)
        print('Localization Evaluation Done.')

        self.kinematics_eval(log_file)
        print('Kinematics Evaluation Done.')

        self.platooning_eval(log_file)
        print('Platooning Evaluation Done.')

        if veh_info is not None:
            csv_path = self.save_trajectory_csv(veh_info, sumo_veh_info)
            self.plot_cav_profiles(csv_path)

        # self.sivan_eval(log_file,veh_info)
        # self.pid_eval(log_file,veh_info)

    def kinematics_eval(self, log_file):
        """
        vehicle kinematics related evaluation.

        Args:
            -log_file (File): The log file to write the data.

        """
        lprint(log_file, "***********Kinematics Module***********")
        for vid, vm in self.cav_world.get_vehicle_managers().items():
            actor_id = vm.vehicle.id
            lprint(log_file, 'Actor ID: %d' % actor_id)

            loc_debug_helper = vm.agent.debug_helper
            figure, perform_txt = loc_debug_helper.evaluate()

            # save plotting
            figure_save_path = os.path.join(
                self.eval_save_path,
                '%d_kinematics_plotting.png' %
                actor_id)
            self._save_figure(figure, figure_save_path, dpi=100)

            lprint(log_file, perform_txt)

    def localization_eval(self, log_file):
        """
        Localization module evaluation.

        Args:
            -log_file (File): The log file to write the data.
        """
        lprint(log_file, "***********Localization Module***********")
        for vid, vm in self.cav_world.get_vehicle_managers().items():
            actor_id = vm.vehicle.id
            lprint(log_file, 'Actor ID: %d' % actor_id)

            loc_debug_helper = vm.localizer.debug_helper
            figure, perform_txt = loc_debug_helper.evaluate()

            # save plotting
            figure_save_path = os.path.join(
                self.eval_save_path,
                '%d_localization_plotting.png' %
                actor_id)
            self._save_figure(figure, figure_save_path, dpi=100)

            # save log txt
            lprint(log_file, perform_txt)

    def platooning_eval(self, log_file):
        """
        Platooning evaluation.

        Args:
            -log_file (File): The log file to write the data.

        """
        lprint(log_file, "***********Platooning Analysis***********")

        for pmid, pm in self.cav_world.get_platoon_dict().items():
            lprint(log_file, 'Platoon ID: %s' % pmid)
            figure, perform_txt = pm.evaluate()

            # save plotting
            figure_save_path = os.path.join(
                self.eval_save_path,
                '%s_platoon_plotting.png' %
                pmid)
            self._save_figure(figure, figure_save_path, dpi=100)

            # save log txt
            lprint(log_file, perform_txt)
    
    def pid_eval(self,log_file,veh_info):
        t =  [i*0.1  for i in range((len(veh_info[0]['x'])))]
        fig,axes = plt.subplots(1,1,figsize=(9,6))
        for idx, veh in enumerate(veh_info):
            if idx == 0:
                axes.plot(t[:-1],veh["spd"][1:],label = "real")
                axes.plot(t[:-1],veh["tgt_spd"][:-1],label = "tgt")
        axes.legend()
        figure_save_path = os.path.join(
            self.eval_save_path,
            'pid_info.svg' )
        self._save_figure(fig, figure_save_path, dpi=2000)

    @staticmethod
    def _build_time_axis(veh):
        if veh.get('time'):
            return np.array(veh['time'], dtype=float)
        return np.arange(len(veh.get('x', [])), dtype=float) * 0.1

    @staticmethod
    def _build_time_ticks(all_times):
        if len(all_times) == 0:
            return np.array([0.0])
        start = math.floor(float(np.min(all_times)) * 10.0) / 10.0
        end = math.ceil(float(np.max(all_times)) * 10.0) / 10.0
        if end <= start:
            end = start + 0.1
        return np.round(np.arange(start, end + 0.05, 0.1), 1)

    @staticmethod
    def _fsm_to_numeric(fsm_values):
        numeric = []
        for value in fsm_values:
            if isinstance(value, FSM):
                numeric.append(value.value)
            elif isinstance(value, str) and value in FSM.__members__:
                numeric.append(FSM[value].value)
            else:
                numeric.append(np.nan)
        return numeric

    @staticmethod
    def _to_float(value):
        if value in (None, ''):
            return None
        try:
            return float(value)
        except (TypeError, ValueError):
            return None

    @staticmethod
    def _snap_small_value(value, epsilon):
        if value is None:
            return None
        return 0.0 if abs(value) <= epsilon else value

    def _load_cav_profiles_from_csv(self, trajectory_csv_path):
        cav_profiles = {}
        stop_speed_epsilon_ms = 0.25 / 3.6
        brake_epsilon = 1e-6

        with open(trajectory_csv_path, 'r', newline='') as f:
            reader = csv.DictReader(f)
            for row in reader:
                if row.get('vehicle_type') != 'CAV':
                    continue

                vehicle_id = row.get('vehicle_id', '')
                if vehicle_id not in cav_profiles:
                    cav_profiles[vehicle_id] = {
                        'time': [],
                        'spd': [],
                        'tgt_spd': [],
                        'brake': [],
                        'fsm': []
                    }

                try:
                    frame = int(row.get('frame', ''))
                except (TypeError, ValueError):
                    frame = len(cav_profiles[vehicle_id]['time'])

                time_value = self._to_float(row.get('time'))
                if time_value is None:
                    time_value = frame * 0.1

                cav_profiles[vehicle_id]['time'].append(time_value)
                cav_profiles[vehicle_id]['spd'].append(
                    self._snap_small_value(
                        self._to_float(row.get('spd')),
                        stop_speed_epsilon_ms))
                cav_profiles[vehicle_id]['tgt_spd'].append(
                    self._snap_small_value(
                        self._to_float(row.get('tgt_spd')),
                        stop_speed_epsilon_ms))
                cav_profiles[vehicle_id]['brake'].append(
                    self._snap_small_value(
                        self._to_float(row.get('brake')),
                        brake_epsilon))
                cav_profiles[vehicle_id]['fsm'].append(
                    row.get('fsm') or row.get('status') or '')

        valid_profiles = []
        for vehicle_id, profile in cav_profiles.items():
            if not profile['time']:
                continue

            order = np.argsort(np.array(profile['time'], dtype=float))
            normalized = {'vehicle_id': vehicle_id}
            for key in ('time', 'spd', 'tgt_spd', 'brake', 'fsm'):
                values = np.array(profile[key], dtype=object)
                normalized[key] = values[order].tolist()
            valid_profiles.append(normalized)

        return valid_profiles

    def plot_cav_profiles(self, trajectory_csv_path):
        valid_vehs = self._load_cav_profiles_from_csv(trajectory_csv_path)
        if not valid_vehs:
            return

        fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
        all_times = np.concatenate([self._build_time_axis(veh) for veh in valid_vehs])
        xticks = self._build_time_ticks(all_times)

        for idx, veh in enumerate(valid_vehs):
            t = self._build_time_axis(veh)
            vehicle_label = f"CAV {veh.get('vehicle_id', idx)}"

            if len(veh.get('spd', [])) == len(t):
                axes[0].plot(t, veh['spd'], label=f"{vehicle_label} actual")
            if len(veh.get('tgt_spd', [])) == len(t):
                axes[0].plot(t, veh['tgt_spd'], linestyle='--', label=f"{vehicle_label} target")
            if len(veh.get('brake', [])) == len(t):
                axes[1].plot(t, veh['brake'], label=vehicle_label)
            if len(veh.get('fsm', [])) == len(t):
                axes[2].step(
                    t,
                    self._fsm_to_numeric(veh['fsm']),
                    where='post',
                    label=vehicle_label)

        axes[0].set_ylabel('Speed (m/s)')
        axes[0].set_title('Actual and Target Speed')
        axes[1].set_ylabel('Brake')
        axes[1].set_title('Brake Curve')
        axes[2].set_ylabel('FSM')
        axes[2].set_title('FSM State Switching')
        axes[2].set_xlabel('Time (s)')

        axes[2].set_yticks([state.value for state in FSM])
        axes[2].set_yticklabels([state.name for state in FSM], fontsize=7)

        for ax in axes:
            ax.set_xlim(xticks[0], xticks[-1])
            ax.set_xticks(xticks)
            ax.tick_params(axis='x', labelrotation=90)
            ax.grid(True, linestyle='--', alpha=0.35)
            ax.legend(fontsize=8, ncol=2)

        plt.tight_layout()
        figure_save_path = os.path.join(
            self.eval_save_path,
            'cav_profile_overview.png')
        self._save_figure(fig, figure_save_path, dpi=300)
        plt.close(fig)
    
    def sivan_eval(self,log_file,veh_info):
        # plot x
        t =  [i*0.1  for i in range((len(veh_info[0]['x'])))]
        color_list = []
        ob_veh_x = 150
        legend_list = ["leader vehicle, id:0",
                       "platoon member, id:1",
                       "platoon member, id:2",
                       "platoon member, id:3",
                       "platoon member, id:4",
                       "platoon member, id:5"]
        # fig,axes = plt.subplots(5,1,figsize=(9,6))
        fig,axes = plt.subplots(3,1,figsize=(9,3.6))
        legend_frontsize = 6
        label_frontsize = 7
        tick_size = 7

        # for idx, veh in enumerate(veh_info):
        #     axes[0].plot(t,veh["x"],label=legend_list[idx])
        # axes[0].plot(t,[ob_veh_x for i in range(len(veh_info[0]["x"]))],label="Obstacle Vehicle")
        # # axes[0].set_title("X")
        # axes[0].set_xlabel("Time (s)",size=label_frontsize)
        # axes[0].set_ylabel("Longitudinal Position (m)",size=label_frontsize)
        # axes[0].legend(fontsize = legend_frontsize)
        # axes[0].tick_params(labelsize = tick_size)

        for idx, veh in enumerate(veh_info):
            axes[0].plot(t,veh["spd_x"],label=legend_list[idx])
        axes[0].plot(t,[0 for i in range(len(veh_info[0]["x"]))],label="Obstacle Vehicle")
        axes[0].legend(fontsize = legend_frontsize,loc="upper right")
        axes[0].set_xlabel("Time (s)",size=label_frontsize)
        axes[0].set_ylabel("Longitudinal Speed (m/s)",size=label_frontsize)
        axes[0].tick_params(labelsize = tick_size)

        for idx, veh in enumerate(veh_info):
            acc_x = [ (veh["spd_x"][i+1]-veh["spd_x"][i])/0.1 for i in range(len(veh["spd_x"])) if i not in [0,len(veh["spd_x"])-1]]
            acc_x = [acc_x[0]] + acc_x + [acc_x[-1]]
            axes[1].plot(t,acc_x,label=legend_list[idx])
        axes[1].set_xlabel("Time (s)",size=label_frontsize)
        axes[1].set_ylabel("Longitudinal Acc (m/$s^2$)",size=label_frontsize)
        axes[1].tick_params(labelsize = tick_size)

        for idx, veh in enumerate(veh_info):
            acc_y = [ (veh["spd_y"][i+1]-veh["spd_y"][i])/0.1 for i in range(len(veh["spd_y"])) if i not in [0,len(veh["spd_y"])-1]]
            acc_y = [acc_y[0]] + acc_y + [acc_y[-1]]
            axes[2].plot(t,acc_y,label=legend_list[idx])
        axes[2].set_xlabel("Time (s)",size=label_frontsize)
        axes[2].set_ylabel("Lateral Acc (m/$s^2$)",size=label_frontsize)
        axes[2].tick_params(labelsize = tick_size)


        # for idx, veh in enumerate(veh_info):
        #     if idx == 0:
        #         dis = [ ob_veh_x - veh_info[idx]["x"][i]-4.75 for i in range(len(veh_info[idx]["x"]))]
        #     else:
        #         dis = [ veh_info[idx-1]["x"][i] - veh_info[idx]["x"][i]-4.75 for i in range(len(veh_info[idx]["x"]))]
        #     axes[2].plot(t,dis,label=legend_list[idx])
        # # axes[1].set_title("Distance Gap")
        # # axes[2].legend(fontsize = legend_frontsize)
        # axes[2].set_xlabel("Time (s)",size=label_frontsize)
        # axes[2].set_ylabel("Distance Gap (m)",size=label_frontsize)
        # axes[2].tick_params(labelsize = tick_size)
        # axes[2].set_ylim(0,20)


        # for idx, veh in enumerate(veh_info):
        #     if idx == 0:
        #         t_dis = [(ob_veh_x - veh_info[idx]["x"][i]-4.75)/veh_info[idx]["spd"][i] \
        #                  if veh_info[idx]["spd"][i] != 0 and (ob_veh_x - veh_info[idx]["x"][i]-4.75)/veh_info[idx]["spd"][i] < 6 else 6 \
        #                  for i in range(len(veh_info[idx]["x"]))]
        #     else:
        #         t_dis = [ (veh_info[idx-1]["x"][i] - veh_info[idx]["x"][i]-4.75)/veh_info[idx]["spd"][i] \
        #                   if veh_info[idx]["spd"][i] != 0 and (veh_info[idx-1]["x"][i] - veh_info[idx]["x"][i]-4.75)/veh_info[idx]["spd"][i] < 6 else 6 \
        #                     for i in range(len(veh_info[idx]["x"]))]
        #     axes[3].plot(t,t_dis,label=legend_list[idx])
        # # axes[2].set_title("Time Gap")
        # axes[3].set_xlabel("Time (s)",size=label_frontsize)
        # axes[3].set_ylabel("Time Gap (m)",size=label_frontsize)
        # axes[3].tick_params(labelsize = tick_size)
        # y_tick_custom1 = [2,4,6]
        # y_tick_custom2 = [2,4,">6"]
        # axes[3].set_yticks(y_tick_custom1)
        # axes[3].set_ylim(0,6.5)
        # axes[3].set_yticklabels(y_tick_custom2)

        # for idx, veh in enumerate(veh_info):
        #     if idx == 0:
        #         ttc = [ (ob_veh_x - veh_info[idx]["x"][i])/max(0.0001,veh_info[idx]["spd"][i]-0) \
        #                if (ob_veh_x - veh_info[idx]["x"][i])/max(0.0001,veh_info[idx]["spd"][i]-0) < 10 else 10\
        #                 for i in range(len(veh_info[idx]["x"]))]
        #     else:
        #         ttc = [ (veh_info[idx-1]["x"][i] - veh_info[idx]["x"][i])/max(0.0001,veh_info[idx]["spd"][i]-veh_info[idx-1]["spd"][i]) \
        #                if (veh_info[idx-1]["x"][i] - veh_info[idx]["x"][i])/max(0.0001,veh_info[idx]["spd"][i]-veh_info[idx-1]["spd"][i]) < 10 else 10\
        #                 for i in range(len(veh_info[idx]["x"]))]
        #     axes[4].plot(t,ttc,label=legend_list[idx])
        # # axes[2].set_title("Time Gap")
        # axes[4].set_xlabel("Time (s)",size=label_frontsize)
        # axes[4].set_ylabel("Time to Collision (m)",size=label_frontsize)
        # axes[4].tick_params(labelsize = tick_size)
        # axes[4].set_ylim(0,5)
        # y_tick_custom3 = [2,4,6,8,10]
        # y_tick_custom4 = [2,4,6,8,">10"]
        # axes[4].set_yticks(y_tick_custom3)
        # axes[4].set_ylim(0,10.5)
        # axes[4].set_yticklabels(y_tick_custom4)

        plt.tight_layout()

        # save plotting
        figure_save_path = os.path.join(
            self.eval_save_path,
            'veh_info.svg' )
        self._save_figure(fig, figure_save_path, dpi=2000)

        # save log txt
        # lprint(log_file, perform_txt)



