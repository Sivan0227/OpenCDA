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

        self.eval_save_path = os.path.join(
            current_path, '../../../evaluation_outputs',
            script_name + '_' + current_time)
        if not os.path.exists(self.eval_save_path):
            os.makedirs(self.eval_save_path)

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
        fieldnames = ['vehicle_type', 'vehicle_id', 'frame',
                      'x', 'y', 'lane_id', 'road_id',
                      'spd', 'tgt_spd', 'status',
                      'platoon_id', 'platoon_index',
                      'front_actor_id', 'front_status',
                      'lane_choice', 'used_lane_id',
                      'left_block', 'right_block', 'informed',
                      'debug_reason', 'debug_dece_needed',
                      'debug_status_before', 'debug_status_after',
                      'debug_front_actor_id', 'debug_front_status',
                      'debug_selected_lane_id', 'debug_finish_ref_lane',
                      'debug_ego_lane_id', 'debug_ego_yaw',
                      'debug_waiting_order_hold']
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
                        'x':            info['x'][frame],
                        'y':            info['y'][frame],
                        'lane_id':      info['lane_id'][frame] if info.get('lane_id') else '',
                        'road_id':      info['road_id'][frame] if info.get('road_id') else '',
                        'spd':          info['spd'][frame],
                        'tgt_spd':      info['tgt_spd'][frame],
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
                        'debug_waiting_order_hold': info['debug_waiting_order_hold'][frame] if info.get('debug_waiting_order_hold') else '',
                    })

            # HDV 行（SUMO 车辆）
            for carla_actor_id, info in (sumo_veh_info or {}).items():
                n_frames = len(info.get('x', []))
                for frame in range(n_frames):
                    writer.writerow({
                        'vehicle_type': 'HDV',
                        'vehicle_id':   carla_actor_id,
                        'frame':        frame,
                        'x':            info['x'][frame],
                        'y':            info['y'][frame],
                        'lane_id':      info['lane_id'][frame] if info.get('lane_id') else '',
                        'road_id':      info['road_id'][frame] if info.get('road_id') else '',
                        'spd':          '',
                        'tgt_spd':      '',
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
                        'debug_ego_yaw': '',
                        'debug_waiting_order_hold': '',
                    })
        print(f'[EvalManager] Trajectory CSV saved → {csv_path}')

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
            self.save_trajectory_csv(veh_info, sumo_veh_info)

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
            figure.savefig(figure_save_path, dpi=100)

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
            figure.savefig(figure_save_path, dpi=100)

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
            figure.savefig(figure_save_path, dpi=100)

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
        fig.savefig(figure_save_path, dpi=2000)
    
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
        fig.savefig(figure_save_path, dpi=2000)

        # save log txt
        # lprint(log_file, perform_txt)



