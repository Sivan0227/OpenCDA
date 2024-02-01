# -*- coding: utf-8 -*-
"""
Evaluation manager.
"""

# Author: Runsheng Xu <rxx3386@ucla.edu>
# License: TDG-Attribution-NonCommercial-NoDistrib

import os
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

    def evaluate(self,veh_info = None):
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
            for i in  range(len(veh["spd"])):
                if i == 0:
                    veh["spdy"] = [0 for i in range(len(veh["spd"]))]
                if i != 0:
                    veh["spdy"][i] = (veh["y"][i]-veh["y"][i-1])/0.1
                    # veh["spd"][i] = (math.sqrt(veh["x"][i]-veh["x"][i-1])**2+(veh["y"][i]-veh["y"][i-1])**2)/0.1
            veh["spdy"][0] = veh["spdy"][1]
            axes[0].plot(t,veh["spd"],label=legend_list[idx])
        axes[0].plot(t,[0 for i in range(len(veh_info[0]["x"]))],label="Obstacle Vehicle")
        # axes[0].set_title("Speed")
        axes[0].legend(fontsize = legend_frontsize,loc="upper right")
        axes[0].set_xlabel("Time (s)",size=label_frontsize)
        axes[0].set_ylabel("Speed (m/s)",size=label_frontsize)
        axes[0].tick_params(labelsize = tick_size)

        for idx, veh in enumerate(veh_info):
            acc = [ (veh["spd"][i+1]-veh["spd"][i])/0.1 for i in range(len(veh["spd"])) if i not in [0,len(veh["spd"])-1]]
            acc = [acc[0]] + acc + [acc[-1]]
            acc = [0.6*i for i in acc]
            axes[1].plot(t,acc,label=legend_list[idx])
        # axes[0].set_title("Speed")
        axes[1].set_xlabel("Time (s)",size=label_frontsize)
        axes[1].set_ylabel("Longnitudinal Acc (m/$s^2$)",size=label_frontsize)
        axes[1].tick_params(labelsize = tick_size)

        for idx, veh in enumerate(veh_info):
            acc = [ (veh["spdy"][i+1]-veh["spdy"][i])/0.1 for i in range(len(veh["spdy"])) if i not in [0,len(veh["spdy"])-1]]
            acc = [acc[0]] + acc + [acc[-1]]
            acc = [0.6*i for i in acc]
            axes[2].plot(t,acc,label=legend_list[idx])
        # axes[0].set_title("Speed")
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



