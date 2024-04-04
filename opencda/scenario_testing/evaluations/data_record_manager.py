# -*- coding: utf-8 -*-
"""
Evaluation manager.
"""

# Author: Runsheng Xu <rxx3386@ucla.edu>
# License: TDG-Attribution-NonCommercial-NoDistrib

import os
from datetime import datetime
import json
import carla
class DataRecordManager(object):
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

    def __init__(self, scenario_manager, script_name,data_loc =  os.path.join(
            os.path.dirname(os.path.realpath(__file__)), '../../../data_outputs/')):
        self.world = scenario_manager.world
        self.map = scenario_manager.carla_map
        if not os.path.exists(data_loc):
            os.makedirs(data_loc)
        self.filename = os.path.join(
            data_loc,
            script_name +'.json')
        self.data_dict = {}
    
    def _data_collection(self,t,count,actor,vr_id):
        id = actor.id
        loc = actor.get_location()
        spd = actor.get_velocity()
        # print('speed        ',spd.x,spd.y,spd.z)
        rotation = actor.get_transform().rotation
        way_point = self.map.get_waypoint(loc)
        self.data_dict[id]['carla_ts'].append(self.world.get_snapshot().timestamp.elapsed_seconds)
        self.data_dict[id]['t'].append(t)
        self.data_dict[id]['t_id'].append(count)
        self.data_dict[id]['x'].append(loc.x)
        self.data_dict[id]['y'].append(loc.y)
        self.data_dict[id]['v_x'].append(spd.x)
        self.data_dict[id]['v_y'].append(spd.y)
        self.data_dict[id]['lane'].append(way_point.lane_id)
        self.data_dict[id]['yaw'].append(rotation.yaw)
        self.data_dict[id]['if_cav'].append(False)
        self.data_dict[id]['platoon_id'].append(-1)
        self.data_dict[id]['member_id'].append(-1)
        # self.data_dict[id]['platoon_status'].append(-1)
        if id == vr_id:
            self.data_dict[id]['if_vr'].append(True)
        else:
            self.data_dict[id]['if_vr'].append(False)

    def tick(self,count,platoon_list,vr_veh):
        t = datetime.now().timestamp()
        vr_id = vr_veh.id
        for vehicle in self.world.get_actors().filter('vehicle.*'):
            if vehicle.id not in self.data_dict:
                self.data_dict.setdefault(
                    vehicle.id,{
                        'carla_ts':[],'t':[],'t_id':[],'x':[],'y':[],'v_x':[],'v_y':[],
                        'yaw':[],'lane':[],'if_vr':[],'if_cav':[],'platoon_id':[],'member_id':[]
                        }
                        )
            self._data_collection(t, count,vehicle,vr_id)
        if vr_veh.id not in self.data_dict:
                self.data_dict.setdefault(
                    vr_veh.id,{
                        'carla_ts':[],'t':[],'t_id':[],'x':[],'y':[],'v_x':[],'v_y':[],
                        'yaw':[],'lane':[],'if_vr':[],'if_cav':[],'platoon_id':[],'member_id':[]
                        }
                        )
        self._data_collection(t, count,vr_veh,vr_id)
        for plt_id,platoon_manager in enumerate(platoon_list):
            for member_id,cav_manager in enumerate(platoon_manager.vehicle_manager_list):
                id = cav_manager.vehicle.id
                self.data_dict[id]['if_cav'][-1] = True
                self.data_dict[id]['platoon_id'][-1] = plt_id
                self.data_dict[id]['member_id'][-1] = member_id
                # self.data_dict[id]['platoon_status'][-1] = cav_manager.v2x_manager.get_platoon_status()

    def output(self):
        print(11111111111111111111111111111111111111111,self.filename)
        # 根据self.data_dict中每辆车的x，y计算每辆车的速度vx和vy      
        for id in self.data_dict:
            if self.data_dict[id]['if_vr'][0]:
                continue
            x = self.data_dict[id]['x']
            y = self.data_dict[id]['y']
            t = 0.1
            v_x = [0]
            v_y = [0]
            for i in range(1,len(x)):
                v_x.append((x[i]-x[i-1])/t)
                v_y.append((y[i]-y[i-1])/t)
            self.data_dict[id]['v_x'] = v_x
            self.data_dict[id]['v_y'] = v_y
        with open(self.filename, 'w') as f:
            json.dump(self.data_dict, f)