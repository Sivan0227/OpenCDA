# -*- coding: utf-8 -*-

# Author: Runsheng Xu <rxx3386@ucla.edu>
# License: TDG-Attribution-NonCommercial-NoDistrib

import importlib


class CavWorld(object):
    """
    A customized world object to save all CDA vehicle
    information and shared ML models. During co-simulation,
    it is also used to save the sumo-carla id mapping.

    Parameters
    ----------
    apply_ml : bool
        Whether apply ml/dl models in this simulation, please make sure
        you have install torch/sklearn before setting this to True.

    Attributes
    ----------
    vehicle_id_set : set
        A set that stores vehicle IDs.

    _vehicle_manager_dict : dict
        A dictionary that stores vehicle managers.

    _platooning_dict : dict
        A dictionary that stores platooning managers.

    _rsu_manager_dict : dict
        A dictionary that stores RSU managers.

    ml_manager : opencda object.
        The machine learning manager class.
    """

    def __init__(self, apply_ml=False):

        self.vehicle_id_set = set()
        self._vehicle_manager_dict = {}
        self._platooning_dict = {}
        self._rsu_manager_dict = {}
        self.ml_manager = None

        if apply_ml:
            # we import in this way so the user don't need to install ml
            # packages unless they require to
            ml_manager = getattr(importlib.import_module(
                "opencda.customize.ml_libs.ml_manager"), 'MLManager')
            # initialize the ml manager to load the DL/ML models into memory
            self.ml_manager = ml_manager()

        # this is used only when co-simulation activated.
        self.sumo2carla_ids = {}
        self._carla2sumo_ids = {}
        self._sumo_speed_by_carla_id = {}
        self._vehicle_actor_snapshot = None
        self._vehicle_actor_snapshot_frame = None
        self._vehicle_actor_snapshot_world_id = None
        self._vehicle_actor_location_snapshot = None
        self._vehicle_actor_location_snapshot_frame = None
        self._vehicle_actor_location_snapshot_world_id = None
        self._traffic_light_actor_snapshot = None
        self._traffic_light_actor_snapshot_frame = None
        self._traffic_light_actor_snapshot_world_id = None
        self._traffic_light_info_snapshot = None
        self._traffic_light_info_actor_ids = None
        self._traffic_light_info_world_id = None
        self._traffic_light_info_map_id = None

    def update_vehicle_manager(self, vehicle_manager):
        """
        Update created CAV manager to the world.

        Parameters
        ----------
        vehicle_manager : opencda object
            The vehicle manager class.
        """
        self.vehicle_id_set.add(vehicle_manager.vehicle.id)
        self._vehicle_manager_dict.update(
            {vehicle_manager.vid: vehicle_manager})

    def update_platooning(self, platooning_manger):
        """
        Add created platooning.

        Parameters
        ----------
        platooning_manger : opencda object
            The platooning manager class.
        """
        self._platooning_dict.update(
            {platooning_manger.pmid: platooning_manger})

    def update_rsu_manager(self, rsu_manager):
        """
        Add rsu manager.

        Parameters
        ----------
        rsu_manager : opencda object
            The RSU manager class.
        """
        self._rsu_manager_dict.update({rsu_manager.rid: rsu_manager})

    def update_sumo_vehicles(self, sumo2carla_ids, sumo_speed_by_id=None):
        """
        Update the sumo carla mapping dict. This is only called
        when cosimulation is conducted.

        Parameters
        ----------
        sumo2carla_ids : dict
            Key is sumo id and value is carla id.
        sumo_speed_by_id : dict
            Optional per-tick SUMO subscription speed keyed by sumo id.
        """
        self.sumo2carla_ids = sumo2carla_ids
        self._carla2sumo_ids = {}
        self._sumo_speed_by_carla_id = {}
        for sumo_id, carla_id in sumo2carla_ids.items():
            try:
                carla_actor_id = int(carla_id)
            except (TypeError, ValueError):
                continue
            self._carla2sumo_ids[carla_actor_id] = sumo_id
            if sumo_speed_by_id is not None and sumo_id in sumo_speed_by_id:
                self._sumo_speed_by_carla_id[carla_actor_id] = \
                    sumo_speed_by_id[sumo_id]

    def get_sumo_speed_by_carla_id(self, carla_id):
        """
        Return a SUMO-controlled actor speed, cached for the current tick.
        """
        try:
            carla_id = int(carla_id)
        except (TypeError, ValueError):
            return -1

        if carla_id in self._sumo_speed_by_carla_id:
            return self._sumo_speed_by_carla_id[carla_id]

        sumo_id = self._carla2sumo_ids.get(carla_id)
        if sumo_id is None:
            return -1

        traci = importlib.import_module("traci")
        speed = traci.vehicle.getSpeed(sumo_id)
        self._sumo_speed_by_carla_id[carla_id] = speed
        return speed

    def get_vehicle_actor_snapshot(self, world):
        """
        Reuse world.get_actors().filter("*vehicle*") within a CARLA frame.
        """
        frame = None
        try:
            frame = world.get_snapshot().frame
        except AttributeError:
            pass

        world_id = self._world_cache_key(world)
        if frame is not None and \
                self._vehicle_actor_snapshot is not None and \
                self._vehicle_actor_snapshot_frame == frame and \
                self._vehicle_actor_snapshot_world_id == world_id:
            return self._vehicle_actor_snapshot

        actors = world.get_actors().filter("*vehicle*")
        if frame is not None:
            self._vehicle_actor_snapshot = actors
            self._vehicle_actor_snapshot_frame = frame
            self._vehicle_actor_snapshot_world_id = world_id
        return actors

    def get_vehicle_actor_location_snapshot(self, world):
        """
        Reuse vehicle locations within one CARLA frame.

        In synchronous mode all CAV perception passes observe the same actor
        positions until the next world tick, so this removes repeated CARLA RPC
        calls without carrying vehicle positions across frames.
        """
        frame = None
        world_snapshot = None
        try:
            world_snapshot = world.get_snapshot()
            frame = world_snapshot.frame
        except AttributeError:
            pass

        world_id = self._world_cache_key(world)
        if frame is not None and \
                self._vehicle_actor_location_snapshot is not None and \
                self._vehicle_actor_location_snapshot_frame == frame and \
                self._vehicle_actor_location_snapshot_world_id == world_id:
            return self._vehicle_actor_location_snapshot

        actors = self.get_vehicle_actor_snapshot(world)
        actor_locations = []
        for actor in actors:
            location = None
            if world_snapshot is not None:
                try:
                    actor_snapshot = world_snapshot.find(actor.id)
                except (AttributeError, RuntimeError):
                    actor_snapshot = None
                if actor_snapshot is not None:
                    try:
                        location = actor_snapshot.get_transform().location
                    except (AttributeError, RuntimeError):
                        location = None
            if location is None:
                location = actor.get_location()
            actor_locations.append((actor, location))
        if frame is not None:
            self._vehicle_actor_location_snapshot = actor_locations
            self._vehicle_actor_location_snapshot_frame = frame
            self._vehicle_actor_location_snapshot_world_id = world_id
        return actor_locations

    def get_traffic_light_actor_snapshot(self, world):
        """
        Reuse world.get_actors().filter("traffic.traffic_light*") within a
        CARLA frame.
        """
        frame = None
        try:
            frame = world.get_snapshot().frame
        except AttributeError:
            pass

        world_id = self._world_cache_key(world)
        if frame is not None and \
                self._traffic_light_actor_snapshot is not None and \
                self._traffic_light_actor_snapshot_frame == frame and \
                self._traffic_light_actor_snapshot_world_id == world_id:
            return self._traffic_light_actor_snapshot

        actors = world.get_actors().filter("traffic.traffic_light*")
        if frame is not None:
            self._traffic_light_actor_snapshot = actors
            self._traffic_light_actor_snapshot_frame = frame
            self._traffic_light_actor_snapshot_world_id = world_id
        return actors

    @classmethod
    def _world_cache_key(cls, world):
        """
        Return a stable key for CARLA world wrappers of the same loaded map.
        """
        try:
            return cls._map_cache_key(world.get_map())
        except (AttributeError, RuntimeError):
            return id(world)

    @staticmethod
    def _map_cache_key(carla_map):
        """
        Return a stable key for CARLA map wrappers of the same loaded map.
        """
        map_name = getattr(carla_map, "name", None)
        if callable(map_name):
            try:
                map_name = map_name()
            except TypeError:
                map_name = None
        return map_name if map_name else id(carla_map)

    def get_traffic_light_info_snapshot(self, world, carla_map):
        """
        Cache static traffic-light geometry for the current CARLA world/map.

        Traffic-light state can change, so the actor itself is retained and its
        state is still read each tick. Trigger geometry, road id, forward
        vector, and intersection trigger location are static and expensive to
        recompute for every CAV every frame.
        """
        map_id = self._map_cache_key(carla_map)
        if self._traffic_light_info_snapshot is not None and \
                self._traffic_light_info_map_id == map_id:
            return self._traffic_light_info_snapshot

        actors = self.get_traffic_light_actor_snapshot(world)
        actor_ids = tuple(
            getattr(actor, "id", id(actor)) for actor in actors)

        traffic_light_cls = getattr(importlib.import_module(
            "opencda.core.sensing.perception.static_obstacle"),
            "TrafficLight")
        infos = []
        for actor in actors:
            trigger_location = \
                traffic_light_cls.get_trafficlight_trigger_location(actor)
            trigger_waypoint = carla_map.get_waypoint(trigger_location)
            intersection_waypoint = trigger_waypoint
            while not intersection_waypoint.is_intersection:
                next_waypoints = intersection_waypoint.next(0.5)
                if not next_waypoints:
                    break
                next_waypoint = next_waypoints[0]
                if next_waypoint and not next_waypoint.is_intersection:
                    intersection_waypoint = next_waypoint
                else:
                    break
            infos.append({
                "actor": actor,
                "road_id": trigger_waypoint.road_id,
                "forward_vector":
                    trigger_waypoint.transform.get_forward_vector(),
                "trigger_location":
                    intersection_waypoint.transform.location,
            })

        self._traffic_light_info_snapshot = infos
        self._traffic_light_info_actor_ids = actor_ids
        self._traffic_light_info_world_id = id(world)
        self._traffic_light_info_map_id = map_id
        return infos

    def get_vehicle_managers(self):
        """
        Return vehicle manager dictionary.
        """
        return self._vehicle_manager_dict

    def get_platoon_dict(self):
        """
        Return existing platoons.
        """
        return self._platooning_dict

    def locate_vehicle_manager(self, loc):
        """
        Locate the vehicle manager based on the given location.

        Parameters
        ----------
        loc : carla.Location
            Vehicle location.

        Returns
        -------
        target_vm : opencda object
            The vehicle manager at the give location.
        """

        target_vm = None
        for key, vm in self._vehicle_manager_dict.items():
            x = vm.localizer.get_ego_pos().location.x
            y = vm.localizer.get_ego_pos().location.y

            if loc.x == x and loc.y == y:
                target_vm = vm
                break

        return target_vm
