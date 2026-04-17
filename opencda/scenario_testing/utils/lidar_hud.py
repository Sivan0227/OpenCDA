# -*- coding: utf-8 -*-
"""
Lidar HUD + Top-Down Scene overlay for CARLA simulation.

Renders top-down lidar point clouds for up to 6 platoon vehicles AND an
optional full-scene 2D map on the right 1/3 of the screen — all in a
single borderless, always-on-top pygame window snapped to CARLA.

Recommended layout (left_side_only=True + show_topdown=True):
  ┌─────┬─────┬──────────────┬─────┬─────┐
  │ Ldr │Fol3 │              │     Map   │
  │ Fol1│Fol4 │  CARLA sim   │  top-down │
  │ Fol2│Fol5 │              │   scene   │
  └─────┴─────┴──────────────┴───────────┘
   left 1/3      middle 1/3    right 1/3

The map surface is rendered once from CARLA's OpenDRIVE topology (adapted
from CARLA's no_rendering_mode.py) and cached to disk for reuse.
"""

import ctypes
import hashlib
import math
import os
import threading
import numpy as np
import carla
import pygame

# Tell Windows this process is Per-Monitor DPI aware so GetWindowRect /
# SetWindowPos coordinates are always in physical pixels on all monitors.
try:
    ctypes.windll.shcore.SetProcessDpiAwareness(2)   # PROCESS_PER_MONITOR_DPI_AWARE
except Exception:
    try:
        ctypes.windll.user32.SetProcessDPIAware()    # fallback: system DPI aware
    except Exception:
        pass

try:
    import win32gui
    import win32con
    import win32api
    HAS_WIN32 = True
except ImportError:
    HAS_WIN32 = False

# Substrings to match against window titles (case-insensitive, first match wins)
CARLA_TITLE_KEYWORDS = ["carlaue4", "carla", "unreal engine"]

# Fraction of CARLA window width taken by each lidar panel column (default mode)
PANEL_WIDTH_FRAC = 0.22

# ---------------------------------------------------------------------------
# Official Tango palette from CARLA no_rendering_mode.py
# ---------------------------------------------------------------------------
COLOR_BUTTER_0 = pygame.Color(252, 233, 79)
COLOR_BUTTER_1 = pygame.Color(237, 212, 0)
COLOR_BUTTER_2 = pygame.Color(196, 160, 0)
COLOR_ORANGE_0 = pygame.Color(252, 175, 62)
COLOR_ORANGE_1 = pygame.Color(245, 121, 0)
COLOR_ORANGE_2 = pygame.Color(209, 92, 0)
COLOR_CHOCOLATE_0 = pygame.Color(233, 185, 110)
COLOR_CHOCOLATE_1 = pygame.Color(193, 125, 17)
COLOR_CHOCOLATE_2 = pygame.Color(143, 89, 2)
COLOR_CHAMELEON_0 = pygame.Color(138, 226, 52)
COLOR_CHAMELEON_1 = pygame.Color(115, 210, 22)
COLOR_CHAMELEON_2 = pygame.Color(78, 154, 6)
COLOR_SKY_BLUE_0 = pygame.Color(114, 159, 207)
COLOR_SKY_BLUE_1 = pygame.Color(52, 101, 164)
COLOR_SKY_BLUE_2 = pygame.Color(32, 74, 135)
COLOR_PLUM_0 = pygame.Color(173, 127, 168)
COLOR_PLUM_1 = pygame.Color(117, 80, 123)
COLOR_PLUM_2 = pygame.Color(92, 53, 102)
COLOR_SCARLET_RED_0 = pygame.Color(239, 41, 41)
COLOR_SCARLET_RED_1 = pygame.Color(204, 0, 0)
COLOR_SCARLET_RED_2 = pygame.Color(164, 0, 0)
COLOR_ALUMINIUM_0 = pygame.Color(238, 238, 236)
COLOR_ALUMINIUM_1 = pygame.Color(211, 215, 207)
COLOR_ALUMINIUM_2 = pygame.Color(186, 189, 182)
COLOR_ALUMINIUM_3 = pygame.Color(136, 138, 133)
COLOR_ALUMINIUM_4 = pygame.Color(85, 87, 83)
COLOR_ALUMINIUM_4_5 = pygame.Color(66, 62, 64)
COLOR_ALUMINIUM_5 = pygame.Color(46, 52, 54)
COLOR_WHITE = pygame.Color(255, 255, 255)
COLOR_BLACK = pygame.Color(0, 0, 0)

# ---------------------------------------------------------------------------
# Lidar HUD colors
# ---------------------------------------------------------------------------
COL_BG           = (12, 12, 18)
COL_TRANSPARENT  = (0, 0, 0)        # chroma-key — pure black = transparent
COL_BORDER       = (55, 55, 70)
COL_EGO          = (255, 70,  70)
COL_LEADER_LABEL = (255, 200,  50)
COL_FOLLOW_LABEL = (200, 200, 200)
COL_GONE_LABEL   = (160,  60,  60)
COL_SPEED        = (140, 200, 255)
COL_BOX_PLATOON  = (80,  180, 255)
COL_BOX_OTHER    = (200, 100, 255)

# ---------------------------------------------------------------------------
# Top-down scene colors
# ---------------------------------------------------------------------------
_TD_PLATOON  = (80,  180, 255)
_TD_OTHER    = (160,  70, 200)
_TD_TEXT     = (200, 205, 215)
_TD_TITLE    = (140, 200, 255)
_TD_SCALE    = (255, 255, 255)
_TD_BG       = (85,  87,  83)    # official COLOR_ALUMINIUM_4
_TD_SIDEWALK = (136, 138, 133)   # official COLOR_ALUMINIUM_3
_TD_ROAD     = (46,  52,  54)    # official COLOR_ALUMINIUM_5
_TD_MARKING  = (186, 189, 182)   # official COLOR_ALUMINIUM_2 for white markings
_TD_VIEW_ZOOM = 0.55             # smaller crop = closer BEV view

# ===========================================================================
# _MapSurface — pre-rendered top-down road map
# Adapted from CARLA PythonAPI/examples/no_rendering_mode.py (MIT licence)
# ===========================================================================

class _MapSurface:
    """
    Renders the full CARLA road network to a pygame Surface once, then caches
    it to disk.  Subsequent runs load from cache (~instant).

    Coordinate system:
        pixel_x = ppm * (world.x - offset_x)
        pixel_y = ppm * (world.y - offset_y)
    Both axes increase in the same direction as CARLA world axes (X east,
    Y south), which is the standard top-down map convention.
    """

    _CACHE_DIR = os.path.join("cache", "no_rendering_mode")
    _BASE_PPM  = 12          # pixels per metre (reduced for large maps)
    _MAX_PX    = (1 << 14) - 1   # maximum pygame surface dimension

    def __init__(self, carla_map):
        print("[TopDown] Sampling map waypoints…")
        waypoints = carla_map.generate_waypoints(2)
        margin = 50
        xs = [w.transform.location.x for w in waypoints]
        ys = [w.transform.location.y for w in waypoints]
        min_x = min(xs) - margin
        min_y = min(ys) - margin
        world_size = max(max(xs) - min_x + margin, max(ys) - min_y + margin)

        self._offset = (min_x, min_y)
        self.ppm = min(self._BASE_PPM, self._MAX_PX // max(1, int(world_size)))
        size_px   = int(self.ppm * world_size)

        # Cache key: SHA-1 of the OpenDRIVE XML (changes only when map changes)
        opendrive = carla_map.to_opendrive()
        render_style = "official_draw_road_map_v2"
        h = hashlib.sha1((opendrive + render_style).encode()).hexdigest()
        map_name = carla_map.name.split('/')[-1]
        fname = f"{map_name}_{h}.tga"
        fpath = os.path.join(self._CACHE_DIR, fname)

        if os.path.isfile(fpath):
            print(f"[TopDown] Loading cached map: {fpath}")
            self.surface = pygame.image.load(fpath).convert()
        else:
            print(f"[TopDown] Rendering map ({size_px}×{size_px} px) — first run, ~10 s…")
            self.surface = pygame.Surface((size_px, size_px)).convert()
            self._render_roads(self.surface, carla_map)
            os.makedirs(self._CACHE_DIR, exist_ok=True)
            pygame.image.save(self.surface, fpath)
            print(f"[TopDown] Map cached → {fpath}")

    # ------------------------------------------------------------------

    def world_to_pixel(self, loc):
        """Convert a carla.Location to (px, py) on the big map surface."""
        return (
            int(self.ppm * (loc.x - self._offset[0])),
            int(self.ppm * (loc.y - self._offset[1])),
        )

    @staticmethod
    def _lateral_shift(transform, shift):
        """
        Return a carla.Location shifted laterally by `shift` metres from
        `transform`.  Mutates transform.rotation.yaw (safe because callers
        always pass w.transform which is a fresh copy in CARLA's Python API).
        """
        transform.rotation.yaw += 90
        return transform.location + shift * transform.get_forward_vector()

    # ------------------------------------------------------------------

    def _render_roads(self, surf, cmap):
        """
        Render the base map using the same road-drawing logic as CARLA's
        official MapImage.draw_road_map() from no_rendering_mode.py.

        The display range and rectangular panel behavior are intentionally left
        unchanged elsewhere in this file. Only the offline base-map rendering
        is swapped to the official style.
        """
        surf.fill(COLOR_ALUMINIUM_4)
        precision = 0.05

        def world_to_pixel(loc):
            return self.world_to_pixel(loc)

        def world_to_pixel_width(width):
            return max(1, int(self.ppm * width))

        def lane_marking_color_to_tango(lane_marking_color):
            tango_color = COLOR_BLACK

            if lane_marking_color == carla.LaneMarkingColor.White:
                tango_color = COLOR_ALUMINIUM_2
            elif lane_marking_color == carla.LaneMarkingColor.Blue:
                tango_color = COLOR_SKY_BLUE_0
            elif lane_marking_color == carla.LaneMarkingColor.Green:
                tango_color = COLOR_CHAMELEON_0
            elif lane_marking_color == carla.LaneMarkingColor.Red:
                tango_color = COLOR_SCARLET_RED_0
            elif lane_marking_color == carla.LaneMarkingColor.Yellow:
                tango_color = COLOR_ORANGE_0

            return tango_color

        def draw_solid_line(surface, color, closed, points, width):
            if len(points) >= 2:
                pygame.draw.lines(surface, color, closed, points, width)

        def draw_broken_line(surface, color, closed, points, width):
            broken_lines = [x for n, x in enumerate(zip(*(iter(points),) * 20)) if n % 3 == 0]
            for line in broken_lines:
                pygame.draw.lines(surface, color, closed, line, width)

        def get_lane_markings(lane_marking_type, lane_marking_color, waypoints, sign):
            margin = 0.25
            marking_1 = [world_to_pixel(lateral_shift(w.transform, sign * w.lane_width * 0.5)) for w in waypoints]
            if lane_marking_type == carla.LaneMarkingType.Broken or lane_marking_type == carla.LaneMarkingType.Solid:
                return [(lane_marking_type, lane_marking_color, marking_1)]
            else:
                marking_2 = [world_to_pixel(lateral_shift(w.transform, sign * (w.lane_width * 0.5 + margin * 2))) for w in waypoints]
                if lane_marking_type == carla.LaneMarkingType.SolidBroken:
                    return [(carla.LaneMarkingType.Broken, lane_marking_color, marking_1),
                            (carla.LaneMarkingType.Solid, lane_marking_color, marking_2)]
                elif lane_marking_type == carla.LaneMarkingType.BrokenSolid:
                    return [(carla.LaneMarkingType.Solid, lane_marking_color, marking_1),
                            (carla.LaneMarkingType.Broken, lane_marking_color, marking_2)]
                elif lane_marking_type == carla.LaneMarkingType.BrokenBroken:
                    return [(carla.LaneMarkingType.Broken, lane_marking_color, marking_1),
                            (carla.LaneMarkingType.Broken, lane_marking_color, marking_2)]
                elif lane_marking_type == carla.LaneMarkingType.SolidSolid:
                    return [(carla.LaneMarkingType.Solid, lane_marking_color, marking_1),
                            (carla.LaneMarkingType.Solid, lane_marking_color, marking_2)]

            return [(carla.LaneMarkingType.NONE, carla.LaneMarkingColor.Other, [])]

        def draw_lane(surface, lane, color):
            for side in lane:
                lane_left_side = [lateral_shift(w.transform, -w.lane_width * 0.5) for w in side]
                lane_right_side = [lateral_shift(w.transform, w.lane_width * 0.5) for w in side]

                polygon = lane_left_side + [x for x in reversed(lane_right_side)]
                polygon = [world_to_pixel(x) for x in polygon]

                if len(polygon) > 2:
                    pygame.draw.polygon(surface, color, polygon, 5)
                    pygame.draw.polygon(surface, color, polygon)

        def draw_lane_marking(surface, waypoints):
            draw_lane_marking_single_side(surface, waypoints[0], -1)
            draw_lane_marking_single_side(surface, waypoints[1], 1)

        def draw_lane_marking_single_side(surface, waypoints, sign):
            marking_type = carla.LaneMarkingType.NONE
            previous_marking_type = carla.LaneMarkingType.NONE
            marking_color = carla.LaneMarkingColor.Other
            previous_marking_color = carla.LaneMarkingColor.Other

            markings_list = []
            temp_waypoints = []
            current_lane_marking = carla.LaneMarkingType.NONE
            for sample in waypoints:
                lane_marking = sample.left_lane_marking if sign < 0 else sample.right_lane_marking

                if lane_marking is None:
                    continue

                marking_type = lane_marking.type
                marking_color = lane_marking.color

                if current_lane_marking != marking_type:
                    markings = get_lane_markings(
                        previous_marking_type,
                        lane_marking_color_to_tango(previous_marking_color),
                        temp_waypoints,
                        sign)
                    current_lane_marking = marking_type

                    for marking in markings:
                        markings_list.append(marking)

                    temp_waypoints = temp_waypoints[-1:]

                else:
                    temp_waypoints.append(sample)
                    previous_marking_type = marking_type
                    previous_marking_color = marking_color

            last_markings = get_lane_markings(
                previous_marking_type,
                lane_marking_color_to_tango(previous_marking_color),
                temp_waypoints,
                sign)
            for marking in last_markings:
                markings_list.append(marking)

            for markings in markings_list:
                if markings[0] == carla.LaneMarkingType.Solid:
                    draw_solid_line(surface, markings[1], False, markings[2], 2)
                elif markings[0] == carla.LaneMarkingType.Broken:
                    draw_broken_line(surface, markings[1], False, markings[2], 2)

        def draw_arrow(surface, transform, color=COLOR_ALUMINIUM_2):
            transform.rotation.yaw += 180
            forward = transform.get_forward_vector()
            transform.rotation.yaw += 90
            right_dir = transform.get_forward_vector()
            end = transform.location
            start = end - 2.0 * forward
            right = start + 0.8 * forward + 0.4 * right_dir
            left = start + 0.8 * forward - 0.4 * right_dir

            pygame.draw.lines(surface, color, False, [world_to_pixel(x) for x in [start, end]], 4)
            pygame.draw.lines(surface, color, False, [world_to_pixel(x) for x in [left, start, right]], 4)

        def lateral_shift(transform, shift):
            transform.rotation.yaw += 90
            return transform.location + shift * transform.get_forward_vector()

        def draw_topology(carla_topology, index):
            topology = [x[index] for x in carla_topology]
            topology = sorted(topology, key=lambda w: w.transform.location.z)
            set_waypoints = []
            for waypoint in topology:
                waypoints = [waypoint]

                nxt = waypoint.next(precision)
                if len(nxt) > 0:
                    nxt = nxt[0]
                    while nxt.road_id == waypoint.road_id:
                        waypoints.append(nxt)
                        nxt = nxt.next(precision)
                        if len(nxt) > 0:
                            nxt = nxt[0]
                        else:
                            break
                set_waypoints.append(waypoints)

                PARKING_COLOR = COLOR_ALUMINIUM_4_5
                SHOULDER_COLOR = COLOR_ALUMINIUM_5
                SIDEWALK_COLOR = COLOR_ALUMINIUM_3

                shoulder = [[], []]
                parking = [[], []]
                sidewalk = [[], []]

                for w in waypoints:
                    l = w.get_left_lane()
                    while l and l.lane_type != carla.LaneType.Driving:
                        if l.lane_type == carla.LaneType.Shoulder:
                            shoulder[0].append(l)
                        if l.lane_type == carla.LaneType.Parking:
                            parking[0].append(l)
                        if l.lane_type == carla.LaneType.Sidewalk:
                            sidewalk[0].append(l)
                        l = l.get_left_lane()

                    r = w.get_right_lane()
                    while r and r.lane_type != carla.LaneType.Driving:
                        if r.lane_type == carla.LaneType.Shoulder:
                            shoulder[1].append(r)
                        if r.lane_type == carla.LaneType.Parking:
                            parking[1].append(r)
                        if r.lane_type == carla.LaneType.Sidewalk:
                            sidewalk[1].append(r)
                        r = r.get_right_lane()

                draw_lane(surf, shoulder, SHOULDER_COLOR)
                draw_lane(surf, parking, PARKING_COLOR)
                draw_lane(surf, sidewalk, SIDEWALK_COLOR)

            for waypoints in set_waypoints:
                waypoint = waypoints[0]
                road_left_side = [lateral_shift(w.transform, -w.lane_width * 0.5) for w in waypoints]
                road_right_side = [lateral_shift(w.transform, w.lane_width * 0.5) for w in waypoints]

                polygon = road_left_side + [x for x in reversed(road_right_side)]
                polygon = [world_to_pixel(x) for x in polygon]

                if len(polygon) > 2:
                    pygame.draw.polygon(surf, COLOR_ALUMINIUM_5, polygon, 5)
                    pygame.draw.polygon(surf, COLOR_ALUMINIUM_5, polygon)

                if not waypoint.is_junction:
                    draw_lane_marking(surf, [waypoints, waypoints])
                    for n, wp in enumerate(waypoints):
                        if ((n + 1) % 400) == 0:
                            draw_arrow(surf, wp.transform)

        topology = cmap.get_topology()
        draw_topology(topology, 0)


# ===========================================================================
# LidarHUD
# ===========================================================================

class LidarHUD:
    """Borderless transparent HUD showing lidar views for up to 6 vehicles,
    and optionally a full-scene top-down 2D map on the right 1/3."""

    ROWS = 3
    COLS = 2
    MAX_VEHICLES = ROWS * COLS   # 6
    LIDAR_RANGE  = 50.0          # metres

    def __init__(self, world, vehicle_managers,
                 left_side_only=False,
                 show_topdown=False,
                 topdown_range=140.0):
        """
        Parameters
        ----------
        world            : carla.World
        vehicle_managers : list[VehicleManager]
        left_side_only   : bool  — pack all 6 lidar panels into left 1/3
        show_topdown     : bool  — render top-down scene on right 1/3
        topdown_range    : float — metres visible each side of centroid
        """
        self.world           = world
        self.vehicle_managers = vehicle_managers[:self.MAX_VEHICLES]
        self.n               = len(self.vehicle_managers)
        self.left_side_only  = left_side_only
        self.show_topdown    = show_topdown
        self.topdown_range   = topdown_range
        self.map_surf        = None

        self._locks        = [threading.Lock() for _ in range(self.n)]
        self._clouds       = [None] * self.n
        self._detected_ids = [set() for _ in range(self.n)]
        self._sensors: list[carla.Actor] = []

        # ------------------------------------------------------------------
        # Locate CARLA window and derive panel geometry
        # ------------------------------------------------------------------
        carla_rect = self._find_carla_window()
        if carla_rect is None:
            raise RuntimeError(
                'Cannot find CARLA window. '
                'Check CARLA_TITLE_KEYWORDS in lidar_hud.py.'
            )
        self.cx, self.cy, self.cw, self.ch = carla_rect

        if self.left_side_only:
            self.panel_w = self.cw // (self.COLS * 3)
            self.panel_h = self.ch // self.ROWS
        else:
            self.panel_w = int(self.cw * PANEL_WIDTH_FRAC)
            self.panel_h = self.ch // self.ROWS

        # ------------------------------------------------------------------
        # pygame window (full CARLA size; transparent centre)
        # ------------------------------------------------------------------
        pygame.init()
        pygame.display.set_caption("LidarHUD")
        self.screen = pygame.display.set_mode(
            (self.cw, self.ch), pygame.NOFRAME
        )
        self.font_label = pygame.font.SysFont("Arial", 17, bold=True)
        self.font_info  = pygame.font.SysFont("Arial", 13)
        self.font_small = pygame.font.SysFont("Arial", 11)
        self.font_td_label = pygame.font.SysFont("Arial", 22, bold=True)
        self.font_td_title = pygame.font.SysFont("Arial", 22, bold=True)
        self.font_td_scale = pygame.font.SysFont("Arial", 22, bold=True)

        # ------------------------------------------------------------------
        # Win32 overlay (transparent + always-on-top)
        # ------------------------------------------------------------------
        if HAS_WIN32:
            self._setup_win32_overlay()
        else:
            print("[LidarHUD] pywin32 not found – running as normal window.")

        # ------------------------------------------------------------------
        # Top-down map surface (pre-render once, cache to disk)
        # ------------------------------------------------------------------
        if self.show_topdown:
            self.map_surf = _MapSurface(world.get_map())

        # ------------------------------------------------------------------
        # Lidar sensors
        # ------------------------------------------------------------------
        self._attach_lidars()

    # ======================================================================
    # Setup helpers
    # ======================================================================

    def _find_carla_window(self):
        """Return (x, y, w, h) of the CARLA window, or None."""
        if not HAS_WIN32:
            return None
        found = []

        def _enum_cb(hwnd, _):
            if not win32gui.IsWindowVisible(hwnd):
                return
            title = win32gui.GetWindowText(hwnd).lower()
            for kw in CARLA_TITLE_KEYWORDS:
                if kw in title:
                    found.append(hwnd)
                    return

        win32gui.EnumWindows(_enum_cb, None)

        if not found:
            titles = []
            def _list(h, _):
                if win32gui.IsWindowVisible(h):
                    t = win32gui.GetWindowText(h)
                    if t: titles.append(t)
            win32gui.EnumWindows(_list, None)
            print("[LidarHUD] Could not find CARLA window. Visible windows:")
            for t in titles:
                print(f"  - {t!r}")
            return None

        hwnd = found[0]
        print(f"[LidarHUD] Found CARLA window: {win32gui.GetWindowText(hwnd)!r}")
        l, t, r, b = win32gui.GetWindowRect(hwnd)
        print(f"[LidarHUD] CARLA rect: left={l} top={t} w={r-l} h={b-t}")
        return l, t, r - l, b - t

    def _setup_win32_overlay(self):
        hwnd = pygame.display.get_wm_info()["window"]
        ex = win32gui.GetWindowLong(hwnd, win32con.GWL_EXSTYLE)
        win32gui.SetWindowLong(
            hwnd, win32con.GWL_EXSTYLE,
            ex | win32con.WS_EX_LAYERED | win32con.WS_EX_TOPMOST,
        )
        win32gui.SetLayeredWindowAttributes(
            hwnd, win32api.RGB(0, 0, 0), 0, win32con.LWA_COLORKEY
        )
        win32gui.SetWindowPos(
            hwnd, win32con.HWND_TOPMOST,
            self.cx, self.cy, self.cw, self.ch, 0,
        )
        print(f"[LidarHUD] Overlay placed at x={self.cx} y={self.cy} w={self.cw} h={self.ch}")

    def _attach_lidars(self):
        bp_lib   = self.world.get_blueprint_library()
        lidar_bp = bp_lib.find('sensor.lidar.ray_cast_semantic')
        lidar_bp.set_attribute('channels',           '32')
        lidar_bp.set_attribute('range',              str(self.LIDAR_RANGE))
        lidar_bp.set_attribute('points_per_second',  '56000')
        lidar_bp.set_attribute('rotation_frequency', '20')
        lidar_bp.set_attribute('upper_fov',          '10')
        lidar_bp.set_attribute('lower_fov',          '-30')

        mount = carla.Transform(carla.Location(x=0.0, z=1.5))
        _dtype = np.dtype([
            ('x',            np.float32),
            ('y',            np.float32),
            ('z',            np.float32),
            ('cos_angle',    np.float32),
            ('object_idx',   np.uint32),
            ('semantic_tag', np.uint32),
        ])

        for i, vm in enumerate(self.vehicle_managers):
            sensor = self.world.spawn_actor(lidar_bp, mount, attach_to=vm.vehicle)

            def _cb(data, idx=i, dtype=_dtype):
                arr = np.frombuffer(data.raw_data, dtype=dtype)
                pts = np.column_stack([arr['x'], arr['y'], arr['z']])
                ids = set(arr['object_idx'].tolist())
                with self._locks[idx]:
                    self._clouds[idx]       = pts
                    self._detected_ids[idx] = ids

            sensor.listen(_cb)
            self._sensors.append(sensor)

    # ======================================================================
    # Per-tick render
    # ======================================================================

    def _get_nearby_vehicles(self):
        platoon_ids = {vm.vehicle.id for vm in self.vehicle_managers}
        return [
            (actor, actor.id in platoon_ids)
            for actor in self.world.get_actors().filter('vehicle.*')
        ]

    @staticmethod
    def _world_to_ego_2d(ego_transform, world_loc):
        dx = world_loc.x - ego_transform.location.x
        dy = world_loc.y - ego_transform.location.y
        yaw = np.deg2rad(ego_transform.rotation.yaw)
        x_fwd =  dx * np.cos(yaw) + dy * np.sin(yaw)
        y_rgt = -dx * np.sin(yaw) + dy * np.cos(yaw)
        return x_fwd, y_rgt

    def _ego_to_screen(self, x_fwd, y_rgt, cx, cy, scale):
        return int(y_rgt * scale + cx), int(-x_fwd * scale + cy)

    def _draw_vehicle_box(self, surf, ego_transform, actor, is_platoon, cx, cy, scale):
        t  = actor.get_transform()
        bb = actor.bounding_box
        ex, ey = bb.extent.x, bb.extent.y

        rel_yaw = np.deg2rad(t.rotation.yaw - ego_transform.rotation.yaw)
        cos_r, sin_r = np.cos(rel_yaw), np.sin(rel_yaw)

        center_world = carla.Location(
            x=t.location.x + bb.location.x * np.cos(np.deg2rad(t.rotation.yaw))
                           - bb.location.y * np.sin(np.deg2rad(t.rotation.yaw)),
            y=t.location.y + bb.location.x * np.sin(np.deg2rad(t.rotation.yaw))
                           + bb.location.y * np.cos(np.deg2rad(t.rotation.yaw)),
        )
        cx_ego, cy_ego = self._world_to_ego_2d(ego_transform, center_world)

        corners_local = [( ex,  ey), ( ex, -ey), (-ex, -ey), (-ex,  ey)]
        screen_pts = []
        for lx, ly in corners_local:
            rx = lx * cos_r - ly * sin_r
            ry = lx * sin_r + ly * cos_r
            screen_pts.append(
                self._ego_to_screen(cx_ego + rx, cy_ego + ry, cx, cy, scale)
            )

        color = COL_BOX_PLATOON if is_platoon else COL_BOX_OTHER
        pygame.draw.polygon(surf, color, screen_pts, 1)

    # ------------------------------------------------------------------

    def render(self, active_vehicle_set):
        """Call once per simulation tick."""
        pygame.event.pump()
        self.screen.fill(COL_TRANSPARENT)

        nearby_vehicles = self._get_nearby_vehicles()

        for i in range(self.n):
            col = i // self.ROWS
            row = i  % self.ROWS

            if self.left_side_only:
                origin_x = col * self.panel_w
            else:
                origin_x = (self.cw - self.panel_w) * col
            origin_y = row * self.panel_h

            with self._locks[i]:
                pts          = self._clouds[i].copy() if self._clouds[i] is not None else None
                detected_ids = self._detected_ids[i].copy()

            vm        = self.vehicle_managers[i]
            is_active = vm.vehicle in active_vehicle_set
            label     = "Leader CAV" if i == 0 else f"Follower CAV {i}"

            self._draw_panel(origin_x, origin_y, self.panel_w, self.panel_h,
                             pts, label, is_active, vm, nearby_vehicles, detected_ids)

        if self.show_topdown and self.map_surf is not None:
            td_x = self.cw * 2 // 3
            td_w = self.cw - td_x
            self._draw_topdown_panel(td_x, 0, td_w, self.ch)

        pygame.display.flip()

    # ------------------------------------------------------------------

    def _draw_panel(self, ox, oy, pw, ph, pts, label, is_active, vm,
                    nearby_vehicles, detected_ids):
        surf = pygame.Surface((pw, ph))
        surf.fill(COL_BG)

        cx, cy = pw // 2, ph // 2
        scale  = min(pw, ph) / 2.0 / self.LIDAR_RANGE

        if pts is not None and len(pts):
            sx = ( pts[:, 1] * scale + cx).astype(np.int32)
            sy = (-pts[:, 0] * scale + cy).astype(np.int32)
            sz =  pts[:, 2]
            in_bounds = (sx >= 0) & (sx < pw) & (sy >= 0) & (sy < ph)
            ground    = in_bounds & (sz < -1.8)
            obstacle  = in_bounds & (sz >= -1.8)
            for px, py in zip(sx[ground],   sy[ground]):
                surf.set_at((int(px), int(py)), (40, 100, 40))
            for px, py in zip(sx[obstacle], sy[obstacle]):
                surf.set_at((int(px), int(py)), (220, 230, 100))

        ego_transform = vm.vehicle.get_transform()
        for actor, is_platoon in nearby_vehicles:
            if actor.id == vm.vehicle.id:
                continue
            if actor.id not in detected_ids:
                continue
            try:
                self._draw_vehicle_box(surf, ego_transform, actor,
                                       is_platoon, cx, cy, scale)
            except Exception:
                pass

        pygame.draw.circle(surf, COL_EGO, (cx, cy), 5)

        try:
            spd     = vm.agent._ego_speed
            spd_txt = self.font_info.render(f"{spd:.1f} km/h", True, COL_SPEED)
            surf.blit(spd_txt, (pw - spd_txt.get_width() - 6,
                                ph - spd_txt.get_height() - 5))
        except Exception:
            pass

        lbl_col = COL_LEADER_LABEL if label == "Leader CAV" else COL_FOLLOW_LABEL
        lbl = self.font_label.render(label, True, lbl_col)
        surf.blit(lbl, (8, 6))
        if not is_active:
            gone = self.font_info.render("[Left Platoon]", True, COL_GONE_LABEL)
            surf.blit(gone, (8 + lbl.get_width() + 6,
                             6 + (lbl.get_height() - gone.get_height()) // 2))

        pygame.draw.rect(surf, COL_BORDER, (0, 0, pw, ph), 1)
        self.screen.blit(surf, (ox, oy))

    # ------------------------------------------------------------------

    def _blit_center_text_with_outline(
        self,
        surface,
        text,
        center,
        color,
        outline=(0, 0, 0),
        rotation_deg=0,
        font=None,
    ):
        """Draw centered text with outline, optionally rotated."""
        if font is None:
            font = self.font_td_label

        label = font.render(text, True, color)
        pad = 3
        temp = pygame.Surface(
            (label.get_width() + pad * 2 + 2, label.get_height() + pad * 2 + 2),
            pygame.SRCALPHA,
        )

        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
            outline_surf = font.render(text, True, outline)
            temp.blit(outline_surf, (pad + dx, pad + dy))

        temp.blit(label, (pad, pad))

        if rotation_deg:
            temp = pygame.transform.rotate(temp, rotation_deg)

        x = int(center[0] - temp.get_width() // 2)
        y = int(center[1] - temp.get_height() // 2)
        surface.blit(temp, (x, y))

    # ------------------------------------------------------------------

    def _draw_topdown_panel(self, ox, oy, pw, ph):
        """
        Fixed north-up aerial view filling the entire panel rectangle.

        Follows the no_rendering_mode.py hero-mode pipeline:
          1. Build a rectangular "hero surface" in map-pixel space centred on the
             leader, containing the pre-rendered road map + pygame vehicle
             graphics.
          2. Draw vehicles in fixed map coordinates; only vehicle polygons rotate.
          3. smoothscale the crop directly to the panel rectangle.
        """
        surf = pygame.Surface((pw, ph))
        surf.fill(_TD_BG)

        ppm = self.map_surf.ppm
        crop_half_h = max(1, int(self.topdown_range * _TD_VIEW_ZOOM * ppm))
        crop_half_w = max(1, int(crop_half_h * ph / max(1, pw)))
        full_crop_w = 2 * crop_half_w
        full_crop_h = 2 * crop_half_h

        # ------------------------------------------------------------------
        # 1. Build hero_surf: pre-rendered map crop centred on leader
        # ------------------------------------------------------------------
        leader_t   = self.vehicle_managers[2].vehicle.get_transform()
        c_mx, c_my = self.map_surf.world_to_pixel(leader_t.location)
        crop_ox    = c_mx - crop_half_w
        crop_oy    = c_my - crop_half_h

        # Hero surface matches the panel aspect ratio in map-pixel space
        hero_surf = pygame.Surface((full_crop_w, full_crop_h))
        hero_surf.fill(_TD_BG)

        map_w, map_h = self.map_surf.surface.get_size()
        x0 = max(0,     c_mx - crop_half_w)
        y0 = max(0,     c_my - crop_half_h)
        x1 = min(map_w, c_mx + crop_half_w)
        y1 = min(map_h, c_my + crop_half_h)
        if x1 > x0 and y1 > y0:
            sub = self.map_surf.surface.subsurface(pygame.Rect(x0, y0, x1-x0, y1-y0))
            hero_surf.blit(sub, (x0 - crop_ox, y0 - crop_oy))

        # ------------------------------------------------------------------
        # 2. Draw vehicles as simple pygame polygons on hero_surf
        #    (pentagon shape pointing forward, same as no_rendering_mode.py)
        # ------------------------------------------------------------------
        platoon_ids = {vm.vehicle.id for vm in self.vehicle_managers}

        def to_hero_px(wx, wy):
            mpx, mpy = self.map_surf.world_to_pixel(carla.Location(x=wx, y=wy))
            return mpx - crop_ox, mpy - crop_oy

        for actor in self.world.get_actors().filter('vehicle.*'):
            t  = actor.get_transform()
            bb = actor.bounding_box
            is_platoon = actor.id in platoon_ids
            color = _TD_PLATOON if is_platoon else _TD_OTHER

            yaw   = math.radians(t.rotation.yaw)
            cos_y = math.cos(yaw)
            sin_y = math.sin(yaw)
            ex, ey = bb.extent.x, bb.extent.y

            local_pts = [(-ex, -ey), (ex*0.6, -ey), (ex, 0.0), (ex*0.6, ey), (-ex, ey)]
            pts = [
                to_hero_px(t.location.x + lx*cos_y - ly*sin_y,
                           t.location.y + lx*sin_y + ly*cos_y)
                for lx, ly in local_pts
            ]
            if not any(-50 < hx < full_crop_w+50 and -50 < hy < full_crop_h+50
                       for hx, hy in pts):
                continue
            pygame.draw.polygon(hero_surf, color, pts, 0)   # 先实心
            pygame.draw.polygon(hero_surf, (255, 255, 255), pts, 3)   # 再白色描边

        # Vehicle labels on hero_surf:
        # platoon vehicles use L / F1 / F2..., other vehicles use H.
        label_items = []
        for actor in self.world.get_actors().filter('vehicle.*'):
            t = actor.get_transform()
            hx, hy = to_hero_px(t.location.x, t.location.y)
            if not (0 <= hx < full_crop_w and 0 <= hy < full_crop_h):
                continue

            if actor.id in platoon_ids:
                idx = next((j for j, vm in enumerate(self.vehicle_managers) if vm.vehicle.id == actor.id), None)
                if idx is None:
                    continue
                label_text = "L" if idx == 0 else f"F{idx}"
                label_color = _TD_TEXT
            else:
                label_text = "H"
                label_color = COLOR_WHITE

            label_items.append((label_text, label_color, hx, hy))

        # ------------------------------------------------------------------
        # 3. Rotate the fixed BEV orientation 90 degrees counter-clockwise,
        #    then stretch it to fill the panel rectangle.
        # ------------------------------------------------------------------
        rotated = pygame.transform.rotate(hero_surf, 90)
        scaled = pygame.transform.smoothscale(rotated, (pw, ph))
        surf.blit(scaled, (0, 0))

        scale_x = pw / max(1, full_crop_h)
        scale_y = ph / max(1, full_crop_w)
        for label_text, label_color, hx, hy in label_items:
            panel_x = hy * scale_x
            panel_y = (full_crop_w - hx) * scale_y
            self._blit_center_text_with_outline(
                surf, label_text, (panel_x, panel_y), label_color
            )

        # ------------------------------------------------------------------
        # 4. Scale bar
        #    Approximation: min(pw,ph) ≈ 2×range metres on screen
        # ------------------------------------------------------------------
        bar_m  = 50
        visible_vertical_m = (2.0 * crop_half_w) / ppm
        px_per_m = ph / visible_vertical_m
        bar_px = int(bar_m * px_per_m)
        scale_width = 4
        tick_half_w = 7
        bx, by = pw - 28, ph - 18
        pygame.draw.line(surf, _TD_SCALE, (bx, by), (bx, by - bar_px), scale_width)
        for ey_ in (by, by - bar_px):
            pygame.draw.line(
                surf,
                _TD_SCALE,
                (bx - tick_half_w, ey_),
                (bx + tick_half_w, ey_),
                scale_width,
            )
        bar_lbl = self.font_td_scale.render(f"{bar_m}m", True, COLOR_WHITE)
        bar_lbl = pygame.transform.rotate(bar_lbl, 90)
        surf.blit(bar_lbl, (bx - bar_lbl.get_width() - 12,
                            by - (bar_px + bar_lbl.get_height())//2))

        # ------------------------------------------------------------------
        # 5. Title
        # ------------------------------------------------------------------
        title = self.font_td_title.render("Bird's Eye View", True, COLOR_WHITE)
        surf.blit(title, (8, 8))

        self.screen.blit(surf, (ox, oy))

    # ======================================================================
    # Cleanup
    # ======================================================================

    def destroy(self):
        for s in self._sensors:
            try:
                s.stop()
                s.destroy()
            except Exception:
                pass
        self._sensors.clear()
        pygame.quit()
