# -*- coding: utf-8 -*-
"""
Lidar HUD overlay for CARLA simulation.

Renders top-down lidar point clouds for up to 6 platoon vehicles in a
borderless, always-on-top pygame window that is snapped to the CARLA
window at startup.

Layout (left column = vehicles 0-2, right column = vehicles 3-5):
  ┌──────────┬──────────┐
  │ Leader   │ Fol. 3   │
  │ Fol. 1   │ Fol. 4   │
  │ Fol. 2   │ Fol. 5   │
  └──────────┴──────────┘

The center of the CARLA window is transparent so the simulation remains
visible. Panel width = 22 % of CARLA width each side.
"""

import threading
import numpy as np
import carla
import pygame

try:
    import win32gui
    import win32con
    import win32api
    HAS_WIN32 = True
except ImportError:
    HAS_WIN32 = False

# Substrings to match against window titles (case-insensitive, first match wins)
CARLA_TITLE_KEYWORDS = ["carlaue4", "carla", "unreal engine"]

# Fraction of CARLA window width taken by each panel column
PANEL_WIDTH_FRAC = 0.22

# Colors
COL_BG           = (12, 12, 18)      # panel background
COL_TRANSPARENT  = (0, 0, 0)         # chroma-key (pure black = transparent)
COL_BORDER       = (55, 55, 70)      # panel border
COL_POINT        = (80, 210, 100)    # lidar point
COL_EGO          = (255, 70,  70)    # ego vehicle dot
COL_LEADER_LABEL = (255, 200,  50)   # Leader CAV text
COL_FOLLOW_LABEL = (200, 200, 200)   # Follower text
COL_GONE_LABEL   = (160,  60,  60)   # Left Platoon text
COL_SPEED        = (140, 200, 255)   # speed readout
COL_BOX_PLATOON  = (80,  180, 255)   # bounding box: platoon member
COL_BOX_OTHER    = (200, 100, 255)   # bounding box: non-platoon vehicle


class LidarHUD:
    """Borderless transparent HUD showing lidar views for up to 6 vehicles."""

    ROWS = 3
    COLS = 2
    MAX_VEHICLES = ROWS * COLS     # 6
    LIDAR_RANGE  = 50.0            # metres

    def __init__(self, world, vehicle_managers):
        """
        Parameters
        ----------
        world : carla.World
        vehicle_managers : list[VehicleManager]
            The first MAX_VEHICLES entries are used.
        """
        self.world = world
        self.vehicle_managers = vehicle_managers[:self.MAX_VEHICLES]
        self.n = len(self.vehicle_managers)

        self._locks       = [threading.Lock() for _ in range(self.n)]
        self._clouds      = [None] * self.n   # latest xyz point clouds (N×3)
        self._detected_ids = [set()  for _ in range(self.n)]  # actor IDs with lidar hits
        self._sensors: list[carla.Actor] = []

        # ------------------------------------------------------------------
        # Locate CARLA window and derive panel geometry
        # ------------------------------------------------------------------
        carla_rect = self._find_carla_window()
        if carla_rect is None:
            raise RuntimeError(
                'Cannot find CARLA window. '
                'Check the window title list printed above and set the correct '
                'keyword in CARLA_TITLE_KEYWORDS inside lidar_hud.py.'
            )
        self.cx, self.cy, self.cw, self.ch = carla_rect

        self.panel_w = int(self.cw * PANEL_WIDTH_FRAC)
        self.panel_h = self.ch // self.ROWS

        # ------------------------------------------------------------------
        # pygame window
        # ------------------------------------------------------------------
        pygame.init()
        pygame.display.set_caption("LidarHUD")
        self.screen = pygame.display.set_mode(
            (self.cw, self.ch), pygame.NOFRAME
        )
        self.font_label = pygame.font.SysFont("Arial", 17, bold=True)
        self.font_info  = pygame.font.SysFont("Arial", 13)

        # ------------------------------------------------------------------
        # Win32 overlay (transparent + always-on-top)
        # ------------------------------------------------------------------
        if HAS_WIN32:
            self._setup_win32_overlay()
        else:
            print("[LidarHUD] pywin32 not found – running as normal window.")

        # ------------------------------------------------------------------
        # Lidar sensors
        # ------------------------------------------------------------------
        self._attach_lidars()

    # ------------------------------------------------------------------
    # Setup helpers
    # ------------------------------------------------------------------

    def _find_carla_window(self):
        """Return (x, y, w, h) of the CARLA window by fuzzy title match, or None."""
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
            # Print visible window titles to help diagnose
            titles = []
            def _list_cb(hwnd, _):
                if win32gui.IsWindowVisible(hwnd):
                    t = win32gui.GetWindowText(hwnd)
                    if t:
                        titles.append(t)
            win32gui.EnumWindows(_list_cb, None)
            print("[LidarHUD] Could not find CARLA window. Visible windows:")
            for t in titles:
                print(f"  - {t!r}")
            return None

        hwnd = found[0]
        title = win32gui.GetWindowText(hwnd)
        print(f"[LidarHUD] Found CARLA window: {title!r}")
        l, t, r, b = win32gui.GetWindowRect(hwnd)
        return l, t, r - l, b - t

    def _setup_win32_overlay(self):
        hwnd = pygame.display.get_wm_info()["window"]
        # Add layered + tool-window style (tool-window hides from taskbar)
        ex = win32gui.GetWindowLong(hwnd, win32con.GWL_EXSTYLE)
        win32gui.SetWindowLong(
            hwnd, win32con.GWL_EXSTYLE,
            ex | win32con.WS_EX_LAYERED | win32con.WS_EX_TOPMOST
        )
        # Pure black (0,0,0) pixels become transparent
        win32gui.SetLayeredWindowAttributes(
            hwnd,
            win32api.RGB(0, 0, 0),
            0,
            win32con.LWA_COLORKEY
        )
        # Snap to CARLA window position
        win32gui.SetWindowPos(
            hwnd, win32con.HWND_TOPMOST,
            self.cx, self.cy, self.cw, self.ch, 0
        )

    def _attach_lidars(self):
        bp_lib   = self.world.get_blueprint_library()
        # Semantic lidar: each point carries object_idx so we know which
        # actors were actually hit → enables occlusion-aware bounding boxes.
        lidar_bp = bp_lib.find('sensor.lidar.ray_cast_semantic')
        lidar_bp.set_attribute('channels',           '32')
        lidar_bp.set_attribute('range',              str(self.LIDAR_RANGE))
        lidar_bp.set_attribute('points_per_second',  '56000')
        lidar_bp.set_attribute('rotation_frequency', '20')
        lidar_bp.set_attribute('upper_fov',          '10')
        lidar_bp.set_attribute('lower_fov',          '-30')

        # z=1.5m → vehicle rooftop (actor origin is at vehicle bottom in CARLA)
        mount = carla.Transform(carla.Location(x=0.0, z=1.5))

        # Semantic lidar raw layout per point (6 × float32 = 24 bytes):
        #   x, y, z, cos_inc_angle, object_idx (uint32), semantic_tag (uint32)
        _dtype = np.dtype([
            ('x',           np.float32),
            ('y',           np.float32),
            ('z',           np.float32),
            ('cos_angle',   np.float32),
            ('object_idx',  np.uint32),
            ('semantic_tag',np.uint32),
        ])

        for i, vm in enumerate(self.vehicle_managers):
            sensor = self.world.spawn_actor(lidar_bp, mount,
                                            attach_to=vm.vehicle)

            def _cb(data, idx=i, dtype=_dtype):
                arr  = np.frombuffer(data.raw_data, dtype=dtype)
                pts  = np.column_stack([arr['x'], arr['y'], arr['z']])
                ids  = set(arr['object_idx'].tolist())
                with self._locks[idx]:
                    self._clouds[idx]       = pts
                    self._detected_ids[idx] = ids

            sensor.listen(_cb)
            self._sensors.append(sensor)

    # ------------------------------------------------------------------
    # Per-tick render
    # ------------------------------------------------------------------

    def _get_nearby_vehicles(self):
        """
        Return a list of (vehicle_actor, is_platoon_member) for all vehicles
        in the world, used for bounding-box overlay.
        """
        platoon_ids = {vm.vehicle.id for vm in self.vehicle_managers}
        result = []
        for actor in self.world.get_actors().filter('vehicle.*'):
            result.append((actor, actor.id in platoon_ids))
        return result

    @staticmethod
    def _world_to_ego_2d(ego_transform, world_loc):
        """
        Convert a world-space carla.Location to (x_fwd, y_right) in ego frame.
        """
        dx = world_loc.x - ego_transform.location.x
        dy = world_loc.y - ego_transform.location.y
        yaw = np.deg2rad(ego_transform.rotation.yaw)
        x_fwd =  dx * np.cos(yaw) + dy * np.sin(yaw)
        y_rgt = -dx * np.sin(yaw) + dy * np.cos(yaw)
        return x_fwd, y_rgt

    def _ego_to_screen(self, x_fwd, y_rgt, cx, cy, scale):
        sx = int( y_rgt * scale + cx)
        sy = int(-x_fwd * scale + cy)
        return sx, sy

    def _draw_vehicle_box(self, surf, ego_transform, actor, is_platoon, cx, cy, scale):
        """Draw a rotated bounding box for `actor` as seen from `ego_transform`."""
        t  = actor.get_transform()
        bb = actor.bounding_box
        ex, ey = bb.extent.x, bb.extent.y   # half-length, half-width

        # Relative yaw of the other vehicle in ego frame
        rel_yaw = np.deg2rad(t.rotation.yaw - ego_transform.rotation.yaw)
        cos_r, sin_r = np.cos(rel_yaw), np.sin(rel_yaw)

        # Centre of bounding box in world space
        # (bounding_box.location is offset from actor origin in actor-local frame)
        center_world = carla.Location(
            x=t.location.x + bb.location.x * np.cos(np.deg2rad(t.rotation.yaw))
                           - bb.location.y * np.sin(np.deg2rad(t.rotation.yaw)),
            y=t.location.y + bb.location.x * np.sin(np.deg2rad(t.rotation.yaw))
                           + bb.location.y * np.cos(np.deg2rad(t.rotation.yaw)),
        )
        cx_ego, cy_ego = self._world_to_ego_2d(ego_transform, center_world)

        # 4 corners in actor-local frame → rotate by rel_yaw
        corners_local = [( ex,  ey), ( ex, -ey), (-ex, -ey), (-ex,  ey)]
        screen_pts = []
        for lx, ly in corners_local:
            rx = lx * cos_r - ly * sin_r
            ry = lx * sin_r + ly * cos_r
            sx, sy = self._ego_to_screen(cx_ego + rx, cy_ego + ry, cx, cy, scale)
            screen_pts.append((sx, sy))

        color = COL_BOX_PLATOON if is_platoon else COL_BOX_OTHER
        pygame.draw.polygon(surf, color, screen_pts, 1)

    def render(self, active_vehicle_set):
        """
        Call once per simulation tick.

        Parameters
        ----------
        active_vehicle_set : set[carla.Vehicle]
            Vehicles still present in the platoon. Others are shown as
            "Left Platoon".
        """
        pygame.event.pump()
        # Fill with chroma key so centre of CARLA is visible
        self.screen.fill(COL_TRANSPARENT)

        nearby_vehicles = self._get_nearby_vehicles()

        for i in range(self.n):
            col = i // self.ROWS          # 0 = left column, 1 = right column
            row = i  % self.ROWS          # 0-2 top to bottom

            origin_x = (self.cw - self.panel_w) * col  # 0 or right edge
            origin_y = row * self.panel_h

            with self._locks[i]:
                pts          = self._clouds[i].copy() if self._clouds[i] is not None else None
                detected_ids = self._detected_ids[i].copy()

            vm        = self.vehicle_managers[i]
            is_active = vm.vehicle in active_vehicle_set
            label     = "Leader CAV" if i == 0 else f"Follower CAV {i}"

            self._draw_panel(origin_x, origin_y, self.panel_w, self.panel_h,
                             pts, label, is_active, vm, nearby_vehicles,
                             detected_ids)

        pygame.display.flip()

    def _draw_panel(self, ox, oy, pw, ph, pts, label, is_active, vm,
                    nearby_vehicles, detected_ids):
        surf = pygame.Surface((pw, ph))
        surf.fill(COL_BG)

        cx, cy = pw // 2, ph // 2
        scale  = min(pw, ph) / 2.0 / self.LIDAR_RANGE

        # Always render point cloud regardless of platoon status
        if pts is not None and len(pts):
            # CARLA sensor frame: X forward, Y right → screen: Y→right, X→up
            sx = ( pts[:, 1] * scale + cx).astype(np.int32)
            sy = (-pts[:, 0] * scale + cy).astype(np.int32)
            sz =  pts[:, 2]   # z in sensor frame; ground ≈ -2m, vehicles > -1.8m
            in_bounds = (sx >= 0) & (sx < pw) & (sy >= 0) & (sy < ph)
            # Ground points (below vehicle height): dim
            ground = in_bounds & (sz < -1.8)
            # Obstacle / vehicle points: bright
            obstacle = in_bounds & (sz >= -1.8)
            for px, py in zip(sx[ground], sy[ground]):
                surf.set_at((int(px), int(py)), (40, 100, 40))   # dim green
            for px, py in zip(sx[obstacle], sy[obstacle]):
                surf.set_at((int(px), int(py)), (220, 230, 100)) # bright yellow

        # Bounding boxes — only for vehicles with actual lidar returns this frame
        # (occlusion-aware: if no rays hit the vehicle, no box is drawn)
        ego_transform = vm.vehicle.get_transform()
        for actor, is_platoon in nearby_vehicles:
            if actor.id == vm.vehicle.id:
                continue   # skip ego – shown as centre dot
            if actor.id not in detected_ids:
                continue   # occluded or out of range – skip
            try:
                self._draw_vehicle_box(surf, ego_transform, actor,
                                       is_platoon, cx, cy, scale)
            except Exception:
                pass

        # Ego dot (drawn on top of boxes)
        pygame.draw.circle(surf, COL_EGO, (cx, cy), 5)

        # Speed readout
        try:
            spd = vm.agent._ego_speed   # km/h
            spd_txt = self.font_info.render(f"{spd:.1f} km/h", True, COL_SPEED)
            surf.blit(spd_txt, (pw - spd_txt.get_width() - 6,
                                ph - spd_txt.get_height() - 5))
        except Exception:
            pass

        # Label row: "Leader CAV" / "Follower CAV N"  [Left Platoon]
        lbl_col = COL_LEADER_LABEL if label == "Leader CAV" else COL_FOLLOW_LABEL
        lbl = self.font_label.render(label, True, lbl_col)
        surf.blit(lbl, (8, 6))
        if not is_active:
            gone = self.font_info.render("[Left Platoon]", True, COL_GONE_LABEL)
            surf.blit(gone, (8 + lbl.get_width() + 6,
                             6 + (lbl.get_height() - gone.get_height()) // 2))

        # Border (drawn last so it's on top)
        pygame.draw.rect(surf, COL_BORDER, (0, 0, pw, ph), 1)

        self.screen.blit(surf, (ox, oy))

    # ------------------------------------------------------------------
    # Cleanup
    # ------------------------------------------------------------------

    def destroy(self):
        for s in self._sensors:
            try:
                s.stop()
                s.destroy()
            except Exception:
                pass
        self._sensors.clear()
        pygame.quit()
