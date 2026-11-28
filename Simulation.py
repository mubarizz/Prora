import sys
import math
import time
import heapq
from collections import deque
import serial
import serial.tools.list_ports
import pygame
from pygame.locals import *
from OpenGL.GL import *
from OpenGL.GLU import *

# ================= Configuration =================
BAUD_RATE = 115200
DEFAULT_PORT = "/dev/cu.usbserial-0001"
WIN_W, WIN_H = 1380, 860
VIEW_3D_W = 930
DRONE_RADIUS_M = 0.65
# =================================================


# ==============================================================================
# 1. Expanded Multi-District City Grid, Solid Buildings, Moving Cars & Pedestrians
# ==============================================================================
# Street Grid Layout:
#   - 5 North-South Avenues:       X = -64.0, -32.0, 0.0, +32.0, +64.0 m (Road width: 8.0-9.0 m)
#   - 8 East-West Cross Streets:   Y = -32.0, 0.0, +32.0, +64.0, +96.0, +128.0, +160.0, +192.0 m
#   - 28 Inner Multi-Building City Blocks + Outer Perimeter Skyline + Mid-Block Alleys & Plazas
AVE_X = [-64.0, -32.0, 0.0, 32.0, 64.0]
CROSS_Y = [-32.0, 0.0, 32.0, 64.0, 96.0, 128.0, 160.0, 192.0]


def build_complex_city():
    """
    Builds a dense 5-Avenue x 8-Cross-Street metropolitan city grid with:
      - 28 inner city blocks across 4 block columns (X = -48, -16, +16, +48) and 7 rows (Y = -16..+176)
      - Varied multi-building architecture: twin-tower narrow canyons, East-West service alleys,
        L-shaped courtyards, stepped skyscrapers, and corner market plazas
      - Street-level clock towers, monuments, and kiosks at key intersections
    Each building tuple: (cx, cy, wx, wy, height, fill_rgb, edge_rgb)
    """
    palette = [
        ((0.17, 0.22, 0.31), (0.32, 0.46, 0.65)),
        ((0.25, 0.21, 0.27), (0.48, 0.39, 0.54)),
        ((0.15, 0.25, 0.28), (0.28, 0.54, 0.58)),
        ((0.26, 0.23, 0.19), (0.50, 0.44, 0.37)),
        ((0.20, 0.24, 0.22), (0.38, 0.50, 0.44)),
        ((0.22, 0.19, 0.25), (0.45, 0.38, 0.55)),
    ]
    buildings = []
    b_idx = 0

    def add_bldg(cx, cy, wx, wy, h):
        nonlocal b_idx
        c_fill, c_edge = palette[b_idx % len(palette)]
        buildings.append((float(cx), float(cy), float(wx), float(wy), float(h), c_fill, c_edge))
        b_idx += 1

    block_y_centers = [-16.0, 16.0, 48.0, 80.0, 112.0, 144.0, 176.0]
    block_x_centers = [-48.0, -16.0, 16.0, 48.0]

    for row_i, cy in enumerate(block_y_centers):
        for col_i, cx in enumerate(block_x_centers):
            pattern = (row_i + col_i) % 4
            if pattern == 0:
                # Twin high-rise towers with a narrow 4.5 m North-South fly-through alley between them
                add_bldg(cx - 5.2, cy, 8.2, 17.5, 11.5 + (row_i % 3) * 3.5)
                add_bldg(cx + 5.2, cy, 8.2, 17.5, 15.0 + (col_i % 2) * 3.0)
            elif pattern == 1:
                # North & South block buildings with an East-West mid-block pedestrian alley
                add_bldg(cx, cy - 5.2, 18.0, 7.8, 9.5 + (row_i % 4) * 2.5)
                add_bldg(cx, cy + 5.2, 18.0, 7.8, 13.5 + (col_i % 3) * 2.5)
            elif pattern == 2:
                # Corner skyscraper + low-rise annex + courtyard kiosk
                sign = 1 if (col_i % 2 == 0) else -1
                add_bldg(cx - 4.0 * sign, cy - 3.5, 10.5, 11.0, 17.0 + (row_i % 2) * 3.0)
                add_bldg(cx + 4.5 * sign, cy + 4.5, 8.5, 9.0, 8.5)
                add_bldg(cx + 4.8 * sign, cy - 5.2, 5.5, 5.5, 6.0)
            else:
                # 4-Quadrant Micro-Block with cross-alley intersection inside the block!
                add_bldg(cx - 5.2, cy - 5.2, 7.8, 7.8, 10.5 + (row_i % 3) * 2.5)
                add_bldg(cx + 5.2, cy - 5.2, 7.8, 7.8, 13.0 + (col_i % 2) * 3.0)
                add_bldg(cx - 5.2, cy + 5.2, 7.8, 7.8, 14.5)
                add_bldg(cx + 5.2, cy + 5.2, 7.8, 7.8, 9.0 + (row_i % 2) * 3.5)

    # Outer Perimeter Skyline beyond West Blvd (X = -78) and East Blvd (X = +78)
    for row_i, cy in enumerate(block_y_centers):
        add_bldg(-78.0, cy, 11.0, 18.5, 11.0 + (row_i % 3) * 4.0)
        add_bldg(78.0, cy, 11.0, 18.5, 12.5 + ((row_i + 1) % 3) * 3.5)

    # Street-Level Obstacles / Kiosks / Monuments at select intersections
    add_bldg(0.0, 48.0, 3.0, 3.0, 9.0)      # Clock-tower monument in Main Ave at Y=48m
    add_bldg(0.0, 112.0, 3.4, 3.4, 11.5)    # Metro ventilation tower in Main Ave at Y=112m
    add_bldg(-16.0, 32.0, 3.8, 2.8, 8.0)    # Cross-street plaza kiosk at (-16, 32)
    add_bldg(16.0, 64.0, 3.8, 2.8, 8.5)     # Cross-street plaza kiosk at (+16, 64)
    add_bldg(-32.0, 80.0, 3.0, 3.0, 9.5)    # West Ave monument at (-32, 80)
    add_bldg(32.0, 80.0, 3.0, 3.0, 9.5)     # East Ave monument at (+32, 80)
    add_bldg(-48.0, 96.0, 3.6, 2.8, 8.0)    # Outer plaza kiosk at (-48, 96)
    add_bldg(48.0, 128.0, 3.6, 2.8, 8.5)    # Outer plaza kiosk at (+48, 128)

    return buildings


CITY_BUILDINGS = build_complex_city()


class CityTrafficManager:
    """
    Simulates living city traffic across the 5-Avenue x 8-Cross-Street grid:
      - 26 Autonomous 3D Vehicles (Sedans, Taxis, Delivery Vans, Police Cruisers) driving in proper
        right-hand lanes, turning at intersections onto cross streets and avenues.
      - 52 Animated 3D Pedestrians walking along block sidewalks and crossing intersections with
        swinging arms/legs.
      - Provides 3D AABB collision checks for low-altitude drone flight (z < 1.9 m).
    """
    def __init__(self):
        self.cars = []
        self.pedestrians = []
        self._init_cars()
        self._init_pedestrians()

    def _init_cars(self):
        car_styles = [
            # (length, width, height, body_rgb, roof_rgb)
            (3.6, 1.65, 1.35, (0.92, 0.76, 0.12), (0.98, 0.86, 0.25)),  # Yellow City Taxi
            (3.7, 1.68, 1.32, (0.85, 0.18, 0.18), (0.95, 0.28, 0.28)),  # Red Sports Sedan
            (3.8, 1.70, 1.38, (0.18, 0.45, 0.88), (0.28, 0.58, 0.98)),  # Blue Cruiser
            (4.3, 1.82, 1.85, (0.88, 0.90, 0.94), (0.96, 0.98, 1.00)),  # White Delivery Van
            (3.7, 1.68, 1.35, (0.22, 0.78, 0.48), (0.32, 0.90, 0.58)),  # Emerald EV Sedan
            (3.8, 1.72, 1.38, (0.28, 0.30, 0.36), (0.40, 0.44, 0.52)),  # Dark Executive Sedan
        ]
        idx = 0
        # 1. Cars cruising North & South along all 5 Avenues
        for ave_i, ax in enumerate(AVE_X):
            for dir_sign in (1, -1):
                for slot in range(2):
                    style = car_styles[idx % len(car_styles)]
                    lane_x = ax + (2.0 if dir_sign > 0 else -2.0)
                    start_y = -24.0 + ((idx * 31 + slot * 85) % 205)
                    speed = 5.5 + (idx % 4) * 1.15
                    self.cars.append({
                        'x': lane_x, 'y': start_y,
                        'vx': 0.0, 'vy': dir_sign * speed,
                        'yaw': 0.0 if dir_sign > 0 else 180.0,
                        'speed': speed,
                        'axis': 'NS', 'road_coord': ax, 'dir': dir_sign,
                        'last_turn_coord': -999.0,
                        'style': style, 'id': idx
                    })
                    idx += 1

        # 2. Cars cruising East & West along Cross Streets
        for cr_i, cy in enumerate(CROSS_Y[1:-1]):
            for dir_sign in (1, -1):
                style = car_styles[idx % len(car_styles)]
                lane_y = cy + (-1.9 if dir_sign > 0 else 1.9)
                start_x = -56.0 + ((idx * 29) % 112)
                speed = 5.0 + (idx % 3) * 1.2
                self.cars.append({
                    'x': start_x, 'y': lane_y,
                    'vx': dir_sign * speed, 'vy': 0.0,
                    'yaw': -90.0 if dir_sign > 0 else 90.0,
                    'speed': speed,
                    'axis': 'EW', 'road_coord': cy, 'dir': dir_sign,
                    'last_turn_coord': -999.0,
                    'style': style, 'id': idx
                })
                idx += 1

    def _init_pedestrians(self):
        shirt_colors = [
            (0.95, 0.32, 0.28), (0.22, 0.75, 0.98), (0.98, 0.82, 0.20),
            (0.35, 0.92, 0.52), (0.88, 0.42, 0.95), (0.95, 0.95, 0.98),
            (1.00, 0.55, 0.18)
        ]
        block_y_centers = [-16.0, 16.0, 48.0, 80.0, 112.0, 144.0, 176.0]
        block_x_centers = [-48.0, -16.0, 16.0, 48.0]
        p_idx = 0
        # Place animated pedestrians patrolling the sidewalk perimeter around city blocks
        for row_i, cy in enumerate(block_y_centers):
            for col_i, cx in enumerate(block_x_centers):
                # 2 pedestrians per block on opposite corners
                for k in range(2):
                    hw, hh = 11.4, 11.4
                    waypoints = [
                        (cx - hw, cy - hh),
                        (cx + hw, cy - hh),
                        (cx + hw, cy + hh),
                        (cx - hw, cy + hh),
                    ]
                    if (row_i + col_i + k) % 2 == 1:
                        waypoints.reverse()
                    wp_idx = (p_idx + k * 2) % 4
                    sx, sy = waypoints[wp_idx]
                    next_wp = (wp_idx + 1) % 4
                    tx, ty = waypoints[next_wp]
                    t_frac = ((p_idx * 37) % 100) / 100.0
                    px = sx + (tx - sx) * t_frac
                    py = sy + (ty - sy) * t_frac
                    self.pedestrians.append({
                        'x': px, 'y': py,
                        'waypoints': waypoints,
                        'target_idx': next_wp,
                        'speed': 1.25 + (p_idx % 4) * 0.18,
                        'phase': p_idx * 1.1,
                        'yaw': 0.0,
                        'color': shirt_colors[p_idx % len(shirt_colors)]
                    })
                    p_idx += 1

    def update(self, dt):
        # 1. Update Moving Vehicles & Intersection Turns
        for idx, car in enumerate(self.cars):
            # Maintain spacing behind another car in the same lane
            spd = car['speed']
            for other in self.cars:
                if other['id'] == car['id'] or other['axis'] != car['axis'] or other['dir'] != car['dir']:
                    continue
                if abs(other['road_coord'] - car['road_coord']) < 0.8:
                    dist_ahead = (other['y'] - car['y']) * car['dir'] if car['axis'] == 'NS' else (other['x'] - car['x']) * car['dir']
                    if 0.0 < dist_ahead < 7.5:
                        spd = min(spd, other['speed'] * 0.45)

            if car['axis'] == 'NS':
                car['vx'] = 0.0
                car['vy'] = car['dir'] * spd
                car['x'] = car['road_coord'] + (2.0 if car['dir'] > 0 else -2.0)
                car['y'] += car['vy'] * dt
                car['yaw'] = 0.0 if car['dir'] > 0 else 180.0

                # Keep clear of the Base Helipad center (0, 0) so a parked pad drone isn't run over on boot
                if abs(car['road_coord']) < 1.0 and abs(car['y']) < 4.5:
                    car['x'] = 3.1 if car['dir'] > 0 else -3.1

                # Turn onto an East-West Cross Street at some intersections
                for cr_i, cy in enumerate(CROSS_Y):
                    if abs(car['y'] - cy) < 0.45 and abs(cy - car['last_turn_coord']) > 8.0:
                        if (car['id'] + cr_i + int(abs(car['road_coord']))) % 3 == 0:
                            new_dir = 1 if ((car['id'] + cr_i) % 2 == 0) else -1
                            if (car['road_coord'] <= -60.0 and new_dir < 0) or (car['road_coord'] >= 60.0 and new_dir > 0):
                                new_dir = -new_dir
                            car['axis'] = 'EW'
                            car['road_coord'] = cy
                            car['dir'] = new_dir
                            car['y'] = cy + (-1.9 if new_dir > 0 else 1.9)
                            car['last_turn_coord'] = car['x']
                            break

                # Wrap around at North/South city boundaries
                if car['y'] > 204.0:
                    car['y'] = -44.0
                    car['last_turn_coord'] = -999.0
                elif car['y'] < -44.0:
                    car['y'] = 204.0
                    car['last_turn_coord'] = -999.0

            else:  # 'EW'
                car['vx'] = car['dir'] * spd
                car['vy'] = 0.0
                car['y'] = car['road_coord'] + (-1.9 if car['dir'] > 0 else 1.9)
                car['x'] += car['vx'] * dt
                car['yaw'] = -90.0 if car['dir'] > 0 else 90.0

                if abs(car['road_coord']) < 1.0 and abs(car['x']) < 4.5:
                    car['y'] = -3.1 if car['dir'] > 0 else 3.1

                # Turn onto a North-South Avenue at some intersections
                for av_i, ax in enumerate(AVE_X):
                    if abs(car['x'] - ax) < 0.45 and abs(ax - car['last_turn_coord']) > 8.0:
                        if (car['id'] + av_i + int(abs(car['road_coord']))) % 3 == 0:
                            new_dir = 1 if ((car['id'] + av_i) % 2 == 0) else -1
                            if (car['road_coord'] <= -28.0 and new_dir < 0) or (car['road_coord'] >= 188.0 and new_dir > 0):
                                new_dir = -new_dir
                            car['axis'] = 'NS'
                            car['road_coord'] = ax
                            car['dir'] = new_dir
                            car['x'] = ax + (2.0 if new_dir > 0 else -2.0)
                            car['last_turn_coord'] = car['y']
                            break

                if car['x'] > 76.0:
                    car['x'] = -76.0
                    car['last_turn_coord'] = -999.0
                elif car['x'] < -76.0:
                    car['x'] = 76.0
                    car['last_turn_coord'] = -999.0

        # 2. Update Walking Pedestrians
        for ped in self.pedestrians:
            tx, ty = ped['waypoints'][ped['target_idx']]
            dx = tx - ped['x']
            dy = ty - ped['y']
            dist = math.hypot(dx, dy)
            if dist < 0.25:
                ped['target_idx'] = (ped['target_idx'] + 1) % len(ped['waypoints'])
                tx, ty = ped['waypoints'][ped['target_idx']]
                dx = tx - ped['x']
                dy = ty - ped['y']
                dist = max(0.01, math.hypot(dx, dy))

            step = min(dist, ped['speed'] * dt)
            ped['x'] += (dx / dist) * step
            ped['y'] += (dy / dist) * step
            ped['yaw'] = math.degrees(math.atan2(-dx, dy))
            ped['phase'] += ped['speed'] * dt * 5.2

    def draw_3d(self):
        # 1. Render 3D Moving Vehicles
        for car in self.cars:
            length, width, height, body_rgb, roof_rgb = car['style']
            glPushMatrix()
            glTranslatef(car['x'], car['y'], 0.0)
            glRotatef(car['yaw'], 0.0, 0.0, 1.0)

            # Lower chassis box
            draw_box_3d(0.0, 0.0, 0.12, width, length, height * 0.55, body_rgb, (0.12, 0.14, 0.18))
            # Upper glass cabin box
            draw_box_3d(0.0, -0.15, 0.12 + height * 0.55, width * 0.84, length * 0.54, height * 0.42, roof_rgb, (0.20, 0.25, 0.32))

            # Headlights (front = +Y) & Taillights (rear = -Y)
            hy = length * 0.5 + 0.03
            wx = width * 0.34
            glPointSize(5.5)
            glBegin(GL_POINTS)
            glColor3f(1.0, 0.98, 0.78)
            glVertex3f(-wx, hy, 0.42)
            glVertex3f(wx, hy, 0.42)
            glColor3f(1.0, 0.15, 0.15)
            glVertex3f(-wx, -hy, 0.42)
            glVertex3f(wx, -hy, 0.42)
            glEnd()
            glPopMatrix()

        # 2. Render 3D Animated Walking Pedestrians
        for ped in self.pedestrians:
            glPushMatrix()
            glTranslatef(ped['x'], ped['y'], 0.0)
            glRotatef(ped['yaw'], 0.0, 0.0, 1.0)

            swing = math.sin(ped['phase']) * 0.24
            r, g, b = ped['color']

            # Animated Legs
            glLineWidth(3.0)
            glColor3f(0.22, 0.26, 0.36)
            glBegin(GL_LINES)
            glVertex3f(-0.11, 0.0, 0.78); glVertex3f(-0.11, swing, 0.02)
            glVertex3f(0.11, 0.0, 0.78);  glVertex3f(0.11, -swing, 0.02)
            glEnd()

            # Torso jacket
            draw_box_3d(0.0, 0.0, 0.78, 0.34, 0.22, 0.58, (r, g, b), (r * 0.7, g * 0.7, b * 0.7))

            # Animated Arms
            glLineWidth(2.4)
            glColor3f(r * 0.9, g * 0.9, b * 0.9)
            glBegin(GL_LINES)
            glVertex3f(-0.22, 0.0, 1.28); glVertex3f(-0.24, -swing * 0.85, 0.78)
            glVertex3f(0.22, 0.0, 1.28);  glVertex3f(0.24, swing * 0.85, 0.78)
            glEnd()

            # Head
            draw_box_3d(0.0, 0.0, 1.38, 0.24, 0.24, 0.26, (0.94, 0.78, 0.64), (0.65, 0.50, 0.40))
            glPopMatrix()


CITY_TRAFFIC = CityTrafficManager()


# ==============================================================================
# 2. 2D Occupancy Grid + A* Shortest Obstacle-Free Path Planner + Potential Field
# ==============================================================================
class CityNavigationPlanner:
    """
    Guarantees collision-free Return-To-Base (RTH) navigation through the complex street grid:
      1. Discretizes the city (-56..+56m X, -48..+176m Y) into a 1.0m resolution occupancy grid
         with a conservative safety margin (DRONE_RADIUS_M + 1.15m) around every building at flight altitude.
      2. Computes the optimal 8-connected A* path from the drone's current position to Base (0, 0).
      3. Prunes redundant collinear nodes via line-of-sight raycasting (String-Pulling / Ray-Shortcut)
         so the drone flies smooth diagonal/street lines around corners instead of jagged grid steps.
      4. Adds a real-time Repulsive Artificial Potential Field (APF) away from nearby walls so
         momentum/overshoot during sharp turns can NEVER scrape a building corner!
    """
    def __init__(self, buildings):
        self.buildings = buildings
        self.res = 1.0  # 1.0 meter grid cells
        self.x_min, self.x_max = -88.0, 88.0
        self.y_min, self.y_max = -52.0, 212.0
        self.nx = int((self.x_max - self.x_min) / self.res) + 1
        self.ny = int((self.y_max - self.y_min) / self.res) + 1
        self.safety_margin = DRONE_RADIUS_M + 1.45  # 2.10 m clearance for main street corridors
        self.alley_margin = DRONE_RADIUS_M + 0.35   # 1.00 m clearance inside narrow mid-block alleys
        self.flight_alt_cutoff = 5.0
        self.occ = [[False] * self.ny for _ in range(self.nx)]
        self._bake_occupancy_grid()

    def _bake_occupancy_grid(self):
        for ix in range(self.nx):
            wx = self.x_min + ix * self.res
            for iy in range(self.ny):
                wy = self.y_min + iy * self.res
                self.occ[ix][iy] = self.is_point_blocked(wx, wy, self.safety_margin)

    def is_point_blocked(self, x, y, margin):
        for cx, cy, wx, wy, h, _, _ in self.buildings:
            if h > 1.5:
                if (cx - wx * 0.5 - margin) <= x <= (cx + wx * 0.5 + margin) and \
                   (cy - wy * 0.5 - margin) <= y <= (cy + wy * 0.5 + margin):
                    return True
        return False

    def world_to_grid(self, x, y):
        ix = int(round((x - self.x_min) / self.res))
        iy = int(round((y - self.y_min) / self.res))
        ix = max(0, min(self.nx - 1, ix))
        iy = max(0, min(self.ny - 1, iy))
        return ix, iy

    def grid_to_world(self, ix, iy):
        return self.x_min + ix * self.res, self.y_min + iy * self.res

    def find_nearest_free_cell(self, ix, iy, sx=None, sy=None):
        if not self.occ[ix][iy]:
            return ix, iy
        best_cell = (ix, iy)
        best_dist = 1e9
        # First prefer a free cell that has direct physical line-of-sight from (sx, sy) through the alley!
        for rad in range(1, 20):
            for dx in range(-rad, rad + 1):
                for dy in range(-rad, rad + 1):
                    nx, ny = ix + dx, iy + dy
                    if 0 <= nx < self.nx and 0 <= ny < self.ny and not self.occ[nx][ny]:
                        wx, wy = self.grid_to_world(nx, ny)
                        d = math.hypot(dx, dy)
                        if sx is not None and sy is not None:
                            if self.line_of_sight_free(sx, sy, wx, wy, self.alley_margin):
                                if d < best_dist:
                                    best_dist = d
                                    best_cell = (nx, ny)
                        else:
                            return nx, ny
            if best_dist < 1e8:
                return best_cell
        # Fallback if no LOS found
        for rad in range(1, 20):
            for dx in range(-rad, rad + 1):
                for dy in range(-rad, rad + 1):
                    nx, ny = ix + dx, iy + dy
                    if 0 <= nx < self.nx and 0 <= ny < self.ny and not self.occ[nx][ny]:
                        return nx, ny
        return ix, iy

    def line_of_sight_free(self, x0, y0, x1, y1, margin=None):
        """Checks if the straight segment from (x0,y0) to (x1,y1) has full wall clearance."""
        if margin is None:
            margin = self.safety_margin * 0.92
        dist = math.hypot(x1 - x0, y1 - y0)
        if dist < 0.2:
            return True
        steps = int(math.ceil(dist / 0.35))
        for i in range(1, steps + 1):
            t = i / float(steps)
            px = x0 + (x1 - x0) * t
            py = y0 + (y1 - y0) * t
            if self.is_point_blocked(px, py, margin):
                return False
        return True

    def plan_path(self, start_x, start_y, goal_x=0.0, goal_y=0.0):
        """Computes smoothed A* waypoint path [(x1,y1), (x2,y2), ..., (goal_x, goal_y)]."""
        # Fast check: only go direct if the start point itself has full safety clearance AND line-of-sight is clear!
        if not self.is_point_blocked(start_x, start_y, self.safety_margin) and \
           self.line_of_sight_free(start_x, start_y, goal_x, goal_y, self.safety_margin):
            return [(goal_x, goal_y)]

        s_ix, s_iy = self.find_nearest_free_cell(*self.world_to_grid(start_x, start_y), sx=start_x, sy=start_y)
        g_ix, g_iy = self.find_nearest_free_cell(*self.world_to_grid(goal_x, goal_y), sx=goal_x, sy=goal_y)

        if (s_ix, s_iy) == (g_ix, g_iy):
            return [(goal_x, goal_y)]

        # 8-connected A* search
        neighbors = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)
        ]
        open_heap = []
        heapq.heappush(open_heap, (0.0, s_ix, s_iy))
        came_from = {}
        g_score = {(s_ix, s_iy): 0.0}

        found = False
        while open_heap:
            _, cx, cy = heapq.heappop(open_heap)
            if (cx, cy) == (g_ix, g_iy):
                found = True
                break

            cur_g = g_score[(cx, cy)]
            for dx, dy, step_cost in neighbors:
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < self.nx and 0 <= ny < self.ny and not self.occ[nx][ny]:
                    # Prevent diagonal corner-cutting across blocked cells
                    if dx != 0 and dy != 0 and (self.occ[cx + dx][cy] or self.occ[cx][cy + dy]):
                        continue
                    tentative_g = cur_g + step_cost
                    if tentative_g < g_score.get((nx, ny), 1e9):
                        came_from[(nx, ny)] = (cx, cy)
                        g_score[(nx, ny)] = tentative_g
                        h = math.hypot(nx - g_ix, ny - g_iy)
                        heapq.heappush(open_heap, (tentative_g + h, nx, ny))

        if not found:
            return [(goal_x, goal_y)]

        # Reconstruct raw grid path including the safe escape cell (s_ix, s_iy)
        raw_pts = []
        curr = (g_ix, g_iy)
        while curr in came_from:
            raw_pts.append(self.grid_to_world(*curr))
            curr = came_from[curr]
        raw_pts.append(self.grid_to_world(s_ix, s_iy))
        raw_pts.reverse()
        raw_pts[-1] = (goal_x, goal_y)

        # String-Pulling / Raycast Path Smoothing:
        # If starting inside a narrow alley (< safety_margin), keep the safe escape point first!
        smoothed = []
        if self.is_point_blocked(start_x, start_y, self.safety_margin):
            smoothed.append(raw_pts[0])
            anchor_x, anchor_y = raw_pts[0]
            i = 1
        else:
            anchor_x, anchor_y = start_x, start_y
            i = 0

        n = len(raw_pts)
        while i < n:
            furthest = i
            for j in range(n - 1, i, -1):
                tx, ty = raw_pts[j]
                if self.line_of_sight_free(anchor_x, anchor_y, tx, ty, self.safety_margin * 0.95):
                    furthest = j
                    break
            wp = raw_pts[furthest]
            smoothed.append(wp)
            anchor_x, anchor_y = wp
            i = furthest + 1

        return smoothed

    def compute_wall_repulsion(self, x, y, z):
        """
        Real-time Artificial Potential Field (APF) repulsive acceleration vector (rep_ax, rep_ay)
        that pushes the drone away from any building wall within 2.4 meters!
        """
        rep_x, rep_y = 0.0, 0.0
        influence_dist = 2.4  # meters from wall surface

        for cx, cy, wx, wy, h, _, _ in self.buildings:
            if z >= h + 0.3:
                continue  # Above roof -> no horizontal wall repulsion
            hx = wx * 0.5
            hy = wy * 0.5
            # Closest point on building AABB to drone (x, y)
            closest_x = max(cx - hx, min(x, cx + hx))
            closest_y = max(cy - hy, min(y, cy + hy))
            dx = x - closest_x
            dy = y - closest_y
            dist = math.hypot(dx, dy)
            if 0.001 < dist < influence_dist:
                # Smooth inverse-distance repulsive force away from wall face/corner
                strength = 16.0 * (1.0 / dist - 1.0 / influence_dist) * (1.0 / dist)
                rep_x += (dx / dist) * strength
                rep_y += (dy / dist) * strength

        return max(-14.0, min(14.0, rep_x)), max(-14.0, min(14.0, rep_y))


CITY_PLANNER = CityNavigationPlanner(CITY_BUILDINGS)


def open_serial():
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("[WARN] No active serial ports found. Running in standalone flight simulator mode.")
        return None

    target_port = None
    for p in ports:
        dev = p.device.lower()
        desc = p.description.lower()
        if any(chip in desc or chip in dev for chip in ["usbserial", "slab", "wch", "cp210", "ch340", "uart", "serial"]):
            target_port = p.device
            break

    if not target_port:
        available_names = [p.device for p in ports]
        target_port = DEFAULT_PORT if DEFAULT_PORT in available_names else available_names[0]

    print(f"Connecting to ESP32 on {target_port}...")
    try:
        ser = serial.Serial(target_port, BAUD_RATE, timeout=0.02)
        print(f"[OK] Connected successfully to {target_port}")
        return ser
    except serial.SerialException as e:
        print(f"[ERROR] Could not open {target_port}: {e}")
        return None


def apply_deadband(val, db=0.08):
    if abs(val) < db:
        return 0.0
    sign = 1.0 if val > 0 else -1.0
    return sign * (abs(val) - db) / (1.0 - db)


def wrap_angle_deg(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


class PS4ControllerManager:
    def __init__(self):
        pygame.joystick.init()
        self.joy = None
        self.name = "Searching for PS4 Controller..."
        self.connected = False
        # Acro angular rate commands (deg/s) + Angle commands (deg)
        self.roll_rate_cmd = 0.0   # deg/s in Acro mode
        self.pitch_rate_cmd = 0.0  # deg/s in Acro mode
        self.roll_cmd = 0.0        # deg in Angle mode / ESP32 mixer excitation
        self.pitch_cmd = 0.0       # deg in Angle mode / ESP32 mixer excitation
        self.yaw_cmd = 0.0         # deg/s
        self.climb_cmd = 0.0       # [-1.0 .. +1.0] collective stick input
        self.throttle_trim = 0.0   # Adjustable collective throttle offset via D-pad/keys
        self.thr_us = 1000
        self.left_x = 0.0
        self.left_y = 0.0
        self.right_x = 0.0
        self.right_y = 0.0
        self.scan_for_controller()

    def scan_for_controller(self):
        count = pygame.joystick.get_count()
        if count > 0 and self.joy is None:
            try:
                self.joy = pygame.joystick.Joystick(0)
                self.joy.init()
                self.name = self.joy.get_name()
                self.connected = True
                print(f"[PS4 CONTROLLER] Connected: {self.name} ({self.joy.get_numaxes()} axes, {self.joy.get_numbuttons()} buttons)")
            except Exception as e:
                print(f"[WARN] Controller init error: {e}")
        elif count == 0 and self.joy is not None:
            print("[PS4 CONTROLLER] Disconnected.")
            self.joy = None
            self.connected = False
            self.name = "Searching for PS4 Controller..."

    @staticmethod
    def super_expo(v, expo=0.45):
        """FPV Super-Expo stick curve: fine center precision + full high-rate authority at stick ends."""
        return (1.0 - expo) * v + expo * (v * v * v)

    def poll_sticks(self):
        if not self.connected or self.joy is None:
            self.roll_rate_cmd = 0.0
            self.pitch_rate_cmd = 0.0
            self.roll_cmd = 0.0
            self.pitch_cmd = 0.0
            self.yaw_cmd = 0.0
            self.climb_cmd = 0.0
            return False

        try:
            num_axes = self.joy.get_numaxes()
            lx = apply_deadband(self.joy.get_axis(0), 0.07) if num_axes > 0 else 0.0
            ly = -apply_deadband(self.joy.get_axis(1), 0.07) if num_axes > 1 else 0.0
            rx = apply_deadband(self.joy.get_axis(2), 0.07) if num_axes > 2 else 0.0
            ry = -apply_deadband(self.joy.get_axis(3), 0.07) if num_axes > 3 else 0.0

            l2_norm, r2_norm = 0.0, 0.0
            if num_axes > 5:
                l2_raw = self.joy.get_axis(4)
                r2_raw = self.joy.get_axis(5)
                if l2_raw > -0.95:
                    l2_norm = max(0.0, (l2_raw + 1.0) * 0.5)
                if r2_raw > -0.95:
                    r2_norm = max(0.0, (r2_raw + 1.0) * 0.5)

            self.left_x, self.left_y = lx, ly
            self.right_x, self.right_y = rx, ry

            rx_expo = self.super_expo(rx, 0.42)
            ry_expo = self.super_expo(ry, 0.42)
            lx_expo = self.super_expo(lx, 0.35)

            # FPV Acro / Rate angular velocity commands (deg/s)
            self.roll_rate_cmd = rx_expo * 240.0
            self.pitch_rate_cmd = ry_expo * 240.0
            self.yaw_cmd = lx_expo * 160.0

            # Equivalent angle excitation sent to ESP32 hardware mixer
            self.roll_cmd = rx_expo * 32.0
            self.pitch_cmd = ry_expo * 32.0

            # Direct manual collective thrust input [-1.0 .. +1.0]
            self.climb_cmd = max(-1.0, min(1.0, ly + r2_norm - l2_norm + self.throttle_trim))

            pilot_override = (abs(rx) > 0.28 or abs(ry) > 0.28 or abs(lx) > 0.28 or abs(ly) > 0.30 or r2_norm > 0.30)
            return pilot_override
        except Exception:
            self.joy = None
            self.connected = False
            return False

    def transmit_to_esp32(self, ser, armed, thr_override=None, roll_override=None, pitch_override=None, yaw_override=None):
        r_cmd = self.roll_cmd if roll_override is None else roll_override
        p_cmd = self.pitch_cmd if pitch_override is None else pitch_override
        y_cmd = self.yaw_cmd if yaw_override is None else yaw_override

        if thr_override is not None:
            self.thr_us = int(max(1000, min(1850, thr_override)))
        elif armed:
            self.thr_us = int(max(1100, min(1800, 1380 + self.climb_cmd * 370)))
        else:
            if abs(self.climb_cmd) > 0.05 or abs(r_cmd) > 0.5 or abs(p_cmd) > 0.5 or abs(y_cmd) > 1.0:
                self.thr_us = int(1300 + max(0.0, self.climb_cmd) * 450)
            else:
                self.thr_us = 1000

        if ser:
            try:
                pkt = f"C,{self.thr_us},{r_cmd:.1f},{p_cmd:.1f},{y_cmd:.1f}\n"
                ser.write(pkt.encode('ascii'))
            except Exception:
                pass


class StreetDronePhysics:
    """
    6-DOF Quadcopter Street Flight Dynamics with:
      1. Solid 3D City Building Wall & Roof Collisions
      2. Obstacle-Free A* Street Pathfinding + Artificial Potential Field (APF) Wall Repulsion
         for Return-To-Base (RTH) so the drone navigates around city blocks, alleys, and street towers
         without ever hitting a wall!
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.p_rate = 0.0  # Roll angular velocity (deg/s)
        self.q_rate = 0.0  # Pitch angular velocity (deg/s)
        self.r_rate = 0.0  # Yaw angular velocity (deg/s)
        self.thrust_accel = 0.0  # Collective motor thrust acceleration (m/s^2)
        self.acro_mode = True    # True = Independent Raw FPV Acro (Rate) Mode; False = Angle Mode
        self.trail = deque(maxlen=220)

        # Return-To-Base (RTH) A* Waypoint Autopilot State
        self.rth_active = False
        self.rth_phase = "STANDBY"
        self.rth_waypoints = []
        self.rth_replan_timer = 0.0
        self.rth_thr_us = 1000
        self.rth_roll_deg = 0.0
        self.rth_pitch_deg = 0.0
        self.rth_yaw_dps = 0.0

        self.wall_contact_timer = 0.0
        self.last_collision_msg = ""

    def engage_rth(self, ser):
        self.rth_active = True
        self.rth_waypoints = CITY_PLANNER.plan_path(self.x, self.y, 0.0, 0.0)
        self.rth_replan_timer = 0.6
        self.rth_phase = f"A* PATH LOCKED ({len(self.rth_waypoints)} Waypoints)"
        if ser:
            try:
                ser.write(b'h')
            except Exception:
                pass

    def cancel_rth(self, ser):
        if self.rth_active:
            self.rth_active = False
            self.rth_waypoints = []
            self.rth_phase = "MANUAL CONTROL"
            if ser:
                try:
                    ser.write(b'h')
                except Exception:
                    pass

    def is_currently_over_roof(self):
        """Returns the roof height if the drone is currently hovering directly over a building footprint."""
        r = DRONE_RADIUS_M + 0.4
        max_h = 0.0
        for cx, cy, wx, wy, h, _, _ in CITY_BUILDINGS:
            if (cx - wx * 0.5 - r) <= self.x <= (cx + wx * 0.5 + r) and \
               (cy - wy * 0.5 - r) <= self.y <= (cy + wy * 0.5 + r):
                max_h = max(max_h, h)
        return max_h

    def compute_rth_guidance(self, dt):
        """
        Obstacle-Avoiding Return-To-Base Autopilot:
          1. If hovering on/over a building roof, climbs 2.0 m above roof height first until clear of the footprint!
          2. Follows smoothed A* street corridor waypoints [(wp_x, wp_y), ..., (0.0, 0.0)].
          3. Uses Pure-Pursuit waypoint switching + corner braking + APF wall repulsion so it never clips a wall.
          4. Auto-lands smoothly on Base Helipad (0, 0, 0) and disarms.
        """
        dist_base = math.hypot(self.x, self.y)
        roof_h = self.is_currently_over_roof()
        safe_alt = max(3.6, roof_h + 2.0)

        # Periodically replan/prune A* path so we always take the cleanest line around corners
        self.rth_replan_timer -= dt
        if self.rth_replan_timer <= 0.0 or not self.rth_waypoints:
            self.rth_waypoints = CITY_PLANNER.plan_path(self.x, self.y, 0.0, 0.0)
            self.rth_replan_timer = 0.5

        # Pop intermediate waypoints once within 1.8 m acceptance radius
        while len(self.rth_waypoints) > 1:
            wx, wy = self.rth_waypoints[0]
            if math.hypot(wx - self.x, wy - self.y) < 1.8:
                self.rth_waypoints.pop(0)
            else:
                break

        target_x, target_y = self.rth_waypoints[0]
        dx = target_x - self.x
        dy = target_y - self.y
        dist_wp = math.hypot(dx, dy)

        # Stage 1: Climb to safe clearance altitude before accelerating horizontally
        if dist_base > 1.8 and self.z < (safe_alt - 0.8):
            self.rth_phase = f"RTH STAGE 1: CLIMBING CLEAR ({self.z:.1f}m -> {safe_alt:.1f}m)"
            desired_z = safe_alt
            max_horiz_speed = 1.2
        elif dist_base > 0.65 or len(self.rth_waypoints) > 1:
            # Stage 2: Follow A* Street Corridor Waypoints back to Base Helipad
            wp_count = len(self.rth_waypoints)
            self.rth_phase = f"RTH STAGE 2: A* STREET NAV ({wp_count} WPs, {dist_base:.1f}m to Base)"
            desired_z = max(safe_alt, min(7.0, self.z)) if dist_base > 5.0 else 2.8
            # Check proximity to any wall so we automatically slow down inside narrow 4m alleys
            rep_ax, rep_ay = CITY_PLANNER.compute_wall_repulsion(self.x, self.y, self.z)
            near_wall = math.hypot(rep_ax, rep_ay) > 1.5
            if near_wall:
                max_horiz_speed = 2.6
            elif wp_count > 1 and dist_wp < 5.5:
                max_horiz_speed = max(2.4, dist_wp * 0.95)
            else:
                max_horiz_speed = 7.0
        elif abs(self.z) > 0.08 or abs(wrap_angle_deg(self.yaw)) > 4.0:
            # Stage 3: Precision Hover & Vertical Auto-Land on Helipad (0, 0)
            self.rth_phase = f"RTH STAGE 3: AUTO-LANDING ON PAD ({self.z:.2f}m)"
            desired_z = 0.0
            max_horiz_speed = 1.5
        else:
            # Touchdown complete!
            self.x, self.y, self.z = 0.0, 0.0, 0.0
            self.vx, self.vy, self.vz = 0.0, 0.0, 0.0
            self.roll, self.pitch, self.yaw = 0.0, 0.0, 0.0
            self.rth_active = False
            self.rth_waypoints = []
            self.rth_phase = "BASE TOUCHDOWN COMPLETE"
            self.rth_thr_us = 1000
            self.rth_roll_deg = 0.0
            self.rth_pitch_deg = 0.0
            self.rth_yaw_dps = 0.0
            return 0.0, True

        # Desired World Velocity toward active A* Waypoint
        des_vx = dx * 1.55
        des_vy = dy * 1.55
        des_spd = math.hypot(des_vx, des_vy)
        if des_spd > max_horiz_speed:
            scale = max_horiz_speed / des_spd
            des_vx *= scale
            des_vy *= scale

        # Add Artificial Potential Field (APF) Wall Repulsion so drone never grazes a wall or corner!
        rep_ax, rep_ay = CITY_PLANNER.compute_wall_repulsion(self.x, self.y, self.z)

        ax_cmd = (des_vx - self.vx) * 2.6 + rep_ax
        ay_cmd = (des_vy - self.vy) * 2.6 + rep_ay

        # Transform World Acceleration into Drone Body Frame (Pitch / Roll)
        yaw_rad = math.radians(self.yaw)
        fwd_x = -math.sin(yaw_rad)
        fwd_y = math.cos(yaw_rad)
        right_x = math.cos(yaw_rad)
        right_y = math.sin(yaw_rad)

        accel_fwd = ax_cmd * fwd_x + ay_cmd * fwd_y
        accel_right = ax_cmd * right_x + ay_cmd * right_y

        self.rth_pitch_deg = max(-24.0, min(24.0, accel_fwd * 1.65))
        self.rth_roll_deg = max(-24.0, min(24.0, accel_right * 1.65))

        # Smoothly align drone heading toward the active A* street waypoint
        if dist_base > 2.2 and dist_wp > 0.8:
            desired_yaw = math.degrees(math.atan2(-dx, dy))
        else:
            desired_yaw = 0.0

        yaw_err = wrap_angle_deg(desired_yaw - self.yaw)
        self.rth_yaw_dps = max(-95.0, min(95.0, -yaw_err * 2.4))

        if desired_z == 0.0:
            climb_vz = -max(0.35, min(1.6, self.z * 0.85))
        else:
            climb_vz = max(-2.5, min(3.8, (desired_z - self.z) * 1.9))

        self.rth_thr_us = int(max(1150, min(1740, 1380 + climb_vz * 85.0)))
        return climb_vz, False

    def resolve_building_collisions(self, prev_x, prev_y, prev_z):
        r = DRONE_RADIUS_M
        for cx, cy, wx, wy, h, _, _ in CITY_BUILDINGS:
            hx = wx * 0.5 + r
            hy = wy * 0.5 + r

            if (cx - hx) < self.x < (cx + hx) and (cy - hy) < self.y < (cy + hy):
                if prev_z >= h and self.z < h:
                    self.z = h
                    if self.vz < 0.0:
                        self.vz = 0.0
                    self.wall_contact_timer = 0.35
                    self.last_collision_msg = f"ROOF CONTACT ({h:.1f}m Building)"
                    continue

                if self.z < h:
                    pen_left   = abs(self.x - (cx - hx))
                    pen_right  = abs((cx + hx) - self.x)
                    pen_front  = abs(self.y - (cy - hy))
                    pen_back   = abs((cy + hy) - self.y)
                    min_pen = min(pen_left, pen_right, pen_front, pen_back)

                    if min_pen == pen_left:
                        self.x = cx - hx
                        if self.vx > 0.0:
                            self.vx = -self.vx * 0.25
                    elif min_pen == pen_right:
                        self.x = cx + hx
                        if self.vx < 0.0:
                            self.vx = -self.vx * 0.25
                    elif min_pen == pen_front:
                        self.y = cy - hy
                        if self.vy > 0.0:
                            self.vy = -self.vy * 0.25
                    else:
                        self.y = cy + hy
                        if self.vy < 0.0:
                            self.vy = -self.vy * 0.25

                    self.wall_contact_timer = 0.45
                    self.last_collision_msg = "SOLID BUILDING WALL BLOCKED"

        # Low-Altitude Moving Vehicle & Pedestrian Collision Guard
        if self.z < 1.90:
            for car in CITY_TRAFFIC.cars:
                length, width, height, _, _ = car['style']
                # Axis-aligned bounding radius for car
                cr = max(length, width) * 0.42 + r
                if math.hypot(self.x - car['x'], self.y - car['y']) < cr and self.z < (height + 0.25):
                    dx = self.x - car['x']
                    dy = self.y - car['y']
                    d = max(0.05, math.hypot(dx, dy))
                    self.x = car['x'] + (dx / d) * cr
                    self.y = car['y'] + (dy / d) * cr
                    self.vx = (dx / d) * 3.5 + car['vx'] * 0.4
                    self.vy = (dy / d) * 3.5 + car['vy'] * 0.4
                    self.wall_contact_timer = 0.45
                    self.last_collision_msg = "MOVING VEHICLE CONTACT GUARD"

        if self.z < 1.75:
            for ped in CITY_TRAFFIC.pedestrians:
                pr = 0.38 + r
                if math.hypot(self.x - ped['x'], self.y - ped['y']) < pr:
                    dx = self.x - ped['x']
                    dy = self.y - ped['y']
                    d = max(0.05, math.hypot(dx, dy))
                    self.x = ped['x'] + (dx / d) * pr
                    self.y = ped['y'] + (dy / d) * pr
                    self.vx = (dx / d) * 2.5
                    self.vy = (dy / d) * 2.5
                    self.wall_contact_timer = 0.45
                    self.last_collision_msg = "PEDESTRIAN SAFETY GUARD"

    def update(self, dt, armed, ps4, hw_state, couple_hw_imu=False):
        if self.wall_contact_timer > 0.0:
            self.wall_contact_timer = max(0.0, self.wall_contact_timer - dt)

        prev_x, prev_y, prev_z = self.x, self.y, self.z
        GRAVITY = 9.81  # m/s^2 real Newtonian gravity

        # =========================================================================
        # 1. A* RETURN-TO-BASE AUTOPILOT OVERRIDE (Only active when RTH is engaged)
        # =========================================================================
        if self.rth_active:
            rth_vz, touchdown_disarm = self.compute_rth_guidance(dt)
            if touchdown_disarm:
                return True
            alpha_att = min(1.0, dt * 11.0)
            self.roll += (self.rth_roll_deg - self.roll) * alpha_att
            self.pitch += (self.rth_pitch_deg - self.pitch) * alpha_att
            self.p_rate = 0.0
            self.q_rate = 0.0
            self.r_rate = self.rth_yaw_dps
            self.yaw = wrap_angle_deg(self.yaw - self.r_rate * dt)

            self.vz += (rth_vz - self.vz) * min(1.0, dt * 6.0)
            self.z += self.vz * dt

            yaw_rad = math.radians(self.yaw)
            fwd_x, fwd_y = -math.sin(yaw_rad), math.cos(yaw_rad)
            right_x, right_y = math.cos(yaw_rad), math.sin(yaw_rad)
            accel_fwd = math.sin(math.radians(self.pitch)) * 18.0
            accel_right = math.sin(math.radians(self.roll)) * 18.0
            self.vx = (self.vx + (fwd_x * accel_fwd + right_x * accel_right) * dt) * max(0.0, 1.0 - 1.8 * dt)
            self.vy = (self.vy + (fwd_y * accel_fwd + right_y * accel_right) * dt) * max(0.0, 1.0 - 1.8 * dt)
            self.x += self.vx * dt
            self.y += self.vy * dt

        # =========================================================================
        # 2. INDEPENDENT RAW FPV / ACRO 6-DOF NEWTONIAN QUADCOPTER PHYSICS
        #    - No DJI Auto-Leveling: Right stick commands Roll/Pitch angular rate (deg/s);
        #      releasing the stick holds the current bank/pitch angle independently!
        #    - No DJI Auto-Hover: Left stick / R2-L2 directly drives 3D collective motor
        #      thrust along the drone's tilted body-Z axis against real gravity (9.81 m/s^2).
        #    - Real 3D Momentum: Tilting redirects the thrust vector horizontally and reduces
        #      vertical lift (cos(roll)*cos(pitch)), requiring manual throttle management.
        # =========================================================================
        else:
            active_flight = armed or self.z > 0.01 or ps4.climb_cmd > 0.06

            if not active_flight:
                # Sitting disarmed on the ground pad
                self.p_rate = 0.0
                self.q_rate = 0.0
                self.r_rate = 0.0
                if couple_hw_imu:
                    self.roll = hw_state['roll']
                    self.pitch = hw_state['pitch']
                    self.yaw = hw_state['yaw']
                else:
                    self.roll *= max(0.0, 1.0 - 10.0 * dt)
                    self.pitch *= max(0.0, 1.0 - 10.0 * dt)
                self.thrust_accel = 0.0
                self.vx *= max(0.0, 1.0 - 10.0 * dt)
                self.vy *= max(0.0, 1.0 - 10.0 * dt)
                self.vz = 0.0
            else:
                # --- A. Rotational Dynamics (Acro Rate vs Angle Mode) ---
                rate_resp = min(1.0, dt * 18.0)  # Fast brushless motor torque response
                if self.acro_mode:
                    # ACRO / RATE MODE: Right stick directly controls angular velocity (deg/s)
                    hw_rate_r = (hw_state['roll'] * 3.5) if couple_hw_imu else 0.0
                    hw_rate_p = (hw_state['pitch'] * 3.5) if couple_hw_imu else 0.0
                    self.p_rate += ((ps4.roll_rate_cmd + hw_rate_r) - self.p_rate) * rate_resp
                    self.q_rate += ((ps4.pitch_rate_cmd + hw_rate_p) - self.q_rate) * rate_resp
                    self.r_rate += (ps4.yaw_cmd - self.r_rate) * min(1.0, dt * 14.0)

                    self.roll = wrap_angle_deg(self.roll + self.p_rate * dt)
                    self.pitch = max(-85.0, min(85.0, self.pitch + self.q_rate * dt))
                    self.yaw = wrap_angle_deg(self.yaw - self.r_rate * dt)
                else:
                    # Optional ANGLE Mode (only if toggled with 'M' key)
                    hw_roll = hw_state['roll'] if couple_hw_imu else 0.0
                    hw_pitch = hw_state['pitch'] if couple_hw_imu else 0.0
                    target_roll = max(-45.0, min(45.0, ps4.roll_cmd + hw_roll))
                    target_pitch = max(-45.0, min(45.0, ps4.pitch_cmd + hw_pitch))
                    self.p_rate = (target_roll - self.roll) * 8.5
                    self.q_rate = (target_pitch - self.pitch) * 8.5
                    self.r_rate = ps4.yaw_cmd
                    self.roll += self.p_rate * dt
                    self.pitch += self.q_rate * dt
                    self.yaw = wrap_angle_deg(self.yaw - self.r_rate * dt)

                # --- B. Collective Motor Thrust along 3D Body-Up Axis vs Real Gravity ---
                # Manual collective thrust acceleration (m/s^2): no altitude PID, no tilt compensation!
                target_thrust = max(0.0, GRAVITY + ps4.climb_cmd * 14.5)
                if self.z <= 0.02 and ps4.climb_cmd < -0.05:
                    target_thrust = 0.0
                self.thrust_accel += (target_thrust - self.thrust_accel) * min(1.0, dt * 16.0)

                # Exact 3D Body-Up unit vector matching OpenGL rotation order: Yaw(Z) -> -Pitch(X) -> Roll(Y)
                r_rad = math.radians(self.roll)
                p_rad = math.radians(self.pitch)
                y_rad = math.radians(self.yaw)

                up_x = math.sin(r_rad) * math.cos(y_rad) - math.cos(r_rad) * math.sin(p_rad) * math.sin(y_rad)
                up_y = math.sin(r_rad) * math.sin(y_rad) + math.cos(r_rad) * math.sin(p_rad) * math.cos(y_rad)
                up_z = math.cos(r_rad) * math.cos(p_rad)

                # Low aerodynamic air drag (preserves real FPV momentum & drift; no fake DJI braking!)
                air_drag_xy = 0.28
                air_drag_z = 0.22

                ax = self.thrust_accel * up_x - air_drag_xy * self.vx
                ay = self.thrust_accel * up_y - air_drag_xy * self.vy
                az = self.thrust_accel * up_z - GRAVITY - air_drag_z * self.vz

                self.vx += ax * dt
                self.vy += ay * dt
                self.vz += az * dt

                self.x += self.vx * dt
                self.y += self.vy * dt
                self.z += self.vz * dt

        # Ground contact & landing skid physics
        if self.z <= 0.0:
            self.z = 0.0
            if self.vz < 0.0:
                self.vz = 0.0
            # Ground skid friction slows horizontal slide and levels skids on touchdown
            ground_fric = max(0.0, 1.0 - 6.5 * dt)
            self.vx *= ground_fric
            self.vy *= ground_fric
            if ps4.climb_cmd <= 0.0:
                self.roll *= max(0.0, 1.0 - 8.0 * dt)
                self.pitch *= max(0.0, 1.0 - 8.0 * dt)

        self.resolve_building_collisions(prev_x, prev_y, prev_z)

        self.x = max(-86.0, min(86.0, self.x))
        self.y = max(-48.0, min(208.0, self.y))
        self.z = max(0.0, min(45.0, self.z))

        if len(self.trail) == 0 or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 0.25 or abs(self.z - self.trail[-1][2]) > 0.15:
            self.trail.append((self.x, self.y, self.z))

        return False


def parse_telemetry(line):
    try:
        parts = line.strip().split(',')
        data = {}
        for part in parts:
            if ':' in part:
                k, v = part.split(':', 1)
                data[k.strip()] = float(v.strip())
        if 'Roll' in data and 'Pitch' in data and 'Yaw' in data:
            return data, True
        return {}, False
    except Exception:
        return {}, False


def draw_box_3d(cx, cy, z_min, wx, wy, h, fill_rgb, edge_rgb):
    x0, x1 = cx - wx * 0.5, cx + wx * 0.5
    y0, y1 = cy - wy * 0.5, cy + wy * 0.5
    z0, z1 = z_min, z_min + h

    r, g, b = fill_rgb
    glBegin(GL_QUADS)
    glColor3f(min(1.0, r * 1.25), min(1.0, g * 1.25), min(1.0, b * 1.25))
    glVertex3f(x0, y0, z1); glVertex3f(x1, y0, z1); glVertex3f(x1, y1, z1); glVertex3f(x0, y1, z1)
    glColor3f(r, g, b)
    glVertex3f(x0, y0, z0); glVertex3f(x1, y0, z0); glVertex3f(x1, y0, z1); glVertex3f(x0, y0, z1)
    glVertex3f(x0, y1, z0); glVertex3f(x1, y1, z0); glVertex3f(x1, y1, z1); glVertex3f(x0, y1, z1)
    glColor3f(r * 0.82, g * 0.82, b * 0.82)
    glVertex3f(x0, y0, z0); glVertex3f(x0, y1, z0); glVertex3f(x0, y1, z1); glVertex3f(x0, y0, z1)
    glVertex3f(x1, y0, z0); glVertex3f(x1, y1, z0); glVertex3f(x1, y1, z1); glVertex3f(x1, y0, z1)
    glEnd()

    glLineWidth(1.3)
    glColor3f(*edge_rgb)
    glBegin(GL_LINE_LOOP)
    glVertex3f(x0, y0, z1); glVertex3f(x1, y0, z1); glVertex3f(x1, y1, z1); glVertex3f(x0, y1, z1)
    glEnd()
    glBegin(GL_LINES)
    glVertex3f(x0, y0, z0); glVertex3f(x0, y0, z1)
    glVertex3f(x1, y0, z0); glVertex3f(x1, y0, z1)
    glVertex3f(x1, y1, z0); glVertex3f(x1, y1, z1)
    glVertex3f(x0, y1, z0); glVertex3f(x0, y1, z1)
    glEnd()

    # Window bands on all 4 facades so cross-streets and alleys look detailed
    if wx >= 5.0 and wy >= 5.0:
        glLineWidth(1.6)
        glColor3f(0.85, 0.78, 0.45)
        glBegin(GL_LINES)
        floor_z = z0 + 2.2
        while floor_z < z1 - 1.0:
            glVertex3f(x0 - 0.02, y0 + 0.7, floor_z); glVertex3f(x0 - 0.02, y1 - 0.7, floor_z)
            glVertex3f(x1 + 0.02, y0 + 0.7, floor_z); glVertex3f(x1 + 0.02, y1 - 0.7, floor_z)
            glVertex3f(x0 + 0.7, y0 - 0.02, floor_z); glVertex3f(x1 - 0.7, y0 - 0.02, floor_z)
            glVertex3f(x0 + 0.7, y1 + 0.02, floor_z); glVertex3f(x1 - 0.7, y1 + 0.02, floor_z)
            floor_z += 2.6
        glEnd()


def draw_street_environment(rth_active=False):
    # 1. City Ground / Sidewalk Base Plane
    glBegin(GL_QUADS)
    glColor3f(0.16, 0.18, 0.22)
    glVertex3f(-95.0, -60.0, -0.015)
    glVertex3f(95.0, -60.0, -0.015)
    glVertex3f(95.0, 218.0, -0.015)
    glVertex3f(-95.0, 218.0, -0.015)

    # 2. 5 North-South Avenues (X = -64, -32, 0, +32, +64)
    glColor3f(0.11, 0.12, 0.15)
    for ax in AVE_X:
        hw = 4.5 if ax == 0.0 else 4.0
        glVertex3f(ax - hw, -60.0, 0.0)
        glVertex3f(ax + hw, -60.0, 0.0)
        glVertex3f(ax + hw, 218.0, 0.0)
        glVertex3f(ax - hw, 218.0, 0.0)

    # 3. 8 East-West Cross Streets (Y = -32, 0, 32, 64, 96, 128, 160, 192)
    for cy in CROSS_Y:
        glVertex3f(-92.0, cy - 4.0, 0.002)
        glVertex3f(92.0, cy - 4.0, 0.002)
        glVertex3f(92.0, cy + 4.0, 0.002)
        glVertex3f(-92.0, cy + 4.0, 0.002)
    glEnd()

    # 4. Dashed Yellow Center Lines & White Zebra Crosswalks at Intersections
    glBegin(GL_QUADS)
    glColor3f(0.95, 0.80, 0.15)
    for ax in AVE_X:
        for y in range(-52, 210, 6):
            glVertex3f(ax - 0.10, y, 0.01)
            glVertex3f(ax + 0.10, y, 0.01)
            glVertex3f(ax + 0.10, y + 3.0, 0.01)
            glVertex3f(ax - 0.10, y + 3.0, 0.01)
    for cy in CROSS_Y:
        for x in range(-84, 86, 6):
            glVertex3f(x, cy - 0.10, 0.01)
            glVertex3f(x + 3.0, cy - 0.10, 0.01)
            glVertex3f(x + 3.0, cy + 0.10, 0.01)
            glVertex3f(x, cy + 0.10, 0.01)

    # White Zebra Crosswalk Stripes at Avenue x Cross-Street Intersections
    glColor3f(0.78, 0.82, 0.88)
    for ax in AVE_X:
        for cy in CROSS_Y:
            for s in range(-3, 4):
                sx = ax + s * 0.95
                glVertex3f(sx - 0.22, cy + 4.3, 0.012)
                glVertex3f(sx + 0.22, cy + 4.3, 0.012)
                glVertex3f(sx + 0.22, cy + 5.4, 0.012)
                glVertex3f(sx - 0.22, cy + 5.4, 0.012)
    glEnd()

    # 5. Base Helipad at Main Intersection Origin (0, 0, 0.018)
    glLineWidth(3.0 if rth_active else 2.5)
    glColor3f(0.1, 1.0, 0.65) if rth_active else glColor3f(0.2, 0.95, 0.5)
    glBegin(GL_LINE_LOOP)
    for i in range(28):
        th = 2.0 * math.pi * i / 28
        glVertex3f(1.4 * math.cos(th), 1.4 * math.sin(th), 0.018)
    glEnd()
    glBegin(GL_LINES)
    glVertex3f(-0.45, -0.5, 0.018); glVertex3f(-0.45, 0.5, 0.018)
    glVertex3f(0.45, -0.5, 0.018);  glVertex3f(0.45, 0.5, 0.018)
    glVertex3f(-0.45, 0.0, 0.018);  glVertex3f(0.45, 0.0, 0.018)
    glEnd()

    if rth_active:
        glLineWidth(2.2)
        glColor3f(0.1, 1.0, 0.7)
        glBegin(GL_LINES)
        glVertex3f(0.0, 0.0, 0.02)
        glVertex3f(0.0, 0.0, 22.0)
        glEnd()

    # 6. Streetlights at Intersections
    for ax in AVE_X:
        for cy in CROSS_Y:
            for sx, sy in [(-4.8, -4.8), (4.8, 4.8)]:
                px, py = ax + sx, cy + sy
                glLineWidth(2.0)
                glColor3f(0.45, 0.50, 0.58)
                glBegin(GL_LINES)
                glVertex3f(px, py, 0.0); glVertex3f(px, py, 4.8)
                glEnd()
                glPointSize(6.0)
                glBegin(GL_POINTS)
                glColor3f(1.0, 0.95, 0.70)
                glVertex3f(px, py, 4.8)
                glEnd()

    # 7. Solid 3D City Buildings & Street Obstacles
    for cx, cy, wx, wy, h, c_fill, c_edge in CITY_BUILDINGS:
        draw_box_3d(cx, cy, 0.0, wx, wy, h, c_fill, c_edge)

    # 8. Moving 3D Cars, Taxis, Vans & Animated Walking Pedestrians
    CITY_TRAFFIC.draw_3d()


def draw_f450_drone(drone, armed=False, rotor_phase=0.0, motors_us=(1000, 1000, 1000, 1000)):
    glLineWidth(2.0)
    glColor3f(0.1, 0.85, 0.95)
    glBegin(GL_LINE_LOOP)
    for i in range(20):
        th = 2.0 * math.pi * i / 20
        glVertex3f(drone.x + 0.45 * math.cos(th), drone.y + 0.45 * math.sin(th), 0.02)
    glEnd()

    if drone.z > 0.05:
        glLineWidth(1.5)
        glColor3f(0.1, 0.75, 0.85)
        glBegin(GL_LINES)
        glVertex3f(drone.x, drone.y, 0.02)
        glVertex3f(drone.x, drone.y, drone.z)
        glEnd()

    # Draw 3D A* Obstacle-Free Waypoint Path Ribbon during Return-To-Base (RTH)
    if drone.rth_active and drone.rth_waypoints:
        path_z = max(3.6, drone.z)
        glLineWidth(3.5)
        glColor3f(0.1, 1.0, 0.65)
        glBegin(GL_LINE_STRIP)
        glVertex3f(drone.x, drone.y, drone.z + 0.12)
        for wx, wy in drone.rth_waypoints:
            glVertex3f(wx, wy, path_z)
        glVertex3f(0.0, 0.0, 0.05)
        glEnd()

        # Waypoint markers at each street turn
        glPointSize(9.0)
        glBegin(GL_POINTS)
        glColor3f(1.0, 0.95, 0.25)
        for wx, wy in drone.rth_waypoints:
            glVertex3f(wx, wy, path_z)
        glEnd()

    if len(drone.trail) > 1:
        glLineWidth(2.2)
        glColor3f(0.15, 0.92, 0.65)
        glBegin(GL_LINE_STRIP)
        for tx, ty, tz in drone.trail:
            glVertex3f(tx, ty, tz + 0.08)
        glEnd()

    glPushMatrix()
    glTranslatef(drone.x, drone.y, drone.z + 0.10)
    glRotatef(drone.yaw, 0.0, 0.0, 1.0)
    glRotatef(-drone.pitch, 1.0, 0.0, 0.0)
    glRotatef(drone.roll, 0.0, 1.0, 0.0)

    glLineWidth(4.5)
    glBegin(GL_LINES)
    glColor3f(1.0, 0.22, 0.22)
    glVertex3f(0.0, 0.0, 0.0); glVertex3f(0.45, 0.45, 0.0)
    glColor3f(1.0, 0.22, 0.22)
    glVertex3f(0.0, 0.0, 0.0); glVertex3f(-0.45, 0.45, 0.0)
    glColor3f(0.88, 0.88, 0.92)
    glVertex3f(0.0, 0.0, 0.0); glVertex3f(0.45, -0.45, 0.0)
    glColor3f(0.88, 0.88, 0.92)
    glVertex3f(0.0, 0.0, 0.0); glVertex3f(-0.45, -0.45, 0.0)
    glEnd()

    glLineWidth(2.2)
    glBegin(GL_LINE_LOOP)
    if drone.rth_active:
        glColor3f(0.15, 1.0, 0.55)
    elif armed:
        glColor3f(1.0, 0.48, 0.12)
    else:
        glColor3f(0.0, 0.85, 1.0)
    glVertex3f(0.15, 0.15, 0.03)
    glVertex3f(-0.15, 0.15, 0.03)
    glVertex3f(-0.15, -0.15, 0.03)
    glVertex3f(0.15, -0.15, 0.03)
    glEnd()

    motor_coords = [
        (-0.45, 0.45, 0.0, motors_us[0]),
        (0.45, 0.45, 0.0, motors_us[1]),
        (0.45, -0.45, 0.0, motors_us[2]),
        (-0.45, -0.45, 0.0, motors_us[3]),
    ]
    for mx, my, mz, pwm in motor_coords:
        glPushMatrix()
        glTranslatef(mx, my, mz)
        norm_p = max(0.0, min(1.0, (pwm - 1000.0) / 1000.0))
        glColor3f(0.2 + 0.8 * norm_p, 0.95, 0.35)
        glLineWidth(2.0)
        glBegin(GL_LINE_LOOP)
        for i in range(20):
            theta = 2.0 * math.pi * i / 20
            glVertex3f(0.18 * math.cos(theta), 0.18 * math.sin(theta), 0.0)
        glEnd()

        if armed or drone.rth_active or norm_p > 0.05:
            glBegin(GL_LINES)
            glColor3f(0.6, 1.0, 0.7)
            glVertex3f(0.17 * math.cos(rotor_phase), 0.17 * math.sin(rotor_phase), 0.01)
            glVertex3f(-0.17 * math.cos(rotor_phase), -0.17 * math.sin(rotor_phase), 0.01)
            glEnd()

        if norm_p > 0.05:
            glLineWidth(3.5)
            glBegin(GL_LINES)
            glColor3f(0.1, 0.88, 1.0)
            glVertex3f(0.0, 0.0, 0.0)
            glVertex3f(0.0, 0.0, 0.06 + 0.40 * norm_p)
            glEnd()
        glPopMatrix()

    glLineWidth(3.5)
    glBegin(GL_LINES)
    glColor3f(1.0, 0.92, 0.0)
    glVertex3f(0.0, 0.15, 0.04)
    glVertex3f(0.0, 0.58, 0.04)
    glEnd()

    glPopMatrix()


def draw_2d_rect(x, y, w, h, color_rgba):
    glColor4f(*color_rgba)
    glBegin(GL_QUADS)
    glVertex2f(x, y); glVertex2f(x + w, y); glVertex2f(x + w, y + h); glVertex2f(x, y + h)
    glEnd()


def draw_2d_rect_outline(x, y, w, h, color_rgba, line_w=1.5):
    glLineWidth(line_w)
    glColor4f(*color_rgba)
    glBegin(GL_LINE_LOOP)
    glVertex2f(x, y); glVertex2f(x + w, y); glVertex2f(x + w, y + h); glVertex2f(x, y + h)
    glEnd()


class TextRenderer:
    def __init__(self, font):
        self.font = font
        self.cache = {}

    def draw(self, x, y, text, color=(225, 235, 245)):
        key = (text, color)
        if key not in self.cache:
            if len(self.cache) > 280:
                for old_tex, _, _ in self.cache.values():
                    glDeleteTextures([old_tex])
                self.cache.clear()
            surf = self.font.render(text, True, color)
            data = pygame.image.tostring(surf, "RGBA", False)
            w, h = surf.get_size()
            tex_id = glGenTextures(1)
            glBindTexture(GL_TEXTURE_2D, tex_id)
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR)
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR)
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, data)
            self.cache[key] = (tex_id, w, h)

        tex_id, w, h = self.cache[key]
        glEnable(GL_TEXTURE_2D)
        glBindTexture(GL_TEXTURE_2D, tex_id)
        glColor4f(1.0, 1.0, 1.0, 1.0)
        glBegin(GL_QUADS)
        glTexCoord2f(0, 0); glVertex2f(x, y)
        glTexCoord2f(1, 0); glVertex2f(x + w, y)
        glTexCoord2f(1, 1); glVertex2f(x + w, y + h)
        glTexCoord2f(0, 1); glVertex2f(x, y + h)
        glEnd()
        glDisable(GL_TEXTURE_2D)


def draw_stick_box(x, y, size, sx, sy, title, txt_sm):
    draw_2d_rect(x, y, size, size, (0.03, 0.04, 0.07, 0.95))
    draw_2d_rect_outline(x, y, size, size, (0.3, 0.45, 0.65, 0.8))

    cx, cy = x + size / 2.0, y + size / 2.0
    glLineWidth(1.0)
    glColor4f(0.25, 0.32, 0.42, 0.8)
    glBegin(GL_LINES)
    glVertex2f(x + 4, cy); glVertex2f(x + size - 4, cy)
    glVertex2f(cx, y + 4); glVertex2f(cx, y + size - 4)
    glEnd()

    px = cx + sx * (size * 0.42)
    py = cy - sy * (size * 0.42)
    draw_2d_rect(px - 5, py - 5, 10, 10, (0.1, 0.92, 1.0, 1.0))
    txt_sm.draw(x, y + size + 4, title, (175, 195, 220))


def draw_city_radar_minimap(mx, my, mw, mh, drone, txt_sm):
    """
    Renders a live top-down 2D City Street & Building Radar Minimap:
    - Shows every solid building block in dark blue/slate
    - Shows the Base Helipad at (0, 0) in bright green
    - Shows the drone's position, heading arrow, flight trail, and active A* RTH waypoint route!
    """
    draw_2d_rect(mx, my, mw, mh, (0.02, 0.03, 0.06, 0.96))
    draw_2d_rect_outline(mx, my, mw, mh, (0.28, 0.48, 0.72, 0.85))

    x_min, x_max = -88.0, 88.0
    y_min, y_max = -50.0, 210.0

    def w2m(wx, wy):
        nx = (wx - x_min) / (x_max - x_min)
        ny = (wy - y_min) / (y_max - y_min)
        px = mx + max(0.0, min(1.0, nx)) * mw
        py = my + mh - max(0.0, min(1.0, ny)) * mh
        return px, py

    # Draw Buildings on Minimap
    for cx, cy, wx, wy, h, _, _ in CITY_BUILDINGS:
        x0, y0 = w2m(cx - wx * 0.5, cy + wy * 0.5)
        x1, y1 = w2m(cx + wx * 0.5, cy - wy * 0.5)
        draw_2d_rect(x0, y0, max(2.0, x1 - x0), max(2.0, y1 - y0), (0.22, 0.30, 0.44, 0.9))

    # Draw Live Moving Cars (Yellow dots) & Pedestrians (Cyan dots) on Radar Minimap
    glPointSize(3.2)
    glBegin(GL_POINTS)
    glColor4f(0.98, 0.82, 0.20, 0.90)
    for car in CITY_TRAFFIC.cars:
        cx_m, cy_m = w2m(car['x'], car['y'])
        glVertex2f(cx_m, cy_m)
    glColor4f(0.35, 0.90, 1.00, 0.75)
    for ped in CITY_TRAFFIC.pedestrians:
        px_m, py_m = w2m(ped['x'], ped['y'])
        glVertex2f(px_m, py_m)
    glEnd()

    # Draw Base Helipad (0, 0)
    hx, hy = w2m(0.0, 0.0)
    draw_2d_rect(hx - 4, hy - 4, 8, 8, (0.15, 1.0, 0.55, 1.0))

    # Draw Flight Trail
    if len(drone.trail) > 1:
        glLineWidth(1.5)
        glColor4f(0.15, 0.85, 0.95, 0.65)
        glBegin(GL_LINE_STRIP)
        for tx, ty, _ in drone.trail:
            px, py = w2m(tx, ty)
            glVertex2f(px, py)
        glEnd()

    # Draw Active A* Return-To-Base Waypoint Path
    if drone.rth_active and drone.rth_waypoints:
        glLineWidth(2.4)
        glColor4f(0.15, 1.0, 0.60, 1.0)
        glBegin(GL_LINE_STRIP)
        dx_m, dy_m = w2m(drone.x, drone.y)
        glVertex2f(dx_m, dy_m)
        for wx, wy in drone.rth_waypoints:
            px, py = w2m(wx, wy)
            glVertex2f(px, py)
        glEnd()

        glPointSize(5.0)
        glBegin(GL_POINTS)
        glColor4f(1.0, 0.95, 0.25, 1.0)
        for wx, wy in drone.rth_waypoints:
            px, py = w2m(wx, wy)
            glVertex2f(px, py)
        glEnd()

    # Draw Drone Position & Heading Indicator
    dx_m, dy_m = w2m(drone.x, drone.y)
    draw_2d_rect(dx_m - 4, dy_m - 4, 8, 8, (1.0, 0.35, 0.20, 1.0))
    yaw_rad = math.radians(drone.yaw)
    hx_dir = -math.sin(yaw_rad) * 11.0
    hy_dir = -math.cos(yaw_rad) * 11.0
    glLineWidth(2.2)
    glColor4f(1.0, 0.95, 0.2, 1.0)
    glBegin(GL_LINES)
    glVertex2f(dx_m, dy_m)
    glVertex2f(dx_m + hx_dir, dy_m + hy_dir)
    glEnd()

    txt_sm.draw(mx + 6, my + 4, "2D CITY RADAR & A* RTH PATH", (140, 220, 255))


def decode_safety_flags(flt, drone):
    if drone.wall_contact_timer > 0.0:
        return f"COLLISION GUARD: {drone.last_collision_msg}", (255, 110, 90)
    if drone.rth_active:
        return f"A* AUTOPILOT: {drone.rth_phase}", (80, 255, 175)
    flt = int(flt)
    if flt == 0:
        return "ALL SYSTEMS NOMINAL (250Hz TWDT + A* City Grid RTH Ready)", (90, 235, 145)
    reasons = []
    if flt & 0x01:
        reasons.append("PREARM: Tilt > 10°")
    if flt & 0x02:
        reasons.append("PREARM: Gyro Motion")
    if flt & 0x04:
        reasons.append("PREARM: Throttle High")
    if flt & 0x08:
        reasons.append("FAILSAFE: Auto-Descent")
    if flt & 0x10:
        reasons.append("FAILSAFE: Link Disarm")
    if flt & 0x20:
        reasons.append("CUTOFF: Tilt > 60°")
    if flt & 0x40:
        reasons.append("I2C Bus Recovered")
    return " | ".join(reasons), (255, 130, 80)


def render_instrument_hud(txt_sm, txt_lg, width, height, state, drone, alt_history, baro_history, ps4, couple_hw):
    glMatrixMode(GL_PROJECTION)
    glPushMatrix()
    glLoadIdentity()
    glOrtho(0, width, height, 0, -1, 1)
    glMatrixMode(GL_MODELVIEW)
    glPushMatrix()
    glLoadIdentity()
    glDisable(GL_DEPTH_TEST)
    glEnable(GL_BLEND)
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)

    # --- 1. Top Street Flight Telemetry Banner ---
    draw_2d_rect(14, 12, VIEW_3D_W - 28, 78, (0.06, 0.07, 0.11, 0.90))
    border_col = (0.2, 0.95, 0.6, 0.85) if drone.rth_active else (0.20, 0.55, 0.78, 0.7)
    draw_2d_rect_outline(14, 12, VIEW_3D_W - 28, 78, border_col)

    armed = int(state['armed']) == 1 or drone.rth_active or drone.z > 0.02
    if drone.rth_active:
        mode_str = "A* RETURN-TO-BASE (OBSTACLE AVOIDANCE)"
        arm_color = (70, 255, 175)
    else:
        mode_str = "RAW FPV ACRO (RATE + 3D THRUST)" if drone.acro_mode else "ANGLE / LEVEL (3D THRUST)"
        arm_color = (255, 130, 65) if armed else (90, 225, 145)

    speed_mps = math.hypot(drone.vx, drone.vy)
    dist_base = math.hypot(drone.x, drone.y)
    g_thrust = drone.thrust_accel / 9.81
    flt_text, flt_col = decode_safety_flags(state.get('flt', 0), drone)

    txt_lg.draw(26, 18, f"{'INDEPENDENT FLIGHT' if armed else 'PAD IDLE'}  |  {mode_str}  |  {state['hz']:.0f} Hz", arm_color)
    txt_sm.draw(
        560, 20,
        f"Pos:({drone.x:+5.1f},{drone.y:+5.1f}) Alt:{drone.z:4.1f}m Vz:{drone.vz:+4.1f}m/s | {speed_mps:3.1f}m/s | {g_thrust:3.2f}G",
        (130, 225, 255)
    )
    txt_sm.draw(
        26, 44,
        f"Drone Roll:{drone.roll:+6.1f}° Pitch:{drone.pitch:+6.1f}° Yaw:{drone.yaw:+6.1f}°  |  "
        f"Acro Rates R:{drone.p_rate:+5.0f}°/s P:{drone.q_rate:+5.0f}°/s Y:{drone.r_rate:+5.0f}°/s",
        (215, 230, 245)
    )
    txt_sm.draw(26, 65, f"STATUS: {flt_text}", flt_col)

    # --- 2. Right-Side Instrument, Radar Minimap & PS4 Controller Panel ---
    panel_x = VIEW_3D_W + 6
    panel_w = width - panel_x - 14
    draw_2d_rect(panel_x, 12, panel_w, height - 24, (0.06, 0.07, 0.11, 0.94))
    draw_2d_rect_outline(panel_x, 12, panel_w, height - 24, (0.22, 0.45, 0.68, 0.7))

    txt_lg.draw(panel_x + 16, 20, "CITY RADAR & ALTIMETER TELEMETRY", (100, 210, 255))
    txt_sm.draw(
        panel_x + 16, 43,
        f"Street Alt: {drone.z:5.2f} m   ESP32 Alt: {state['alt_m']:+5.2f} m   P: {state['press_hpa']:.1f} hPa",
        (230, 240, 250)
    )

    # --- 2A. Vertical Altimeter Tape ---
    tape_x, tape_y, tape_w, tape_h = panel_x + 16, 68, 76, 215
    draw_2d_rect(tape_x, tape_y, tape_w, tape_h, (0.03, 0.04, 0.07, 0.95))
    draw_2d_rect_outline(tape_x, tape_y, tape_w, tape_h, (0.3, 0.4, 0.55, 0.8))

    max_tape_alt = max(2.0, min(30.0, math.ceil((drone.z + 1.0) / 2.0) * 2.0))

    def tape_alt_to_y(a):
        clamped = max(0.0, min(max_tape_alt, a))
        return tape_y + tape_h - (clamped / max_tape_alt) * tape_h

    for i in range(5):
        val = (max_tape_alt * i) / 4.0
        ty = tape_alt_to_y(val)
        glLineWidth(1.0)
        glColor4f(0.55, 0.65, 0.75, 0.7)
        glBegin(GL_LINES)
        glVertex2f(tape_x + tape_w - 10, ty); glVertex2f(tape_x + tape_w, ty)
        glEnd()
        txt_sm.draw(tape_x + 5, ty - 7, f"{val:4.1f}m", (170, 185, 205))

    y_drone = tape_alt_to_y(drone.z)
    y_bot = tape_alt_to_y(0.0)
    draw_2d_rect(tape_x + tape_w - 20, y_drone, 18, max(3.0, y_bot - y_drone), (0.0, 0.80, 0.98, 0.65))

    # --- 2B. Top-Down 2D City Street Radar & A* Path Minimap ---
    map_x = tape_x + tape_w + 12
    map_w = panel_w - tape_w - 44
    draw_city_radar_minimap(map_x, 68, map_w, 215, drone, txt_sm)

    # --- 3. Quad-X Motor Mixer Output Bars (M1..M4 from ESP32 Hardware PID) ---
    mx_y = 298
    txt_lg.draw(panel_x + 16, mx_y, f"ESP32 QUAD-X MOTOR MIXER  (Thr: {int(state['thr'])} us)", (100, 210, 255))

    motors = [
        ("M1 Front-Left (CW) ", state['m1']),
        ("M2 Front-Right(CCW)", state['m2']),
        ("M3 Rear-Right (CW) ", state['m3']),
        ("M4 Rear-Left  (CCW)", state['m4']),
    ]
    bar_y = mx_y + 26
    for label, pwm in motors:
        txt_sm.draw(panel_x + 16, bar_y + 3, f"{label}: {int(pwm):4d} us", (220, 230, 245))
        bx = panel_x + 208
        bw = panel_w - 224
        bh = 19
        draw_2d_rect(bx, bar_y, bw, bh, (0.03, 0.04, 0.07, 0.95))
        draw_2d_rect_outline(bx, bar_y, bw, bh, (0.3, 0.4, 0.55, 0.8))

        fill_ratio = max(0.0, min(1.0, (pwm - 1000.0) / 1000.0))
        if fill_ratio > 0.0:
            col = (0.15, 0.95, 0.65, 0.9) if drone.rth_active else ((0.15, 0.88, 0.55, 0.88) if not armed else (1.0, 0.52, 0.15, 0.92))
            draw_2d_rect(bx + 2, bar_y + 2, (bw - 4) * fill_ratio, bh - 4, col)
        bar_y += 26

    # --- 4. PS4 Controller Live Sticks & Controls ---
    ps_y = 445
    txt_lg.draw(panel_x + 16, ps_y, "PS4 DUALSHOCK 4 FLIGHT CONTROLS", (100, 210, 255))
    status_col = (90, 235, 145) if ps4.connected else (255, 175, 70)
    txt_sm.draw(panel_x + 16, ps_y + 22, f"Controller: {ps4.name}", status_col)

    draw_stick_box(panel_x + 18, ps_y + 48, 102, ps4.left_x, ps4.left_y, "L-Stick: Thrust/Yaw", txt_sm)
    draw_stick_box(panel_x + 145, ps_y + 48, 102, ps4.right_x, ps4.right_y, "R-Stick: Acro Rates", txt_sm)

    disp_r = drone.rth_roll_deg if drone.rth_active else ps4.roll_rate_cmd
    disp_p = drone.rth_pitch_deg if drone.rth_active else ps4.pitch_rate_cmd
    disp_y = drone.rth_yaw_dps if drone.rth_active else ps4.yaw_cmd

    txt_sm.draw(panel_x + 262, ps_y + 48, f"Roll Rate: {disp_r:+5.0f}°/s", (215, 230, 245))
    txt_sm.draw(panel_x + 262, ps_y + 70, f"PitchRate: {disp_p:+5.0f}°/s", (215, 230, 245))
    txt_sm.draw(panel_x + 262, ps_y + 92, f"Yaw Rate:  {disp_y:+5.0f}°/s", (215, 230, 245))
    txt_sm.draw(panel_x + 262, ps_y + 114, f"Mode:      {'RAW ACRO' if drone.acro_mode else 'ANGLE'}", (130, 255, 185))
    txt_sm.draw(panel_x + 262, ps_y + 136, f"Desk IMU:  {'COUPLED' if couple_hw else 'INDEPENDENT'}", (130, 225, 255))

    guide_y = ps_y + 180
    draw_2d_rect(panel_x + 14, guide_y, panel_w - 28, 165, (0.04, 0.05, 0.08, 0.95))
    draw_2d_rect_outline(panel_x + 14, guide_y, panel_w - 28, 165, (0.25, 0.40, 0.60, 0.7))
    txt_sm.draw(panel_x + 22, guide_y + 10, "[RAW FPV ACRO MODE]  No Auto-Level! Holds Bank Angle + Real 3D Thrust", (255, 185, 85))
    txt_sm.draw(panel_x + 22, guide_y + 32, "[L-Stick / R2 / L2]  Manual 3D Collective Thrust vs Gravity (9.81 m/s^2)", (140, 235, 175))
    txt_sm.draw(panel_x + 22, guide_y + 54, "[Triangle / R1 / H]  A* RETURN-TO-BASE (Navigates Around Blocks!)", (80, 255, 175))
    txt_sm.draw(panel_x + 22, guide_y + 76, "[X: Arm | O: Disarm] [Square / SPACE]: Reset to Helipad (0, 0, 0)", (180, 215, 250))
    txt_sm.draw(panel_x + 22, guide_y + 98, "[L1 Button / M]      Toggle RAW FPV ACRO (Rate) vs ANGLE Mode", (180, 215, 250))
    txt_sm.draw(panel_x + 22, guide_y + 120, "[Share Button / I]   Toggle Desk ESP32 IMU Coupling (Default: OFF)", (255, 220, 120))
    txt_sm.draw(panel_x + 22, guide_y + 140, "[Up/Down Arrows]     Adjust Collective Throttle Trim Offset", (130, 225, 255))

    glDisable(GL_BLEND)
    glEnable(GL_DEPTH_TEST)
    glMatrixMode(GL_PROJECTION)
    glPopMatrix()
    glMatrixMode(GL_MODELVIEW)
    glPopMatrix()


def main():
    pygame.init()
    pygame.font.init()
    display = (WIN_W, WIN_H)
    pygame.display.set_mode(display, DOUBLEBUF | OPENGL)
    pygame.display.set_caption("Prora Flight Controller — Independent Raw FPV / Acro 3D City Simulator")

    font_sm = pygame.font.SysFont("Menlo,Consolas,Monospace", 12)
    font_lg = pygame.font.SysFont("Menlo,Consolas,Monospace", 15, bold=True)
    txt_sm = TextRenderer(font_sm)
    txt_lg = TextRenderer(font_lg)

    ser = open_serial()
    ps4 = PS4ControllerManager()
    drone = StreetDronePhysics()
    clock = pygame.time.Clock()

    state = {
        'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
        'alt_m': 0.0, 'baro_m': 0.0, 'vz': 0.0, 'press_hpa': 1013.25,
        'armed': 0, 'mode': 0, 'thr': 1000,
        'm1': 1000, 'm2': 1000, 'm3': 1000, 'm4': 1000, 'hz': 250.0, 'flt': 0
    }
    alt_history = deque([0.0] * 180, maxlen=180)
    baro_history = deque([0.0] * 180, maxlen=180)

    couple_hw_imu = False  # Independent from flat desk IMU by default!
    rotor_phase = 0.0
    last_joy_scan = time.time()
    last_rc_tx = 0.0
    prev_time = time.time()

    cam_x, cam_y, cam_z = 0.0, -3.5, 1.8

    running = True
    while running:
        now = time.time()
        dt = min(0.05, max(0.001, now - prev_time))
        prev_time = now

        if now - last_joy_scan > 1.5:
            ps4.scan_for_controller()
            last_joy_scan = now

        for event in pygame.event.get():
            if event.type == pygame.QUIT or (event.type == KEYDOWN and event.key == K_ESCAPE):
                running = False
            elif event.type in (JOYDEVICEADDED, JOYDEVICEREMOVED):
                ps4.scan_for_controller()
            elif event.type == JOYBUTTONDOWN:
                if event.button == 0:    # Cross (X): Arm & Take Off
                    drone.cancel_rth(ser)
                    state['armed'] = 1
                    if ser:
                        ser.write(b'a')
                elif event.button == 1:  # Circle (O): Disarm & Cut Motors
                    drone.cancel_rth(ser)
                    state['armed'] = 0
                    drone.thrust_accel = 0.0
                    if ser:
                        ser.write(b'd')
                elif event.button == 2:  # Square: Instant Reset to Helipad & Zero Sensors
                    drone.reset()
                    if ser:
                        ser.write(b'z')
                elif event.button in (3, 5):  # Triangle (3) or R1 (5): A* Return-To-Base Autopilot!
                    if not drone.rth_active:
                        state['armed'] = 1
                        drone.engage_rth(ser)
                    else:
                        drone.cancel_rth(ser)
                elif event.button == 4:  # L1: Toggle RAW FPV ACRO (Rate) vs ANGLE Mode
                    drone.acro_mode = not drone.acro_mode
                elif event.button in (8, 9):  # Share / Options: Toggle Desk ESP32 IMU Coupling
                    couple_hw_imu = not couple_hw_imu
            elif event.type == KEYDOWN:
                if event.key == K_SPACE:
                    drone.reset()
                    if ser:
                        ser.write(b'z')
                elif event.key in (K_h, K_r):
                    if not drone.rth_active:
                        state['armed'] = 1
                        drone.engage_rth(ser)
                    else:
                        drone.cancel_rth(ser)
                elif event.key == K_a:
                    drone.cancel_rth(ser)
                    state['armed'] = 1
                    if ser:
                        ser.write(b'a')
                elif event.key == K_d:
                    drone.cancel_rth(ser)
                    state['armed'] = 0
                    drone.thrust_accel = 0.0
                    if ser:
                        ser.write(b'd')
                elif event.key == K_m:
                    drone.acro_mode = not drone.acro_mode
                    if ser:
                        ser.write(b'm')
                elif event.key == K_i:
                    couple_hw_imu = not couple_hw_imu
                elif event.key == K_UP:
                    ps4.throttle_trim = min(0.6, ps4.throttle_trim + 0.05)
                elif event.key == K_DOWN:
                    ps4.throttle_trim = max(-0.6, ps4.throttle_trim - 0.05)

        pilot_override = ps4.poll_sticks()
        if drone.rth_active and pilot_override:
            drone.cancel_rth(ser)

        # Auto-enable independent simulator flight whenever pilot pushes collective throttle up
        if ps4.climb_cmd > 0.12 and not drone.rth_active:
            state['armed'] = 1

        armed_flag = int(state['armed']) == 1 or drone.rth_active

        CITY_TRAFFIC.update(dt)
        touchdown_disarm = drone.update(dt, armed_flag, ps4, state, couple_hw_imu=couple_hw_imu)
        if touchdown_disarm:
            state['armed'] = 0
            if ser:
                ser.write(b'd')

        if now - last_rc_tx >= 0.033:
            if drone.rth_active:
                ps4.transmit_to_esp32(
                    ser, armed=True,
                    thr_override=drone.rth_thr_us,
                    roll_override=drone.rth_roll_deg,
                    pitch_override=drone.rth_pitch_deg,
                    yaw_override=drone.rth_yaw_dps
                )
            else:
                ps4.transmit_to_esp32(ser, armed=(int(state['armed']) == 1))
            last_rc_tx = now

        if ser:
            last_line = None
            while ser.in_waiting > 0:
                try:
                    last_line = ser.readline().decode('utf-8', errors='ignore')
                except Exception:
                    break

            if last_line:
                parsed, ok = parse_telemetry(last_line)
                if ok:
                    state['roll'] = parsed.get('Roll', state['roll'])
                    state['pitch'] = parsed.get('Pitch', state['pitch'])
                    state['yaw'] = parsed.get('Yaw', state['yaw'])
                    state['alt_m'] = parsed.get('Alt_m', state['alt_m'])
                    state['baro_m'] = parsed.get('Baro_m', state['baro_m'])
                    state['vz'] = parsed.get('V_z', state['vz'])
                    state['press_hpa'] = parsed.get('Press_hPa', state['press_hpa'])
                    state['armed'] = parsed.get('Armed', state['armed'])
                    state['mode'] = parsed.get('Mode', state['mode'])
                    state['thr'] = parsed.get('Thr', state['thr'])
                    state['m1'] = parsed.get('M1', state['m1'])
                    state['m2'] = parsed.get('M2', state['m2'])
                    state['m3'] = parsed.get('M3', state['m3'])
                    state['m4'] = parsed.get('M4', state['m4'])
                    state['hz'] = parsed.get('Hz', state['hz'])
                    state['flt'] = parsed.get('Flt', state['flt'])

        alt_history.append(drone.z)
        baro_history.append(state['alt_m'])

        if armed_flag or drone.z > 0.02 or state['m1'] > 1050:
            rotor_phase += 0.55

        yaw_rad = math.radians(drone.yaw)
        fwd_x = -math.sin(yaw_rad)
        fwd_y = math.cos(yaw_rad)

        target_cam_x = drone.x - fwd_x * 3.4
        target_cam_y = drone.y - fwd_y * 3.4
        target_cam_z = max(0.75, drone.z + 1.35)

        cam_lerp = min(1.0, dt * 8.0)
        cam_x += (target_cam_x - cam_x) * cam_lerp
        cam_y += (target_cam_y - cam_y) * cam_lerp
        cam_z += (target_cam_z - cam_z) * cam_lerp

        glClearColor(0.05, 0.07, 0.12, 1.0)
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glEnable(GL_DEPTH_TEST)

        glViewport(0, 0, VIEW_3D_W, WIN_H)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(52, (float(VIEW_3D_W) / WIN_H), 0.15, 240.0)
        glMatrixMode(GL_MODELVIEW)
        glLoadIdentity()

        gluLookAt(
            cam_x, cam_y, cam_z,
            drone.x + fwd_x * 1.2, drone.y + fwd_y * 1.2, drone.z + 0.25,
            0.0, 0.0, 1.0
        )

        draw_street_environment(rth_active=drone.rth_active)
        draw_f450_drone(
            drone,
            armed=armed_flag,
            rotor_phase=rotor_phase,
            motors_us=(state['m1'], state['m2'], state['m3'], state['m4'])
        )

        glViewport(0, 0, WIN_W, WIN_H)
        render_instrument_hud(
            txt_sm, txt_lg, WIN_W, WIN_H,
            state, drone, alt_history, baro_history, ps4, couple_hw_imu
        )

        pygame.display.flip()
        clock.tick(60)

    if ser:
        ser.close()
    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()
