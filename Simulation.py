import sys
import math
import time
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
WIN_W, WIN_H = 1360, 840
VIEW_3D_W = 920
DRONE_RADIUS_M = 0.62
# =================================================


def build_city_buildings():
    """
    Generates the deterministic list of 3D city street buildings for both
    OpenGL rendering and solid AABB physical wall/roof collision checking.
    Each tuple: (cx, cy, wx, wy, height, fill_rgb, edge_rgb)
    """
    building_palette = [
        ((0.18, 0.22, 0.30), (0.32, 0.45, 0.62)),
        ((0.24, 0.21, 0.26), (0.45, 0.38, 0.52)),
        ((0.16, 0.25, 0.27), (0.28, 0.52, 0.56)),
        ((0.25, 0.23, 0.20), (0.48, 0.44, 0.38)),
    ]
    heights = [7.5, 12.0, 9.5, 16.0, 11.0, 8.5, 14.5]
    buildings = []
    idx = 0
    for y in range(-60, 250, 16):
        h_left = heights[idx % len(heights)]
        c_fill, c_edge = building_palette[idx % len(building_palette)]
        buildings.append((-12.5, float(y), 8.5, 11.5, h_left, c_fill, c_edge))

        h_right = heights[(idx + 3) % len(heights)]
        c_fill2, c_edge2 = building_palette[(idx + 1) % len(building_palette)]
        buildings.append((12.5, float(y), 8.5, 11.5, h_right, c_fill2, c_edge2))
        idx += 1
    return buildings


CITY_BUILDINGS = build_city_buildings()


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
    """
    Mode-2 Quadcopter PS4 DualShock 4 Controller:
      - Left Stick Y  (Axis 1) / R2 (Axis 5) / L2 (Axis 4): Vertical Climb / Throttle
      - Left Stick X  (Axis 0): Yaw Rate (-110 .. +110 deg/s)
      - Right Stick X (Axis 2): Roll Angle (-28 .. +28 deg) -> Strafe Left / Right
      - Right Stick Y (Axis 3): Pitch Angle (-28 .. +28 deg) -> Fly Forward / Backward
      - Cross (X):     Arm Flight Controller & Take Off
      - Circle (O):    Disarm / Cut Motors
      - Triangle / R1: Engage Autonomous Return-To-Base (RTH Autopilot)
      - Square:        Instant Reset to Street Helipad & Zero ESP32 Sensors
    """
    def __init__(self):
        pygame.joystick.init()
        self.joy = None
        self.name = "Searching for PS4 Controller..."
        self.connected = False
        self.roll_cmd = 0.0
        self.pitch_cmd = 0.0
        self.yaw_cmd = 0.0
        self.climb_cmd = 0.0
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

    def poll_sticks(self):
        if not self.connected or self.joy is None:
            self.roll_cmd = 0.0
            self.pitch_cmd = 0.0
            self.yaw_cmd = 0.0
            self.climb_cmd = 0.0
            return False

        try:
            num_axes = self.joy.get_numaxes()
            lx = apply_deadband(self.joy.get_axis(0), 0.08) if num_axes > 0 else 0.0
            ly = -apply_deadband(self.joy.get_axis(1), 0.08) if num_axes > 1 else 0.0
            rx = apply_deadband(self.joy.get_axis(2), 0.08) if num_axes > 2 else 0.0
            ry = -apply_deadband(self.joy.get_axis(3), 0.08) if num_axes > 3 else 0.0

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

            self.yaw_cmd = lx * 110.0
            self.roll_cmd = rx * 28.0
            self.pitch_cmd = ry * 28.0
            self.climb_cmd = max(-1.0, min(1.0, ly + r2_norm - l2_norm))

            # Return True if pilot moves sticks past 25% (used to cancel RTH back to manual control)
            pilot_override = (abs(rx) > 0.25 or abs(ry) > 0.25 or abs(lx) > 0.25 or abs(self.climb_cmd) > 0.28)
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
      1. Solid 3D Building Wall & Roof Collision Physics (cannot fly inside buildings!)
      2. Multi-Stage Autonomous Return-To-Base (RTH) Guidance Autopilot:
         - Stage 1 (CLIMB / CLEAR): Climbs to safe corridor altitude (3.5 m) and steers toward street centerline (X=0) if near buildings
         - Stage 2 (CRUISE TO BASE): Aligns heading toward Base Helipad (0, 0) and flies autonomously along the street
         - Stage 3 (PRECISION ALIGN): Centers directly over (0.0, 0.0) and rotates Yaw back to 0.0 deg
         - Stage 4 (AUTO-LAND): Smooth vertical touchdown onto the green 'H' Helipad and auto-disarm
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
        self.trail = deque(maxlen=180)

        # Return-To-Base (RTH) Autopilot State
        self.rth_active = False
        self.rth_phase = "STANDBY"
        self.rth_thr_us = 1000
        self.rth_roll_deg = 0.0
        self.rth_pitch_deg = 0.0
        self.rth_yaw_dps = 0.0

        # Wall Collision Feedback State
        self.wall_contact_timer = 0.0
        self.last_collision_msg = ""

    def engage_rth(self, ser):
        self.rth_active = True
        self.rth_phase = "CLIMBING TO SAFE ALT"
        if ser:
            try:
                ser.write(b'h')
            except Exception:
                pass

    def cancel_rth(self, ser):
        if self.rth_active:
            self.rth_active = False
            self.rth_phase = "MANUAL CONTROL"
            if ser:
                try:
                    ser.write(b'h')
                except Exception:
                    pass

    def compute_rth_guidance(self, dt):
        """
        Computes outer-loop position/velocity guidance setpoints (Roll, Pitch, YawRate, ClimbRate, Throttle)
        to fly the drone safely down the street corridor back to the Base Helipad (0, 0, 0) and land.
        """
        dist_xy = math.hypot(self.x, self.y)
        safe_alt = 3.5

        # Waypoint selection:
        # If the drone is far out laterally near/above the sidewalk or buildings (|x| > 3.8 m)
        # while still down the street (|y| > 2.5 m), first steer into the clear street center (x=0)!
        if abs(self.x) > 3.8 and abs(self.y) > 2.5:
            target_x = 0.0
            target_y = self.y * 0.85
            self.rth_phase = "RTH: ENTERING STREET CORRIDOR"
        else:
            target_x = 0.0
            target_y = 0.0

        dx = target_x - self.x
        dy = target_y - self.y

        # Stage 1: Climb to safe altitude if below 2.5 m and still far from the pad (> 2.0 m)
        if dist_xy > 2.0 and self.z < 2.4:
            self.rth_phase = f"RTH STAGE 1: CLIMBING ({self.z:.1f}m -> {safe_alt:.1f}m)"
            desired_z = safe_alt
            max_horiz_speed = 1.5
        elif dist_xy > 0.65:
            # Stage 2: Cruise along street back to Base Helipad (0, 0)
            self.rth_phase = f"RTH STAGE 2: CRUISING TO BASE ({dist_xy:.1f}m)"
            desired_z = max(safe_alt, min(8.0, self.z)) if dist_xy > 5.0 else 2.6
            max_horiz_speed = 7.5
        elif abs(self.z) > 0.08 or abs(wrap_angle_deg(self.yaw)) > 4.0:
            # Stage 3 & 4: Precision hover alignment over Helipad (0,0) + Smooth Auto-Land
            self.rth_phase = f"RTH STAGE 3: AUTO-LANDING ON PAD ({self.z:.2f}m)"
            desired_z = 0.0
            max_horiz_speed = 1.8
        else:
            # Touchdown complete!
            self.x, self.y, self.z = 0.0, 0.0, 0.0
            self.vx, self.vy, self.vz = 0.0, 0.0, 0.0
            self.roll, self.pitch, self.yaw = 0.0, 0.0, 0.0
            self.rth_active = False
            self.rth_phase = "BASE TOUCHDOWN COMPLETE"
            self.rth_thr_us = 1000
            self.rth_roll_deg = 0.0
            self.rth_pitch_deg = 0.0
            self.rth_yaw_dps = 0.0
            return 0.0, True  # Signal auto-disarm on touchdown

        # Desired World Velocity (PD Position Controller with speed limit)
        des_vx = dx * 1.45
        des_vy = dy * 1.45
        des_spd = math.hypot(des_vx, des_vy)
        if des_spd > max_horiz_speed:
            scale = max_horiz_speed / des_spd
            des_vx *= scale
            des_vy *= scale

        # Velocity error in World Frame -> Desired Acceleration
        ax_cmd = (des_vx - self.vx) * 2.4
        ay_cmd = (des_vy - self.vy) * 2.4

        # Transform World Acceleration (ax_cmd, ay_cmd) into Drone Body Frame (Forward, Right)
        yaw_rad = math.radians(self.yaw)
        fwd_x = -math.sin(yaw_rad)
        fwd_y = math.cos(yaw_rad)
        right_x = math.cos(yaw_rad)
        right_y = math.sin(yaw_rad)

        accel_fwd = ax_cmd * fwd_x + ay_cmd * fwd_y
        accel_right = ax_cmd * right_x + ay_cmd * right_y

        self.rth_pitch_deg = max(-22.0, min(22.0, accel_fwd * 1.6))
        self.rth_roll_deg = max(-22.0, min(22.0, accel_right * 1.6))

        # Heading Guidance: Point nose toward Base Helipad while cruising (> 2.5 m),
        # then align nose to 0.0 deg (straight down the street) for landing!
        if dist_xy > 2.5:
            desired_yaw = math.degrees(math.atan2(-dx, dy))
        else:
            desired_yaw = 0.0

        yaw_err = wrap_angle_deg(desired_yaw - self.yaw)
        # Note: in update(), yaw -= yaw_cmd * dt, so negative yaw_dps increases yaw
        self.rth_yaw_dps = max(-85.0, min(85.0, -yaw_err * 2.2))

        # Vertical Climb/Descent Rate Controller
        if desired_z == 0.0:
            # Controlled soft landing descent
            climb_vz = -max(0.35, min(1.6, self.z * 0.85))
        else:
            climb_vz = max(-2.5, min(3.5, (desired_z - self.z) * 1.8))

        self.rth_thr_us = int(max(1150, min(1720, 1380 + climb_vz * 85.0)))
        return climb_vz, False

    def resolve_building_collisions(self, prev_x, prev_y, prev_z):
        """
        Enforces solid 3D Axis-Aligned Bounding Box (AABB) walls & roofs for every building:
        - Prevents flying through building facades or side walls
        - Allows landing on top of building roofs if flying above building height
        - Zeroes normal velocity component with light inelastic rebound on wall contact
        """
        r = DRONE_RADIUS_M
        for cx, cy, wx, wy, h, _, _ in CITY_BUILDINGS:
            hx = wx * 0.5 + r
            hy = wy * 0.5 + r

            # Check if inside expanded XY footprint of building
            if (cx - hx) < self.x < (cx + hx) and (cy - hy) < self.y < (cy + hy):
                # Case A: Drone was above the roof in previous step and descended onto the roof
                if prev_z >= h and self.z < h:
                    self.z = h
                    if self.vz < 0.0:
                        self.vz = 0.0
                    self.wall_contact_timer = 0.35
                    self.last_collision_msg = f"ROOF CONTACT ({h:.1f}m Building)"
                    continue

                # Case B: Drone is below roof height -> solid vertical wall collision!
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

                    # Level the bank angle into the wall so it doesn't stay glued
                    self.wall_contact_timer = 0.45
                    self.last_collision_msg = "SOLID BUILDING WALL BLOCKED"

    def update(self, dt, armed, ps4, hw_state, couple_hw_imu=True):
        if self.wall_contact_timer > 0.0:
            self.wall_contact_timer = max(0.0, self.wall_contact_timer - dt)

        prev_x, prev_y, prev_z = self.x, self.y, self.z
        touchdown_disarm = False

        if self.rth_active:
            rth_vz, touchdown_disarm = self.compute_rth_guidance(dt)
            if touchdown_disarm:
                return True
            target_roll = self.rth_roll_deg
            target_pitch = self.rth_pitch_deg
            yaw_rate_cmd = self.rth_yaw_dps
            target_vz = rth_vz
        else:
            hw_roll = hw_state['roll'] if couple_hw_imu else 0.0
            hw_pitch = hw_state['pitch'] if couple_hw_imu else 0.0
            target_roll = max(-35.0, min(35.0, ps4.roll_cmd + hw_roll))
            target_pitch = max(-35.0, min(35.0, ps4.pitch_cmd + hw_pitch))
            yaw_rate_cmd = ps4.yaw_cmd
            target_vz = ps4.climb_cmd * 5.5

        alpha_att = min(1.0, dt * 11.0)
        self.roll += (target_roll - self.roll) * alpha_att
        self.pitch += (target_pitch - self.pitch) * alpha_att

        if abs(yaw_rate_cmd) > 0.5:
            self.yaw -= yaw_rate_cmd * dt
        elif couple_hw_imu and not armed and not self.rth_active:
            self.yaw = hw_state['yaw']

        self.yaw = wrap_angle_deg(self.yaw)

        # Vertical Dynamics
        if armed or self.rth_active:
            self.vz += (target_vz - self.vz) * min(1.0, dt * 6.0)
            self.z += self.vz * dt
            if not self.rth_active and self.z < 0.25 and ps4.climb_cmd >= -0.05:
                self.z += 1.5 * dt
        else:
            target_z = max(0.0, hw_state['alt_m'] * 2.5) if couple_hw_imu else 0.0
            self.z += (target_z - self.z) * min(1.0, dt * 5.0)
            self.vz = 0.0

        if self.z <= 0.0:
            self.z = 0.0
            if self.vz < 0.0:
                self.vz = 0.0

        # Horizontal Translation
        if self.z > 0.04 or armed or self.rth_active or abs(self.roll) > 1.5 or abs(self.pitch) > 1.5:
            yaw_rad = math.radians(self.yaw)
            fwd_x = -math.sin(yaw_rad)
            fwd_y = math.cos(yaw_rad)
            right_x = math.cos(yaw_rad)
            right_y = math.sin(yaw_rad)

            accel_fwd = math.sin(math.radians(self.pitch)) * 18.0
            accel_right = math.sin(math.radians(self.roll)) * 18.0

            ax = fwd_x * accel_fwd + right_x * accel_right
            ay = fwd_y * accel_fwd + right_y * accel_right

            self.vx += ax * dt
            self.vy += ay * dt

        drag = max(0.0, 1.0 - 1.8 * dt)
        if self.z <= 0.02 and not armed and not self.rth_active and abs(ps4.roll_cmd) < 0.5 and abs(ps4.pitch_cmd) < 0.5:
            drag = max(0.0, 1.0 - 8.0 * dt)
        self.vx *= drag
        self.vy *= drag

        self.x += self.vx * dt
        self.y += self.vy * dt

        # Enforce solid 3D building walls and roofs
        self.resolve_building_collisions(prev_x, prev_y, prev_z)

        # World boundaries
        self.x = max(-35.0, min(35.0, self.x))
        self.y = max(-80.0, min(260.0, self.y))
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
    # Roof
    glColor3f(min(1.0, r * 1.25), min(1.0, g * 1.25), min(1.0, b * 1.25))
    glVertex3f(x0, y0, z1); glVertex3f(x1, y0, z1); glVertex3f(x1, y1, z1); glVertex3f(x0, y1, z1)
    # Front / Back walls
    glColor3f(r, g, b)
    glVertex3f(x0, y0, z0); glVertex3f(x1, y0, z0); glVertex3f(x1, y0, z1); glVertex3f(x0, y0, z1)
    glVertex3f(x0, y1, z0); glVertex3f(x1, y1, z0); glVertex3f(x1, y1, z1); glVertex3f(x0, y1, z1)
    # Left / Right walls
    glColor3f(r * 0.82, g * 0.82, b * 0.82)
    glVertex3f(x0, y0, z0); glVertex3f(x0, y1, z0); glVertex3f(x0, y1, z1); glVertex3f(x0, y0, z1)
    glVertex3f(x1, y0, z0); glVertex3f(x1, y1, z0); glVertex3f(x1, y1, z1); glVertex3f(x1, y0, z1)
    glEnd()

    glLineWidth(1.4)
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

    face_x = x1 + 0.02 if cx < 0 else x0 - 0.02
    glLineWidth(2.0)
    glColor3f(0.85, 0.78, 0.45)
    glBegin(GL_LINES)
    floor_z = z0 + 2.2
    while floor_z < z1 - 1.0:
        glVertex3f(face_x, y0 + 0.8, floor_z)
        glVertex3f(face_x, y1 - 0.8, floor_z)
        floor_z += 2.4
    glEnd()


def draw_street_environment(rth_active=False):
    # 1. Ground plane
    glBegin(GL_QUADS)
    glColor3f(0.08, 0.12, 0.10)
    glVertex3f(-60.0, -90.0, -0.02)
    glVertex3f(60.0, -90.0, -0.02)
    glVertex3f(60.0, 270.0, -0.02)
    glVertex3f(-60.0, 270.0, -0.02)

    # 2. Sidewalks
    glColor3f(0.22, 0.24, 0.28)
    glVertex3f(-7.2, -90.0, -0.005)
    glVertex3f(-4.5, -90.0, -0.005)
    glVertex3f(-4.5, 270.0, -0.005)
    glVertex3f(-7.2, 270.0, -0.005)

    glVertex3f(4.5, -90.0, -0.005)
    glVertex3f(7.2, -90.0, -0.005)
    glVertex3f(7.2, 270.0, -0.005)
    glVertex3f(4.5, 270.0, -0.005)

    # 3. Asphalt Street Roadway
    glColor3f(0.13, 0.14, 0.17)
    glVertex3f(-4.5, -90.0, 0.0)
    glVertex3f(4.5, -90.0, 0.0)
    glVertex3f(4.5, 270.0, 0.0)
    glVertex3f(-4.5, 270.0, 0.0)
    glEnd()

    # 4. Road Curbs & Dashed Yellow Center Line
    glLineWidth(2.0)
    glBegin(GL_LINES)
    glColor3f(0.75, 0.78, 0.85)
    glVertex3f(-4.4, -90.0, 0.01); glVertex3f(-4.4, 270.0, 0.01)
    glVertex3f(4.4, -90.0, 0.01);  glVertex3f(4.4, 270.0, 0.01)
    glEnd()

    glBegin(GL_QUADS)
    glColor3f(0.95, 0.80, 0.15)
    for y in range(-80, 265, 6):
        glVertex3f(-0.12, y, 0.01)
        glVertex3f(0.12, y, 0.01)
        glVertex3f(0.12, y + 3.2, 0.01)
        glVertex3f(-0.12, y + 3.2, 0.01)
    glEnd()

    glLineWidth(1.0)
    glColor3f(0.22, 0.24, 0.30)
    glBegin(GL_LINES)
    for y in range(-80, 270, 10):
        glVertex3f(-4.4, y, 0.005)
        glVertex3f(4.4, y, 0.005)
    glEnd()

    # 5. Base Helipad at Origin (0, 0, 0.015) + Vertical Beacon Beam during RTH
    glLineWidth(3.0 if rth_active else 2.5)
    glColor3f(0.1, 1.0, 0.65) if rth_active else glColor3f(0.2, 0.95, 0.5)
    glBegin(GL_LINE_LOOP)
    for i in range(28):
        th = 2.0 * math.pi * i / 28
        glVertex3f(1.3 * math.cos(th), 1.3 * math.sin(th), 0.015)
    glEnd()
    glBegin(GL_LINES)
    glVertex3f(-0.45, -0.5, 0.015); glVertex3f(-0.45, 0.5, 0.015)
    glVertex3f(0.45, -0.5, 0.015);  glVertex3f(0.45, 0.5, 0.015)
    glVertex3f(-0.45, 0.0, 0.015);  glVertex3f(0.45, 0.0, 0.015)
    glEnd()

    if rth_active:
        # Glowing vertical RTH guidance beacon above Base Helipad
        glLineWidth(2.0)
        glColor3f(0.1, 1.0, 0.7)
        glBegin(GL_LINES)
        glVertex3f(0.0, 0.0, 0.02)
        glVertex3f(0.0, 0.0, 18.0)
        glEnd()

    # 6. Streetlights & Trees
    for y in range(-60, 250, 18):
        for side in (-1, 1):
            pole_x = side * 5.2
            arm_x = side * 3.8
            glLineWidth(2.5)
            glColor3f(0.45, 0.50, 0.58)
            glBegin(GL_LINES)
            glVertex3f(pole_x, y, 0.0); glVertex3f(pole_x, y, 4.8)
            glVertex3f(pole_x, y, 4.8); glVertex3f(arm_x, y, 5.0)
            glEnd()
            glPointSize(7.0)
            glBegin(GL_POINTS)
            glColor3f(1.0, 0.95, 0.70)
            glVertex3f(arm_x, y, 5.0)
            glEnd()

            tree_y = y + 9.0
            tx = side * 6.0
            glLineWidth(3.0)
            glColor3f(0.40, 0.26, 0.15)
            glBegin(GL_LINES)
            glVertex3f(tx, tree_y, 0.0); glVertex3f(tx, tree_y, 1.4)
            glEnd()
            draw_box_3d(tx, tree_y, 1.4, 1.4, 1.4, 1.8, (0.14, 0.42, 0.22), (0.22, 0.62, 0.34))

    # 7. Solid 3D City Buildings
    for cx, cy, wx, wy, h, c_fill, c_edge in CITY_BUILDINGS:
        draw_box_3d(cx, cy, 0.0, wx, wy, h, c_fill, c_edge)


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

    # RTH Guidance Vector Line from Drone to Base Helipad (0, 0, 0)
    if drone.rth_active:
        glLineWidth(2.5)
        glColor3f(0.2, 1.0, 0.6)
        glBegin(GL_LINES)
        glVertex3f(drone.x, drone.y, drone.z + 0.10)
        glVertex3f(0.0, 0.0, 0.05)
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


def decode_safety_flags(flt, drone):
    if drone.wall_contact_timer > 0.0:
        return f"COLLISION GUARD: {drone.last_collision_msg}", (255, 110, 90)
    if drone.rth_active:
        return f"AUTOPILOT ACTIVE: {drone.rth_phase}", (80, 255, 175)
    flt = int(flt)
    if flt == 0:
        return "ALL SYSTEMS NOMINAL (250Hz TWDT + Solid Walls + RTH Ready)", (90, 235, 145)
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

    armed = int(state['armed']) == 1 or drone.rth_active
    if drone.rth_active:
        mode_str = "RETURN-TO-BASE (RTH AUTOPILOT)"
        arm_color = (70, 255, 175)
    else:
        mode_str = "ALT-HOLD" if int(state['mode']) == 1 else "STABILIZE"
        arm_color = (255, 100, 75) if armed else (90, 225, 145)

    speed_mps = math.hypot(drone.vx, drone.vy)
    dist_base = math.hypot(drone.x, drone.y)
    flt_text, flt_col = decode_safety_flags(state.get('flt', 0), drone)

    txt_lg.draw(26, 18, f"{'ARMED' if armed else 'BENCH / PREVIEW'}  |  {mode_str}  |  {state['hz']:.0f} Hz", arm_color)
    txt_sm.draw(
        485, 20,
        f"Pos: X={drone.x:+5.1f}m Y={drone.y:+5.1f}m Alt={drone.z:4.1f}m | BaseDist={dist_base:4.1f}m | {speed_mps:3.1f}m/s",
        (130, 225, 255)
    )
    txt_sm.draw(
        26, 44,
        f"Drone Roll:{drone.roll:+6.1f}° Pitch:{drone.pitch:+6.1f}° Yaw:{drone.yaw:+6.1f}°  |  "
        f"ESP32 IMU Roll:{state['roll']:+5.1f}° Pitch:{state['pitch']:+5.1f}° BaroAlt:{state['alt_m']:+4.2f}m",
        (215, 230, 245)
    )
    txt_sm.draw(26, 65, f"STATUS: {flt_text}", flt_col)

    # --- 2. Right-Side Instrument & PS4 Controller Panel ---
    panel_x = VIEW_3D_W + 6
    panel_w = width - panel_x - 14
    draw_2d_rect(panel_x, 12, panel_w, height - 24, (0.06, 0.07, 0.11, 0.94))
    draw_2d_rect_outline(panel_x, 12, panel_w, height - 24, (0.22, 0.45, 0.68, 0.7))

    txt_lg.draw(panel_x + 16, 22, "ALTIMETER & BAROMETER TELEMETRY", (100, 210, 255))
    txt_sm.draw(
        panel_x + 16, 46,
        f"Street Alt: {drone.z:5.2f} m   ESP32 Alt: {state['alt_m']:+5.2f} m   P: {state['press_hpa']:.1f} hPa",
        (230, 240, 250)
    )

    # --- 2A. Vertical Altimeter Tape ---
    tape_x, tape_y, tape_w, tape_h = panel_x + 16, 74, 86, 225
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
        glVertex2f(tape_x + tape_w - 12, ty); glVertex2f(tape_x + tape_w, ty)
        glEnd()
        txt_sm.draw(tape_x + 6, ty - 7, f"{val:4.1f}m", (170, 185, 205))

    y_drone = tape_alt_to_y(drone.z)
    y_bot = tape_alt_to_y(0.0)
    draw_2d_rect(tape_x + tape_w - 24, y_drone, 22, max(3.0, y_bot - y_drone), (0.0, 0.80, 0.98, 0.65))

    # --- 2B. Live Scrolling Altitude Graph ---
    gx, gy, gw, gh = tape_x + tape_w + 14, 74, panel_w - tape_w - 46, 225
    draw_2d_rect(gx, gy, gw, gh, (0.03, 0.04, 0.07, 0.95))
    draw_2d_rect_outline(gx, gy, gw, gh, (0.3, 0.4, 0.55, 0.8))
    txt_sm.draw(gx + 8, gy + 8, "Cyan: Drone Street Alt   Orange: ESP32 Baro", (165, 195, 220))

    if len(baro_history) > 1:
        glLineWidth(1.5)
        glColor4f(1.0, 0.55, 0.15, 0.8)
        glBegin(GL_LINE_STRIP)
        for i, val in enumerate(baro_history):
            px = gx + (i / max(1, baro_history.maxlen - 1)) * gw
            py = tape_alt_to_y(max(0.0, val))
            glVertex2f(px, py)
        glEnd()

    if len(alt_history) > 1:
        glLineWidth(2.4)
        glColor4f(0.1, 0.92, 1.0, 1.0)
        glBegin(GL_LINE_STRIP)
        for i, val in enumerate(alt_history):
            px = gx + (i / max(1, alt_history.maxlen - 1)) * gw
            py = tape_alt_to_y(val)
            glVertex2f(px, py)
        glEnd()

    # --- 3. Quad-X Motor Mixer Output Bars (M1..M4 from ESP32 Hardware PID) ---
    mx_y = 316
    txt_lg.draw(panel_x + 16, mx_y, f"ESP32 QUAD-X MOTOR MIXER  (Thr: {int(state['thr'])} us)", (100, 210, 255))

    motors = [
        ("M1 Front-Left (CW) ", state['m1']),
        ("M2 Front-Right(CCW)", state['m2']),
        ("M3 Rear-Right (CW) ", state['m3']),
        ("M4 Rear-Left  (CCW)", state['m4']),
    ]
    bar_y = mx_y + 28
    for label, pwm in motors:
        txt_sm.draw(panel_x + 16, bar_y + 3, f"{label}: {int(pwm):4d} us", (220, 230, 245))
        bx = panel_x + 208
        bw = panel_w - 224
        bh = 20
        draw_2d_rect(bx, bar_y, bw, bh, (0.03, 0.04, 0.07, 0.95))
        draw_2d_rect_outline(bx, bar_y, bw, bh, (0.3, 0.4, 0.55, 0.8))

        fill_ratio = max(0.0, min(1.0, (pwm - 1000.0) / 1000.0))
        if fill_ratio > 0.0:
            col = (0.15, 0.95, 0.65, 0.9) if drone.rth_active else ((0.15, 0.88, 0.55, 0.88) if not armed else (1.0, 0.52, 0.15, 0.92))
            draw_2d_rect(bx + 2, bar_y + 2, (bw - 4) * fill_ratio, bh - 4, col)
        bar_y += 28

    # --- 4. PS4 Controller Live Sticks & Controls ---
    ps_y = 472
    txt_lg.draw(panel_x + 16, ps_y, "PS4 DUALSHOCK 4 FLIGHT CONTROLS", (100, 210, 255))
    status_col = (90, 235, 145) if ps4.connected else (255, 175, 70)
    txt_sm.draw(panel_x + 16, ps_y + 24, f"Controller: {ps4.name}", status_col)

    draw_stick_box(panel_x + 18, ps_y + 52, 105, ps4.left_x, ps4.left_y, "L-Stick: Climb/Yaw", txt_sm)
    draw_stick_box(panel_x + 148, ps_y + 52, 105, ps4.right_x, ps4.right_y, "R-Stick: Pitch/Roll", txt_sm)

    disp_r = drone.rth_roll_deg if drone.rth_active else ps4.roll_cmd
    disp_p = drone.rth_pitch_deg if drone.rth_active else ps4.pitch_cmd
    disp_y = drone.rth_yaw_dps if drone.rth_active else ps4.yaw_cmd

    txt_sm.draw(panel_x + 268, ps_y + 52, f"Roll Cmd:  {disp_r:+5.1f}°", (215, 230, 245))
    txt_sm.draw(panel_x + 268, ps_y + 74, f"Pitch Cmd: {disp_p:+5.1f}°", (215, 230, 245))
    txt_sm.draw(panel_x + 268, ps_y + 96, f"Yaw Rate:  {disp_y:+5.0f}°/s", (215, 230, 245))
    txt_sm.draw(panel_x + 268, ps_y + 118, f"Base Dist: {dist_base:5.1f} m", (130, 255, 185))
    txt_sm.draw(panel_x + 268, ps_y + 142, f"IMU Mix:   {'ON (ESP32+PS4)' if couple_hw else 'PS4 ONLY'}", (130, 225, 255))

    guide_y = ps_y + 190
    draw_2d_rect(panel_x + 14, guide_y, panel_w - 28, 148, (0.04, 0.05, 0.08, 0.95))
    draw_2d_rect_outline(panel_x + 14, guide_y, panel_w - 28, 148, (0.25, 0.40, 0.60, 0.7))
    txt_sm.draw(panel_x + 24, guide_y + 10, "[Triangle / R1 / H]  AUTONOMOUS RETURN-TO-BASE (Fly Home & Land)", (80, 255, 175))
    txt_sm.draw(panel_x + 24, guide_y + 32, "[X Button / A]       Arm Motors & Take Off on Street", (140, 235, 175))
    txt_sm.draw(panel_x + 24, guide_y + 54, "[O Button / D]       Disarm / Cut Throttle", (255, 150, 130))
    txt_sm.draw(panel_x + 24, guide_y + 76, "[Square / SPACE]     Instant Teleport Reset to Helipad & Zero IMU", (180, 215, 250))
    txt_sm.draw(panel_x + 24, guide_y + 98, "[L1 Button / I]      Toggle Physical ESP32 Tilt Coupling", (180, 215, 250))
    txt_sm.draw(panel_x + 24, guide_y + 120, "[Solid 3D Buildings] Walls & Roofs have Real Collision Physics!", (255, 220, 120))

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
    pygame.display.set_caption("Prora Flight Controller — 3D City Street Simulator (Solid Buildings + Return-To-Base Autopilot)")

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

    couple_hw_imu = True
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
                elif event.button == 1:  # Circle (O): Disarm
                    drone.cancel_rth(ser)
                    state['armed'] = 0
                    if ser:
                        ser.write(b'd')
                elif event.button == 2:  # Square: Instant Reset to Helipad & Zero Sensors
                    drone.reset()
                    if ser:
                        ser.write(b'z')
                elif event.button in (3, 5):  # Triangle (3) or R1 (5): Autonomous Return-To-Base (RTH)!
                    if not drone.rth_active:
                        state['armed'] = 1
                        drone.engage_rth(ser)
                    else:
                        drone.cancel_rth(ser)
                elif event.button in (4, 9):  # L1 / Share: Toggle ESP32 physical IMU coupling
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
                    if ser:
                        ser.write(b'd')
                elif event.key == K_m and ser:
                    ser.write(b'm')
                elif event.key == K_i:
                    couple_hw_imu = not couple_hw_imu

        # 1. Poll PS4 Sticks (if pilot strongly moves sticks during RTH, cancel RTH and hand back manual control)
        pilot_override = ps4.poll_sticks()
        if drone.rth_active and pilot_override:
            drone.cancel_rth(ser)

        # 2. Step 6-DOF Street Flight Physics (with Solid Building Collisions & RTH Autopilot)
        armed_flag = int(state['armed']) == 1 or drone.rth_active
        if not armed_flag and not drone.rth_active and ps4.climb_cmd > 0.12:
            drone.z = max(drone.z, 0.20)
            drone.z += ps4.climb_cmd * 3.5 * dt
        elif not armed_flag and not drone.rth_active and ps4.climb_cmd < -0.12 and drone.z > 0.0:
            drone.z = max(0.0, drone.z + ps4.climb_cmd * 3.5 * dt)

        touchdown_disarm = drone.update(dt, armed_flag, ps4, state, couple_hw_imu=couple_hw_imu)
        if touchdown_disarm:
            state['armed'] = 0
            if ser:
                ser.write(b'd')

        # 3. Stream Either RTH Autopilot Setpoints or Manual PS4 Setpoints to ESP32 at 30 Hz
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

        # 4. Read live telemetry from ESP32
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

        # 5. Smooth 3rd-Person Chase Camera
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

        # 6. Render 3D Street Scene
        glClearColor(0.05, 0.07, 0.12, 1.0)
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glEnable(GL_DEPTH_TEST)

        glViewport(0, 0, VIEW_3D_W, WIN_H)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(52, (float(VIEW_3D_W) / WIN_H), 0.15, 220.0)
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

        # 7. Render Right-Side Flight Instrument & PS4 Controller HUD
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
