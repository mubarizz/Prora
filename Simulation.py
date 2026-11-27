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
WIN_W, WIN_H = 1280, 820
# =================================================


def open_serial():
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("[WARN] No active serial ports found. Running in visual-test mode.")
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
        print("[CONTROLS] PS4 Controller or Keyboard: SPACE/Touchpad = Zero | X/A = Arm | O/D = Disarm | Triangle/M = Mode")
        return ser
    except serial.SerialException as e:
        print(f"[ERROR] Could not open {target_port}: {e}")
        print("Tip: Make sure the Arduino Serial Monitor is completely closed!")
        return None


def apply_deadband(val, db=0.08):
    if abs(val) < db:
        return 0.0
    sign = 1.0 if val > 0 else -1.0
    return sign * (abs(val) - db) / (1.0 - db)


class PS4ControllerManager:
    """
    Hot-plug PS4 DualShock 4 / DualSense Controller Manager (Mode-2 Quadcopter Layout):
      - Left Stick Y  (Axis 1): Throttle (or L2/R2 Triggers)
      - Left Stick X  (Axis 0): Yaw Rate (-150 .. +150 deg/s)
      - Right Stick X (Axis 2): Roll Angle (-30 .. +30 deg)
      - Right Stick Y (Axis 3): Pitch Angle (-30 .. +30 deg)
      - Cross (X) / OPTIONS:    Arm Flight Controller
      - Circle (O) / SHARE:     Emergency Disarm
      - Triangle:               Toggle Flight Mode (Stabilize / Alt-Hold)
      - Square / Touchpad:      Zero Yaw & Ground Barometer Altitude
    """
    def __init__(self):
        pygame.joystick.init()
        self.joy = None
        self.name = "Searching for PS4 Controller (Bluetooth / USB)..."
        self.connected = False
        self.roll_cmd = 0.0
        self.pitch_cmd = 0.0
        self.yaw_cmd = 0.0
        self.thr_us = 1100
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
            self.name = "Searching for PS4 Controller (Bluetooth / USB)..."

    def update(self, ser, armed):
        if not self.connected or self.joy is None:
            self.roll_cmd = 0.0
            self.pitch_cmd = 0.0
            self.yaw_cmd = 0.0
            return

        try:
            num_axes = self.joy.get_numaxes()
            # Standard SDL2 GameController mapping on macOS for PS4 DualShock 4:
            # Axis 0: Left Stick X (-1 left, +1 right)
            # Axis 1: Left Stick Y (-1 up, +1 down)
            # Axis 2: Right Stick X (-1 left, +1 right)
            # Axis 3: Right Stick Y (-1 up, +1 down)
            lx = apply_deadband(self.joy.get_axis(0), 0.08) if num_axes > 0 else 0.0
            ly = -apply_deadband(self.joy.get_axis(1), 0.08) if num_axes > 1 else 0.0
            rx = apply_deadband(self.joy.get_axis(2), 0.08) if num_axes > 2 else 0.0
            ry = -apply_deadband(self.joy.get_axis(3), 0.08) if num_axes > 3 else 0.0

            self.left_x, self.left_y = lx, ly
            self.right_x, self.right_y = rx, ry

            self.yaw_cmd = lx * 120.0    # deg/s
            self.roll_cmd = rx * 25.0    # deg
            self.pitch_cmd = ry * 25.0   # deg

            # Also support R2 Trigger (Axis 5 on macOS SDL2) as progressive throttle
            r2_norm = 0.0
            if num_axes > 5:
                r2_raw = self.joy.get_axis(5)  # -1.0 released .. +1.0 full press
                r2_norm = max(0.0, (r2_raw + 1.0) * 0.5)

            stick_thr = max(0.0, ly)
            thr_cmd = max(stick_thr, r2_norm)

            if armed:
                if ly < -0.15 and r2_norm < 0.05:
                    self.thr_us = 1100
                else:
                    self.thr_us = int(1220 + thr_cmd * 580)
                self.thr_us = max(1100, min(1800, self.thr_us))
            else:
                if thr_cmd > 0.02:
                    self.thr_us = int(1000 + thr_cmd * 750)
                else:
                    self.thr_us = 1000

            if ser:
                pkt = f"C,{self.thr_us},{self.roll_cmd:.1f},{self.pitch_cmd:.1f},{self.yaw_cmd:.1f}\n"
                ser.write(pkt.encode('ascii'))
        except Exception:
            self.joy = None
            self.connected = False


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


def draw_f450_frame(armed=False, rotor_phase=0.0):
    glLineWidth(4.0)

    # 1. Quadcopter X-Arms
    glBegin(GL_LINES)
    glColor3f(1.0, 0.22, 0.22)  # Front-Right (Red)
    glVertex3f(0.0, 0.0, 0.0)
    glVertex3f(0.42, 0.42, 0.0)

    glColor3f(1.0, 0.22, 0.22)  # Front-Left (Red)
    glVertex3f(0.0, 0.0, 0.0)
    glVertex3f(-0.42, 0.42, 0.0)

    glColor3f(0.85, 0.85, 0.88)  # Rear-Right (White)
    glVertex3f(0.0, 0.0, 0.0)
    glVertex3f(0.42, -0.42, 0.0)

    glColor3f(0.85, 0.85, 0.88)  # Rear-Left (White)
    glVertex3f(0.0, 0.0, 0.0)
    glVertex3f(-0.42, -0.42, 0.0)
    glEnd()

    # 2. Center Carbon Plate
    glLineWidth(2.2)
    glBegin(GL_LINE_LOOP)
    if armed:
        glColor3f(1.0, 0.45, 0.1)
    else:
        glColor3f(0.0, 0.82, 1.0)
    glVertex3f(0.13, 0.13, 0.02)
    glVertex3f(-0.13, 0.13, 0.02)
    glVertex3f(-0.13, -0.13, 0.02)
    glVertex3f(0.13, -0.13, 0.02)
    glEnd()

    # 3. Motor Rotors
    motors = [(-0.42, 0.42, 0.0), (0.42, 0.42, 0.0), (0.42, -0.42, 0.0), (-0.42, -0.42, 0.0)]
    for mx, my, mz in motors:
        glPushMatrix()
        glTranslatef(mx, my, mz)
        glColor3f(0.2, 0.95, 0.35)
        glLineWidth(2.0)
        glBegin(GL_LINE_LOOP)
        for i in range(24):
            theta = 2.0 * math.pi * i / 24
            glVertex3f(0.17 * math.cos(theta), 0.17 * math.sin(theta), 0.0)
        glEnd()

        if armed:
            glBegin(GL_LINES)
            glColor3f(0.5, 1.0, 0.6)
            glVertex3f(0.15 * math.cos(rotor_phase), 0.15 * math.sin(rotor_phase), 0.005)
            glVertex3f(-0.15 * math.cos(rotor_phase), -0.15 * math.sin(rotor_phase), 0.005)
            glEnd()
        glPopMatrix()

    # 4. Heading Indicator (Front Yellow Arrow)
    glLineWidth(3.5)
    glBegin(GL_LINES)
    glColor3f(1.0, 0.9, 0.0)
    glVertex3f(0.0, 0.13, 0.03)
    glVertex3f(0.0, 0.50, 0.03)
    glEnd()


def draw_ground_grid():
    glLineWidth(1.0)
    glColor3f(0.18, 0.19, 0.24)
    glBegin(GL_LINES)
    for i in range(-6, 7):
        glVertex3f(i * 0.4, -2.4, 0.0)
        glVertex3f(i * 0.4, 2.4, 0.0)
        glVertex3f(-2.4, i * 0.4, 0.0)
        glVertex3f(2.4, i * 0.4, 0.0)
    glEnd()


def draw_2d_rect(x, y, w, h, color_rgba):
    glColor4f(*color_rgba)
    glBegin(GL_QUADS)
    glVertex2f(x, y)
    glVertex2f(x + w, y)
    glVertex2f(x + w, y + h)
    glVertex2f(x, y + h)
    glEnd()


def draw_2d_rect_outline(x, y, w, h, color_rgba, line_w=1.5):
    glLineWidth(line_w)
    glColor4f(*color_rgba)
    glBegin(GL_LINE_LOOP)
    glVertex2f(x, y)
    glVertex2f(x + w, y)
    glVertex2f(x + w, y + h)
    glVertex2f(x, y + h)
    glEnd()


class TextRenderer:
    def __init__(self, font):
        self.font = font
        self.cache = {}

    def draw(self, x, y, text, color=(225, 235, 245)):
        key = (text, color)
        if key not in self.cache:
            if len(self.cache) > 250:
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


def render_instrument_hud(txt_sm, txt_lg, width, height, state, alt_history, baro_history, ps4):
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

    # --- 1. Top Telemetry Banner ---
    draw_2d_rect(16, 14, 790, 68, (0.07, 0.08, 0.12, 0.88))
    draw_2d_rect_outline(16, 14, 790, 68, (0.20, 0.55, 0.78, 0.7))

    armed = int(state['armed']) == 1
    mode_str = "ALTITUDE HOLD" if int(state['mode']) == 1 else "STABILIZE"
    arm_color = (255, 95, 75) if armed else (90, 220, 140)
    txt_lg.draw(28, 22, f"{'ARMED' if armed else 'DISARMED'}  |  {mode_str}", arm_color)
    txt_sm.draw(380, 25, f"Loop: {state['hz']:.0f} Hz   Pressure: {state['press_hpa']:.2f} hPa", (175, 200, 225))
    txt_sm.draw(
        28, 52,
        f"Roll: {state['roll']:+6.2f}°   Pitch: {state['pitch']:+6.2f}°   Yaw: {state['yaw']:+6.2f}°   "
        f"Alt: {state['alt_m']:+5.2f} m   Vz: {state['vz']:+5.2f} m/s",
        (215, 230, 245)
    )

    # --- 2. Right-Side Flight Instrument & PS4 Controller Panel ---
    panel_x = 830
    panel_w = width - panel_x - 16
    draw_2d_rect(panel_x, 14, panel_w, height - 28, (0.06, 0.07, 0.11, 0.92))
    draw_2d_rect_outline(panel_x, 14, panel_w, height - 28, (0.22, 0.45, 0.68, 0.7))

    txt_lg.draw(panel_x + 18, 24, "BAROMETER & KALMAN ALTIMETER", (100, 210, 255))
    txt_sm.draw(
        panel_x + 18, 48,
        f"Fused Alt: {state['alt_m']:+5.2f} m   Raw Baro: {state['baro_m']:+5.2f} m   Climb Vz: {state['vz']:+5.2f} m/s",
        (230, 240, 250)
    )

    # --- 2A. Vertical Altimeter Tape (0.00 m to +1.50 m) ---
    tape_x, tape_y, tape_w, tape_h = panel_x + 20, 76, 92, 235
    draw_2d_rect(tape_x, tape_y, tape_w, tape_h, (0.03, 0.04, 0.07, 0.95))
    draw_2d_rect_outline(tape_x, tape_y, tape_w, tape_h, (0.3, 0.4, 0.55, 0.8))

    min_alt, max_alt = -0.10, 1.50

    def alt_to_y(a):
        clamped = max(min_alt, min(max_alt, a))
        norm = (clamped - min_alt) / (max_alt - min_alt)
        return tape_y + tape_h - norm * tape_h

    y_zero = alt_to_y(0.0)
    glLineWidth(2.0)
    glColor4f(0.3, 0.85, 0.45, 0.85)
    glBegin(GL_LINES)
    glVertex2f(tape_x, y_zero)
    glVertex2f(tape_x + tape_w, y_zero)
    glEnd()

    tick = 0.0
    while tick <= 1.501:
        ty = alt_to_y(tick)
        glLineWidth(1.0)
        glColor4f(0.55, 0.65, 0.75, 0.7)
        glBegin(GL_LINES)
        glVertex2f(tape_x + tape_w - 14, ty)
        glVertex2f(tape_x + tape_w, ty)
        glEnd()
        txt_sm.draw(tape_x + 8, ty - 7, f"{tick:+4.2f}m", (170, 185, 205))
        tick += 0.25

    y_cur = alt_to_y(state['alt_m'])
    top_y, bot_y = min(y_zero, y_cur), max(y_zero, y_cur)
    draw_2d_rect(tape_x + tape_w - 26, top_y, 24, max(3.0, bot_y - top_y), (0.0, 0.78, 0.98, 0.55))

    # --- 2B. Live Scrolling Altitude Waveform Graph ---
    gx, gy, gw, gh = tape_x + tape_w + 18, 76, panel_w - tape_w - 54, 235
    draw_2d_rect(gx, gy, gw, gh, (0.03, 0.04, 0.07, 0.95))
    draw_2d_rect_outline(gx, gy, gw, gh, (0.3, 0.4, 0.55, 0.8))

    glLineWidth(1.2)
    glColor4f(0.3, 0.85, 0.45, 0.55)
    glBegin(GL_LINES)
    glVertex2f(gx, y_zero)
    glVertex2f(gx + gw, y_zero)
    glEnd()
    txt_sm.draw(gx + 8, gy + 8, "Cyan: Kalman Alt (m)   Orange: Raw Baro (m)", (170, 195, 220))
    txt_sm.draw(gx + 8, y_zero - 16, "0.00 m (Table Reference Floor)", (90, 210, 120))

    if len(baro_history) > 1:
        glLineWidth(1.5)
        glColor4f(1.0, 0.55, 0.15, 0.75)
        glBegin(GL_LINE_STRIP)
        for i, val in enumerate(baro_history):
            px = gx + (i / max(1, baro_history.maxlen - 1)) * gw
            py = alt_to_y(val)
            glVertex2f(px, py)
        glEnd()

    if len(alt_history) > 1:
        glLineWidth(2.5)
        glColor4f(0.1, 0.92, 1.0, 1.0)
        glBegin(GL_LINE_STRIP)
        for i, val in enumerate(alt_history):
            px = gx + (i / max(1, alt_history.maxlen - 1)) * gw
            py = alt_to_y(val)
            glVertex2f(px, py)
        glEnd()

    # --- 3. Quad-X Motor Mixer Output Bars (M1..M4) ---
    mx_y = 328
    txt_lg.draw(panel_x + 18, mx_y, f"QUAD-X MOTOR MIXER   (Throttle: {int(state['thr'])} us)", (100, 210, 255))

    motors = [
        ("M1 Front-Left (CW) ", state['m1']),
        ("M2 Front-Right(CCW)", state['m2']),
        ("M3 Rear-Right (CW) ", state['m3']),
        ("M4 Rear-Left  (CCW)", state['m4']),
    ]
    bar_y = mx_y + 28
    for label, pwm in motors:
        txt_sm.draw(panel_x + 18, bar_y + 3, f"{label}: {int(pwm):4d} us", (220, 230, 245))
        bx = panel_x + 215
        bw = panel_w - 235
        bh = 20
        draw_2d_rect(bx, bar_y, bw, bh, (0.03, 0.04, 0.07, 0.95))
        draw_2d_rect_outline(bx, bar_y, bw, bh, (0.3, 0.4, 0.55, 0.8))

        fill_ratio = max(0.0, min(1.0, (pwm - 1000.0) / 1000.0))
        if fill_ratio > 0.0:
            col = (0.15, 0.85, 0.55, 0.85) if not armed else (1.0, 0.50, 0.15, 0.90)
            draw_2d_rect(bx + 2, bar_y + 2, (bw - 4) * fill_ratio, bh - 4, col)
        bar_y += 28

    # --- 4. PS4 DualShock 4 Controller Telemetry & Stick Widget ---
    ps_y = 485
    txt_lg.draw(panel_x + 18, ps_y, "PS4 CONTROLLER (MODE-2 RC LINK)", (100, 210, 255))
    status_col = (90, 235, 145) if ps4.connected else (255, 175, 70)
    txt_sm.draw(panel_x + 18, ps_y + 24, f"Status: {ps4.name}", status_col)

    draw_stick_box(panel_x + 24, ps_y + 52, 110, ps4.left_x, ps4.left_y, "L-Stick: Thr / Yaw", txt_sm)
    draw_stick_box(panel_x + 165, ps_y + 52, 110, ps4.right_x, ps4.right_y, "R-Stick: Pitch / Roll", txt_sm)

    txt_sm.draw(panel_x + 290, ps_y + 54, f"Cmd Roll:  {ps4.roll_cmd:+5.1f}°", (215, 230, 245))
    txt_sm.draw(panel_x + 290, ps_y + 76, f"Cmd Pitch: {ps4.pitch_cmd:+5.1f}°", (215, 230, 245))
    txt_sm.draw(panel_x + 290, ps_y + 98, f"Cmd Yaw:   {ps4.yaw_cmd:+5.0f}°/s", (215, 230, 245))
    txt_sm.draw(panel_x + 290, ps_y + 122, "[X] Arm   [O] Disarm", (150, 220, 175))
    txt_sm.draw(panel_x + 290, ps_y + 142, "[Triangle] Mode", (150, 220, 175))
    txt_sm.draw(panel_x + 290, ps_y + 162, "[Square] Zero Sensors", (150, 220, 175))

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
    pygame.display.set_caption("Prora Flight Controller — 3D Attitude, Altimeter & PS4 RC Ground Station")

    font_sm = pygame.font.SysFont("Menlo,Consolas,Monospace", 13)
    font_lg = pygame.font.SysFont("Menlo,Consolas,Monospace", 15, bold=True)
    txt_sm = TextRenderer(font_sm)
    txt_lg = TextRenderer(font_lg)

    ser = open_serial()
    ps4 = PS4ControllerManager()
    clock = pygame.time.Clock()

    state = {
        'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
        'alt_m': 0.0, 'baro_m': 0.0, 'vz': 0.0, 'press_hpa': 1013.25,
        'armed': 0, 'mode': 0, 'thr': 1000,
        'm1': 1000, 'm2': 1000, 'm3': 1000, 'm4': 1000, 'hz': 250.0
    }
    alt_history = deque([0.0] * 180, maxlen=180)
    baro_history = deque([0.0] * 180, maxlen=180)

    rotor_phase = 0.0
    last_joy_scan = time.time()
    last_rc_tx = 0.0

    running = True
    while running:
        now = time.time()
        if now - last_joy_scan > 1.5:
            ps4.scan_for_controller()
            last_joy_scan = now

        for event in pygame.event.get():
            if event.type == pygame.QUIT or (event.type == KEYDOWN and event.key == K_ESCAPE):
                running = False
            elif event.type in (JOYDEVICEADDED, JOYDEVICEREMOVED):
                ps4.scan_for_controller()
            elif event.type == JOYBUTTONDOWN and ser:
                # DualShock 4 SDL2 Button Mapping on macOS:
                # 0 = Cross (X), 1 = Circle (O), 2 = Square, 3 = Triangle
                if event.button == 0:    # Cross (X): Arm
                    ser.write(b'a')
                elif event.button == 1:  # Circle (O): Disarm
                    ser.write(b'd')
                elif event.button == 2:  # Square: Zero Yaw & Altitude
                    ser.write(b'z')
                elif event.button == 3:  # Triangle: Toggle Mode
                    ser.write(b'm')
            elif event.type == KEYDOWN and ser:
                if event.key == K_SPACE:
                    ser.write(b'z')
                elif event.key == K_a:
                    ser.write(b'a')
                elif event.key == K_d:
                    ser.write(b'd')
                elif event.key == K_m:
                    ser.write(b'm')
                elif event.key == K_UP:
                    ser.write(b'+')
                elif event.key == K_DOWN:
                    ser.write(b'-')

        # Stream PS4 controller RC setpoints at 30 Hz to ESP32 Flight Controller
        if now - last_rc_tx >= 0.033:
            ps4.update(ser, armed=(int(state['armed']) == 1))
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

                    alt_history.append(state['alt_m'])
                    baro_history.append(state['baro_m'])

        if int(state['armed']) == 1:
            rotor_phase += 0.45

        glClearColor(0.04, 0.045, 0.065, 1.0)
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)

        # Left 3D Attitude Viewport
        glViewport(0, 0, 820, WIN_H)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(45, (820.0 / WIN_H), 0.1, 50.0)
        glMatrixMode(GL_MODELVIEW)
        glLoadIdentity()

        gluLookAt(0.0, -1.9, 1.15,
                  0.0, 0.0, 0.30,
                  0.0, 0.0, 1.0)

        draw_ground_grid()

        glPushMatrix()
        glTranslatef(0.0, 0.0, 0.35)
        glRotatef(state['yaw'], 0.0, 0.0, 1.0)
        glRotatef(-state['pitch'], 1.0, 0.0, 0.0)
        glRotatef(state['roll'], 0.0, 1.0, 0.0)
        draw_f450_frame(armed=(int(state['armed']) == 1), rotor_phase=rotor_phase)
        glPopMatrix()

        # Full-Window 2D Instrument & PS4 Controller Overlay
        glViewport(0, 0, WIN_W, WIN_H)
        render_instrument_hud(txt_sm, txt_lg, WIN_W, WIN_H, state, alt_history, baro_history, ps4)

        pygame.display.flip()
        clock.tick(60)

    if ser:
        ser.close()
    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()
