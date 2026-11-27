import sys
import math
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
WIN_W, WIN_H = 1280, 800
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
        print("[CONTROLS] SPACE = Zero Yaw/Alt | A = Arm | D = Disarm | M = Mode | UP/DOWN = Throttle")
        return ser
    except serial.SerialException as e:
        print(f"[ERROR] Could not open {target_port}: {e}")
        print("Tip: Make sure the Arduino Serial Monitor is completely closed!")
        return None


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
    """Caches rendered Pygame font textures as OpenGL textures for crisp, fast 2D HUD text."""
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


def render_instrument_hud(txt_sm, txt_lg, width, height, state, alt_history, baro_history):
    """
    Dedicated 2D Flight Controller Telemetry Panel on the right side of the window:
    - Keeps the 3D drone cleanly centered on the left so rotations are never distorted
    - Displays a precision Vertical Altimeter Tape (-0.50 m to +2.00 m) + V_z Variometer bar
    - Displays a real-time scrolling Altitude vs Barometer waveform chart
    - Displays 4-Motor PWM percentage/microsecond bars
    """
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
    draw_2d_rect(16, 14, 790, 66, (0.07, 0.08, 0.12, 0.88))
    draw_2d_rect_outline(16, 14, 790, 66, (0.20, 0.55, 0.78, 0.7))

    armed = int(state['armed']) == 1
    mode_str = "ALTITUDE HOLD" if int(state['mode']) == 1 else "STABILIZE"
    arm_color = (255, 95, 75) if armed else (90, 220, 140)
    txt_lg.draw(28, 22, f"{'ARMED' if armed else 'DISARMED'}  |  {mode_str}", arm_color)
    txt_sm.draw(380, 25, f"Loop: {state['hz']:.0f} Hz   Pressure: {state['press_hpa']:.2f} hPa", (175, 200, 225))
    txt_sm.draw(
        28, 52,
        f"Roll: {state['roll']:+6.2f}°    Pitch: {state['pitch']:+6.2f}°    Yaw: {state['yaw']:+6.2f}°    "
        f"[SPACE] Zero Yaw & Table Alt   [A/D] Arm/Disarm   [M] Mode   [UP/DOWN] Thr",
        (215, 230, 245)
    )

    # --- 2. Right-Side Altimeter & Variometer Instrument Panel ---
    panel_x = 830
    panel_w = width - panel_x - 16
    draw_2d_rect(panel_x, 14, panel_w, height - 28, (0.06, 0.07, 0.11, 0.92))
    draw_2d_rect_outline(panel_x, 14, panel_w, height - 28, (0.22, 0.45, 0.68, 0.7))

    txt_lg.draw(panel_x + 18, 26, "BAROMETER & KALMAN ALTIMETER", (100, 210, 255))
    txt_sm.draw(
        panel_x + 18, 54,
        f"Fused Alt: {state['alt_m']:+5.2f} m   Raw Baro: {state['baro_m']:+5.2f} m   Climb Vz: {state['vz']:+5.2f} m/s",
        (230, 240, 250)
    )

    # --- 2A. Vertical Altimeter Tape (-0.5 m to +2.0 m) ---
    tape_x, tape_y, tape_w, tape_h = panel_x + 20, 88, 95, 290
    draw_2d_rect(tape_x, tape_y, tape_w, tape_h, (0.03, 0.04, 0.07, 0.95))
    draw_2d_rect_outline(tape_x, tape_y, tape_w, tape_h, (0.3, 0.4, 0.55, 0.8))

    min_alt, max_alt = -0.50, 2.00

    def alt_to_y(a):
        clamped = max(min_alt, min(max_alt, a))
        norm = (clamped - min_alt) / (max_alt - min_alt)
        return tape_y + tape_h - norm * tape_h

    # Table 0.00 m ground line
    y_zero = alt_to_y(0.0)
    glLineWidth(2.0)
    glColor4f(0.3, 0.85, 0.45, 0.85)
    glBegin(GL_LINES)
    glVertex2f(tape_x, y_zero)
    glVertex2f(tape_x + tape_w, y_zero)
    glEnd()

    # Tick marks every 0.25 m
    tick = -0.50
    while tick <= 2.001:
        ty = alt_to_y(tick)
        glLineWidth(1.0)
        glColor4f(0.55, 0.65, 0.75, 0.7)
        glBegin(GL_LINES)
        glVertex2f(tape_x + tape_w - 14, ty)
        glVertex2f(tape_x + tape_w, ty)
        glEnd()
        txt_sm.draw(tape_x + 8, ty - 7, f"{tick:+4.2f}m", (170, 185, 205))
        tick += 0.25

    # Fill bar from 0.00m table reference to current Fused Altitude
    y_cur = alt_to_y(state['alt_m'])
    top_y, bot_y = min(y_zero, y_cur), max(y_zero, y_cur)
    bar_col = (0.0, 0.78, 0.98, 0.55) if state['alt_m'] >= -0.02 else (0.95, 0.4, 0.25, 0.55)
    draw_2d_rect(tape_x + tape_w - 26, top_y, 24, max(3.0, bot_y - top_y), bar_col)

    # Current altitude pointer arrow
    glColor4f(0.1, 0.95, 1.0, 1.0)
    glBegin(GL_TRIANGLES)
    glVertex2f(tape_x + tape_w, y_cur)
    glVertex2f(tape_x + tape_w + 12, y_cur - 7)
    glVertex2f(tape_x + tape_w + 12, y_cur + 7)
    glEnd()

    # --- 2B. Live Scrolling Altitude Waveform Graph (Fused Alt vs Raw Baro) ---
    gx, gy, gw, gh = tape_x + tape_w + 22, 88, panel_w - tape_w - 58, 290
    draw_2d_rect(gx, gy, gw, gh, (0.03, 0.04, 0.07, 0.95))
    draw_2d_rect_outline(gx, gy, gw, gh, (0.3, 0.4, 0.55, 0.8))

    # 0.00 m reference line across graph
    glLineWidth(1.2)
    glColor4f(0.3, 0.85, 0.45, 0.55)
    glBegin(GL_LINES)
    glVertex2f(gx, y_zero)
    glVertex2f(gx + gw, y_zero)
    glEnd()
    txt_sm.draw(gx + 8, gy + 8, "Cyan: Kalman Alt (m)   Orange: Raw Baro (m)", (170, 195, 220))
    txt_sm.draw(gx + 8, y_zero - 16, "0.00 m (Table Baseline)", (90, 210, 120))

    # Plot Raw Baro history (orange)
    if len(baro_history) > 1:
        glLineWidth(1.5)
        glColor4f(1.0, 0.55, 0.15, 0.75)
        glBegin(GL_LINE_STRIP)
        for i, val in enumerate(baro_history):
            px = gx + (i / max(1, baro_history.maxlen - 1)) * gw
            py = alt_to_y(val)
            glVertex2f(px, py)
        glEnd()

    # Plot Fused Kalman Altitude history (bright cyan)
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
    mx_y = 402
    txt_lg.draw(panel_x + 18, mx_y, f"QUAD-X MOTOR MIXER   (Base Throttle: {int(state['thr'])} us)", (100, 210, 255))

    motors = [
        ("M1  Front-Left (CW) ", state['m1']),
        ("M2  Front-Right(CCW)", state['m2']),
        ("M3  Rear-Right (CW) ", state['m3']),
        ("M4  Rear-Left  (CCW)", state['m4']),
    ]
    bar_y = mx_y + 34
    for label, pwm in motors:
        txt_sm.draw(panel_x + 18, bar_y + 4, f"{label}: {int(pwm):4d} us", (220, 230, 245))
        bx = panel_x + 215
        bw = panel_w - 235
        bh = 22
        draw_2d_rect(bx, bar_y, bw, bh, (0.03, 0.04, 0.07, 0.95))
        draw_2d_rect_outline(bx, bar_y, bw, bh, (0.3, 0.4, 0.55, 0.8))

        fill_ratio = max(0.0, min(1.0, (pwm - 1000.0) / 1000.0))
        if fill_ratio > 0.0:
            col = (0.15, 0.85, 0.55, 0.85) if not armed else (1.0, 0.50, 0.15, 0.90)
            draw_2d_rect(bx + 2, bar_y + 2, (bw - 4) * fill_ratio, bh - 4, col)
        bar_y += 34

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
    pygame.display.set_caption("Prora Flight Controller — 3D Attitude & Barometer Altimeter Station")

    font_sm = pygame.font.SysFont("Menlo,Consolas,Monospace", 13)
    font_lg = pygame.font.SysFont("Menlo,Consolas,Monospace", 16, bold=True)
    txt_sm = TextRenderer(font_sm)
    txt_lg = TextRenderer(font_lg)

    ser = open_serial()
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

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT or (event.type == KEYDOWN and event.key == K_ESCAPE):
                running = False
            elif event.type == KEYDOWN:
                if event.key == K_SPACE and ser:
                    ser.write(b'z')
                elif event.key == K_a and ser:
                    ser.write(b'a')
                elif event.key == K_d and ser:
                    ser.write(b'd')
                elif event.key == K_m and ser:
                    ser.write(b'm')
                elif event.key == K_UP and ser:
                    ser.write(b'+')
                elif event.key == K_DOWN and ser:
                    ser.write(b'-')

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

        # Render 3D Drone Viewport on the left 820px area, always centered at z=0.35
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
        # Keep the 3D quadcopter at a fixed center hover position so attitude rotations stay rock-solid
        glTranslatef(0.0, 0.0, 0.35)
        glRotatef(state['yaw'], 0.0, 0.0, 1.0)
        glRotatef(-state['pitch'], 1.0, 0.0, 0.0)
        glRotatef(state['roll'], 0.0, 1.0, 0.0)
        draw_f450_frame(armed=(int(state['armed']) == 1), rotor_phase=rotor_phase)
        glPopMatrix()

        # Restore full-window viewport for the 2D Altimeter Tape, Waveform Chart & Motor HUD
        glViewport(0, 0, WIN_W, WIN_H)
        render_instrument_hud(txt_sm, txt_lg, WIN_W, WIN_H, state, alt_history, baro_history)

        pygame.display.flip()
        clock.tick(60)

    if ser:
        ser.close()
    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()
