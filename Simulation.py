import sys
import math
import serial
import serial.tools.list_ports
import pygame
from pygame.locals import *
from OpenGL.GL import *
from OpenGL.GLU import *

# ================= Configuration =================
BAUD_RATE = 115200
DEFAULT_PORT = "/dev/cu.usbserial-0001"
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
        print("[CONTROLS] SPACE = Zero Yaw/Alt | A = Arm | D = Disarm | M = Mode (Stab/AltHold) | UP/DOWN = Throttle")
        return ser
    except serial.SerialException as e:
        print(f"[ERROR] Could not open {target_port}: {e}")
        print("Tip: Make sure the Arduino Serial Monitor is completely closed!")
        return None


def parse_telemetry(line):
    """
    Parses key:value CSV telemetry from Prora Flight Controller:
    Roll:0.00,Pitch:0.00,Yaw:0.00,Alt_m:0.00,Baro_m:0.00,V_z:0.00,Press_hPa:1003.80,
    Armed:0,Mode:0,Thr:1000,M1:1000,M2:1000,M3:1000,M4:1000,Hz:250
    """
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


def draw_f450_frame(motors_us=(1000, 1000, 1000, 1000), armed=False, rotor_phase=0.0):
    glLineWidth(4.0)

    # 1. Quadcopter X-Arms
    glBegin(GL_LINES)
    glColor3f(1.0, 0.2, 0.2)  # Front-Right (Red)
    glVertex3f(0.0, 0.0, 0.0)
    glVertex3f(0.42, 0.42, 0.0)

    glColor3f(1.0, 0.2, 0.2)  # Front-Left (Red)
    glVertex3f(0.0, 0.0, 0.0)
    glVertex3f(-0.42, 0.42, 0.0)

    glColor3f(0.85, 0.85, 0.85)  # Rear-Right (White)
    glVertex3f(0.0, 0.0, 0.0)
    glVertex3f(0.42, -0.42, 0.0)

    glColor3f(0.85, 0.85, 0.85)  # Rear-Left (White)
    glVertex3f(0.0, 0.0, 0.0)
    glVertex3f(-0.42, -0.42, 0.0)
    glEnd()

    # 2. Center Carbon Plate
    glLineWidth(2.0)
    glBegin(GL_LINE_LOOP)
    if armed:
        glColor3f(1.0, 0.35, 0.1)
    else:
        glColor3f(0.0, 0.8, 1.0)
    glVertex3f(0.13, 0.13, 0.02)
    glVertex3f(-0.13, 0.13, 0.02)
    glVertex3f(-0.13, -0.13, 0.02)
    glVertex3f(0.13, -0.13, 0.02)
    glEnd()

    # 3. Motor Rotors & Vertical Thrust Vectors (FL=M1, FR=M2, RR=M3, RL=M4)
    motor_coords = [
        (-0.42, 0.42, 0.0, motors_us[0]),   # M1: Front-Left
        (0.42, 0.42, 0.0, motors_us[1]),    # M2: Front-Right
        (0.42, -0.42, 0.0, motors_us[2]),   # M3: Rear-Right
        (-0.42, -0.42, 0.0, motors_us[3]),  # M4: Rear-Left
    ]
    for mx, my, mz, pwm in motor_coords:
        glPushMatrix()
        glTranslatef(mx, my, mz)

        # Color shifts from green to bright cyan/yellow with higher PWM
        norm_pwm = max(0.0, min(1.0, (pwm - 1000.0) / 1000.0))
        glColor3f(0.2 + 0.8 * norm_pwm, 0.95, 0.3)

        glLineWidth(2.0)
        glBegin(GL_LINE_LOOP)
        for i in range(24):
            theta = 2.0 * math.pi * i / 24
            glVertex3f(0.17 * math.cos(theta), 0.17 * math.sin(theta), 0.0)
        glEnd()

        # Spinning propeller blades when armed
        blade_angle = rotor_phase if armed else 0.0
        glBegin(GL_LINES)
        glVertex3f(0.16 * math.cos(blade_angle), 0.16 * math.sin(blade_angle), 0.01)
        glVertex3f(-0.16 * math.cos(blade_angle), -0.16 * math.sin(blade_angle), 0.01)
        glEnd()

        # Vertical thrust pillar proportional to motor PWM output
        if pwm > 1020:
            pillar_h = 0.05 + 0.45 * norm_pwm
            glLineWidth(5.0)
            glBegin(GL_LINES)
            glColor3f(0.1, 0.85, 1.0)
            glVertex3f(0.0, 0.0, 0.0)
            glVertex3f(0.0, 0.0, pillar_h)
            glEnd()

        glPopMatrix()

    # 4. Heading Indicator (Front Yellow Arrow)
    glLineWidth(3.5)
    glBegin(GL_LINES)
    glColor3f(1.0, 0.9, 0.0)
    glVertex3f(0.0, 0.13, 0.03)
    glVertex3f(0.0, 0.50, 0.03)
    glEnd()


def draw_ground_grid_and_altitude_scale(alt_m):
    glLineWidth(1.0)
    glColor3f(0.20, 0.20, 0.24)
    glBegin(GL_LINES)
    for i in range(-6, 7):
        glVertex3f(i * 0.4, -2.4, 0.0)
        glVertex3f(i * 0.4, 2.4, 0.0)
        glVertex3f(-2.4, i * 0.4, 0.0)
        glVertex3f(2.4, i * 0.4, 0.0)
    glEnd()

    # Vertical altitude reference pole on the left
    glLineWidth(2.0)
    glBegin(GL_LINES)
    glColor3f(0.35, 0.35, 0.45)
    glVertex3f(-1.2, 0.0, 0.0)
    glVertex3f(-1.2, 0.0, 1.8)
    glEnd()

    # Shadow / ground projection under the drone
    hover_z = max(0.05, min(1.75, 0.35 + alt_m * 0.45))
    glLineWidth(1.5)
    glBegin(GL_LINES)
    glColor3f(0.0, 0.6, 0.7)
    glVertex3f(0.0, 0.0, 0.0)
    glVertex3f(0.0, 0.0, hover_z)
    glEnd()


def draw_hud_overlay(font, width, height, state):
    """Renders a 2D telemetry & motor mixer HUD overlay on top of the OpenGL scene."""
    glMatrixMode(GL_PROJECTION)
    glPushMatrix()
    glLoadIdentity()
    glOrtho(0, width, height, 0, -1, 1)
    glMatrixMode(GL_MODELVIEW)
    glPushMatrix()
    glLoadIdentity()
    glDisable(GL_DEPTH_TEST)

    mode_str = "ALT-HOLD" if int(state['mode']) == 1 else "STABILIZE"
    arm_str = "ARMED" if int(state['armed']) == 1 else "DISARMED"

    lines = [
        f"STATUS: {arm_str} | MODE: {mode_str} | LOOP: {state['hz']:.0f} Hz",
        f"ATTITUDE  Roll: {state['roll']:+6.2f} deg | Pitch: {state['pitch']:+6.2f} deg | Yaw: {state['yaw']:+6.2f} deg",
        f"BARO/ALT  Alt: {state['alt_m']:+5.2f} m | Baro: {state['baro_m']:+5.2f} m | Vz: {state['vz']:+5.2f} m/s | P: {state['press_hpa']:.2f} hPa",
        f"MOTORS    Thr: {int(state['thr'])} us | M1(FL): {int(state['m1'])} | M2(FR): {int(state['m2'])} | M3(RR): {int(state['m3'])} | M4(RL): {int(state['m4'])}",
        "KEYS      [SPACE] Zero Yaw & Alt | [A] Arm | [D] Disarm | [M] Toggle Mode | [UP/DOWN] Throttle +/-25us"
    ]

    glEnable(GL_BLEND)
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)

    y_offset = 12
    for idx, text in enumerate(lines):
        color = (255, 110, 80) if (idx == 0 and int(state['armed']) == 1) else (220, 240, 255)
        surf = font.render(text, True, color, (18, 20, 28))
        tex_data = pygame.image.tostring(surf, "RGBA", True)
        w, h = surf.get_size()
        glRasterPos2i(14, y_offset + h)
        glDrawPixels(w, h, GL_RGBA, GL_UNSIGNED_BYTE, tex_data)
        y_offset += h + 6

    glDisable(GL_BLEND)
    glEnable(GL_DEPTH_TEST)
    glMatrixMode(GL_PROJECTION)
    glPopMatrix()
    glMatrixMode(GL_MODELVIEW)
    glPopMatrix()


def main():
    pygame.init()
    pygame.font.init()
    display = (1100, 780)
    pygame.display.set_mode(display, DOUBLEBUF | OPENGL)
    pygame.display.set_caption("Prora Flight Controller — 3D Attitude, Altitude & Motor Mixer Visualizer")
    hud_font = pygame.font.SysFont("Menlo,Consolas,Monospace", 14)

    glMatrixMode(GL_PROJECTION)
    gluPerspective(45, (display[0] / display[1]), 0.1, 50.0)
    glMatrixMode(GL_MODELVIEW)
    glEnable(GL_DEPTH_TEST)

    ser = open_serial()
    clock = pygame.time.Clock()

    state = {
        'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
        'alt_m': 0.0, 'baro_m': 0.0, 'vz': 0.0, 'press_hpa': 1013.25,
        'armed': 0, 'mode': 0, 'thr': 1000,
        'm1': 1000, 'm2': 1000, 'm3': 1000, 'm4': 1000, 'hz': 250.0
    }
    rotor_phase = 0.0
    frame_count = 0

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

        # Drain serial buffer so we always render the newest telemetry packet with zero lag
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

        if int(state['armed']) == 1:
            rotor_phase += 0.45

        frame_count += 1
        if frame_count % 6 == 0:
            pygame.display.set_caption(
                f"Prora FC | {'ARMED' if int(state['armed']) else 'DISARMED'} | "
                f"Roll: {state['roll']:+5.1f}° Pitch: {state['pitch']:+5.1f}° Yaw: {state['yaw']:+5.1f}° | "
                f"Alt: {state['alt_m']:+4.2f}m ({state['press_hpa']:.1f} hPa)"
            )

        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glLoadIdentity()

        gluLookAt(0.0, -2.1, 1.25,
                  0.0, 0.0, 0.40,
                  0.0, 0.0, 1.0)

        draw_ground_grid_and_altitude_scale(state['alt_m'])

        glPushMatrix()

        # Dynamic hover height driven by fused Barometer + Accelerometer Kalman altitude
        hover_z = max(0.05, min(1.75, 0.35 + state['alt_m'] * 0.45))
        glTranslatef(0.0, 0.0, hover_z)

        # Intrinsic Z-X-Y Euler rotation sequence (Yaw -> Pitch -> Roll)
        glRotatef(state['yaw'], 0.0, 0.0, 1.0)
        glRotatef(-state['pitch'], 1.0, 0.0, 0.0)
        glRotatef(state['roll'], 0.0, 1.0, 0.0)

        draw_f450_frame(
            motors_us=(state['m1'], state['m2'], state['m3'], state['m4']),
            armed=(int(state['armed']) == 1),
            rotor_phase=rotor_phase
        )
        glPopMatrix()

        draw_hud_overlay(hud_font, display[0], display[1], state)

        pygame.display.flip()
        clock.tick(60)

    if ser:
        ser.close()
    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()
