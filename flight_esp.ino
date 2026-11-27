#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>

// ============================================================================
// Prora Flight Controller Firmware (ESP32 Dual-Core FreeRTOS @ 250 Hz)
// ============================================================================
// Core 0 (Priority 2, 250 Hz Deterministic Loop):
//   - I2C IMU (MPU6050/MPU6500 @ 0x69/0x68) 250 Hz readout
//   - I2C Barometer (BME280 @ 0x77/0x76) 50 Hz readout
//   - 1D Attitude Kalman Filters (Roll & Pitch) + Tilt-Compensated Earth Yaw
//   - 2-State Kinematic Altitude & Vertical Velocity (Alt_m, V_z) Kalman Filter
//   - Cascaded Attitude / Rate / Altitude-Hold PID Controller
//   - Quadcopter X-Frame Motor Mixer + 250 Hz ESC Hardware PWM Output
//   - Safety Interlocks (Tilt cutoff > 60 deg, Calibration lock, Disarm clamp)
//
// Core 1 (Telemetry & Command Interface):
//   - Non-blocking Serial Telemetry Stream (115200 baud)
//   - Interactive Serial Command Parser ('z' zero, 'a' arm, 'd' disarm,
//     'm' flight mode toggle, 't' throttle step, 'c' control packet)
// ============================================================================

// --- Hardware Pin & I2C Definitions ---
#define IMU_ADDR         0x69
#define IMU_ADDR_ALT     0x68
#define REG_PWR_MGMT_1   0x6B
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT   0x3B

#define I2C_SDA          21
#define I2C_SCL          22
#define LED_STATUS_PIN   2

// Quad-X Motor ESC PWM Output Pins (ESP32 safe output GPIOs)
#define MOTOR_FL_PIN     25  // Front-Left  (CW)
#define MOTOR_FR_PIN     26  // Front-Right (CCW)
#define MOTOR_RR_PIN     27  // Rear-Right  (CW)
#define MOTOR_RL_PIN     32  // Rear-Left   (CCW)

#define ESC_PWM_FREQ_HZ  250 // 250 Hz standard fast ESC update rate (4000 us period)
#define ESC_PWM_RES_BITS 14  // 14-bit timer resolution (16384 ticks per 4000 us)

#define PWM_DISARM_US    1000
#define PWM_IDLE_US      1100
#define PWM_MIN_FLY_US   1120
#define PWM_MAX_US       1950

// Safety limits
#define MAX_TILT_CUTOFF_DEG 60.0f
#define MAX_ANGLE_CMD_DEG   30.0f
#define MAX_YAW_RATE_DPS    120.0f

// Flight Modes
enum FlightMode : uint8_t {
  MODE_STABILIZE = 0, // Cascaded Angle + Rate stabilization
  MODE_ALT_HOLD  = 1  // Cascaded Angle + Rate + Barometer/IMU Altitude Hold
};

uint8_t activeImuAddr = IMU_ADDR;
Adafruit_BME280 bme;
bool baroAvailable = false;

// --- Calibrated Sensor Parameters ---
float accOffsetX = 0.0f, accOffsetY = 0.0f, accOffsetZ = 0.0f;
float accScale   = 16384.0f;
float gyrOffsetX = 0.0f, gyrOffsetY = 0.0f, gyrOffsetZ = 0.0f;
float groundPressure_hPa = 1013.25f;

// --- Filtered Sensor States ---
float az_lpf = 0.0f;
float baro_lpf = 0.0f;
float baroWindow[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
int baroWinIdx = 0;

// ==========================================
// 1. 1D Angle Kalman Filter (Roll & Pitch)
// ==========================================
struct KalmanAngle {
  float angle = 0.0f;
  float bias  = 0.0f;
  float P[2][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}};

  float Q_angle   = 0.001f;
  float Q_bias    = 0.003f;
  float R_measure = 0.03f;

  void reset() {
    angle = 0.0f;
    bias  = 0.0f;
    P[0][0] = 0.0f; P[0][1] = 0.0f;
    P[1][0] = 0.0f; P[1][1] = 0.0f;
  }

  float update(float newAngle, float newRate, float dt) {
    float rate = newRate - bias;
    angle += dt * rate;

    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;

    float S  = P[0][0] + R_measure;
    float K0 = P[0][0] / S;
    float K1 = P[1][0] / S;

    float y = newAngle - angle;
    angle += K0 * y;
    bias  += K1 * y;

    float P00_temp = P[0][0];
    float P01_temp = P[0][1];

    P[0][0] -= K0 * P00_temp;
    P[0][1] -= K0 * P01_temp;
    P[1][0] -= K1 * P00_temp;
    P[1][1] -= K1 * P01_temp;

    return angle;
  }
};

KalmanAngle kfRoll;
KalmanAngle kfPitch;
float kfYaw = 0.0f;

// ==========================================
// 2. Non-Oscillating Altitude Kalman Filter
// ==========================================
struct KalmanAltitude {
  float z = 0.0f;    // Relative Altitude (m)
  float v = 0.0f;    // Vertical Velocity (m/s)
  float P[2][2] = {{0.1f, 0.0f}, {0.0f, 0.1f}};

  float Q_accel = 0.08f;
  float R_baro  = 0.04f;

  void reset() {
    z = 0.0f;
    v = 0.0f;
    P[0][0] = 0.1f; P[0][1] = 0.0f;
    P[1][0] = 0.0f; P[1][1] = 0.1f;
  }

  void predict(float accel_z, float dt) {
    z += v * dt + 0.5f * accel_z * dt * dt;
    v += accel_z * dt;

    float dt2 = dt * dt;
    float dt3 = dt2 * dt;
    float dt4 = dt3 * dt;

    float Q00 = 0.25f * dt4 * Q_accel;
    float Q01 = 0.5f  * dt3 * Q_accel;
    float Q11 = dt2   * Q_accel;

    float P00 = P[0][0] + dt * (P[1][0] + P[0][1]) + dt2 * P[1][1] + Q00;
    float P01 = P[0][1] + dt * P[1][1] + Q01;
    float P10 = P[1][0] + dt * P[1][1] + Q01;
    float P11 = P[1][1] + Q11;

    P[0][0] = P00; P[0][1] = P01;
    P[1][0] = P10; P[1][1] = P11;
  }

  void update(float z_baro) {
    float y = z_baro - z;
    float S = P[0][0] + R_baro;

    float K0 = P[0][0] / S;
    float K1 = P[1][0] / S;

    z += K0 * y;
    v += K1 * y;

    float P00_temp = P[0][0];
    float P01_temp = P[0][1];

    P[0][0] -= K0 * P00_temp;
    P[0][1] -= K0 * P01_temp;
    P[1][0] -= K1 * P00_temp;
    P[1][1] -= K1 * P01_temp;
  }
};

KalmanAltitude kfAlt;

// ==========================================
// 3. PID Controller with D-term LPF & Anti-Windup
// ==========================================
struct PIDController {
  float kp;
  float ki;
  float kd;
  float integralLimit;
  float outputLimit;

  float integral = 0.0f;
  float prevMeasurement = 0.0f;
  float dFiltered = 0.0f;

  void reset() {
    integral = 0.0f;
    prevMeasurement = 0.0f;
    dFiltered = 0.0f;
  }

  // Derivative-on-measurement avoids derivative kick on setpoint changes
  float compute(float setpoint, float measurement, float dt) {
    float error = setpoint - measurement;

    integral += error * dt;
    if (integral > integralLimit)  integral = integralLimit;
    if (integral < -integralLimit) integral = -integralLimit;

    float dMeas = (dt > 0.0001f) ? -(measurement - prevMeasurement) / dt : 0.0f;
    prevMeasurement = measurement;

    // Low-pass filter on derivative to suppress high-frequency frame vibration
    dFiltered = 0.75f * dFiltered + 0.25f * dMeas;

    float out = (kp * error) + (ki * integral) + (kd * dFiltered);
    if (out > outputLimit)  out = outputLimit;
    if (out < -outputLimit) out = -outputLimit;
    return out;
  }
};

// Outer loop: Angle error (deg) -> Target angular rate (deg/s)
float angleRollKp  = 4.2f;
float anglePitchKp = 4.2f;

// Inner loop: Angular rate error (deg/s) -> Motor PWM differential (us)
PIDController pidRateRoll  = {1.35f, 0.80f, 0.035f, 120.0f, 350.0f};
PIDController pidRatePitch = {1.35f, 0.80f, 0.035f, 120.0f, 350.0f};
PIDController pidRateYaw   = {2.20f, 0.90f, 0.000f, 100.0f, 250.0f};

// Altitude Hold loop: Altitude error (m) & Vertical velocity (m/s) -> Throttle offset (us)
PIDController pidAltHold   = {140.0f, 35.0f, 95.0f, 120.0f, 250.0f};

// --- Helper: 5-Sample Median Filter to Reject Barometer Spikes ---
float median5(float *arr) {
  float tmp[5];
  for (int i = 0; i < 5; i++) tmp[i] = arr[i];
  for (int i = 0; i < 4; i++) {
    for (int j = i + 1; j < 5; j++) {
      if (tmp[j] < tmp[i]) {
        float t = tmp[i]; tmp[i] = tmp[j]; tmp[j] = t;
      }
    }
  }
  return tmp[2];
}

float readRelativeBaroMeters(float pressure_hPa) {
  if (pressure_hPa <= 300.0f || isnan(pressure_hPa)) return baro_lpf;
  return 44330.0f * (1.0f - pow(pressure_hPa / groundPressure_hPa, 0.190295f));
}

// Convert pulse width in microseconds (1000..2000 us) to 14-bit LEDC duty ticks at 250 Hz
uint32_t usToDuty(int us) {
  int clamped = constrain(us, PWM_DISARM_US, PWM_MAX_US);
  // Period at 250 Hz is 4000 us; 14-bit max duty is 16384
  return (uint32_t)((clamped * 16384UL) / 4000UL);
}

void writeMotorsPWM(int mFL, int mFR, int mRR, int mRL) {
  ledcWrite(MOTOR_FL_PIN, usToDuty(mFL));
  ledcWrite(MOTOR_FR_PIN, usToDuty(mFR));
  ledcWrite(MOTOR_RR_PIN, usToDuty(mRR));
  ledcWrite(MOTOR_RL_PIN, usToDuty(mRL));
}

// --- FreeRTOS Threading & Cross-Core Synchronization ---
TaskHandle_t FlightTaskHandle = NULL;
SemaphoreHandle_t stateMutex = NULL;

// Shared state between Core 0 (Flight Loop) and Core 1 (Telemetry & Commands)
struct DroneState {
  // Attitude & Rates
  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;
  float gx = 0.0f;
  float gy = 0.0f;
  float gz = 0.0f;

  // Altitude & Barometer
  float alt_m = 0.0f;
  float baro_m = 0.0f;
  float vz = 0.0f;
  float pressure_hPa = 0.0f;
  float temp_c = 0.0f;

  // Flight Controller Status & Setpoints
  bool armed = false;
  FlightMode mode = MODE_STABILIZE;
  int baseThrottleUs = PWM_DISARM_US;
  float targetRollDeg = 0.0f;
  float targetPitchDeg = 0.0f;
  float targetYawRateDps = 0.0f;
  float targetAltMeters = 0.0f;

  // Motor Mixer Outputs (1000 - 2000 us)
  int motorFL = PWM_DISARM_US;
  int motorFR = PWM_DISARM_US;
  int motorRR = PWM_DISARM_US;
  int motorRL = PWM_DISARM_US;

  // Diagnostics
  float loopHz = 250.0f;
} sharedState;

volatile bool zeroSensorsRequest = false;
unsigned long prevMicros = 0;

void calibrateSensors() {
  if (baroAvailable) {
    Serial.println("\n[CALIBRATION] Warming up BME280 (2 seconds)... Keep ESP32 flat and still.");
    for (int i = 0; i < 100; i++) {
      bme.readPressure();
      delay(20);
    }
  } else {
    Serial.println("\n[CALIBRATION] Keep ESP32 flat and completely still...");
    delay(1000);
  }

  Serial.println("[CALIBRATION] Sampling IMU & Barometer baseline...");
  const int samples = 800;
  double aX = 0, aY = 0, aZ = 0;
  double gX = 0, gY = 0, gZ = 0;

  for (int i = 0; i < samples; i++) {
    Wire.beginTransmission(activeImuAddr);
    Wire.write(REG_ACCEL_XOUT);
    Wire.endTransmission(false);
    Wire.requestFrom(activeImuAddr, (uint8_t)14);

    if (Wire.available() >= 14) {
      aX += (int16_t)((Wire.read() << 8) | Wire.read());
      aY += (int16_t)((Wire.read() << 8) | Wire.read());
      aZ += (int16_t)((Wire.read() << 8) | Wire.read());
      Wire.read(); Wire.read();
      gX += (int16_t)((Wire.read() << 8) | Wire.read());
      gY += (int16_t)((Wire.read() << 8) | Wire.read());
      gZ += (int16_t)((Wire.read() << 8) | Wire.read());
    }
    delay(2);
  }

  accOffsetX = (float)(aX / samples);
  accOffsetY = (float)(aY / samples);
  accScale   = (float)(aZ / samples);
  if (accScale < 12000.0f || accScale > 20000.0f) accScale = 16384.0f;
  accOffsetZ = accScale - 16384.0f;

  gyrOffsetX = (float)(gX / samples);
  gyrOffsetY = (float)(gY / samples);
  gyrOffsetZ = (float)(gZ / samples);

  if (baroAvailable) {
    double pSum = 0.0;
    int valid = 0;
    for (int i = 0; i < 100; i++) {
      float p = bme.readPressure() / 100.0f;
      if (p > 300.0f && p < 1200.0f) {
        pSum += p;
        valid++;
      }
      delay(10);
    }
    if (valid > 0) groundPressure_hPa = (float)(pSum / valid);
    Serial.printf("[CALIBRATION] Ready! FreeRTOS Flight Task Active (250 Hz). Ground Pressure: %.2f hPa\n",
                  groundPressure_hPa);
  } else {
    Serial.println("[CALIBRATION] Ready! FreeRTOS Flight Task Active (Barometer offline).");
  }

  for (int i = 0; i < 5; i++) baroWindow[i] = 0.0f;
  baro_lpf = 0.0f;
  az_lpf   = 0.0f;
  kfRoll.reset();
  kfPitch.reset();
  kfAlt.reset();
  kfYaw = 0.0f;

  sharedState.pressure_hPa = groundPressure_hPa;
}

// ==========================================
// Core 0: Deterministic Flight Control Task (250 Hz)
// ==========================================
void FlightControl_Task(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(4); // 4ms = 250 Hz
  unsigned long taskPrevMicros = micros();

  int baroCounter = 0;
  int stillCounter = 0;
  float lastPressure_hPa = groundPressure_hPa;
  float lastTemp_c = 25.0f;
  float smoothedHz = 250.0f;

  for (;;) {
    vTaskDelayUntil(&xLastWakeTime, xFrequency);

    // Handle Yaw & Ground-Altitude Zeroing requested from Core 1 ('z')
    if (zeroSensorsRequest) {
      if (baroAvailable) {
        float p = bme.readPressure() / 100.0f;
        if (p > 300.0f && p < 1200.0f) {
          groundPressure_hPa = p;
          lastPressure_hPa = p;
        }
      }
      for (int i = 0; i < 5; i++) baroWindow[i] = 0.0f;
      baro_lpf = 0.0f;
      kfAlt.reset();
      kfYaw = 0.0f;
      zeroSensorsRequest = false;
      xLastWakeTime = xTaskGetTickCount();
      taskPrevMicros = micros();
      continue;
    }

    unsigned long currentMicros = micros();
    float dt = (currentMicros - taskPrevMicros) / 1000000.0f;
    taskPrevMicros = currentMicros;
    if (dt <= 0.0005f || dt > 0.05f) dt = 0.004f;

    float instHz = 1.0f / dt;
    if (instHz > 50.0f && instHz < 500.0f) {
      smoothedHz = 0.96f * smoothedHz + 0.04f * instHz;
    }

    // 1. Read IMU via 400 kHz I2C
    Wire.beginTransmission(activeImuAddr);
    Wire.write(REG_ACCEL_XOUT);
    Wire.endTransmission(false);
    Wire.requestFrom(activeImuAddr, (uint8_t)14);

    if (Wire.available() >= 14) {
      int16_t rawAX = (Wire.read() << 8) | Wire.read();
      int16_t rawAY = (Wire.read() << 8) | Wire.read();
      int16_t rawAZ = (Wire.read() << 8) | Wire.read();
      Wire.read(); Wire.read();
      int16_t rawGX = (Wire.read() << 8) | Wire.read();
      int16_t rawGY = (Wire.read() << 8) | Wire.read();
      int16_t rawGZ = (Wire.read() << 8) | Wire.read();

      float ax = (rawAX - accOffsetX) / accScale;
      float ay = (rawAY - accOffsetY) / accScale;
      float az = (float)rawAZ / accScale;

      float gx = (rawGX - gyrOffsetX) / 131.0f;
      float gy = (rawGY - gyrOffsetY) / 131.0f;
      float gz = (rawGZ - gyrOffsetZ) / 131.0f;

      // 2. Attitude Estimation (Kalman Roll/Pitch + Tilt-Compensated Earth Yaw)
      float rollAcc  = atan2(ay, az) * 180.0f / PI;
      float pitchAcc = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / PI;

      float rollEst  = kfRoll.update(rollAcc, gx, dt);
      float pitchEst = kfPitch.update(pitchAcc, gy, dt);

      float rollRad  = rollEst * PI / 180.0f;
      float pitchRad = pitchEst * PI / 180.0f;
      float cosPitch = cos(pitchRad);

      if (fabs(cosPitch) > 0.15f) {
        float yawRateEarth = (gy * sin(rollRad) + gz * cos(rollRad)) / cosPitch;
        if (fabs(yawRateEarth) > 0.20f) {
          kfYaw += yawRateEarth * dt;
        }
      }

      if (kfYaw > 180.0f)  kfYaw -= 360.0f;
      if (kfYaw < -180.0f) kfYaw += 360.0f;

      // 3. Tilt-Compensated Vertical Linear Acceleration in Earth Frame
      float az_world = (-sin(pitchRad) * ax +
                         sin(rollRad) * cos(pitchRad) * ay +
                         cos(rollRad) * cos(pitchRad) * az - 1.0f) * 9.80665f;

      az_lpf = 0.85f * az_lpf + 0.15f * az_world;

      float gyroMag = fabs(gx) + fabs(gy) + fabs(gz);
      if (fabs(az_lpf) < 0.22f && gyroMag < 3.0f) {
        stillCounter++;
      } else {
        stillCounter = 0;
      }
      bool isStill = (stillCounter > 20);

      float az_input = az_lpf;
      if (isStill || fabs(az_input) < 0.22f) {
        az_input = 0.0f;
        kfAlt.v *= 0.70f;
        if (fabs(kfAlt.v) < 0.02f) kfAlt.v = 0.0f;
      }

      // 4. Altitude Kalman Prediction (250 Hz)
      kfAlt.predict(az_input, dt);

      // 5. Barometer Update (50 Hz)
      if (baroAvailable) {
        baroCounter++;
        if (baroCounter >= 5) {
          baroCounter = 0;
          float p_hPa = bme.readPressure() / 100.0f;
          if (p_hPa > 300.0f && p_hPa < 1200.0f) {
            lastPressure_hPa = p_hPa;
            float rawAlt = readRelativeBaroMeters(p_hPa);

            baroWindow[baroWinIdx] = rawAlt;
            baroWinIdx = (baroWinIdx + 1) % 5;
            float medAlt = median5(baroWindow);

            baro_lpf = 0.75f * baro_lpf + 0.25f * medAlt;

            // Table Zero-Hold when flat, motionless, and near 0 m
            bool onTableSurface = (isStill && fabs(rollEst) < 1.2f && fabs(pitchEst) < 1.2f && fabs(baro_lpf) < 0.12f);
            if (onTableSurface) {
              groundPressure_hPa = 0.98f * groundPressure_hPa + 0.02f * p_hPa;
              baro_lpf = 0.0f;
            }

            kfAlt.update(baro_lpf);
          }
        }
      }

      float displayAlt = (fabs(kfAlt.z) < 0.05f && isStill) ? 0.00f : kfAlt.z;

      // 6. Read Command Setpoints & Armed Status
      bool isArmed = false;
      FlightMode currentMode = MODE_STABILIZE;
      int baseThr = PWM_DISARM_US;
      float cmdRollDeg = 0.0f, cmdPitchDeg = 0.0f, cmdYawRateDps = 0.0f, cmdAltM = 0.0f;

      if (xSemaphoreTake(stateMutex, 0) == pdTRUE) {
        isArmed       = sharedState.armed;
        currentMode   = sharedState.mode;
        baseThr       = sharedState.baseThrottleUs;
        cmdRollDeg    = sharedState.targetRollDeg;
        cmdPitchDeg   = sharedState.targetPitchDeg;
        cmdYawRateDps = sharedState.targetYawRateDps;
        cmdAltM       = sharedState.targetAltMeters;
        xSemaphoreGive(stateMutex);
      }

      // Safety Tilt Interlock: automatically disarm if tilt exceeds 60 degrees
      if (isArmed && (fabs(rollEst) > MAX_TILT_CUTOFF_DEG || fabs(pitchEst) > MAX_TILT_CUTOFF_DEG)) {
        isArmed = false;
        digitalWrite(LED_STATUS_PIN, LOW);
      }

      int mFL = PWM_DISARM_US;
      int mFR = PWM_DISARM_US;
      int mRR = PWM_DISARM_US;
      int mRL = PWM_DISARM_US;

      // 7. Cascaded PID Control & Quad-X Motor Mixing
      if (isArmed) {
        // Effective throttle (with optional Altitude Hold PID correction)
        int effectiveThrottle = baseThr;
        if (currentMode == MODE_ALT_HOLD && baroAvailable) {
          float altError = cmdAltM - displayAlt;
          // Combine position error and vertical velocity damping
          float altAdjust = (pidAltHold.kp * altError) - (pidAltHold.kd * kfAlt.v);
          altAdjust = constrain(altAdjust, -200.0f, 200.0f);
          effectiveThrottle = constrain(baseThr + (int)altAdjust, PWM_IDLE_US, 1800);
        }

        if (effectiveThrottle > PWM_MIN_FLY_US) {
          // Outer Loop: Angle Error -> Desired Angular Rate (deg/s)
          float desiredRollRate  = constrain((cmdRollDeg  - rollEst)  * angleRollKp,  -250.0f, 250.0f);
          float desiredPitchRate = constrain((cmdPitchDeg - pitchEst) * anglePitchKp, -250.0f, 250.0f);

          // Inner Loop: Gyro Rate PID -> Motor PWM Differential
          float rollOut  = pidRateRoll.compute(desiredRollRate,   gx, dt);
          float pitchOut = pidRatePitch.compute(desiredPitchRate, gy, dt);
          float yawOut   = pidRateYaw.compute(cmdYawRateDps,      gz, dt);

          // Standard Quadcopter X-Configuration Mixer:
          // Front-Left (CW):   Throttle + Pitch + Roll - Yaw
          // Front-Right (CCW): Throttle + Pitch - Roll + Yaw
          // Rear-Right (CW):   Throttle - Pitch - Roll - Yaw
          // Rear-Left (CCW):   Throttle - Pitch + Roll + Yaw
          mFL = constrain((int)(effectiveThrottle + pitchOut + rollOut - yawOut), PWM_IDLE_US, PWM_MAX_US);
          mFR = constrain((int)(effectiveThrottle + pitchOut - rollOut + yawOut), PWM_IDLE_US, PWM_MAX_US);
          mRR = constrain((int)(effectiveThrottle - pitchOut - rollOut - yawOut), PWM_IDLE_US, PWM_MAX_US);
          mRL = constrain((int)(effectiveThrottle - pitchOut + rollOut + yawOut), PWM_IDLE_US, PWM_MAX_US);
        } else {
          // Armed at idle throttle: spin motors at idle, keep PID integrals zeroed
          pidRateRoll.reset();
          pidRatePitch.reset();
          pidRateYaw.reset();
          pidAltHold.reset();
          mFL = mFR = mRR = mRL = PWM_IDLE_US;
        }
      } else {
        // Disarmed: lock all motors at 1000 us and reset PID integrators
        pidRateRoll.reset();
        pidRatePitch.reset();
        pidRateYaw.reset();
        pidAltHold.reset();
        mFL = mFR = mRR = mRL = PWM_DISARM_US;
      }

      // Drive hardware PWM outputs
      writeMotorsPWM(mFL, mFR, mRR, mRL);

      // 8. Publish Telemetry State to Core 1
      if (xSemaphoreTake(stateMutex, 0) == pdTRUE) {
        sharedState.roll         = rollEst;
        sharedState.pitch        = pitchEst;
        sharedState.yaw          = kfYaw;
        sharedState.gx           = gx;
        sharedState.gy           = gy;
        sharedState.gz           = gz;
        sharedState.alt_m        = displayAlt;
        sharedState.baro_m       = baro_lpf;
        sharedState.vz           = kfAlt.v;
        sharedState.pressure_hPa = lastPressure_hPa;
        sharedState.temp_c       = lastTemp_c;
        sharedState.armed        = isArmed;
        sharedState.motorFL      = mFL;
        sharedState.motorFR      = mFR;
        sharedState.motorRR      = mRR;
        sharedState.motorRL      = mRL;
        sharedState.loopHz       = smoothedHz;
        xSemaphoreGive(stateMutex);
      }
    }
  }
}

void scanI2CBus() {
  Serial.println("\n=========================================");
  Serial.println("   Prora Flight Controller - I2C Scan    ");
  Serial.println("=========================================");
  int count = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("[I2C] Found device at 0x%02X", addr);
      if (addr == 0x68 || addr == 0x69) Serial.print(" (MPU6050/MPU6500/ICM IMU)");
      if (addr == 0x76 || addr == 0x77) Serial.print(" (BME280/BMP280 Barometer)");
      Serial.println();
      count++;
    }
  }
  Serial.printf("[I2C] Scan complete: %d device(s) detected.\n", count);
}

void configureIMUHardwareFilter(uint8_t addr) {
  // Wake IMU
  Wire.beginTransmission(addr);
  Wire.write(REG_PWR_MGMT_1);
  Wire.write(0x00);
  Wire.endTransmission();

  // Enable Digital Low Pass Filter (DLPF_CFG = 3 -> ~44 Hz bandwidth) to reject motor vibration
  Wire.beginTransmission(addr);
  Wire.write(REG_CONFIG);
  Wire.write(0x03);
  Wire.endTransmission();

  // Gyroscope full-scale range: +/- 250 deg/s (131 LSB/deg/s)
  Wire.beginTransmission(addr);
  Wire.write(REG_GYRO_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();

  // Accelerometer full-scale range: +/- 2g (16384 LSB/g)
  Wire.beginTransmission(addr);
  Wire.write(REG_ACCEL_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();
}

void setupMotorPWM() {
  ledcAttach(MOTOR_FL_PIN, ESC_PWM_FREQ_HZ, ESC_PWM_RES_BITS);
  ledcAttach(MOTOR_FR_PIN, ESC_PWM_FREQ_HZ, ESC_PWM_RES_BITS);
  ledcAttach(MOTOR_RR_PIN, ESC_PWM_FREQ_HZ, ESC_PWM_RES_BITS);
  ledcAttach(MOTOR_RL_PIN, ESC_PWM_FREQ_HZ, ESC_PWM_RES_BITS);
  writeMotorsPWM(PWM_DISARM_US, PWM_DISARM_US, PWM_DISARM_US, PWM_DISARM_US);
}

void setup() {
  pinMode(LED_STATUS_PIN, OUTPUT);
  digitalWrite(LED_STATUS_PIN, LOW);

  Serial.begin(115200);
  delay(500);

  setupMotorPWM();

  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  Wire.setTimeOut(50);

  scanI2CBus();

  // Detect IMU address (0x69 or 0x68)
  Wire.beginTransmission(IMU_ADDR);
  if (Wire.endTransmission() == 0) {
    activeImuAddr = IMU_ADDR;
  } else {
    activeImuAddr = IMU_ADDR_ALT;
  }

  configureIMUHardwareFilter(activeImuAddr);
  Serial.printf("[IMU] Initialized at 0x%02X (DLPF 44Hz, +/-250dps, +/-2g)\n", activeImuAddr);

  // Detect BME280 Barometer (0x76 or 0x77)
  if (bme.begin(0x76, &Wire)) {
    baroAvailable = true;
    Serial.println("[BARO] BME280 initialized at 0x76");
  } else if (bme.begin(0x77, &Wire)) {
    baroAvailable = true;
    Serial.println("[BARO] BME280 initialized at 0x77");
  } else {
    baroAvailable = false;
    Serial.println("[WARN] BME280 not detected on 0x76/0x77!");
  }

  if (baroAvailable) {
    bme.setSampling(Adafruit_BME280::MODE_NORMAL,
                    Adafruit_BME280::SAMPLING_X1,   // Fast temp
                    Adafruit_BME280::SAMPLING_X8,   // High accuracy pressure
                    Adafruit_BME280::SAMPLING_NONE, // No humidity needed
                    Adafruit_BME280::FILTER_X4,     // Fast IIR filter
                    Adafruit_BME280::STANDBY_MS_0_5);
  }

  calibrateSensors();
  prevMicros = micros();

  stateMutex = xSemaphoreCreateMutex();

  xTaskCreatePinnedToCore(
    FlightControl_Task,
    "Flight_Task",
    6144,
    NULL,
    2,
    &FlightTaskHandle,
    0
  );
}

// ==========================================
// Core 1: Serial Command Parser & Telemetry
// ==========================================
void processSerialCommand(char c) {
  if (c == 'z' || c == 'Z') {
    zeroSensorsRequest = true;
    return;
  }

  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    if (c == 'a' || c == 'A') {
      // Arm only when drone is relatively level (< 15 deg)
      if (fabs(sharedState.roll) < 15.0f && fabs(sharedState.pitch) < 15.0f) {
        sharedState.armed = true;
        sharedState.baseThrottleUs = PWM_IDLE_US;
        sharedState.targetAltMeters = sharedState.alt_m;
        digitalWrite(LED_STATUS_PIN, HIGH);
      }
    } else if (c == 'd' || c == 'D') {
      sharedState.armed = false;
      sharedState.baseThrottleUs = PWM_DISARM_US;
      digitalWrite(LED_STATUS_PIN, LOW);
    } else if (c == 'm' || c == 'M') {
      if (sharedState.mode == MODE_STABILIZE) {
        sharedState.mode = MODE_ALT_HOLD;
        sharedState.targetAltMeters = sharedState.alt_m;
      } else {
        sharedState.mode = MODE_STABILIZE;
      }
    } else if (c == '+' || c == '=') {
      if (sharedState.armed) {
        sharedState.baseThrottleUs = constrain(sharedState.baseThrottleUs + 25, PWM_IDLE_US, 1750);
      }
    } else if (c == '-' || c == '_') {
      if (sharedState.armed) {
        sharedState.baseThrottleUs = constrain(sharedState.baseThrottleUs - 25, PWM_IDLE_US, 1750);
      }
    }
    xSemaphoreGive(stateMutex);
  }
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    processSerialCommand(c);
  }

  DroneState local;
  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
    local = sharedState;
    xSemaphoreGive(stateMutex);
  }

  // Stream telemetry in key:value format compatible with Simulation.py
  Serial.printf(
    "Roll:%.2f,Pitch:%.2f,Yaw:%.2f,Alt_m:%.2f,Baro_m:%.2f,V_z:%.2f,Press_hPa:%.2f,"
    "Armed:%d,Mode:%d,Thr:%d,M1:%d,M2:%d,M3:%d,M4:%d,Hz:%.0f\n",
    local.roll, local.pitch, local.yaw,
    local.alt_m, local.baro_m, local.vz, local.pressure_hPa,
    local.armed ? 1 : 0, (int)local.mode, local.baseThrottleUs,
    local.motorFL, local.motorFR, local.motorRR, local.motorRL,
    local.loopHz
  );

  vTaskDelay(pdMS_TO_TICKS(10)); // 100 Hz telemetry stream
}
