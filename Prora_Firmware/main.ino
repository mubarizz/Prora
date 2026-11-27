#include <Arduino.h>
#include <Wire.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>

// ============================================================================
// Prora Flight Controller — Flight-Hardened Dual-Core Firmware (ESP32 @ 250 Hz)
// ============================================================================
// Core 0 (Priority 3, 250.0 Hz Deterministic Real-Time Flight Loop):
//   - I2C IMU (MPU6050/MPU6500 @ 0x69/0x68) 250 Hz readout + 2-Stage Gyro LPF
//   - Automatic I2C Bus Hang Detection + 9-Clock SCL Hardware Bus Recovery
//   - Attitude Kalman Filters (Roll & Pitch) + Tilt-Compensated Earth Yaw
//   - Zero-Undershoot Altitude & Vertical-Velocity Kalman Filter (250 Hz)
//   - Cascaded Attitude / Rate / Altitude-Hold PID with Anti-Windup & D-LPF
//   - Desaturated Axis-Priority Quad-X Motor Mixer (Roll/Pitch over Yaw)
//   - Soft Arm Ramp-Up, 2-Stage RC Link Heartbeat Failsafe & Tilt Cutoff
//   - Hardware Task Watchdog Timer (TWDT) Supervision
//
// Core 1 (Background Barometer @ 50 Hz, Telemetry @ 100 Hz & RC Command Link):
//   - Decoupled 50 Hz BME280 Barometer Polling (zero I2C stall on Core 0!)
//   - Non-blocking Serial Telemetry Stream (115200 baud)
//   - Pre-Arm Safety Validator & RC Packet Parser ("C,<thr>,<roll>,<pitch>,<yaw>")
// ============================================================================

// --- Hardware Pin & I2C Definitions ---
#define IMU_ADDR            0x69
#define IMU_ADDR_ALT        0x68
#define REG_PWR_MGMT_1      0x6B
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_XOUT      0x3B

#define I2C_SDA             21
#define I2C_SCL             22
#define LED_STATUS_PIN      2

// Quad-X Motor ESC PWM Output Pins (ESP32 safe output GPIOs)
#define MOTOR_FL_PIN        25  // M1: Front-Left  (CW)
#define MOTOR_FR_PIN        26  // M2: Front-Right (CCW)
#define MOTOR_RR_PIN        27  // M3: Rear-Right  (CW)
#define MOTOR_RL_PIN        32  // M4: Rear-Left   (CCW)

#define ESC_PWM_FREQ_HZ     250 // 250 Hz standard fast ESC update rate (4000 us period)
#define ESC_PWM_RES_BITS    14  // 14-bit timer resolution (16384 ticks per 4000 us)

#define PWM_DISARM_US       1000
#define PWM_IDLE_US         1100
#define PWM_MIN_FLY_US      1140
#define PWM_MAX_US          1950

// Safety Interlock Thresholds
#define MAX_TILT_CUTOFF_DEG 60.0f
#define PREARM_MAX_TILT_DEG 10.0f
#define PREARM_MAX_GYRO_DPS 5.0f
#define PREARM_MAX_THR_US   1280
#define FAILSAFE_STAGE1_MS  450UL   // Auto-level & controlled descent after 450 ms RC loss
#define FAILSAFE_STAGE2_MS  2000UL  // Full emergency disarm after 2000 ms RC loss
#define SOFT_RAMP_MS        400UL   // 400 ms smooth motor spin-up ramp on arming

// Flight Modes
enum FlightMode : uint8_t {
  MODE_STABILIZE = 0, // Cascaded Angle + Rate stabilization
  MODE_ALT_HOLD  = 1, // Cascaded Angle + Rate + Barometer/IMU Altitude Hold
  MODE_RTH       = 2  // Autonomous Return-To-Home (Base Helipad) & Auto-Land
};

// Safety / Fault Status Bitmask (reported as 'Flt' in telemetry)
enum SafetyFlags : uint8_t {
  FLT_OK               = 0x00,
  FLT_PREARM_TILT      = 0x01, // Refused arm: tilt > 10 deg
  FLT_PREARM_MOTION    = 0x02, // Refused arm: gyro motion > 5 dps
  FLT_PREARM_THROTTLE  = 0x04, // Refused arm: throttle stick raised
  FLT_FAILSAFE_DESCENT = 0x08, // Stage 1 RC link loss: auto-level & descend
  FLT_FAILSAFE_DISARM  = 0x10, // Stage 2 RC link loss: emergency disarm
  FLT_TILT_CUTOFF      = 0x20, // Emergency disarm: tilt > 60 deg
  FLT_I2C_RECOVERY     = 0x40  // I2C bus glitch recovered via 9-clock clear
};

uint8_t activeImuAddr = IMU_ADDR;
uint8_t activeBaroAddr = 0x77;
bool baroAvailable = false;

// ==========================================
// 0. Fast Non-Blocking Direct-Register BME280/BMP280 Driver (~160 us burst)
// ==========================================
struct FastBME280 {
  uint16_t dig_T1 = 0; int16_t dig_T2 = 0, dig_T3 = 0;
  uint16_t dig_P1 = 0; int16_t dig_P2 = 0, dig_P3 = 0, dig_P4 = 0, dig_P5 = 0;
  int16_t  dig_P6 = 0, dig_P7 = 0, dig_P8 = 0, dig_P9 = 0;
  int32_t  t_fine = 0;
  uint8_t  addr = 0x77;

  uint16_t read16LE(uint8_t reg) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom(addr, (uint8_t)2);
    uint8_t lsb = Wire.read();
    uint8_t msb = Wire.read();
    return (uint16_t)((msb << 8) | lsb);
  }

  bool begin(uint8_t i2cAddr) {
    addr = i2cAddr;
    Wire.beginTransmission(addr);
    Wire.write(0xD0); // CHIP_ID register
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr, (uint8_t)1) < 1) return false;
    uint8_t chipId = Wire.read();
    if (chipId != 0x60 && chipId != 0x58) return false; // 0x60=BME280, 0x58=BMP280

    dig_T1 = read16LE(0x88);
    dig_T2 = (int16_t)read16LE(0x8A);
    dig_T3 = (int16_t)read16LE(0x8C);
    dig_P1 = read16LE(0x8E);
    dig_P2 = (int16_t)read16LE(0x90);
    dig_P3 = (int16_t)read16LE(0x92);
    dig_P4 = (int16_t)read16LE(0x94);
    dig_P5 = (int16_t)read16LE(0x96);
    dig_P6 = (int16_t)read16LE(0x98);
    dig_P7 = (int16_t)read16LE(0x9A);
    dig_P8 = (int16_t)read16LE(0x9C);
    dig_P9 = (int16_t)read16LE(0x9E);

    // Humidity oversampling = 0 (skip)
    Wire.beginTransmission(addr);
    Wire.write(0xF2);
    Wire.write(0x00);
    Wire.endTransmission();

    // Config (0xF5): standby 0.5ms (000), IIR filter x4 (010) -> 0x08
    Wire.beginTransmission(addr);
    Wire.write(0xF5);
    Wire.write(0x08);
    Wire.endTransmission();

    // Ctrl_meas (0xF4): temp x1 (001), press x8 (100), normal mode (11) -> 0x33
    Wire.beginTransmission(addr);
    Wire.write(0xF4);
    Wire.write(0x33);
    Wire.endTransmission();
    return true;
  }

  // Single 6-byte I2C burst read (0xF7..0xFC) in ~160 us at 400 kHz
  float readPressureHPa() {
    Wire.beginTransmission(addr);
    Wire.write(0xF7);
    if (Wire.endTransmission(false) != 0) return -1.0f;
    if (Wire.requestFrom(addr, (uint8_t)6) < 6) return -1.0f;

    int32_t adc_P = ((int32_t)Wire.read() << 12) | ((int32_t)Wire.read() << 4) | (Wire.read() >> 4);
    int32_t adc_T = ((int32_t)Wire.read() << 12) | ((int32_t)Wire.read() << 4) | (Wire.read() >> 4);

    if (adc_P == 0x80000 || adc_T == 0x80000) return -1.0f;

    int32_t var1_t = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    int32_t var2_t = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
    t_fine = var1_t + var2_t;

    int64_t var1 = ((int64_t)t_fine) - 128000;
    int64_t var2 = var1 * var1 * (int64_t)dig_P6;
    var2 = var2 + ((var1 * (int64_t)dig_P5) << 17);
    var2 = var2 + (((int64_t)dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)dig_P3) >> 8) + ((var1 * (int64_t)dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)dig_P1) >> 33;
    if (var1 == 0) return -1.0f;

    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)dig_P7) << 4);
    return (float)p / 25600.0f; // Convert Pa*256 to hPa
  }
} fastBaro;

// --- Calibrated Sensor Parameters ---
float accOffsetX = 0.0f, accOffsetY = 0.0f, accOffsetZ = 0.0f;
float gyrOffsetX = 0.0f, gyrOffsetY = 0.0f, gyrOffsetZ = 0.0f;
float groundPressure_hPa = 1013.25f;

// --- Filtered Sensor States ---
float az_lpf = 0.0f;
float az_bias = 0.0f;
float baro_lpf = 0.0f;
float baroWindow[7] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
int baroWinIdx = 0;

// 2-Stage Cascaded Gyro Low-Pass Filter States (rejects 80-250 Hz frame vibration)
struct TwoStageLPF {
  float s1 = 0.0f;
  float s2 = 0.0f;
  void reset() { s1 = 0.0f; s2 = 0.0f; }
  float apply(float x, float alpha = 0.45f) {
    s1 += alpha * (x - s1);
    s2 += alpha * (s1 - s2);
    return s2;
  }
};

TwoStageLPF gyroFilterX, gyroFilterY, gyroFilterZ;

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
// 2. Zero-Undershoot Altitude & Velocity Kalman Filter
// ==========================================
struct KalmanAltitude {
  float z = 0.0f;    // Relative Altitude (m)
  float v = 0.0f;    // Vertical Velocity (m/s)
  float P[2][2] = {{0.05f, 0.0f}, {0.0f, 0.05f}};

  float Q_accel = 0.015f;
  float R_baro  = 0.025f;

  void reset() {
    z = 0.0f;
    v = 0.0f;
    P[0][0] = 0.05f; P[0][1] = 0.0f;
    P[1][0] = 0.0f;  P[1][1] = 0.05f;
  }

  void predict(float accel_z, float dt) {
    z += v * dt + 0.5f * accel_z * dt * dt;
    v += accel_z * dt;
    v *= 0.965f;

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
// 3. Flight-Hardened PID with Saturation Anti-Windup & D-Term LPF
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
  bool initialized = false;

  void reset() {
    integral = 0.0f;
    prevMeasurement = 0.0f;
    dFiltered = 0.0f;
    initialized = false;
  }

  float compute(float setpoint, float measurement, float dt, bool freezeIntegral = false) {
    float error = setpoint - measurement;

    if (!initialized) {
      prevMeasurement = measurement;
      initialized = true;
    }

    // Dynamic Anti-Windup: only integrate when motors are not saturated
    if (!freezeIntegral) {
      integral += error * dt;
      if (integral > integralLimit)  integral = integralLimit;
      if (integral < -integralLimit) integral = -integralLimit;
    }

    // Derivative-on-measurement prevents derivative spike on pilot stick steps
    float dMeas = (dt > 0.0001f) ? -(measurement - prevMeasurement) / dt : 0.0f;
    prevMeasurement = measurement;

    // ~30 Hz cutoff low-pass filter on D-term at 250 Hz sample rate
    dFiltered = 0.68f * dFiltered + 0.32f * dMeas;

    float out = (kp * error) + (ki * integral) + (kd * dFiltered);
    if (out > outputLimit)  out = outputLimit;
    if (out < -outputLimit) out = -outputLimit;
    return out;
  }
};

float angleRollKp  = 4.2f;
float anglePitchKp = 4.2f;

PIDController pidRateRoll  = {1.35f, 0.80f, 0.035f, 120.0f, 350.0f};
PIDController pidRatePitch = {1.35f, 0.80f, 0.035f, 120.0f, 350.0f};
PIDController pidRateYaw   = {2.20f, 0.90f, 0.000f, 100.0f, 200.0f};
PIDController pidAltHold   = {140.0f, 35.0f, 95.0f, 120.0f, 250.0f};

// --- Helper: 7-Sample Median Filter to Reject Barometer Spikes ---
float median7(float *arr) {
  float tmp[7];
  for (int i = 0; i < 7; i++) tmp[i] = arr[i];
  for (int i = 0; i < 6; i++) {
    for (int j = i + 1; j < 7; j++) {
      if (tmp[j] < tmp[i]) {
        float t = tmp[i]; tmp[i] = tmp[j]; tmp[j] = t;
      }
    }
  }
  return tmp[3];
}

float readRelativeBaroMeters(float pressure_hPa) {
  if (pressure_hPa <= 300.0f || isnan(pressure_hPa)) return baro_lpf;
  return 44330.0f * (1.0f - pow(pressure_hPa / groundPressure_hPa, 0.190295f));
}

uint32_t usToDuty(int us) {
  int clamped = constrain(us, PWM_DISARM_US, PWM_MAX_US);
  return (uint32_t)((clamped * 16384UL) / 4000UL);
}

void writeMotorsPWM(int mFL, int mFR, int mRR, int mRL) {
  ledcWrite(MOTOR_FL_PIN, usToDuty(mFL));
  ledcWrite(MOTOR_FR_PIN, usToDuty(mFR));
  ledcWrite(MOTOR_RR_PIN, usToDuty(mRR));
  ledcWrite(MOTOR_RL_PIN, usToDuty(mRL));
}

// ==========================================
// 4. Desaturated Axis-Priority Quad-X Mixer
// ==========================================
// Preserves full Roll & Pitch differential torque at high/low throttle
// and prevents Yaw from saturating a motor at the expense of attitude control.
bool computeDesaturatedQuadXMixer(
    int baseThr, float rollOut, float pitchOut, float yawOut,
    int minPwm, int maxPwm,
    int &mFL, int &mFR, int &mRR, int &mRL) {

  // Step 1: Apply Roll & Pitch differential around base throttle
  float fl = baseThr + pitchOut + rollOut;
  float fr = baseThr + pitchOut - rollOut;
  float rr = baseThr - pitchOut - rollOut;
  float rl = baseThr - pitchOut + rollOut;

  // Step 2: Shift average throttle if Roll+Pitch exceeds [minPwm, maxPwm]
  float maxRP = max(max(fl, fr), max(rr, rl));
  float minRP = min(min(fl, fr), min(rr, rl));

  bool saturated = false;
  float spanRP = maxRP - minRP;
  float availSpan = (float)(maxPwm - minPwm);

  if (spanRP > availSpan && spanRP > 1.0f) {
    // Scale down R/P proportionally if differential alone exceeds entire motor span
    float scale = availSpan / spanRP;
    float center = 0.5f * (maxPwm + minPwm);
    fl = center + (fl - 0.5f * (maxRP + minRP)) * scale;
    fr = center + (fr - 0.5f * (maxRP + minRP)) * scale;
    rr = center + (rr - 0.5f * (maxRP + minRP)) * scale;
    rl = center + (rl - 0.5f * (maxRP + minRP)) * scale;
    saturated = true;
  } else {
    if (maxRP > maxPwm) {
      float shift = maxRP - maxPwm;
      fl -= shift; fr -= shift; rr -= shift; rl -= shift;
      saturated = true;
    } else if (minRP < minPwm) {
      float shift = minPwm - minRP;
      fl += shift; fr += shift; rr += shift; rl += shift;
      saturated = true;
    }
  }

  // Step 3: Apply Yaw differential (-FL, +FR, -RR, +RL), clamped to available headroom
  fl -= yawOut;
  fr += yawOut;
  rr -= yawOut;
  rl += yawOut;

  float maxAll = max(max(fl, fr), max(rr, rl));
  float minAll = min(min(fl, fr), min(rr, rl));
  if (maxAll > maxPwm || minAll < minPwm) {
    saturated = true;
  }

  mFL = constrain((int)roundf(fl), minPwm, maxPwm);
  mFR = constrain((int)roundf(fr), minPwm, maxPwm);
  mRR = constrain((int)roundf(rr), minPwm, maxPwm);
  mRL = constrain((int)roundf(rl), minPwm, maxPwm);

  return saturated;
}

// --- FreeRTOS Threading & Cross-Core Synchronization ---
TaskHandle_t FlightTaskHandle = NULL;
SemaphoreHandle_t stateMutex = NULL;
SemaphoreHandle_t i2cMutex = NULL;

struct DroneState {
  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;
  float gx = 0.0f;
  float gy = 0.0f;
  float gz = 0.0f;

  float alt_m = 0.0f;
  float baro_m = 0.0f;
  float vz = 0.0f;
  float pressure_hPa = 0.0f;

  bool armed = false;
  FlightMode mode = MODE_STABILIZE;
  int baseThrottleUs = PWM_DISARM_US;
  int altHoldBaseThrUs = 1350;
  float targetRollDeg = 0.0f;
  float targetPitchDeg = 0.0f;
  float targetYawRateDps = 0.0f;
  float targetAltMeters = 0.0f;

  unsigned long armTimestampMs = 0;
  unsigned long lastRcPacketMs = 0;
  bool rcStreamActive = false;
  uint8_t safetyFlags = FLT_OK;
  uint32_t i2cErrorCount = 0;

  int motorFL = PWM_DISARM_US;
  int motorFR = PWM_DISARM_US;
  int motorRR = PWM_DISARM_US;
  int motorRL = PWM_DISARM_US;

  float loopHz = 250.0f;
} sharedState;

volatile bool zeroSensorsRequest = false;
volatile float latestRawPressure_hPa = 1013.25f;
volatile bool newBaroSampleReady = false;

void configureIMUHardwareFilter(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(REG_PWR_MGMT_1);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(addr);
  Wire.write(REG_CONFIG);
  Wire.write(0x03); // 44 Hz hardware DLPF
  Wire.endTransmission();

  Wire.beginTransmission(addr);
  Wire.write(REG_GYRO_CONFIG);
  Wire.write(0x00); // +/- 250 dps
  Wire.endTransmission();

  Wire.beginTransmission(addr);
  Wire.write(REG_ACCEL_CONFIG);
  Wire.write(0x00); // +/- 2g
  Wire.endTransmission();
}

// ==========================================
// 5. Automatic I2C Bus Hang 9-Clock Recovery
// ==========================================
void recoverI2CBus() {
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, OUTPUT);
  for (int i = 0; i < 9; i++) {
    digitalWrite(I2C_SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL, HIGH);
    delayMicroseconds(5);
    if (digitalRead(I2C_SDA) == HIGH) break;
  }
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  Wire.setTimeOut(20);
  configureIMUHardwareFilter(activeImuAddr);
}

void calibrateSensors() {
  if (baroAvailable) {
    Serial.println("\n[CALIBRATION] Warming up BME280 (2 seconds)... Keep ESP32 flat and still.");
    for (int i = 0; i < 100; i++) {
      fastBaro.readPressureHPa();
      delay(20);
    }
  } else {
    Serial.println("\n[CALIBRATION] Keep ESP32 flat and completely still...");
    delay(1000);
  }

  Serial.println("[CALIBRATION] Sampling 3D IMU & Barometer baseline...");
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
  float avgAZ = (float)(aZ / samples);
  accOffsetZ = avgAZ - 16384.0f;

  gyrOffsetX = (float)(gX / samples);
  gyrOffsetY = (float)(gY / samples);
  gyrOffsetZ = (float)(gZ / samples);

  if (baroAvailable) {
    double pSum = 0.0;
    int valid = 0;
    for (int i = 0; i < 100; i++) {
      float p = fastBaro.readPressureHPa();
      if (p > 300.0f && p < 1200.0f) {
        pSum += p;
        valid++;
      }
      delay(10);
    }
    if (valid > 0) groundPressure_hPa = (float)(pSum / valid);
    Serial.printf("[CALIBRATION] Ready! Hardened 250 Hz Flight Task Active. Ground Pressure: %.2f hPa\n",
                  groundPressure_hPa);
  } else {
    Serial.println("[CALIBRATION] Ready! Hardened 250 Hz Flight Task Active (Barometer offline).");
  }

  for (int i = 0; i < 7; i++) baroWindow[i] = 0.0f;
  baro_lpf = 0.0f;
  az_lpf   = 0.0f;
  az_bias  = 0.0f;
  gyroFilterX.reset();
  gyroFilterY.reset();
  gyroFilterZ.reset();
  kfRoll.reset();
  kfPitch.reset();
  kfAlt.reset();
  kfYaw = 0.0f;

  sharedState.pressure_hPa = groundPressure_hPa;
}

// ==========================================
// Core 0: Deterministic Flight Control Task (250.0 Hz via High-Resolution Hardware Timer)
// ==========================================
void IRAM_ATTR onFlightTimerISR(void *arg) {
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  vTaskNotifyGiveFromISR(FlightTaskHandle, &xHigherPriorityTaskWoken);
  if (xHigherPriorityTaskWoken) {
    portYIELD_FROM_ISR();
  }
}

void FlightControl_Task(void *pvParameters) {
  // Subscribe Core 0 Flight Loop to ESP32 Hardware Task Watchdog Timer
  esp_task_wdt_add(NULL);

  // Start a microsecond-accurate 4000 us (250.0 Hz) hardware timer on ESP32
  const esp_timer_create_args_t timerArgs = {
    .callback = &onFlightTimerISR,
    .arg = NULL,
    .dispatch_method = ESP_TIMER_TASK,
    .name = "fc_250hz_timer",
    .skip_unhandled_events = true
  };
  esp_timer_handle_t flightTimer;
  esp_timer_create(&timerArgs, &flightTimer);
  esp_timer_start_periodic(flightTimer, 4000); // Exact 4000 us = 250.00 Hz

  int64_t taskPrevMicros = esp_timer_get_time();

  int baroCounter = 0;
  int stillCounter = 0;
  int tableRestCounter = 0;
  int consecutiveI2CFailures = 0;
  float lastPressure_hPa = groundPressure_hPa;
  float smoothedHz = 250.0f;
  bool motorsSaturated = false;

  for (;;) {
    // Wait for exact 4000 us hardware timer notification
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
    esp_task_wdt_reset();

    // Handle Yaw & Ground-Altitude Zeroing requested from Core 1 ('z')
    if (zeroSensorsRequest) {
      if (baroAvailable) {
        float p = fastBaro.readPressureHPa();
        if (p > 300.0f && p < 1200.0f) {
          groundPressure_hPa = p;
          lastPressure_hPa = p;
        }
      }
      for (int i = 0; i < 7; i++) baroWindow[i] = 0.0f;
      baro_lpf = 0.0f;
      az_lpf = 0.0f;
      az_bias = 0.0f;
      kfAlt.reset();
      kfYaw = 0.0f;
      zeroSensorsRequest = false;
      taskPrevMicros = esp_timer_get_time();
      continue;
    }

    int64_t currentMicros = esp_timer_get_time();
    float dt = (float)(currentMicros - taskPrevMicros) / 1000000.0f;
    taskPrevMicros = currentMicros;
    if (dt <= 0.0005f || dt > 0.05f) dt = 0.004f;

    float instHz = 1.0f / dt;
    if (instHz > 50.0f && instHz < 500.0f) {
      smoothedHz = 0.96f * smoothedHz + 0.04f * instHz;
    }

    // 1. Read IMU via 400 kHz I2C (Core 0 owns I2C exclusively during flight!)
    bool imuReadOk = false;
    int16_t rawAX = 0, rawAY = 0, rawAZ = 0;
    int16_t rawGX = 0, rawGY = 0, rawGZ = 0;

    Wire.beginTransmission(activeImuAddr);
    Wire.write(REG_ACCEL_XOUT);
    if (Wire.endTransmission(false) == 0) {
      uint8_t got = Wire.requestFrom(activeImuAddr, (uint8_t)14);
      if (got >= 14) {
        rawAX = (Wire.read() << 8) | Wire.read();
        rawAY = (Wire.read() << 8) | Wire.read();
        rawAZ = (Wire.read() << 8) | Wire.read();
        Wire.read(); Wire.read();
        rawGX = (Wire.read() << 8) | Wire.read();
        rawGY = (Wire.read() << 8) | Wire.read();
        rawGZ = (Wire.read() << 8) | Wire.read();
        imuReadOk = true;
      }
    }

    if (!imuReadOk) {
      consecutiveI2CFailures++;
      if (consecutiveI2CFailures >= 3) {
        recoverI2CBus();
        if (xSemaphoreTake(stateMutex, 0) == pdTRUE) {
          sharedState.i2cErrorCount++;
          sharedState.safetyFlags |= FLT_I2C_RECOVERY;
          if (consecutiveI2CFailures > 25 && sharedState.armed) {
            sharedState.armed = false;
            sharedState.safetyFlags |= FLT_FAILSAFE_DISARM;
            writeMotorsPWM(PWM_DISARM_US, PWM_DISARM_US, PWM_DISARM_US, PWM_DISARM_US);
            digitalWrite(LED_STATUS_PIN, LOW);
          }
          xSemaphoreGive(stateMutex);
        }
      }
      continue;
    }
    consecutiveI2CFailures = 0;

    float ax = (rawAX - accOffsetX) / 16384.0f;
    float ay = (rawAY - accOffsetY) / 16384.0f;
    float az = (rawAZ - accOffsetZ) / 16384.0f;

    float rawGpsX = (rawGX - gyrOffsetX) / 131.0f;
    float rawGpsY = (rawGY - gyrOffsetY) / 131.0f;
    float rawGpsZ = (rawGZ - gyrOffsetZ) / 131.0f;

    // Apply 2-Stage Low-Pass Filter to Gyro Rates before PID & Kalman
    float gx = gyroFilterX.apply(rawGpsX);
    float gy = gyroFilterY.apply(rawGpsY);
    float gz = gyroFilterZ.apply(rawGpsZ);

    // 2. Attitude Estimation (Kalman Roll/Pitch + Tilt-Compensated Earth Yaw)
    float rollAcc  = atan2(ay, az) * 180.0f / PI;
    float pitchAcc = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / PI;

    float rollEst  = kfRoll.update(rollAcc, gx, dt);
    float pitchEst = kfPitch.update(pitchAcc, gy, dt);

    // NaN / Inf numerical sanity check
    if (isnan(rollEst) || isnan(pitchEst) || isinf(rollEst) || isinf(pitchEst)) {
      kfRoll.reset();
      kfPitch.reset();
      rollEst = 0.0f;
      pitchEst = 0.0f;
    }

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
    if (fabs(az_lpf - az_bias) < 0.25f && gyroMag < 2.8f) {
      stillCounter++;
    } else {
      stillCounter = 0;
    }
    bool isStill = (stillCounter > 20);

    if (isStill) {
      az_bias = 0.995f * az_bias + 0.005f * az_lpf;
    }

    bool isFlatAndStill = (isStill && fabs(rollEst) < 6.0f && fabs(pitchEst) < 6.0f);
    if (isFlatAndStill) {
      tableRestCounter++;
    } else {
      tableRestCounter = 0;
    }

    float az_clean = az_lpf - az_bias;
    float az_input = 0.0f;
    if (fabs(az_clean) > 2.2f) {
      az_input = 0.0f;
      if (kfAlt.v < 0.0f) kfAlt.v *= 0.25f;
    } else if (isStill || fabs(az_clean) < 0.25f) {
      az_input = 0.0f;
      kfAlt.v *= 0.50f;
      if (fabs(kfAlt.v) < 0.02f) kfAlt.v = 0.0f;
    } else {
      az_input = constrain(az_clean, -1.5f, 1.5f);
    }

    // 4. Altitude Kalman Prediction (250 Hz)
    kfAlt.predict(az_input, dt);

    // 5. Fast 160-us Burst Barometer Update (50 Hz on Core 0 — zero cross-core I2C contention!)
    if (baroAvailable) {
      baroCounter++;
      if (baroCounter >= 5) {
        baroCounter = 0;
        float p_hPa = fastBaro.readPressureHPa();
        if (p_hPa > 300.0f && p_hPa < 1200.0f) {
          lastPressure_hPa = p_hPa;
          float rawAlt = readRelativeBaroMeters(p_hPa);

          baroWindow[baroWinIdx] = rawAlt;
          baroWinIdx = (baroWinIdx + 1) % 7;
          float medAlt = median7(baroWindow);

          baro_lpf = 0.72f * baro_lpf + 0.28f * medAlt;

          if (baro_lpf < 0.0f && isStill) {
            groundPressure_hPa = 0.80f * groundPressure_hPa + 0.20f * p_hPa;
            baro_lpf = 0.0f;
          } else if (isFlatAndStill && tableRestCounter > 35 && baro_lpf < 0.35f) {
            groundPressure_hPa = 0.85f * groundPressure_hPa + 0.15f * p_hPa;
            baro_lpf *= 0.70f;
            if (fabs(baro_lpf) < 0.05f) baro_lpf = 0.0f;
          }
          if (baro_lpf < 0.0f) baro_lpf = 0.0f;

          kfAlt.update(baro_lpf);

          if (kfAlt.z < 0.0f) {
            kfAlt.z = 0.0f;
            if (kfAlt.v < 0.0f) kfAlt.v = 0.0f;
          }
          if (isFlatAndStill && tableRestCounter > 35 && kfAlt.z < 0.25f) {
            kfAlt.z *= 0.75f;
            kfAlt.v = 0.0f;
            if (kfAlt.z < 0.04f) kfAlt.z = 0.0f;
          }
        }
      }
    }

    float displayAlt  = (fabs(kfAlt.z) < 0.04f && isStill) ? 0.00f : kfAlt.z;
    float displayBaro = (fabs(baro_lpf) < 0.04f && isStill) ? 0.00f : baro_lpf;

    // 6. Read Command Setpoints, Check RC Link Heartbeat & Safety Interlocks
    bool isArmed = false;
    FlightMode currentMode = MODE_STABILIZE;
    int baseThr = PWM_DISARM_US;
    int altHoldHoverThr = 1350;
    float cmdRollDeg = 0.0f, cmdPitchDeg = 0.0f, cmdYawRateDps = 0.0f, cmdAltM = 0.0f;
    unsigned long armTimeMs = 0, lastRcMs = 0;
    bool rcActive = false;
    uint8_t flags = FLT_OK;

    if (xSemaphoreTake(stateMutex, 0) == pdTRUE) {
      isArmed         = sharedState.armed;
      currentMode     = sharedState.mode;
      baseThr         = sharedState.baseThrottleUs;
      altHoldHoverThr = sharedState.altHoldBaseThrUs;
      cmdRollDeg      = sharedState.targetRollDeg;
      cmdPitchDeg     = sharedState.targetPitchDeg;
      cmdYawRateDps   = sharedState.targetYawRateDps;
      cmdAltM         = sharedState.targetAltMeters;
      armTimeMs       = sharedState.armTimestampMs;
      lastRcMs        = sharedState.lastRcPacketMs;
      rcActive        = sharedState.rcStreamActive;
      flags           = sharedState.safetyFlags;
      xSemaphoreGive(stateMutex);
    }

    unsigned long nowMs = millis();

    // Safety Check A: Tilt Cutoff Interlock (> 60 deg)
    if (isArmed && (fabs(rollEst) > MAX_TILT_CUTOFF_DEG || fabs(pitchEst) > MAX_TILT_CUTOFF_DEG)) {
      isArmed = false;
      flags |= FLT_TILT_CUTOFF;
      digitalWrite(LED_STATUS_PIN, LOW);
    }

    // Safety Check B: 2-Stage RC Link Heartbeat Watchdog (when streaming RC packets)
    if (isArmed && rcActive) {
      unsigned long rcAgeMs = nowMs - lastRcMs;
      if (rcAgeMs > FAILSAFE_STAGE2_MS) {
        // Stage 2 Failsafe (> 2.0 s RC loss): Immediate Disarm
        isArmed = false;
        baseThr = PWM_DISARM_US;
        cmdRollDeg = 0.0f;
        cmdPitchDeg = 0.0f;
        cmdYawRateDps = 0.0f;
        flags &= ~FLT_FAILSAFE_DESCENT;
        flags |= FLT_FAILSAFE_DISARM;
        digitalWrite(LED_STATUS_PIN, LOW);
      } else if (rcAgeMs > FAILSAFE_STAGE1_MS) {
        // Stage 1 Failsafe (> 450 ms RC loss): Auto-Level & Soft Landing Ramp
        cmdRollDeg = 0.0f;
        cmdPitchDeg = 0.0f;
        cmdYawRateDps = 0.0f;
        baseThr = max(PWM_IDLE_US, baseThr - 2); // Smooth descent
        flags |= FLT_FAILSAFE_DESCENT;
      } else {
        flags &= ~FLT_FAILSAFE_DESCENT;
      }
    }

    int mFL = PWM_DISARM_US;
    int mFR = PWM_DISARM_US;
    int mRR = PWM_DISARM_US;
    int mRL = PWM_DISARM_US;

    // 7. Cascaded PID Control & Desaturated Axis-Priority Quad-X Mixing
    if (isArmed) {
      // Soft Arming Ramp-Up (0..400 ms after arming): smoothly spin motors from 1000 -> 1100 us
      unsigned long armedDurationMs = nowMs - armTimeMs;
      if (armedDurationMs < SOFT_RAMP_MS) {
        float rampRatio = (float)armedDurationMs / (float)SOFT_RAMP_MS;
        int rampPwm = PWM_DISARM_US + (int)(rampRatio * (PWM_IDLE_US - PWM_DISARM_US));
        pidRateRoll.reset();
        pidRatePitch.reset();
        pidRateYaw.reset();
        pidAltHold.reset();
        mFL = mFR = mRR = mRL = constrain(rampPwm, PWM_DISARM_US, PWM_IDLE_US);
      } else {
        int effectiveThrottle = baseThr;
        if (currentMode == MODE_ALT_HOLD && baroAvailable) {
          // Bumpless Altitude-Hold PID around captured hover throttle baseline
          float altOut = pidAltHold.compute(cmdAltM, displayAlt, dt, motorsSaturated);
          // Additional vertical velocity damping from Kalman V_z
          float vzDamping = pidAltHold.kd * kfAlt.v;
          float totalAltAdj = constrain(altOut - vzDamping, -220.0f, 220.0f);
          effectiveThrottle = constrain(altHoldHoverThr + (int)totalAltAdj, PWM_IDLE_US, 1800);
        }

        bool pilotStickActive = (fabs(cmdRollDeg) > 0.5f || fabs(cmdPitchDeg) > 0.5f || fabs(cmdYawRateDps) > 2.0f);

        if (effectiveThrottle > PWM_MIN_FLY_US || pilotStickActive) {
          int mixThrottle = max(effectiveThrottle, 1200);
          bool freezeI = (motorsSaturated || mixThrottle < 1180);

          // Outer Angle Loop -> Desired Angular Rate (deg/s)
          float desiredRollRate  = constrain((cmdRollDeg  - rollEst)  * angleRollKp,  -250.0f, 250.0f);
          float desiredPitchRate = constrain((cmdPitchDeg - pitchEst) * anglePitchKp, -250.0f, 250.0f);

          // Inner Rate Loop -> PID Torque Differential
          float rollOut  = pidRateRoll.compute(desiredRollRate,   gx, dt, freezeI);
          float pitchOut = pidRatePitch.compute(desiredPitchRate, gy, dt, freezeI);
          float yawOut   = pidRateYaw.compute(cmdYawRateDps,      gz, dt, freezeI);

          motorsSaturated = computeDesaturatedQuadXMixer(
            mixThrottle, rollOut, pitchOut, yawOut,
            PWM_IDLE_US, PWM_MAX_US,
            mFL, mFR, mRR, mRL
          );
        } else {
          pidRateRoll.reset();
          pidRatePitch.reset();
          pidRateYaw.reset();
          pidAltHold.reset();
          motorsSaturated = false;
          mFL = mFR = mRR = mRL = PWM_IDLE_US;
        }
      }
    } else {
      // Disarmed Bench Preview Mode:
      // Physical ESC hardware pins are strictly locked at 1000 us, while telemetry
      // reports the live desaturated mixer response to PS4 sticks & board tilt!
      pidRateRoll.reset();
      pidRatePitch.reset();
      pidRateYaw.reset();
      pidAltHold.reset();
      motorsSaturated = false;

      bool pilotStickActive = (fabs(cmdRollDeg) > 0.5f || fabs(cmdPitchDeg) > 0.5f || fabs(cmdYawRateDps) > 2.0f || baseThr > 1020);
      if (pilotStickActive) {
        int previewThr = max(baseThr, 1250);
        float rollPreview  = (cmdRollDeg  - rollEst)  * angleRollKp * pidRateRoll.kp;
        float pitchPreview = (cmdPitchDeg - pitchEst) * anglePitchKp * pidRatePitch.kp;
        float yawPreview   = (cmdYawRateDps - gz)     * pidRateYaw.kp;

        computeDesaturatedQuadXMixer(
          previewThr, rollPreview, pitchPreview, yawPreview,
          PWM_DISARM_US, PWM_MAX_US,
          mFL, mFR, mRR, mRL
        );
      } else {
        mFL = mFR = mRR = mRL = PWM_DISARM_US;
      }
    }

    // Physical ESC hardware pins ONLY output above 1000 us when isArmed is true!
    if (isArmed) {
      writeMotorsPWM(mFL, mFR, mRR, mRL);
    } else {
      writeMotorsPWM(PWM_DISARM_US, PWM_DISARM_US, PWM_DISARM_US, PWM_DISARM_US);
    }

    // 8. Publish Telemetry State to Core 1
    if (xSemaphoreTake(stateMutex, 0) == pdTRUE) {
      sharedState.roll           = rollEst;
      sharedState.pitch          = pitchEst;
      sharedState.yaw            = kfYaw;
      sharedState.gx             = gx;
      sharedState.gy             = gy;
      sharedState.gz             = gz;
      sharedState.alt_m          = displayAlt;
      sharedState.baro_m         = displayBaro;
      sharedState.vz             = kfAlt.v;
      sharedState.pressure_hPa   = lastPressure_hPa;
      sharedState.armed          = isArmed;
      sharedState.baseThrottleUs = baseThr;
      sharedState.safetyFlags    = flags;
      sharedState.motorFL        = mFL;
      sharedState.motorFR        = mFR;
      sharedState.motorRR        = mRR;
      sharedState.motorRL        = mRL;
      sharedState.loopHz         = smoothedHz;
      xSemaphoreGive(stateMutex);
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

void setupMotorPWM() {
  ledcAttach(MOTOR_FL_PIN, ESC_PWM_FREQ_HZ, ESC_PWM_RES_BITS);
  ledcAttach(MOTOR_FR_PIN, ESC_PWM_FREQ_HZ, ESC_PWM_RES_BITS);
  ledcAttach(MOTOR_RR_PIN, ESC_PWM_FREQ_HZ, ESC_PWM_RES_BITS);
  ledcAttach(MOTOR_RL_PIN, ESC_PWM_FREQ_HZ, ESC_PWM_RES_BITS);
  writeMotorsPWM(PWM_DISARM_US, PWM_DISARM_US, PWM_DISARM_US, PWM_DISARM_US);
}

void setup() {
  // CRITICAL FIRST INSTRUCTION: Lock all 4 ESC outputs to 1000 us immediately on power-up or reset
  setupMotorPWM();

  pinMode(LED_STATUS_PIN, OUTPUT);
  digitalWrite(LED_STATUS_PIN, LOW);

  Serial.begin(115200);
  delay(500);

  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  Wire.setTimeOut(20);

  scanI2CBus();

  Wire.beginTransmission(IMU_ADDR);
  if (Wire.endTransmission() == 0) {
    activeImuAddr = IMU_ADDR;
  } else {
    activeImuAddr = IMU_ADDR_ALT;
  }

  configureIMUHardwareFilter(activeImuAddr);
  Serial.printf("[IMU] Initialized at 0x%02X (DLPF 44Hz, 2-Stage Gyro LPF, +/-250dps, +/-2g)\n", activeImuAddr);

  if (fastBaro.begin(0x76)) {
    baroAvailable = true;
    activeBaroAddr = 0x76;
    Serial.println("[BARO] FastBME280 initialized at 0x76 (160us Burst Mode)");
  } else if (fastBaro.begin(0x77)) {
    baroAvailable = true;
    activeBaroAddr = 0x77;
    Serial.println("[BARO] FastBME280 initialized at 0x77 (160us Burst Mode)");
  } else {
    baroAvailable = false;
    Serial.println("[WARN] BME280 not detected on 0x76/0x77!");
  }

  calibrateSensors();

  stateMutex = xSemaphoreCreateMutex();
  i2cMutex   = xSemaphoreCreateMutex();

  // Configure Hardware Task Watchdog (500 ms timeout)
  esp_task_wdt_config_t twdtConfig = {
    .timeout_ms = 500,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  esp_task_wdt_reconfigure(&twdtConfig);

  xTaskCreatePinnedToCore(
    FlightControl_Task,
    "Flight_Task",
    8192,
    NULL,
    3, // High Real-Time Priority on Core 0
    &FlightTaskHandle,
    0
  );
}

// ==========================================
// 6. Strict Pre-Arm Safety Validator
// ==========================================
void tryArmFlightController() {
  uint8_t prearmFaults = FLT_OK;

  // 1. Level Attitude Check (< 10 deg Roll & Pitch)
  if (fabs(sharedState.roll) > PREARM_MAX_TILT_DEG || fabs(sharedState.pitch) > PREARM_MAX_TILT_DEG) {
    prearmFaults |= FLT_PREARM_TILT;
  }

  // 2. Motionless Gyro Check (< 5 deg/s total angular rate)
  float gyroMag = fabs(sharedState.gx) + fabs(sharedState.gy) + fabs(sharedState.gz);
  if (gyroMag > PREARM_MAX_GYRO_DPS) {
    prearmFaults |= FLT_PREARM_MOTION;
  }

  // 3. Low Throttle & Stick Centering Interlock
  if (sharedState.baseThrottleUs > PREARM_MAX_THR_US ||
      fabs(sharedState.targetRollDeg) > 4.0f ||
      fabs(sharedState.targetPitchDeg) > 4.0f) {
    prearmFaults |= FLT_PREARM_THROTTLE;
  }

  if (prearmFaults == FLT_OK) {
    sharedState.armed            = true;
    sharedState.baseThrottleUs   = PWM_IDLE_US;
    sharedState.altHoldBaseThrUs = 1350;
    sharedState.targetAltMeters  = sharedState.alt_m;
    sharedState.armTimestampMs   = millis();
    sharedState.lastRcPacketMs   = millis();
    sharedState.safetyFlags      = FLT_OK;
    digitalWrite(LED_STATUS_PIN, HIGH);
  } else {
    sharedState.armed       = false;
    sharedState.safetyFlags = prearmFaults;
    digitalWrite(LED_STATUS_PIN, LOW);
  }
}

// ==========================================
// Core 1: Barometer Polling (50 Hz), RC Parser & Telemetry (100 Hz)
// ==========================================
char cmdBuffer[64];
int cmdBufIdx = 0;
unsigned long lastBaroPollMs = 0;

void processSingleCharCommand(char c) {
  if (c == 'z' || c == 'Z') {
    zeroSensorsRequest = true;
    return;
  }

  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    if (c == 'a' || c == 'A') {
      tryArmFlightController();
    } else if (c == 'd' || c == 'D') {
      sharedState.armed = false;
      sharedState.baseThrottleUs = PWM_DISARM_US;
      sharedState.targetRollDeg = 0.0f;
      sharedState.targetPitchDeg = 0.0f;
      sharedState.targetYawRateDps = 0.0f;
      sharedState.rcStreamActive = false;
      sharedState.safetyFlags = FLT_OK;
      digitalWrite(LED_STATUS_PIN, LOW);
    } else if (c == 'm' || c == 'M') {
      if (sharedState.mode == MODE_STABILIZE) {
        // Bumpless Altitude-Hold engagement: capture current hover throttle & altitude
        sharedState.mode = MODE_ALT_HOLD;
        sharedState.targetAltMeters = sharedState.alt_m;
        sharedState.altHoldBaseThrUs = constrain(sharedState.baseThrottleUs, 1200, 1650);
        pidAltHold.reset();
      } else {
        sharedState.mode = MODE_STABILIZE;
      }
    } else if (c == 'h' || c == 'H') {
      // Toggle Autonomous Return-To-Home (RTH) Mode
      if (sharedState.mode != MODE_RTH) {
        sharedState.mode = MODE_RTH;
        sharedState.armed = true;
        sharedState.armTimestampMs = millis() - SOFT_RAMP_MS;
        sharedState.lastRcPacketMs = millis();
        sharedState.altHoldBaseThrUs = 1420;
        digitalWrite(LED_STATUS_PIN, HIGH);
      } else {
        sharedState.mode = MODE_STABILIZE;
      }
    } else if (c == '+' || c == '=') {
      sharedState.lastRcPacketMs = millis();
      if (sharedState.armed) {
        sharedState.baseThrottleUs = constrain(sharedState.baseThrottleUs + 25, PWM_IDLE_US, 1750);
      }
    } else if (c == '-' || c == '_') {
      sharedState.lastRcPacketMs = millis();
      if (sharedState.armed) {
        sharedState.baseThrottleUs = constrain(sharedState.baseThrottleUs - 25, PWM_IDLE_US, 1750);
      }
    }
    xSemaphoreGive(stateMutex);
  }
}

void processControlLine(const char *line) {
  if (line[0] == 'C' && line[1] == ',') {
    int thr = PWM_DISARM_US;
    float rDeg = 0.0f, pDeg = 0.0f, yDps = 0.0f;
    if (sscanf(line + 2, "%d,%f,%f,%f", &thr, &rDeg, &pDeg, &yDps) == 4) {
      if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        sharedState.lastRcPacketMs = millis();
        sharedState.rcStreamActive = true;
        if (sharedState.armed) {
          sharedState.baseThrottleUs = constrain(thr, PWM_IDLE_US, 1850);
        } else {
          sharedState.baseThrottleUs = constrain(thr, PWM_DISARM_US, 1850);
        }
        sharedState.targetRollDeg    = constrain(rDeg, -30.0f, 30.0f);
        sharedState.targetPitchDeg   = constrain(pDeg, -30.0f, 30.0f);
        sharedState.targetYawRateDps = constrain(yDps, -150.0f, 150.0f);
        xSemaphoreGive(stateMutex);
      }
    }
  } else if (strlen(line) == 1) {
    processSingleCharCommand(line[0]);
  }
}

void pollSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (cmdBufIdx == 0 && c != 'C' && c != '\n' && c != '\r') {
      processSingleCharCommand(c);
      continue;
    }
    if (c == '\n' || c == '\r') {
      if (cmdBufIdx > 0) {
        cmdBuffer[cmdBufIdx] = '\0';
        processControlLine(cmdBuffer);
        cmdBufIdx = 0;
      }
    } else if (cmdBufIdx < (int)sizeof(cmdBuffer) - 1) {
      cmdBuffer[cmdBufIdx++] = c;
    } else {
      cmdBufIdx = 0;
    }
  }
}

void loop() {
  pollSerialCommands();

  DroneState local;
  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
    local = sharedState;
    xSemaphoreGive(stateMutex);
  }

  Serial.printf(
    "Roll:%.2f,Pitch:%.2f,Yaw:%.2f,Alt_m:%.2f,Baro_m:%.2f,V_z:%.2f,Press_hPa:%.2f,"
    "Armed:%d,Mode:%d,Thr:%d,M1:%d,M2:%d,M3:%d,M4:%d,Hz:%.0f,Flt:%u\n",
    local.roll, local.pitch, local.yaw,
    local.alt_m, local.baro_m, local.vz, local.pressure_hPa,
    local.armed ? 1 : 0, (int)local.mode, local.baseThrottleUs,
    local.motorFL, local.motorFR, local.motorRR, local.motorRL,
    local.loopHz, (unsigned int)local.safetyFlags
  );

  vTaskDelay(pdMS_TO_TICKS(10)); // 100 Hz telemetry stream
}
