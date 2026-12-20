/* ============================================================================
   Robot8_ESP32_RL.ino — RL onboard 100 Hz cho robot8 (ESP32-S3)
   Kien truc: 14 obs / 2 action (MLP 128-128, Tanh) + 3 vong ngoai:
     RollPriorityLegController, BalanceFirstDriveController (S4: uu tien thang bang #1),
     YawController
   - Pinout / FastAccelStepper / 2 servo / GY-6500 SPI / Wi-Fi UDP / bo loc IMU
     GIONG Calib_Robot8.ino (da calib khong day).
   - 100 Hz cung (dt=0.01s) — khong delay(), khong Serial.print() trong vong lap.
   - File di kem: robot_config.h (tu calib_pc.py), rl_weights.h (tu export_inner_s4.py).

   Lenh UDP tu PC (cong 4210) — goi tu ui_real_robot8.py:
     C <v_user> <wz_user> <h_cmd> <roll_cmd_rad> <hold_pos> <roll_level>   (gui lien tuc ~20-25 Hz)
     TUNE <max_pitch_deg> <kp_v_drive> <ki_v_drive>                        (tinh chinh live)
     ARM | DISARM | STOP | DRY <0|1> | REZERO | PING
   Telemetry 20 Hz ve IP:port PC (dong "R,..."), su kien "MSG,...".
   Trang thai: 0=DISARMED, 1=DRY_RUN, 2=ARMED, 3=TILT_STOP.

   Telemetry (sau chu 'R'):
     state,loop_us,loop_max_us,pitch_raw_deg,pitch_rl_deg,pitch_err_deg,
     roll_raw_deg,roll_meas_deg,cmd_roll_deg,legL,legR,wL,wR,aL,aR,
     x_err_cm,i_pitch_deg,i_roll,cmd_pitch_deg,cmd_wz,v_step,w_cmdL,w_cmdR,
     yaw_deg,dry,hold_pos,roll_level,h_cmd,reason,rezero,bx,by,bz,gate
   ============================================================================ */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <SPI.h>
#include <math.h>
#include <FastAccelStepper.h>
#include "robot_config.h"
#include "rl_weights.h"
#include "ws_mini.h"
#include "web_ui.h"

// ===== 0. PINOUT (GIONG Calib_Robot8.ino / Full.ino) =====
#define DIR_PIN_L     4
#define STEP_PIN_L    5
#define DIR_PIN_R     6
#define STEP_PIN_R    7

#define IMU_CS_PIN    10
#define IMU_MOSI_PIN  11
#define IMU_SCK_PIN   12
#define IMU_MISO_PIN  13

#define SERVO_PIN_L   14
#define SERVO_PIN_R   15

// Thanh ghi MPU-6500 (GY-6500)
#define REG_WHO_AM_I    0x75
#define REG_PWR_MGMT_1  0x6B
#define REG_USER_CTRL   0x6A
#define REG_CONFIG      0x1A
#define REG_GYRO_CFG    0x1B
#define REG_ACCEL_CFG   0x1C
#define REG_ACCEL_XOUT  0x3B

// ===== 1. Wi-Fi / UDP / Web UI =====
const char* WIFI_SSID     = "thanh";
const char* WIFI_PASS     = "11111111";
const char* WIFI_HOSTNAME = "robot-esp32s3";
const uint16_t UDP_PORT          = 4210;   // ESP32 nghe lenh
const uint16_t PC_BROADCAST_PORT = 4211;   // PC bind de nghe HELLO
// AP uu tien ngoai troi (khong can laptop/Wi-Fi nha): dien thoai ket noi AP nay
const char* AP_SSID = "Robot8_RL";
const char* AP_PASS = "12345678";
const IPAddress AP_IP(192, 168, 4, 1);
const IPAddress AP_MASK(255, 255, 255, 0);
const uint16_t WS_PORT = 81;

// ===== 2. CONSTANTS (giong sim robot8_inner_env.py) =====
const float RL_DT = 0.01f;                  // 100 Hz
const uint32_t RL_DT_US = 10000;
const float WHEEL_RADIUS = 0.04f;
const float WHEEL_VEL_MAX = 19.635f;        // rad/s
const float ACC_CMD_MAX = 45.0f;            // rad/s²
const int32_t MAX_ACCEL_STEPS = 30000;      // 117.8 rad/s² (tran phan cung)
const float SERVO_PWM_FREQ = 50.0f;
const uint8_t SERVO_PWM_RES = 14;
const uint32_t SERVO_MAX_DUTY = (1UL << SERVO_PWM_RES) - 1;
const float SERVO_PERIOD_US = 20000.0f;
const int PWM_MIN_US = 500;
const int PWM_MAX_US = 2500;
const float LEG_RATE_MAX = 0.30f;           // leg/s
const float SERVO_L_LOW_DEG = 105.0f;       // leg=0 -> 105°, leg=1 -> 50°
const float LEG_SPAN_DEG = 55.0f;
const float SERVO_R_LOW_DEG = 70.0f;        // leg=0 -> 70°, leg=1 -> 125°
const float H_MIN = 0.20f, H_MAX = 0.80f;
const float H_DEFAULT = 0.50f;

// 3 diem pitch can bang cua SIM (robot8_constants.md, dh=0)
const float PITCH_SIM_LOW_DEG  = 11.575f;
const float PITCH_SIM_MID_DEG  = 9.897f;
const float PITCH_SIM_HIGH_DEG = 9.492f;

// 3 diem pitch can bang THUC (robot_config.h, rad)
const float PITCH_REAL_LOW_RAD  = PITCH_REAL_EQ_LOW_RAD;
const float PITCH_REAL_MID_RAD  = PITCH_REAL_EQ_MID_RAD;
const float PITCH_REAL_HIGH_RAD = PITCH_REAL_EQ_HIGH_RAD;

// K_ff: dung K_FF_REAL neu co ve hop ly; neu 0/am (chua calib) -> fallback 0.71 (sim)
static const bool  KFF_CALIB_VALID = (K_FF_REAL >= 0.30f && K_FF_REAL <= 1.20f);
static const float KFF_USE = KFF_CALIB_VALID ? K_FF_REAL : 0.71f;

// Gioi han an toan
const float ARM_PITCH_ERR_MAX = 8.0f * DEG_TO_RAD;
const float ARM_ROLL_MAX = 12.0f * DEG_TO_RAD;
const float TILT_PITCH_MAX = 35.0f * DEG_TO_RAD;
const float TILT_ROLL_MAX = 35.0f * DEG_TO_RAD;
const uint32_t PC_WATCHDOG_MS = 400;   // 0.4 s: mat lenh WS/UDP -> v_user=0, wz_user=0

// ===== 3. STATE =====
enum RobotState : uint8_t { ST_DISARMED = 0, ST_DRY = 1, ST_ARMED = 2, ST_TILT = 3 };
RobotState state = ST_DISARMED;
bool dryFlag = false;
uint8_t lastReason = 0;

// PC inputs (tu lenh C, bi watchdog dua v/wz ve 0 neu mat tin hieu)
float ui_v = 0.0f, ui_wz = 0.0f, ui_h = H_DEFAULT, ui_roll = 0.0f;
bool ui_hold_pos = true;
bool ui_roll_level = false;
uint32_t lastPcPacketMs = 0;
bool pcEver = false;

// ===== 3b. DUNG CHUNG 2 NHAN (Core 1: dieu khien 100 Hz | Core 0: mang) =====
// Chi copy vai chuc byte duoi critical section ngan (taskENTER_CRITICAL).
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

struct SharedCmd {
  float v = 0.0f, wz = 0.0f, h = H_DEFAULT, roll = 0.0f;   // lenh dieu khien
  bool holdPos = true, rollLevel = false;
  uint32_t lastCmdMs = 0;      // moc nhan lenh moi nhat (WebSocket hoac UDP)
  bool ever = false;           // da tung nhan lenh
  uint8_t pend = 0;            // bit0 ARM, bit1 DISARM, bit2 REZERO
  uint8_t pendDry = 0;         // 1 -> duoi dryFlag = dryVal
  bool dryVal = false;
  bool pendTune = false;
  float t_mp = 6.0f, t_kp = 0.30f, t_ki = 0.22f, t_vmax = 0.25f, t_wzmax = 1.0f;
};
struct SharedTel {
  uint8_t state = 0, lastReason = 0, rezero = 0;
  bool dry = false, holdPos = true, rollLevel = false;
  float pitchRaw = 0, pitchRl = 0, pitchErr = 0, rollRaw = 0, rollMeas = 0, cmdRoll = 0;
  float legL = 0, legR = 0, h = H_DEFAULT;
  float wMeas0 = 0, wMeas1 = 0, a0 = 0, a1 = 0, wCmd0 = 0, wCmd1 = 0, yaw = 0;
  float vStep = 0, xErrCm = 0, iPitch = 0, iRoll = 0, cmdPitch = 0, cmdWz = 0, gate = 1;
  float loopUs = 0, loopMaxUs = 0, vUser = 0, wzUser = 0;
  float gyroBx = 0, gyroBy = 0, gyroBz = 0;
};
SharedCmd g_cmd;
SharedTel g_tel;

struct MsgRing {
  char b[8][96];
  volatile uint8_t head = 0, tail = 0;
};
MsgRing g_msgs;

// ===== 4. HARDWARE =====
FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *stepperL = NULL;
FastAccelStepper *stepperR = NULL;

WiFiUDP udp;
IPAddress pcIP;
uint16_t pcPort = 0;
bool hasPc = false;
uint32_t lastTelemetryMs = 0;
uint32_t lastHelloMs = 0;
uint32_t lastWifiTryMs = 0;
bool wifiUp = false;

// ---- Web UI (Core 0): HTTP port 80 + WebSocket port 81 ----
WebServer webServer(80);
WsMini ws(WS_PORT);
uint32_t lastWsTelMs = 0;

// ===== 5. IMU (bo loc CF 100 Hz giong env/Calib) =====
const uint32_t IMU_PERIOD_US = 4000;   // raw 250 Hz
const float COMP_ALPHA = 0.98f;
const float IMU_CF_SUBSTEP = 0.005f;
const int IMU_CF_SUBSTEPS = 2;
const uint8_t IMU_DLPF_CFG = 0x03;     // 41 Hz

bool imuOk = false;
float imuPitch = 0.0f, imuRoll = 0.0f;
float imuGx = 0.0f, imuGy = 0.0f, imuGz = 0.0f;
float rawGx = 0.0f, rawGy = 0.0f, rawGz = 0.0f;
float gyroBiasX = GYRO_BIAS_X;
float gyroBiasY = GYRO_BIAS_Y;
float gyroBiasZ = GYRO_BIAS_Z;
float imuAccPitchRaw = 0.0f, imuAccRollRaw = 0.0f;
uint32_t lastImuUs = 0;

// ===== 6. SERVO =====
float curLegL = H_DEFAULT, curLegR = H_DEFAULT;
uint32_t lastServoDutyL = 0xFFFFFFFF, lastServoDutyR = 0xFFFFFFFF;
float disLegH = H_DEFAULT;   // ramp chieu cao trong DISARMED

// ===== 7. CONTROLLERS (port 1:1 tu controllers_robot8.py) =====
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

float wrap_pi(float a) {
  while (a > (float)PI) a -= 2.0f * (float)PI;
  while (a < -(float)PI) a += 2.0f * (float)PI;
  return a;
}

float interp3h(float h, float ylo, float ymid, float yhi) {
  if (h <= 0.50f) {
    float t = clampf((h - 0.20f) / 0.30f, 0.0f, 1.0f);
    return ylo + t * (ymid - ylo);
  } else {
    float t = clampf((h - 0.50f) / 0.30f, 0.0f, 1.0f);
    return ymid + t * (yhi - ymid);
  }
}

struct RollPriorityLegController {
  float k_ff = 0.71f;
  float kp_roll = 0.15f, ki_roll = 2.0f, kd_roll = 0.02f;
  float deadband = 0.8f * DEG_TO_RAD;
  float h_rate_max = 0.30f, dh_rate_max = 0.80f;
  float dh_max = 0.30f;
  float gyro_lpf_alpha = 0.30f;
  float roll_cmd_rate_max = 25.0f * DEG_TO_RAD;   // rad/s: ramp roll_cmd -> trieu tieu overshoot
  float h_ramp = 0.5f, dh_ramp = 0.0f, i_roll = 0.0f, roll_rate_f = 0.0f;
  float roll_cmd_ramp = 0.0f;

  void init(float kff) {
    k_ff = kff;
    reset(0.5f);
  }
  void reset(float h) {
    h_ramp = clampf(h, H_MIN, H_MAX);
    dh_ramp = 0.0f;
    i_roll = 0.0f;
    roll_rate_f = 0.0f;
    roll_cmd_ramp = 0.0f;
  }
  // level_en=false: khong PD+I (i_roll=0), dh = K_ff*roll_cmd (cmd_roll=0 -> dh=0),
  //                van nang ha h binh thuong.
  void step(float h_cmd, float roll_cmd, float roll_meas, float gyro_x, float dt,
            float pitch, float gyro_y, float gyro_z, bool level_en,
            float &outL, float &outR) {
    float h_target = clampf(h_cmd, H_MIN, H_MAX);
    float dh_target;
    if (level_en) {
      // ramp roll_cmd -> tranh buoc nhay cmd khien roll vot qua (quet shin)
      roll_cmd_ramp += clampf(roll_cmd - roll_cmd_ramp, -roll_cmd_rate_max * dt, roll_cmd_rate_max * dt);
      float rc = roll_cmd_ramp;
      // roll_rate = gx + tan(pitch) * (gy*sin(roll) + gz*cos(roll)), loc LPF alpha=0.3
      float roll_rate = gyro_x + tanf(pitch) * (gyro_y * sinf(roll_meas) + gyro_z * cosf(roll_meas));
      roll_rate_f += gyro_lpf_alpha * (roll_rate - roll_rate_f);
      float e_roll = rc - roll_meas;
      float e_db = 0.0f;
      if (fabsf(e_roll) <= deadband) {
        e_db = 0.0f;   // dong bang i_roll trong deadband
      } else {
        e_db = e_roll - copysignf(deadband, e_roll);
        i_roll = clampf(i_roll + ki_roll * e_db * dt, -dh_max, dh_max);
      }
      dh_target = clampf(k_ff * rc + i_roll + kp_roll * e_db - kd_roll * roll_rate_f,
                         -dh_max, dh_max);
    } else {
      i_roll = 0.0f;
      roll_rate_f = 0.0f;
      dh_target = clampf(k_ff * roll_cmd, -dh_max, dh_max);
    }
    h_ramp += clampf(h_target - h_ramp, -h_rate_max * dt, h_rate_max * dt);
    dh_ramp += clampf(dh_target - dh_ramp, -dh_rate_max * dt, dh_rate_max * dt);
    float h_eff = clampf(h_ramp, H_MIN + fabsf(dh_ramp), H_MAX - fabsf(dh_ramp));
    outL = clampf(h_eff + dh_ramp, 0.0f, 1.0f);
    outR = clampf(h_eff - dh_ramp, 0.0f, 1.0f);
  }
};

// S4: vong ngoai "uu tien thang bang #1" — port 1:1 tu controllers_robot8.py
// BalanceFirstDriveController (thay PositionHoldController: bo ghim x_ref, velocity PI +
// cong uu tien thang bang + xa nhanh i_pitch 2x khi vuot dinh doc).
struct BalanceFirstDriveController {
  float kp_v_stand = 0.28f, ki_v_stand = 0.14f, kp_v_drive = 0.30f, ki_v_drive = 0.22f;
  float pitch_max = 11.5f * DEG_TO_RAD, i_pitch_max = 10.0f * DEG_TO_RAD;
  float v_accel = 0.35f, v_brake_lo = 0.35f, v_brake_hi = 0.22f, v_max = 0.30f;
  float deadband_v = 0.02f;
  float gate_err_start = 3.5f * DEG_TO_RAD, gate_err_span = 4.5f * DEG_TO_RAD;
  float gate_gyro_max = 1.0f, discharge_gain = 2.0f, v_drive_on = 0.01f;
  float x_start = 0.0f, i_pitch = 0.0f, v_drive = 0.0f, v_err = 0.0f, gate = 1.0f;
  bool frozen = false, drive_mode = false;

  void init() { reset(0.0f); }
  void reset(float x_step) {
    x_start = x_step;            // chi de bao cao do troi (KHONG dua vao dieu khien)
    i_pitch = 0.0f;
    v_drive = 0.0f;
    v_err = 0.0f;
    gate = 1.0f;
    frozen = false;
    drive_mode = false;
  }
  float brake_accel(float h_cmd) {
    float f = clampf((h_cmd - 0.20f) / 0.60f, 0.0f, 1.0f);
    return v_brake_lo + f * (v_brake_hi - v_brake_lo);
  }
  float step(float v_user, float v_step, float h_cmd, float pitch_err, float gyro_y, float dt) {
    v_user = clampf(v_user, -v_max, v_max);
    // ---- ramp v_drive (khong co x_ref)
    float a;
    if (fabsf(v_user) > 1e-4f) {
      a = (fabsf(v_user) < fabsf(v_drive) || v_user * v_drive < 0.0f)
              ? brake_accel(h_cmd) : v_accel;
      v_drive += clampf(v_user - v_drive, -a * dt, a * dt);
    } else {
      a = brake_accel(h_cmd);
      v_drive += clampf(0.0f - v_drive, -a * dt, a * dt);
    }
    bool drive = (fabsf(v_user) > 1e-4f) || (fabsf(v_drive) >= v_drive_on);
    drive_mode = drive;
    float kp_v = drive ? kp_v_drive : kp_v_stand;
    float ki_v = drive ? ki_v_drive : ki_v_stand;
    float ve = v_drive - v_step;
    v_err = ve;

    // ---- cong uu tien thang bang
    float pe = fabsf(pitch_err);
    float gy = fabsf(gyro_y);
    gate = clampf(1.0f - (pe - gate_err_start) / gate_err_span, 0.0f, 1.0f);
    frozen = (pe > gate_err_start) || (gy > gate_gyro_max);

    if (!frozen) {
      bool ramping = fabsf(v_drive - v_user) > 0.01f;
      bool db_ok = drive || (fabsf(ve) > deadband_v);   // deadband +-0.02 m/s chi che do dung
      if (ramping && fabsf(ve) <= 0.10f) {
        // dang ramp ga/phanh va sai so nho -> DONG BANG i_pitch (dung giua doc khong tut)
      } else if (db_ok) {
        float ki_eff = (fabsf(i_pitch) > 1e-9f && i_pitch * ve < 0.0f
                        && (fabsf(ve) > 0.10f || !ramping))
                           ? discharge_gain * ki_v : ki_v;
        float out_pre = gate * kp_v * ve + i_pitch;
        bool sat_hi = ((out_pre >= pitch_max) || (i_pitch >= i_pitch_max)) && ve > 0.0f;
        bool sat_lo = ((out_pre <= -pitch_max) || (i_pitch <= -i_pitch_max)) && ve < 0.0f;
        if (!(sat_hi || sat_lo)) {
          i_pitch = clampf(i_pitch + ki_eff * ve * dt, -i_pitch_max, i_pitch_max);
        }
      }
    }
    float cmd_pitch = gate * kp_v * ve + i_pitch;
    return clampf(cmd_pitch, -pitch_max, pitch_max);
  }
};

struct YawController {
  float kp_yaw = 1.0f, wz_accel = 3.0f, wz_max = 2.0f;
  float yaw_ref = 0.0f, wz_drive = 0.0f;
  void init() { reset(0.0f); }
  void reset(float yaw_meas) {
    yaw_ref = yaw_meas;
    wz_drive = 0.0f;
  }
  float step(float wz_user, float yaw_meas, float dt) {
    float cmd;
    if (fabsf(wz_user) > 1e-4f) {
      wz_drive += clampf(wz_user - wz_drive, -wz_accel * dt, wz_accel * dt);
      yaw_ref = yaw_meas;
      cmd = wz_drive;
    } else {
      wz_drive += clampf(0.0f - wz_drive, -wz_accel * dt, wz_accel * dt);
      cmd = kp_yaw * wrap_pi(yaw_ref - yaw_meas);
    }
    return clampf(cmd, -wz_max, wz_max);
  }
};

RollPriorityLegController legCtrl;
BalanceFirstDriveController posCtrl;
YawController yawCtrl;

// ===== 8. RUNTIME STATE =====
float legL = H_DEFAULT, legR = H_DEFAULT;
float cmdPitchCur = 0.0f, cmdWzCur = 0.0f;
float prevA[2] = {0.0f, 0.0f};
float wCmd[2] = {0.0f, 0.0f};
float wMeas[2] = {0.0f, 0.0f};
float thetaPrev[2] = {0.0f, 0.0f};
float xStepPrev = 0.0f;
float vStep = 0.0f;
float yawEst = 0.0f;
float loopUs = 0.0f, loopMaxUs = 0.0f;
uint32_t tickCount = 0;
// measured values luu lai cho telemetry / arm gate: cap nhat moi tick 100 Hz
float mPitchRaw = 0.0f, mPitchRl = 0.0f, mPitchErr = 0.0f;
float mRollRaw = 0.0f, mRollMeas = 0.0f;
float mH = H_DEFAULT;

// re-zero gyro (chi khi DISARMED)
bool rezeroActive = false;
int rezeroN = 0;
float rezeroSx = 0.0f, rezeroSy = 0.0f, rezeroSz = 0.0f;

// ===== 9. HELPER SERVO / STEPPER =====
uint32_t degToDuty(float deg) {
  deg = clampf(deg, 0.0f, 180.0f);
  float pulseUs = PWM_MIN_US + (deg / 180.0f) * (PWM_MAX_US - PWM_MIN_US);
  return (uint32_t)lroundf((pulseUs / SERVO_PERIOD_US) * SERVO_MAX_DUTY);
}

float legToDegL(float leg) {
  leg = clampf(leg, 0.0f, 1.0f);
  float d = SERVO_L_LOW_DEG - LEG_SPAN_DEG * leg + SERVO_L_TRIM;
  return clampf(d, 50.0f, 105.0f);
}

float legToDegR(float leg) {
  leg = clampf(leg, 0.0f, 1.0f);
  float d = SERVO_R_LOW_DEG + LEG_SPAN_DEG * leg + SERVO_R_TRIM;
  return clampf(d, 70.0f, 125.0f);
}

void servoWrite(float lL, float lR) {
  uint32_t dL = degToDuty(legToDegL(lL));
  uint32_t dR = degToDuty(legToDegR(lR));
  if (dL != lastServoDutyL) { ledcWrite(SERVO_PIN_L, dL); lastServoDutyL = dL; }
  if (dR != lastServoDutyR) { ledcWrite(SERVO_PIN_R, dR); lastServoDutyR = dR; }
}

void initSteppers() {
  engine.init();
  stepperL = engine.stepperConnectToPin(STEP_PIN_L);
  stepperR = engine.stepperConnectToPin(STEP_PIN_R);
  if (stepperL) {
    stepperL->setDirectionPin(DIR_PIN_L, !INVERT_WHEEL_L);
    stepperL->setSpeedInHz((uint32_t)(WHEEL_VEL_MAX * STEPS_PER_RAD));
    stepperL->setAcceleration(MAX_ACCEL_STEPS);
  }
  if (stepperR) {
    stepperR->setDirectionPin(DIR_PIN_R, !INVERT_WHEEL_R);
    stepperR->setSpeedInHz((uint32_t)(WHEEL_VEL_MAX * STEPS_PER_RAD));
    stepperR->setAcceleration(MAX_ACCEL_STEPS);
  }
}

// lenh toc do w_std (rad/s, quy uoc + = tien) cho 1 banh
void setWheel(FastAccelStepper *st, float w_std) {
  if (!st) return;
  if (fabsf(w_std) < 0.03f) {
    if (st->isRunning()) st->stopMove();
    return;
  }
  float sps = fabsf(w_std) * STEPS_PER_RAD;
  if (sps > (float)((uint32_t)(WHEEL_VEL_MAX * STEPS_PER_RAD))) sps = WHEEL_VEL_MAX * STEPS_PER_RAD;
  if (sps < 1.0f) sps = 1.0f;
  st->setSpeedInHz((uint32_t)sps);
  if (w_std > 0.0f) st->runForward();
  else st->runBackward();
}

void stopWheelsSoft() {
  if (stepperL && stepperL->isRunning()) stepperL->stopMove();
  if (stepperR && stepperR->isRunning()) stepperR->stopMove();
  wCmd[0] = wCmd[1] = 0.0f;
}

void stopWheelsHard() {
  if (stepperL) stepperL->forceStopAndNewPosition(stepperL->getCurrentPosition());
  if (stepperR) stepperR->forceStopAndNewPosition(stepperR->getCurrentPosition());
  wCmd[0] = wCmd[1] = 0.0f;
}

// ===== 10. IMU (SPI, GY-6500; ky hieu lay tu robot_config.h) =====
void imuWriteReg(uint8_t reg, uint8_t data) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(IMU_CS_PIN, LOW);
  SPI.transfer(reg & 0x7F);
  SPI.transfer(data);
  digitalWrite(IMU_CS_PIN, HIGH);
  SPI.endTransaction();
}

uint8_t imuReadReg(uint8_t reg) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(IMU_CS_PIN, LOW);
  SPI.transfer(reg | 0x80);
  uint8_t val = SPI.transfer(0x00);
  digitalWrite(IMU_CS_PIN, HIGH);
  SPI.endTransaction();
  return val;
}

// doc raw + ap dung swap/sign cua robot_config.h; khong tru bias
void imuReadRaw(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  uint8_t raw[14];
  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(IMU_CS_PIN, LOW);
  SPI.transfer(REG_ACCEL_XOUT | 0x80);
  for (uint8_t i = 0; i < 14; i++) raw[i] = SPI.transfer(0x00);
  digitalWrite(IMU_CS_PIN, HIGH);
  SPI.endTransaction();
  int16_t rax = (int16_t)((raw[0] << 8) | raw[1]);
  int16_t ray = (int16_t)((raw[2] << 8) | raw[3]);
  int16_t raz = (int16_t)((raw[4] << 8) | raw[5]);
  int16_t rgx = (int16_t)((raw[8] << 8) | raw[9]);
  int16_t rgy = (int16_t)((raw[10] << 8) | raw[11]);
  int16_t rgz = (int16_t)((raw[12] << 8) | raw[13]);
  ax = rax / 8192.0f;                 // ±4g
  ay = ray / 8192.0f;
  az = raz / 8192.0f;
  gx = (rgx / 65.5f) * DEG_TO_RAD;    // ±500°/s
  gy = (rgy / 65.5f) * DEG_TO_RAD;
  gz = (rgz / 65.5f) * DEG_TO_RAD;
  if (IMU_SWAP_XY) {
    float t;
    t = ax; ax = ay; ay = t;
    t = gx; gx = gy; gy = t;
  }
  ax *= IMU_ACC_SIGN_X; ay *= IMU_ACC_SIGN_Y; az *= IMU_ACC_SIGN_Z;
  gx *= IMU_GYRO_SIGN_X; gy *= IMU_GYRO_SIGN_Y; gz *= IMU_GYRO_SIGN_Z;
}

void initIMU() {
  pinMode(IMU_CS_PIN, OUTPUT);
  digitalWrite(IMU_CS_PIN, HIGH);
  SPI.begin(IMU_SCK_PIN, IMU_MISO_PIN, IMU_MOSI_PIN, IMU_CS_PIN);
  imuWriteReg(REG_PWR_MGMT_1, 0x01);
  delay(50);
  imuWriteReg(REG_USER_CTRL, 0x10);
  imuWriteReg(REG_CONFIG, IMU_DLPF_CFG);
  imuWriteReg(REG_GYRO_CFG, 0x08);
  imuWriteReg(REG_ACCEL_CFG, 0x08);
  delay(20);
  uint8_t whoami = imuReadReg(REG_WHO_AM_I);
  imuOk = (whoami != 0x00 && whoami != 0xFF);
}

void readIMU250() {
  if (!imuOk) return;
  uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastImuUs) < IMU_PERIOD_US) return;
  lastImuUs = nowUs;
  float ax, ay, az, gx, gy, gz;
  imuReadRaw(ax, ay, az, gx, gy, gz);
  rawGx = gx; rawGy = gy; rawGz = gz;           // dung cho Re-zero Gyro
  imuGx = gx - gyroBiasX;
  imuGy = gy - gyroBiasY;
  imuGz = gz - gyroBiasZ;
  imuAccRollRaw  = atan2f(ay, az);
  imuAccPitchRaw = atan2f(-ax, sqrtf(ay * ay + az * az));
}

// bo loc CF 100 Hz (giong env/Calib): alpha=0.98, 2 substep x 5 ms
void applyImuFilter() {
  if (!imuOk) return;
  for (int i = 0; i < IMU_CF_SUBSTEPS; i++) {
    imuPitch = COMP_ALPHA * (imuPitch + imuGy * IMU_CF_SUBSTEP) + (1.0f - COMP_ALPHA) * imuAccPitchRaw;
    imuRoll  = COMP_ALPHA * (imuRoll  + imuGx * IMU_CF_SUBSTEP) + (1.0f - COMP_ALPHA) * imuAccRollRaw;
  }
}

// ===== 11. STATE TRANSITIONS =====
void sendMsg(const char *text);   // forward

void syncMeasurementBaseline() {
  int32_t pL = stepperL ? stepperL->getCurrentPosition() : 0;
  int32_t pR = stepperR ? stepperR->getCurrentPosition() : 0;
  thetaPrev[0] = pL / STEPS_PER_RAD;
  thetaPrev[1] = pR / STEPS_PER_RAD;
  float x = 0.5f * (thetaPrev[0] + thetaPrev[1]) * WHEEL_RADIUS;
  xStepPrev = x;
  vStep = 0.0f;
  wMeas[0] = wMeas[1] = 0.0f;
}

void resetRunIntegrals() {
  prevA[0] = prevA[1] = 0.0f;
  wCmd[0] = wCmd[1] = 0.0f;
  cmdPitchCur = 0.0f;
  cmdWzCur = 0.0f;
  posCtrl.reset(xStepPrev);
  yawCtrl.reset(yawEst);
  legCtrl.reset(clampf(0.5f * (legL + legR), H_MIN, H_MAX));
  syncMeasurementBaseline();
}

void enterDisarmed() {
  stopWheelsSoft();
  state = ST_DISARMED;
  disLegH = clampf(0.5f * (legL + legR), H_MIN, H_MAX);
  legCtrl.reset(disLegH);
  posCtrl.reset(xStepPrev);
  yawCtrl.reset(yawEst);
  prevA[0] = prevA[1] = 0.0f;
  cmdPitchCur = 0.0f;
  cmdWzCur = 0.0f;
  syncMeasurementBaseline();
}

void enterDry() {
  // vao DRY_RUN: khong can gate, banh khoa = 0
  stopWheelsSoft();
  resetRunIntegrals();
  state = ST_DRY;
  lastReason = 0;
  sendMsg("DRY_RUN (banh khoa, chi test chieu RL)");
}

void enterArmed() {
  resetRunIntegrals();
  state = ST_ARMED;
  lastReason = 0;
  sendMsg("ARMED");
}

void enterTiltStop(uint8_t why) {
  stopWheelsHard();
  prevA[0] = prevA[1] = 0.0f;
  wCmd[0] = wCmd[1] = 0.0f;
  posCtrl.reset(xStepPrev);
  yawCtrl.reset(yawEst);
  legCtrl.i_roll = 0.0f;
  legCtrl.roll_rate_f = 0.0f;
  state = ST_TILT;
  lastReason = why;
  char msg[96];
  if (why == 3) snprintf(msg, sizeof(msg), "TILT_STOP: |pitch_err| > %.0fdeg", TILT_PITCH_MAX * RAD_TO_DEG);
  else snprintf(msg, sizeof(msg), "TILT_STOP: |roll_meas - cmd_roll| > %.0fdeg", TILT_ROLL_MAX * RAD_TO_DEG);
  sendMsg(msg);
}

// ===== 12. 100 Hz CONTROL TICK =====
void runTick() {
  uint32_t t0 = micros();

  // ---- 1) doc SharedCmd + xu ly yeu cau (ARM/DISARM/DRY/REZERO/TUNE) tren Core 1 ----
  SharedCmd c;
  uint8_t pend, pendDry;
  bool dryVal, pendTune;
  float tmp_mp, tmp_kp, tmp_ki, tmp_vmax, tmp_wzmax;
  taskENTER_CRITICAL(&g_mux);
  c = g_cmd;
  pend = g_cmd.pend; g_cmd.pend = 0;
  pendDry = g_cmd.pendDry; g_cmd.pendDry = 0;
  dryVal = g_cmd.dryVal;
  pendTune = g_cmd.pendTune; g_cmd.pendTune = false;
  tmp_mp = g_cmd.t_mp; tmp_kp = g_cmd.t_kp; tmp_ki = g_cmd.t_ki;
  tmp_vmax = g_cmd.t_vmax; tmp_wzmax = g_cmd.t_wzmax;
  taskEXIT_CRITICAL(&g_mux);

  ui_v = c.v; ui_wz = c.wz; ui_h = c.h; ui_roll = c.roll;
  ui_hold_pos = c.holdPos; ui_roll_level = c.rollLevel;
  bool cmdTimeout = c.ever && (millis() - c.lastCmdMs > PC_WATCHDOG_MS);

  if (pendDry) {
    if (state == ST_DISARMED) dryFlag = dryVal;
    else sendMsg("DRY chi doi duoc khi DISARMED");
  }
  if (pend & 1) {   // ARM
    if (state != ST_DISARMED) {
      sendMsg("ARM: dang o trang thai khac DISARMED");
    } else if (!imuOk || tickCount < 50) {
      sendMsg("ARM tu choi: IMU chua san sang");
    } else if (dryFlag) {
      enterDry();
    } else if (fabsf(mPitchErr) > ARM_PITCH_ERR_MAX) {
      lastReason = 1;
      char msg[120];
      snprintf(msg, sizeof(msg), "ARM TU CHOI: |pitch_err|=%.1f deg > 8 deg (giu thang dung)",
               mPitchErr * RAD_TO_DEG);
      sendMsg(msg);
    } else if (fabsf(mRollMeas) > ARM_ROLL_MAX) {
      lastReason = 2;
      char msg[120];
      snprintf(msg, sizeof(msg), "ARM TU CHOI: |roll|=%.1f deg > 12 deg (giu thang)",
               mRollMeas * RAD_TO_DEG);
      sendMsg(msg);
    } else {
      enterArmed();
    }
  }
  if (pend & 2) {   // DISARM / STOP
    if (state != ST_DISARMED) { enterDisarmed(); sendMsg("DISARMED"); }
  }
  if (pend & 4) {   // REZERO
    if (state != ST_DISARMED) {
      sendMsg("REZERO chi khi DISARMED");
    } else {
      rezeroActive = true;
      rezeroN = 0;
      rezeroSx = rezeroSy = rezeroSz = 0.0f;
      sendMsg("REZERO started: giu xe im 3 s");
    }
  }
  if (pendTune) {
    posCtrl.pitch_max = tmp_mp * DEG_TO_RAD;
    posCtrl.kp_v_drive = tmp_kp;
    posCtrl.ki_v_drive = tmp_ki;
    posCtrl.v_max = tmp_vmax;
    yawCtrl.wz_max = tmp_wzmax;
    lastReason = 6;
    char msg[150];
    snprintf(msg, sizeof(msg), "TUNE: max_pitch=%.1f deg kp_v=%.3f ki_v=%.3f v_max=%.2f wz_max=%.2f",
             posCtrl.pitch_max * RAD_TO_DEG, posCtrl.kp_v_drive, posCtrl.ki_v_drive,
             posCtrl.v_max, yawCtrl.wz_max);
    sendMsg(msg);
  }

  if (!imuOk) { return; }
  applyImuFilter();

  float pitchRaw = imuPitch;
  float rollRaw = imuRoll;
  float gx = imuGx, gy = imuGy, gz = imuGz;
  float rollMeas = rollRaw - ROLL_OFFSET_RAD;

  // --- wheels: do vi tri/toc do thuc tu FastAccelStepper (quy uoc doi xung) ---
  int32_t pL = stepperL ? stepperL->getCurrentPosition() : 0;
  int32_t pR = stepperR ? stepperR->getCurrentPosition() : 0;
  float thL = (float)pL / STEPS_PER_RAD;
  float thR = (float)pR / STEPS_PER_RAD;
  wMeas[0] = (thL - thetaPrev[0]) / RL_DT;
  wMeas[1] = (thR - thetaPrev[1]) / RL_DT;
  thetaPrev[0] = thL;
  thetaPrev[1] = thR;
  float xStep = 0.5f * (thL + thR) * WHEEL_RADIUS;
  vStep = (xStep - xStepPrev) / RL_DT;
  xStepPrev = xStep;

  // --- yaw est: tich phan gyro world-Z (dung pitch/roll thuc) ---
  float gyroWz = -sinf(pitchRaw) * gx
               + cosf(pitchRaw) * sinf(rollRaw) * gy
               + cosf(pitchRaw) * cosf(rollRaw) * gz;
  yawEst = wrap_pi(yawEst + gyroWz * RL_DT);

  // pitch_rl tam tinh voi h hien tai (cho vong chan)
  float hPrev = 0.5f * (legL + legR);
  float peqSimPrev = interp3h(hPrev, PITCH_SIM_LOW_DEG * DEG_TO_RAD,
                              PITCH_SIM_MID_DEG * DEG_TO_RAD, PITCH_SIM_HIGH_DEG * DEG_TO_RAD);
  float peqRealPrev = interp3h(hPrev, PITCH_REAL_LOW_RAD, PITCH_REAL_MID_RAD, PITCH_REAL_HIGH_RAD);
  float pitchRl = pitchRaw + (peqSimPrev - peqRealPrev);
  float pitchErr = pitchRl - peqSimPrev;

  mPitchRaw = pitchRaw; mRollRaw = rollRaw; mRollMeas = rollMeas; mH = hPrev;
  mPitchRl = pitchRl; mPitchErr = pitchErr;

  if (state == ST_DISARMED) {
    // stepper dung; servo dua em ve h=0.50; re-zero gyro neu dang chay
    if (stepperL && stepperL->isRunning()) stepperL->stopMove();
    if (stepperR && stepperR->isRunning()) stepperR->stopMove();
    disLegH += clampf(H_DEFAULT - disLegH, -LEG_RATE_MAX * RL_DT, LEG_RATE_MAX * RL_DT);
    legL = legR = disLegH;
    servoWrite(legL, legR);
    cmdPitchCur = 0.0f; cmdWzCur = 0.0f;
    if (rezeroActive) {
      rezeroSx += rawGx; rezeroSy += rawGy; rezeroSz += rawGz;
      rezeroN++;
      if (rezeroN >= 300) {          // 3 s @100 Hz
        rezeroActive = false;
        gyroBiasX = rezeroSx / rezeroN;
        gyroBiasY = rezeroSy / rezeroN;
        gyroBiasZ = rezeroSz / rezeroN;
        lastReason = 5;
        char msg[100];
        snprintf(msg, sizeof(msg), "REZERO done: bx=%.5f by=%.5f bz=%.5f rad/s",
                 gyroBiasX, gyroBiasY, gyroBiasZ);
        sendMsg(msg);
      }
    }
  } else if (state == ST_TILT) {
    // do stepper, giu chan o vi tri hien tai (khong goi servoWrite)
    cmdPitchCur = 0.0f; cmdWzCur = 0.0f;
  } else {
    // ---- DRY_RUN hoac ARMED: 3 vong ngoai + RL ----
    // Watchdog 0.4 s: mat lenh tu WebSocket/UDP -> v_user=0, wz_user=0 (dung giu thang bang tai cho)
    float vUserEff = ui_v;
    float wzUserEff = ui_wz;
    if (cmdTimeout) {
      vUserEff = 0.0f; wzUserEff = 0.0f;
    }

    // BalanceFirstDriveController (cmd_pitch) — S4: uu tien thang bang #1
    // Cong thang bang do sai so TRACKING cua RL: (pitch_rl - pitch_eq) - cmd_pitch (truoc).
    // Dung sai so truc tiep voi diem can bang (pitchErr) se khoa i_pitch tren doc -> khong leo duoc.
    if (ui_hold_pos) {
      float pitchErrGate = mPitchErr - cmdPitchCur;
      cmdPitchCur = posCtrl.step(vUserEff, vStep, ui_h, pitchErrGate, gy, RL_DT);
    } else {
      posCtrl.reset(xStep);
      cmdPitchCur = 0.0f;
    }
    // YawController (cmd_wz)
    cmdWzCur = yawCtrl.step(wzUserEff, yawEst, RL_DT);

    // RollPriorityLegController (leg_L, leg_R)
    float newL, newR;
    legCtrl.step(ui_h, ui_roll, rollMeas, gx, RL_DT, pitchRl, gy, gz, ui_roll_level, newL, newR);
    legL = newL; legR = newR;
    servoWrite(legL, legR);

    // cap nhat pitch_rl theo h moi (h = 0.5*(legL+legR))
    float hNew = 0.5f * (legL + legR);
    float peqSim = interp3h(hNew, PITCH_SIM_LOW_DEG * DEG_TO_RAD,
                            PITCH_SIM_MID_DEG * DEG_TO_RAD, PITCH_SIM_HIGH_DEG * DEG_TO_RAD);
    float peqReal = interp3h(hNew, PITCH_REAL_LOW_RAD, PITCH_REAL_MID_RAD, PITCH_REAL_HIGH_RAD);
    pitchRl = pitchRaw + (peqSim - peqReal);
    pitchErr = pitchRl - peqSim;      // = pitchRaw - peqReal
    mPitchRl = pitchRl; mPitchErr = pitchErr; mH = hNew;

    // RL obs 14 chieu (dung thu tu robot8_inner_env.py)
    float obs[14];
    obs[0]  = pitchRl;
    obs[1]  = rollMeas;
    obs[2]  = gx;
    obs[3]  = gy;
    obs[4]  = gz;
    obs[5]  = wMeas[0] / WHEEL_VEL_MAX;
    obs[6]  = wMeas[1] / WHEEL_VEL_MAX;
    obs[7]  = legL;
    obs[8]  = legR;
    obs[9]  = prevA[0];
    obs[10] = prevA[1];
    obs[11] = cmdPitchCur;
    obs[12] = ui_roll;
    obs[13] = cmdWzCur;

    float act[2];
    rl_infer(obs, act);

    // tich phan gia toc -> w_cmd
    wCmd[0] = clampf(wCmd[0] + act[0] * ACC_CMD_MAX * RL_DT, -WHEEL_VEL_MAX, WHEEL_VEL_MAX);
    wCmd[1] = clampf(wCmd[1] + act[1] * ACC_CMD_MAX * RL_DT, -WHEEL_VEL_MAX, WHEEL_VEL_MAX);
    prevA[0] = act[0];
    prevA[1] = act[1];

    if (state == ST_ARMED) {
      if (fabsf(pitchErr) > TILT_PITCH_MAX) {
        enterTiltStop(3);
      } else if (fabsf(rollMeas - ui_roll) > TILT_ROLL_MAX) {
        enterTiltStop(4);
      } else {
        setWheel(stepperL, wCmd[0]);
        setWheel(stepperR, wCmd[1]);
      }
    } else {
      // DRY_RUN: khoa toc do stepper = 0
      if (stepperL && stepperL->isRunning()) stepperL->stopMove();
      if (stepperR && stepperR->isRunning()) stepperR->stopMove();
    }
  }

  loopUs = (float)(micros() - t0);
  if (loopUs > loopMaxUs) loopMaxUs = loopUs;

  // ---- 3) day telemetry sang Core 0 (copy duoi critical section ngan) ----
  taskENTER_CRITICAL(&g_mux);
  g_tel.state = (uint8_t)state;
  g_tel.lastReason = lastReason;
  g_tel.rezero = rezeroActive ? 1 : 0;
  g_tel.dry = dryFlag;
  g_tel.holdPos = ui_hold_pos;
  g_tel.rollLevel = ui_roll_level;
  g_tel.pitchRaw = mPitchRaw; g_tel.pitchRl = mPitchRl; g_tel.pitchErr = mPitchErr;
  g_tel.rollRaw = mRollRaw; g_tel.rollMeas = mRollMeas; g_tel.cmdRoll = ui_roll;
  g_tel.legL = legL; g_tel.legR = legR;
  g_tel.h = ui_h;
  g_tel.wMeas0 = wMeas[0]; g_tel.wMeas1 = wMeas[1];
  g_tel.a0 = prevA[0]; g_tel.a1 = prevA[1];
  g_tel.wCmd0 = wCmd[0]; g_tel.wCmd1 = wCmd[1];
  g_tel.yaw = yawEst;
  g_tel.vStep = vStep;
  g_tel.xErrCm = (posCtrl.x_start - xStepPrev) * 100.0f;
  g_tel.iPitch = posCtrl.i_pitch;
  g_tel.iRoll = legCtrl.i_roll;
  g_tel.cmdPitch = cmdPitchCur;
  g_tel.cmdWz = cmdWzCur;
  g_tel.gate = posCtrl.gate;
  g_tel.loopUs = loopUs;
  g_tel.loopMaxUs = loopMaxUs;
  g_tel.vUser = ui_v;
  g_tel.wzUser = ui_wz;
  g_tel.gyroBx = gyroBiasX; g_tel.gyroBy = gyroBiasY; g_tel.gyroBz = gyroBiasZ;
  if ((tickCount % 10) == 9) loopMaxUs = 0.0f;   // cua so max ~100 ms
  taskEXIT_CRITICAL(&g_mux);
  tickCount++;
}

// ===== 13. UDP / Wi-Fi =====
void replyToPc(const char *msg) {
  if (!hasPc) return;
  udp.beginPacket(pcIP, pcPort);
  udp.write((const uint8_t *)msg, strlen(msg));
  udp.endPacket();
}

// sendMsg(): day vao hang doi (goi duoc tu Core 1 — chi critical section ngan, KHONG mang/Serial)
void sendMsg(const char *text) {
  taskENTER_CRITICAL(&g_mux);
  uint8_t next = (uint8_t)((g_msgs.head + 1) % 8);
  if (next != g_msgs.tail) {
    strncpy(g_msgs.b[g_msgs.head], text, 95);
    g_msgs.b[g_msgs.head][95] = 0;
    g_msgs.head = next;
  }
  taskEXIT_CRITICAL(&g_mux);
}

SharedTel snapshotTel() {
  SharedTel t;
  taskENTER_CRITICAL(&g_mux);
  t = g_tel;
  taskEXIT_CRITICAL(&g_mux);
  return t;
}

// Telemetry UDP cu (R,... 34 truong) cho ui_real_robot8.py — doc snapshot tu Core 1
void sendTelemetry() {
  if (!hasPc) return;
  SharedTel t = snapshotTel();
  char line[480];
  int n = snprintf(
      line, sizeof(line),
      "R,%u,%lu,%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.3f,%.3f,%.4f,%.4f,%.2f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%d,%d,%d,%.3f,%u,%d,%.5f,%.5f,%.5f,%.3f\n",
      (unsigned)t.state,
      (unsigned long)t.loopUs,
      (unsigned long)t.loopMaxUs,
      t.pitchRaw * RAD_TO_DEG,
      t.pitchRl * RAD_TO_DEG,
      t.pitchErr * RAD_TO_DEG,
      t.rollRaw * RAD_TO_DEG,
      t.rollMeas * RAD_TO_DEG,
      t.cmdRoll * RAD_TO_DEG,
      t.legL, t.legR,
      t.wMeas0, t.wMeas1,
      t.a0, t.a1,
      t.xErrCm,
      t.iPitch * RAD_TO_DEG,
      t.iRoll,
      t.cmdPitch * RAD_TO_DEG,
      t.cmdWz,
      t.vStep,
      t.wCmd0, t.wCmd1,
      t.yaw * RAD_TO_DEG,
      t.dry ? 1 : 0,
      t.holdPos ? 1 : 0,
      t.rollLevel ? 1 : 0,
      t.h,
      (unsigned)t.lastReason,
      (int)t.rezero,
      t.gyroBx, t.gyroBy, t.gyroBz,
      t.gate);
  (void)n;
  udp.beginPacket(pcIP, pcPort);
  udp.write((const uint8_t *)line, strlen(line));
  udp.endPacket();
}

// Telemetry gon cho dien thoai (15-20 Hz):
// T,state,pitch,roll,cmdP,iP,gate,loop_us,v,h,roll_cmd,dry,v_user,wz_user
void sendWsTelemetry() {
  if (!ws.connected()) return;
  SharedTel t = snapshotTel();
  char line[220];
  int n = snprintf(line, sizeof(line),
                   "T,%u,%.2f,%.2f,%.2f,%.2f,%.2f,%lu,%.3f,%.2f,%.2f,%d,%.2f,%.2f",
                   (unsigned)t.state, t.pitchRaw * RAD_TO_DEG, t.rollMeas * RAD_TO_DEG,
                   t.cmdPitch * RAD_TO_DEG, t.iPitch * RAD_TO_DEG, t.gate,
                   (unsigned long)t.loopUs, t.vStep, t.h, t.cmdRoll * RAD_TO_DEG,
                   t.dry ? 1 : 0, t.vUser, t.wzUser);
  if (n > 0) ws.sendText(line, (size_t)n);
}

// Day cac MSG tu hang doi ra UDP (PC) + WebSocket (dien thoai)
void flushMsgs() {
  for (;;) {
    char txt[96];
    bool any = false;
    taskENTER_CRITICAL(&g_mux);
    if (g_msgs.tail != g_msgs.head) {
      memcpy(txt, g_msgs.b[g_msgs.tail], 96);
      g_msgs.tail = (uint8_t)((g_msgs.tail + 1) % 8);
      any = true;
    }
    taskEXIT_CRITICAL(&g_mux);
    if (!any) break;
    txt[95] = 0;
    if (hasPc) {
      char line[120];
      snprintf(line, sizeof(line), "MSG,%s\n", txt);
      udp.beginPacket(pcIP, pcPort);
      udp.write((const uint8_t *)line, strlen(line));
      udp.endPacket();
    }
    if (ws.connected()) {
      char wl[110];
      int n = snprintf(wl, sizeof(wl), "M,%s", txt);
      if (n > 0) ws.sendText(wl, (size_t)n);
    }
  }
}

void sendHello() {
  char line[64];
  IPAddress ip, bcast;
  if (WiFi.status() == WL_CONNECTED) {
    ip = WiFi.localIP();
    bcast = WiFi.broadcastIP();
    if (bcast[0] == 0 && bcast[1] == 0 && bcast[2] == 0 && bcast[3] == 0)
      bcast = IPAddress(255, 255, 255, 255);
  } else {
    // chi co AP: broadcast subnet AP cho PC/phone trong mang AP
    ip = WiFi.softAPIP();
    bcast = IPAddress(192, 168, 4, 255);
    if (ip[0] == 0) return;
  }
  snprintf(line, sizeof(line), "HELLO,%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  udp.beginPacket(bcast, PC_BROADCAST_PORT);
  udp.write((const uint8_t *)line, strlen(line));
  udp.endPacket();
}

int tokenize(char *buf, char *tok[], int maxTok) {
  int n = 0;
  char *p = strtok(buf, " ,\t\r\n");
  while (p && n < maxTok) {
    tok[n++] = p;
    p = strtok(NULL, " ,\t\r\n");
  }
  return n;
}

// Parser lenh dung chung cho UDP (PC) va WebSocket (dien thoai).
// Chi ghi SharedCmd (critical section ngan) + pending requests; KHONG chay transition/mang/Serial.
void handleCommand(char *buf) {
  char *tok[12];
  int n = tokenize(buf, tok, 12);
  if (n <= 0) return;
  const char *cmd = tok[0];

  if (strcasecmp(cmd, "PING") == 0) {
    char line[64];
    IPAddress ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP() : WiFi.softAPIP();
    snprintf(line, sizeof(line), "PONG,%u.%u.%u.%u\n", ip[0], ip[1], ip[2], ip[3]);
    replyToPc(line);
    return;
  }
  // moi lenh (tru PING) duoc tinh vao watchdog 0.4 s (WS hoac UDP)
  taskENTER_CRITICAL(&g_mux);
  g_cmd.lastCmdMs = millis();
  g_cmd.ever = true;
  taskEXIT_CRITICAL(&g_mux);

  if (strcasecmp(cmd, "C") == 0 && n >= 6) {
    float v = atof(tok[1]);
    float wz = atof(tok[2]);
    float h = clampf(atof(tok[3]), H_MIN, H_MAX);
    float roll;
    bool hold;
    bool rollEn;
    if (n >= 7) {
      // UDP cu: C,v,wz,h,roll_rad,hold_pos,roll_en
      roll = clampf(atof(tok[4]), -10.0f * DEG_TO_RAD, 10.0f * DEG_TO_RAD);
      hold = atoi(tok[5]) != 0;
      rollEn = atoi(tok[6]) != 0;
    } else {
      // WebSocket: C,v,wz,h,roll_deg,roll_en (hold_pos luon true)
      roll = clampf(atof(tok[4]) * DEG_TO_RAD, -10.0f * DEG_TO_RAD, 10.0f * DEG_TO_RAD);
      hold = true;
      rollEn = atoi(tok[5]) != 0;
    }
    taskENTER_CRITICAL(&g_mux);
    g_cmd.v = v; g_cmd.wz = wz; g_cmd.h = h; g_cmd.roll = roll;
    g_cmd.holdPos = hold; g_cmd.rollLevel = rollEn;
    taskEXIT_CRITICAL(&g_mux);
    return;
  }
  if (strcasecmp(cmd, "TUNE") == 0 && n >= 4) {
    // TUNE, max_pitch_deg, kp_v_drive, ki_v_drive [, v_max, wz_max]
    taskENTER_CRITICAL(&g_mux);
    g_cmd.pendTune = true;
    g_cmd.t_mp = clampf(atof(tok[1]), 4.0f, 11.5f);
    g_cmd.t_kp = clampf(atof(tok[2]), 0.10f, 0.45f);
    g_cmd.t_ki = clampf(atof(tok[3]), 0.0f, 0.40f);
    if (n >= 6) {
      g_cmd.t_vmax = clampf(atof(tok[4]), 0.10f, 0.35f);
      g_cmd.t_wzmax = clampf(atof(tok[5]), 0.5f, 1.8f);
    }
    taskEXIT_CRITICAL(&g_mux);
    return;
  }
  if (strcasecmp(cmd, "DRY") == 0 && n >= 2) {
    taskENTER_CRITICAL(&g_mux);
    g_cmd.pendDry = 1;
    g_cmd.dryVal = atoi(tok[1]) != 0;
    taskEXIT_CRITICAL(&g_mux);
    return;
  }
  if (strcasecmp(cmd, "ARM") == 0) {
    taskENTER_CRITICAL(&g_mux); g_cmd.pend |= 1; taskEXIT_CRITICAL(&g_mux);
    return;
  }
  if (strcasecmp(cmd, "DISARM") == 0 || strcasecmp(cmd, "STOP") == 0) {
    taskENTER_CRITICAL(&g_mux); g_cmd.pend |= 2; taskEXIT_CRITICAL(&g_mux);
    return;
  }
  if (strcasecmp(cmd, "REZERO") == 0) {
    taskENTER_CRITICAL(&g_mux); g_cmd.pend |= 4; taskEXIT_CRITICAL(&g_mux);
    return;
  }
  // lenh khac: bo qua
}

// WebSocket text -> handleCommand (map ZERO -> REZERO)
void onWsText(const char *msg, size_t len) {
  char buf[200];
  if (len >= sizeof(buf)) len = sizeof(buf) - 1;
  memcpy(buf, msg, len);
  buf[len] = 0;
  if (strcasecmp(buf, "ZERO") == 0) {
    strcpy(buf, "REZERO");
  }
  handleCommand(buf);
}

void pollUdp() {
  while (true) {
    int sz = udp.parsePacket();
    if (sz <= 0) break;
    char buf[200];
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len <= 0) break;
    if (len >= (int)sizeof(buf)) len = (int)sizeof(buf) - 1;
    buf[len] = 0;
    lastPcPacketMs = millis();
    pcEver = true;
    pcIP = udp.remoteIP();
    pcPort = udp.remotePort();
    hasPc = true;
    handleCommand(buf);
  }
}

// AP thuan (ngoai troi): KHONG STA / KHONG scan nen -> khong lam nhien radio cua SoftAP.
// Thu tu: mode AP + setSleep(false) + softAPConfig(192.168.4.1) TRUOC softAP; sau do moi begin Web/WS.
void startWifi() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
  WiFi.softAP(AP_SSID, AP_PASS);
  udp.begin(UDP_PORT);
  lastWifiTryMs = millis();
}

void setupWeb() {
  webServer.on("/", HTTP_GET, []() {
    Serial.println("[HTTP] GET /");
    // WEB_UI_HTML 13.8 KB -> gzip ~4.5 KB (gui 1 goi TCP, khong bi partial/keep-alive treo)
    webServer.sendHeader("Content-Encoding", "gzip");
    webServer.sendHeader("Cache-Control", "no-store");
    webServer.send_P(200, "text/html", (const char *)WEB_UI_GZ, WEB_UI_GZ_LEN);
  });
  webServer.on("/ping", HTTP_GET, []() {
    Serial.println("[HTTP] GET /ping");
    webServer.send(200, "text/plain", "pong");
  });
  webServer.on("/favicon.ico", HTTP_GET, []() {
    Serial.println("[HTTP] GET /favicon.ico");
    webServer.send(204, "text/plain", "");
  });
  webServer.onNotFound([]() {
    webServer.send(404, "text/plain", "not found");
  });
  webServer.begin();
  ws.setOnText(onWsText);
  ws.begin();
}

// ===== 14a. HAI TASK FREERTOS: Core 1 dieu khien 100 Hz | Core 0 mang =====
void netTask(void *arg) {
  (void)arg;
  for (;;) {
    uint32_t now = millis();
    pollUdp();
    webServer.handleClient();
    ws.poll();
    flushMsgs();
    if (hasPc && now - lastTelemetryMs >= 50) {
      lastTelemetryMs = now;
      sendTelemetry();
    }
    if (ws.connected() && now - lastWsTelMs >= 60) {
      lastWsTelMs = now;
      sendWsTelemetry();
    }
    if (now - lastHelloMs >= 2000) {
      lastHelloMs = now;
      sendHello();
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void controlTask(void *arg) {
  (void)arg;
  // CHO loopTask chay het setup (tao xong netTask + in [TASK]) roi moi busy-loop 100 Hz.
  // Thieu delay nay: controlTask prio 4 (core 1) chiem ngay core 1 -> setup() dung giua chung
  // -> netTask KHONG duoc tao -> HTTP/WS/UDP chet (ping van thong) = treo HTTP.
  vTaskDelay(pdMS_TO_TICKS(50));
  uint32_t nextTickUs = micros();
  for (;;) {
    readIMU250();
    uint32_t nowUs = micros();
    if ((int32_t)(nowUs - nextTickUs) >= 0) {
      nextTickUs += RL_DT_US;
      if ((int32_t)(nowUs - nextTickUs) > 50000) nextTickUs = nowUs + RL_DT_US;
      runTick();
    }
  }
}

// ===== 14. SETUP / LOOP =====
void setup() {
  Serial.begin(115200);
  delay(100);
  initIMU();
  // seed bo loc bang goc accel ban dau (tranh ARM sai khi filter chua hoi tu)
  if (imuOk) {
    float ax, ay, az, gx, gy, gz;
    imuReadRaw(ax, ay, az, gx, gy, gz);
    imuAccRollRaw = atan2f(ay, az);
    imuAccPitchRaw = atan2f(-ax, sqrtf(ay * ay + az * az));
    imuPitch = imuAccPitchRaw;
    imuRoll = imuAccRollRaw;
  }
  initSteppers();
  ledcAttach(SERVO_PIN_L, (uint32_t)SERVO_PWM_FREQ, SERVO_PWM_RES);
  ledcAttach(SERVO_PIN_R, (uint32_t)SERVO_PWM_FREQ, SERVO_PWM_RES);
  ledcWrite(SERVO_PIN_L, 0);
  ledcWrite(SERVO_PIN_R, 0);
  legL = legR = disLegH = H_DEFAULT;
  servoWrite(legL, legR);

  legCtrl.init(KFF_USE);
  posCtrl.init();
  yawCtrl.init();
  syncMeasurementBaseline();
  state = ST_DISARMED;

  Serial.printf("[BOOT] IMU=%s | K_FF_REAL=%.3f use=%.3f (%s) | STEPS_PER_RAD=%.4f\n",
                imuOk ? "OK" : "FAIL", (double)K_FF_REAL, (double)KFF_USE,
                KFF_CALIB_VALID ? "calib" : "FALLBACK 0.71", (double)STEPS_PER_RAD);
  Serial.printf("[BOOT] pitch_eq real: %.2f/%.2f/%.2f deg | sim: %.2f/%.2f/%.2f deg\n",
                PITCH_REAL_LOW_RAD * RAD_TO_DEG, PITCH_REAL_MID_RAD * RAD_TO_DEG,
                PITCH_REAL_HIGH_RAD * RAD_TO_DEG,
                PITCH_SIM_LOW_DEG, PITCH_SIM_MID_DEG, PITCH_SIM_HIGH_DEG);

  startWifi();
  setupWeb();
  lastWifiTryMs = millis();
  lastTelemetryMs = millis();
  lastHelloMs = millis();
  lastWsTelMs = millis();
  lastPcPacketMs = millis();
  lastImuUs = micros();
  Serial.printf("[WIFI] AP %s IP=%s | UDP %u (lenh) / %u (hello) | Web http://%s/ WS :%u\n",
                AP_SSID, WiFi.softAPIP().toString().c_str(), UDP_PORT, PC_BROADCAST_PORT,
                WiFi.softAPIP().toString().c_str(), WS_PORT);
  // 2 nhan: tao netTask (prio 1, core 0) TRUOC, controlTask (prio 4, core 1) SAU CUNG
  // (controlTask co vTaskDelay 50 ms dau -> setup() chay het, in [TASK], roi moi busy-loop).
  BaseType_t okNet = xTaskCreatePinnedToCore(netTask, "net", 12288, NULL, 1, NULL, 0);
  Serial.printf("[TASK] net=%s (core0 prio1 12288B)\n", okNet == pdPASS ? "OK" : "FAIL");
  BaseType_t okCtrl = xTaskCreatePinnedToCore(controlTask, "ctrl", 8192, NULL, 4, NULL, 1);
  Serial.printf("[TASK] ctrl=%s (core1 prio4 8192B)\n", okCtrl == pdPASS ? "OK" : "FAIL");
}

void loop() {
  // controlTask (Core 1) + netTask (Core 0) chay rieng; loop() chi nghi
  delay(1000);
}
