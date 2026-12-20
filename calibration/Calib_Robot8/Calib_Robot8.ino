/* ============================================================================
   Calib_Robot8.ino — ESP32-S3 — CALIB KHONG DAY qua Wi-Fi UDP (pin 3S; rut cap USB)
   Chay voi calib_pc.py (Tkinter) tren PC. Serial 115200 chi de xem IP/log.

   - Wi-Fi STA: SSID "thanh" / pass "11111111" (giong Full.ino); hostname robot-esp32s3.
   - UDP nghe lenh o cong 4210. Telemetry 20 Hz (moi 50 ms) gui ve IP:port cua goi
     lenh gan nhat. Hello broadcast "HELLO,<ip>" gui toi <broadcast>:4211 moi 2 s
     (calib_pc.py bind 4211 de tu tim ESP32).
   - Serial 115200: in IP luc boot + log / in block #define (GETCONFIG).
   - Bo loc IMU 100 Hz: Complementary alpha=0.98, 2 substep x 5 ms/tick
     (GIONG robot8_inner_env.py._imu_filter va Full.ino).
   - Ky hieu quy uoc (khop robot8_inner_env.py):
       pitch + = chui mat toi truoc ; gyro_y + = toc do chui truoc
       roll  + = nghieng sang phai ; gyro_x + = toc do nghieng phai
       gyro_z + = xoay trai (CCW nhin tu tren xuong)
       w_L_std > 0, w_R_std > 0 : CA 2 BANH QUAY TIEN TOI
       xoay trai : w_L_std < 0, w_R_std > 0
       leg_L > leg_R (dh > 0) : than nghieng sang PHAI (roll > 0)
   - DUNG KHAN: lenh UDP "STOP" (calib_pc.py: phim Space / nut DONG KHAN) hoac
     go 'x' o Serial Monitor (stop tuc thoi 2 stepper).

   Lenh UDP (text, token cach nhau boi dau cach / phay / xuong dong):
     PING
     IMUBIAS
     IMUSWAP <0|1>
     GYS <x> <y> <z>          (moi gia tri +1/-1 — dao dau gyro)
     ACS <x> <y> <z>          (moi gia tri +1/-1 — dao dau accel)
     H <h>                    (ca 2 chan: leg = h, 0..1; ramp 0.30/s)
     LEG <legL> <legR>        (dat rieng 2 chan)
     TRIM <L|R> <delta_deg>   (cong/ tru trim, vd TRIM L 1)
     TRIMSET <L> <R>          (dat trim truc tiep, deg)
     MICRO <4|8|16>
     WHEEL <L|R|BOTH|TURN|STOP> [rad_per_s]
     INV <L|R>                (dao INVERT_WHEEL_L/R)
     SPIN360                  (moi banh move 2*PI*STEPS_PER_RAD xung)
     RAMP                     (ramp +-12 rad/s, 45 rad/s^2, dao chieu moi 1.5 s)
     ZEROROLL                 (trung binh 2 s -> ROLL_OFFSET_RAD)
     KFF                      (legL=0.65 legR=0.35 -> do roll -> K_FF=0.15/roll -> 0.50/0.50)
     PITCHLEVEL <h>           (h=0.20/0.50/0.80; luu level LOW/MID/HIGH)
     PITCHCAP                 (trung binh 2 s pitch -> PITCH_REAL_EQ_* cua level hien tai)
     GETCONFIG                (in block #define ra Serial)
     STOP                     (DUNG KHAN 2 stepper)

   Telemetry 20 Hz (CSV, 37 field):
     T,pitch,roll,gx,gy,gz,legL,legR,wL,wR,state,wheelTest,
       tgtLegL,tgtLegR,trimL,trimR,rollOff,kff,eqLow,eqMid,eqHigh,
       swap,gySx,gySy,gySz,acSx,acSy,acSz,invL,invR,micro,stepsPerRad,imuOk,
       biasX,biasY,biasZ,calibState
   ============================================================================ */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESPmDNS.h>
#include <SPI.h>
#include <math.h>
#include <FastAccelStepper.h>

// ===== 0. PINOUT (GIỐNG code_esp/Full/Full.ino) =====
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

// ===== 1. Wi-Fi / UDP =====
const char* WIFI_SSID     = "thanh";
const char* WIFI_PASS     = "11111111";
const char* WIFI_HOSTNAME = "robot-esp32s3";
const uint16_t UDP_PORT          = 4210;   // ESP32 nghe lenh
const uint16_t PC_BROADCAST_PORT = 4211;   // PC bind de nghe HELLO

// ===== 2. STEPPER / BANH XE =====
bool     INVERT_WHEEL_L = true;      // = Full.ino INVERT_L
bool     INVERT_WHEEL_R = true;      // = Full.ino INVERT_R
int      MICROSTEP      = 8;         // 4 / 8 / 16
float    STEPS_PER_REV  = 200.0f * 8.0f;
float    STEPS_PER_RAD  = 254.6479f;
const float WHEEL_RADIUS      = 0.04f;
const float WHEEL_VEL_MAX     = 19.635f;   // rad/s (env.WHEEL_VEL_MAX)
const float ACC_CMD_MAX       = 45.0f;     // rad/s² (env.ACC_CMD_MAX)
const uint32_t MAX_STEPS_SEC  = 5000;      // 19.635 rad/s @1/8
const uint32_t MAX_ACCEL_STEPS = 30000;    // 117.8 rad/s²

FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *stepperL = NULL;
FastAccelStepper *stepperR = NULL;
float wCmdL = 0.0f, wCmdR = 0.0f;          // lenh toc do banh hien tai (rad/s, quy uoc w_std)

// ===== 3. SERVO CHAN =====
const uint32_t SERVO_PWM_FREQ  = 50;
const uint8_t  SERVO_PWM_RES   = 14;
const uint32_t SERVO_MAX_DUTY  = (1UL << SERVO_PWM_RES) - 1;
const float    SERVO_PERIOD_US = 20000.0f;
const int      PWM_MIN_US      = 500;
const int      PWM_MAX_US      = 2500;
const float    SERVO_L_LOW_DEG  = 105.0f;   // leg=0 -> 105°, leg=1 -> 50°
const float    SERVO_L_HIGH_DEG = 50.0f;
const float    SERVO_R_LOW_DEG  = 70.0f;    // leg=0 -> 70°, leg=1 -> 125°
const float    SERVO_R_HIGH_DEG = 125.0f;
const float    LEG_SPAN_DEG     = 55.0f;
float          SERVO_L_TRIM     = 0.0f;
float          SERVO_R_TRIM     = 5.0f;     // giong Full.ino
const float    LEG_RATE_MAX     = 0.30f;    // leg/s (ramp em)

float curLegL = 0.50f, curLegR = 0.50f;
float tgtLegL = 0.50f, tgtLegR = 0.50f;
float rollOffsetRad = 0.0f;
float k_ff_real = 0.0f;
uint32_t lastServoDutyL = 0xFFFFFFFF, lastServoDutyR = 0xFFFFFFFF;

// ===== 4. IMU + CF 100 Hz =====
const uint32_t IMU_PERIOD_US = 4000;   // raw 250 Hz
const float    COMP_ALPHA    = 0.98f;
const float    IMU_CF_SUBSTEP = 0.005f;
const int      IMU_CF_SUBSTEPS = 2;
const uint8_t  IMU_DLPF_CFG  = 0x03;   // 41 Hz

bool   imuSwapXY      = false;
int8_t imuGyroSign[3] = {+1, +1, +1};
int8_t imuAccSign[3]  = {+1, +1, +1};

bool  imuOk    = false;
float imuPitch = 0.0f, imuRoll = 0.0f;
float imuGx = 0.0f, imuGy = 0.0f, imuGz = 0.0f;
float rawGx = 0.0f, rawGy = 0.0f, rawGz = 0.0f;   // gyro raw (da ao truc, chua tru bias)
float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
float imuAccPitchRaw = 0.0f, imuAccRollRaw = 0.0f;
uint32_t lastImuUs = 0;

// ===== 5. TRANG THAI CALIB =====
uint8_t wheelTest = 0;        // 0 none,1 L+3,2 R+3,3 both,4 turn,5 360,6 ramp
uint32_t wheelTestStartMs = 0;
int rampPhase = 0;

// capteur khong block (chay trong tick 100 Hz)
uint8_t calibState = 0;       // 0 idle,1 IMUBIAS,2 ZEROROLL,3 KFF,4 PITCHCAP
uint32_t calibT0 = 0;
int   calibN = 0;
float calibSum = 0.0f, calibSx = 0.0f, calibSy = 0.0f, calibSz = 0.0f;

// K_ff state (trong calibState==3)
uint8_t kffPhase = 0;         // 0 wait legs, 1 settle, 2 measure

// 3 diem can bang pitch
uint8_t  pitchLevel = 1;      // 0=LOW(0.20),1=MID(0.50),2=HIGH(0.80)
float    PITCH_REAL_EQ_LOW_RAD = 0.0f,  PITCH_REAL_EQ_MID_RAD = 0.0f,  PITCH_REAL_EQ_HIGH_RAD = 0.0f;
float    PITCH_REAL_EQ_LOW_DEG = 0.0f,  PITCH_REAL_EQ_MID_DEG = 0.0f,  PITCH_REAL_EQ_HIGH_DEG = 0.0f;

// ===== 6. UDP / Wi-Fi =====
WiFiUDP udp;
IPAddress pcIP;
uint16_t  pcPort = 0;
bool      hasPc = false;
uint32_t  lastTelemetryMs = 0;
uint32_t  lastHelloMs = 0;
uint32_t  lastWifiTryMs = 0;
uint32_t  lastPcPacketMs = 0;   // watchdog: mat PC > 1.5 s -> dung banh
bool      wifiUp = false;
bool      pcWatchdogTripped = false;

// ===== 7. TIỆN ÍCH =====
float clampf2(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float fabsf3(float v) { return v < 0 ? -v : v; }

// ===== 8. IMU =====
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
  if (imuSwapXY) {
    float t;
    t = ax; ax = ay; ay = t;
    t = gx; gx = gy; gy = t;
  }
  ax *= imuAccSign[0]; ay *= imuAccSign[1]; az *= imuAccSign[2];
  gx *= imuGyroSign[0]; gy *= imuGyroSign[1]; gz *= imuGyroSign[2];
  rawGx = gx; rawGy = gy; rawGz = gz;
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
  Serial.printf("[IMU] WHO_AM_I=0x%02X -> %s\n", whoami, imuOk ? "OK" : "FAIL");
}

void readIMU250() {
  if (!imuOk) return;
  uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastImuUs) < IMU_PERIOD_US) return;
  lastImuUs = nowUs;
  float ax, ay, az, gx, gy, gz;
  imuReadRaw(ax, ay, az, gx, gy, gz);
  imuGx = gx - gyroBiasX;
  imuGy = gy - gyroBiasY;
  imuGz = gz - gyroBiasZ;
  imuAccRollRaw  = atan2f(ay, az);
  imuAccPitchRaw = atan2f(-ax, sqrtf(ay * ay + az * az));
}

// CF 100 Hz: alpha=0.98, nsub=2, h=0.005 (giong env/Full.ino)
void applyImuFilter() {
  if (!imuOk) return;
  for (int i = 0; i < IMU_CF_SUBSTEPS; i++) {
    imuPitch = COMP_ALPHA * (imuPitch + imuGy * IMU_CF_SUBSTEP) + (1.0f - COMP_ALPHA) * imuAccPitchRaw;
    imuRoll  = COMP_ALPHA * (imuRoll  + imuGx * IMU_CF_SUBSTEP) + (1.0f - COMP_ALPHA) * imuAccRollRaw;
  }
}

// ===== 9. SERVO =====
uint32_t degToDuty(float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  float pulseUs = PWM_MIN_US + (deg / 180.0f) * (PWM_MAX_US - PWM_MIN_US);
  return (uint32_t)lroundf((pulseUs / SERVO_PERIOD_US) * SERVO_MAX_DUTY);
}

float legToDegL(float leg) {
  leg = constrain(leg, 0.0f, 1.0f);
  float d = SERVO_L_LOW_DEG - LEG_SPAN_DEG * leg + SERVO_L_TRIM;
  return constrain(d, 50.0f, 105.0f);
}

float legToDegR(float leg) {
  leg = constrain(leg, 0.0f, 1.0f);
  float d = SERVO_R_LOW_DEG + LEG_SPAN_DEG * leg + SERVO_R_TRIM;
  return constrain(d, 70.0f, 125.0f);
}

void servoWrite(float legL, float legR) {
  uint32_t dL = degToDuty(legToDegL(legL));
  uint32_t dR = degToDuty(legToDegR(legR));
  if (dL != lastServoDutyL) { ledcWrite(SERVO_PIN_L, dL); lastServoDutyL = dL; }
  if (dR != lastServoDutyR) { ledcWrite(SERVO_PIN_R, dR); lastServoDutyR = dR; }
}

void tickServoRamp(float dt) {
  float step = LEG_RATE_MAX * dt;
  float dL = tgtLegL - curLegL;
  if (fabsf3(dL) <= step) curLegL = tgtLegL;
  else curLegL += (dL > 0) ? step : -step;
  float dR = tgtLegR - curLegR;
  if (fabsf3(dR) <= step) curLegR = tgtLegR;
  else curLegR += (dR > 0) ? step : -step;
  curLegL = constrain(curLegL, 0.0f, 1.0f);
  curLegR = constrain(curLegR, 0.0f, 1.0f);
  servoWrite(curLegL, curLegR);
}

// ===== 10. STEPPER =====
void applyStepSettings() {
  STEPS_PER_REV = 200.0f * (float)MICROSTEP;
  STEPS_PER_RAD = STEPS_PER_REV / (2.0f * PI);
}

void initSteppers() {
  engine.init();
  stepperL = engine.stepperConnectToPin(STEP_PIN_L);
  stepperR = engine.stepperConnectToPin(STEP_PIN_R);
  if (stepperL) {
    stepperL->setDirectionPin(DIR_PIN_L, !INVERT_WHEEL_L);
    stepperL->setSpeedInHz(MAX_STEPS_SEC);
    stepperL->setAcceleration(MAX_ACCEL_STEPS);
  }
  if (stepperR) {
    stepperR->setDirectionPin(DIR_PIN_R, !INVERT_WHEEL_R);
    stepperR->setSpeedInHz(MAX_STEPS_SEC);
    stepperR->setAcceleration(MAX_ACCEL_STEPS);
  }
}

void refreshWheelDir() {
  if (stepperL) stepperL->setDirectionPin(DIR_PIN_L, !INVERT_WHEEL_L);
  if (stepperR) stepperR->setDirectionPin(DIR_PIN_R, !INVERT_WHEEL_R);
}

void stopWheels() {
  if (stepperL) stepperL->stopMove();
  if (stepperR) stepperR->stopMove();
  wheelTest = 0;
  wCmdL = 0.0f; wCmdR = 0.0f;
}

// DUNG KHAN: stop tuc thoi 2 stepper
void emergencyStop() {
  if (stepperL) stepperL->forceStopAndNewPosition(stepperL->getCurrentPosition());
  if (stepperR) stepperR->forceStopAndNewPosition(stepperR->getCurrentPosition());
  wheelTest = 0;
  wCmdL = 0.0f; wCmdR = 0.0f;
  Serial.println("[STOP] DUNG KHAN 2 STEPPER");
}

// chay 1 banh theo w_std (rad/s): + = TIEN (vi tri tang) — giong Full.ino
void runWheelL(float w_std) {
  if (!stepperL) return;
  wCmdL = w_std;
  float sps = fabsf3(w_std) * STEPS_PER_RAD;
  sps = constrain(sps, 1.0f, (float)MAX_STEPS_SEC);
  stepperL->setSpeedInHz((uint32_t)sps);
  stepperL->setAcceleration(MAX_ACCEL_STEPS);
  if (w_std >= 0.0f) stepperL->runForward();
  else stepperL->runBackward();
}

void runWheelR(float w_std) {
  if (!stepperR) return;
  wCmdR = w_std;
  float sps = fabsf3(w_std) * STEPS_PER_RAD;
  sps = constrain(sps, 1.0f, (float)MAX_STEPS_SEC);
  stepperR->setSpeedInHz((uint32_t)sps);
  stepperR->setAcceleration(MAX_ACCEL_STEPS);
  if (w_std >= 0.0f) stepperR->runForward();
  else stepperR->runBackward();
}

void startWheelTest(uint8_t which, float rad_s) {
  stopWheels();
  wheelTest = which;
  wheelTestStartMs = millis();
  rampPhase = 0;
  if (which == 1) runWheelL(rad_s);
  else if (which == 2) runWheelR(rad_s);
  else if (which == 3) { runWheelL(rad_s); runWheelR(rad_s); }
  else if (which == 4) { runWheelL(-rad_s); runWheelR(rad_s); }   // xoay trai (CCW)
}

void startFull360Test() {
  stopWheels();
  wheelTest = 5;
  wheelTestStartMs = millis();
  int32_t n = (int32_t)lroundf(2.0f * PI * STEPS_PER_RAD);
  if (stepperL) {
    stepperL->setSpeedInHz(800);
    stepperL->setAcceleration(20000);
    stepperL->move(n);
  }
  if (stepperR) {
    stepperR->setSpeedInHz(800);
    stepperR->setAcceleration(20000);
    stepperR->move(n);
  }
  Serial.printf("[2c] co 2 banh khong? move %ld xung = 360° (STEPS_PER_RAD=%.4f, 1/%d)\n",
                (long)n, STEPS_PER_RAD, MICROSTEP);
}

void startRampTest() {
  stopWheels();
  wheelTest = 6;
  wheelTestStartMs = millis();
  rampPhase = 0;
  if (stepperL) {
    stepperL->setSpeedInHz((uint32_t)lroundf(12.0f * STEPS_PER_RAD));
    stepperL->setAcceleration((int32_t)lroundf(45.0f * STEPS_PER_RAD));
  }
  if (stepperR) {
    stepperR->setSpeedInHz((uint32_t)lroundf(12.0f * STEPS_PER_RAD));
    stepperR->setAcceleration((int32_t)lroundf(45.0f * STEPS_PER_RAD));
  }
  if (stepperL) stepperL->runForward();
  if (stepperR) stepperR->runForward();
  wCmdL = 12.0f; wCmdR = 12.0f;
  Serial.println("[2d] RAMP +-12 rad/s @45 rad/s²");
}

void tickWheelTests() {
  if (wheelTest != 6) return;
  uint32_t elapsed = millis() - wheelTestStartMs;
  int phase = (int)(elapsed / 1500UL);
  if (phase != rampPhase) {
    rampPhase = phase;
    bool fwd = (phase % 2) == 0;
    if (stepperL) { if (fwd) stepperL->runForward(); else stepperL->runBackward(); }
    if (stepperR) { if (fwd) stepperR->runForward(); else stepperR->runBackward(); }
    wCmdL = fwd ? 12.0f : -12.0f;
    wCmdR = fwd ? 12.0f : -12.0f;
  }
  if (elapsed > 9000) {
    stopWheels();
    Serial.println("[2d] xong ramp test");
  }
}

// ===== 11. CAPTURE KHONG BLOCK (goi trong tick 100 Hz) =====
void startImuBiasCapture() {
  calibState = 1;
  calibT0 = millis();
  calibN = 0;
  calibSx = calibSy = calibSz = 0.0f;
  Serial.println("[1] Giu xe im 3 s -> lay GYRO_BIAS...");
}

void startZeroRollCapture() {
  calibState = 2;
  calibT0 = millis();
  calibN = 0;
  calibSum = 0.0f;
  Serial.println("[3] Zero roll: trung binh 2 s...");
}

void startKffTest() {
  stopWheels();
  tgtLegL = 0.65f;
  tgtLegR = 0.35f;
  calibState = 3;
  kffPhase = 0;
  calibT0 = millis();
  calibN = 0;
  calibSum = 0.0f;
  Serial.println("[3k] legL=0.65 legR=0.35 (dh=+0.15) -> do roll -> K_FF");
}

void startPitchCapture() {
  if (calibState != 0) return;
  calibState = 4;
  calibT0 = millis();
  calibN = 0;
  calibSum = 0.0f;
  Serial.printf("[4] Pitch cap 2 s tai level %u...\n", (unsigned)pitchLevel);
}

void setPitchLevelFromH(float h) {
  if (h < 0.35f) pitchLevel = 0;
  else if (h < 0.65f) pitchLevel = 1;
  else pitchLevel = 2;
  tgtLegL = h;
  tgtLegR = h;
  Serial.printf("[4] h=%.2f -> level %u\n", h, (unsigned)pitchLevel);
}

void tickCalib(float dt) {
  uint32_t el = millis() - calibT0;
  if (calibState == 1) {          // IMUBIAS 3 s
    if (imuOk) {
      calibSx += rawGx; calibSy += rawGy; calibSz += rawGz;
      calibN++;
    }
    if (el >= 3000UL) {
      if (calibN > 0) {
        gyroBiasX = calibSx / calibN;
        gyroBiasY = calibSy / calibN;
        gyroBiasZ = calibSz / calibN;
        Serial.printf("[1] GYRO_BIAS = X=%.5f Y=%.5f Z=%.5f rad/s (n=%d)\n",
                      gyroBiasX, gyroBiasY, gyroBiasZ, calibN);
      }
      calibState = 0;
    }
  } else if (calibState == 2) {    // ZEROROLL 2 s
    if (imuOk) { calibSum += imuRoll; calibN++; }
    if (el >= 2000UL) {
      if (calibN > 0) {
        rollOffsetRad = calibSum / calibN;
        Serial.printf("[3] ROLL_OFFSET_RAD = %.5f rad (%.2f deg)\n",
                      rollOffsetRad, rollOffsetRad / DEG_TO_RAD);
      }
      calibState = 0;
    }
  } else if (calibState == 3) {    // KFF
    float rollAdj = imuRoll - rollOffsetRad;
    if (kffPhase == 0) {
      if (fabsf3(curLegL - 0.65f) < 0.002f && fabsf3(curLegR - 0.35f) < 0.002f) {
        kffPhase = 1;
        calibT0 = millis();
      } else if (el > 5000UL) {
        Serial.println("[3k] TIMEOUT cho chan toi vi tri");
        tgtLegL = 0.50f; tgtLegR = 0.50f;
        calibState = 0;
      }
    } else if (kffPhase == 1) {
      if (el >= 1500UL) {
        kffPhase = 2;
        calibT0 = millis();
        calibN = 0;
        calibSum = 0.0f;
      }
    } else if (kffPhase == 2) {
      calibSum += rollAdj;
      calibN++;
      if (el >= 1000UL) {
        float meanRoll = calibSum / (calibN > 0 ? calibN : 1);
        if (meanRoll > 0.002f) {
          k_ff_real = 0.15f / meanRoll;
          Serial.printf("[3k] roll=%.2f deg (%.4f rad) -> K_FF_REAL=%.3f (sim 0.71)\n",
                        meanRoll / DEG_TO_RAD, meanRoll, k_ff_real);
        } else {
          Serial.printf("[3k] roll=%.3f deg <= 0 -> KHONG dat (kiem tra chieu/offset)\n",
                        meanRoll / DEG_TO_RAD);
        }
        tgtLegL = 0.50f; tgtLegR = 0.50f;
        calibState = 0;
      }
    }
  } else if (calibState == 4) {    // PITCHCAP 2 s
    if (imuOk) { calibSum += imuPitch; calibN++; }
    if (el >= 2000UL) {
      if (calibN > 0) {
        float mean = calibSum / calibN;
        if (pitchLevel == 0) {
          PITCH_REAL_EQ_LOW_RAD = mean; PITCH_REAL_EQ_LOW_DEG = mean / DEG_TO_RAD;
          Serial.printf("[4] PITCH_REAL_EQ_LOW = %.4f rad = %.2f deg\n", mean, mean / DEG_TO_RAD);
        } else if (pitchLevel == 1) {
          PITCH_REAL_EQ_MID_RAD = mean; PITCH_REAL_EQ_MID_DEG = mean / DEG_TO_RAD;
          Serial.printf("[4] PITCH_REAL_EQ_MID = %.4f rad = %.2f deg\n", mean, mean / DEG_TO_RAD);
        } else {
          PITCH_REAL_EQ_HIGH_RAD = mean; PITCH_REAL_EQ_HIGH_DEG = mean / DEG_TO_RAD;
          Serial.printf("[4] PITCH_REAL_EQ_HIGH = %.4f rad = %.2f deg\n", mean, mean / DEG_TO_RAD);
        }
      }
      calibState = 0;
    }
  }
}

// ===== 12. CONFIG BLOCK (#define) =====
void printConfigBlock() {
  Serial.println();
  Serial.println("// === PASTE VAO robot_config.h ===");
  Serial.printf("#define GYRO_BIAS_X  %.5ff\n", gyroBiasX);
  Serial.printf("#define GYRO_BIAS_Y  %.5ff\n", gyroBiasY);
  Serial.printf("#define GYRO_BIAS_Z  %.5ff\n", gyroBiasZ);
  Serial.printf("#define INVERT_WHEEL_L  %s\n", INVERT_WHEEL_L ? "true" : "false");
  Serial.printf("#define INVERT_WHEEL_R  %s\n", INVERT_WHEEL_R ? "true" : "false");
  Serial.printf("#define MICROSTEP  %d\n", MICROSTEP);
  Serial.printf("#define STEPS_PER_RAD  %.4ff\n", STEPS_PER_RAD);
  Serial.printf("#define SERVO_L_TRIM  %.2ff\n", SERVO_L_TRIM);
  Serial.printf("#define SERVO_R_TRIM  %.2ff\n", SERVO_R_TRIM);
  Serial.printf("#define ROLL_OFFSET_RAD  %.5ff\n", rollOffsetRad);
  Serial.printf("#define K_FF_REAL  %.4ff\n", k_ff_real);
  Serial.printf("#define PITCH_REAL_EQ_LOW_RAD  %.5ff\n", PITCH_REAL_EQ_LOW_RAD);
  Serial.printf("#define PITCH_REAL_EQ_LOW_DEG  %.3ff\n", PITCH_REAL_EQ_LOW_DEG);
  Serial.printf("#define PITCH_REAL_EQ_MID_RAD  %.5ff\n", PITCH_REAL_EQ_MID_RAD);
  Serial.printf("#define PITCH_REAL_EQ_MID_DEG  %.3ff\n", PITCH_REAL_EQ_MID_DEG);
  Serial.printf("#define PITCH_REAL_EQ_HIGH_RAD  %.5ff\n", PITCH_REAL_EQ_HIGH_RAD);
  Serial.printf("#define PITCH_REAL_EQ_HIGH_DEG  %.3ff\n", PITCH_REAL_EQ_HIGH_DEG);
  Serial.printf("#define IMU_SWAP_XY  %s\n", imuSwapXY ? "true" : "false");
  Serial.printf("#define IMU_GYRO_SIGN_X  %d\n", (int)imuGyroSign[0]);
  Serial.printf("#define IMU_GYRO_SIGN_Y  %d\n", (int)imuGyroSign[1]);
  Serial.printf("#define IMU_GYRO_SIGN_Z  %d\n", (int)imuGyroSign[2]);
  Serial.printf("#define IMU_ACC_SIGN_X  %d\n", (int)imuAccSign[0]);
  Serial.printf("#define IMU_ACC_SIGN_Y  %d\n", (int)imuAccSign[1]);
  Serial.printf("#define IMU_ACC_SIGN_Z  %d\n", (int)imuAccSign[2]);
  Serial.println("// === END ===");
}

// ===== 13. UDP: LENH + TELEMETRY =====
void replyToPc(const char *msg) {
  if (!hasPc) return;
  udp.beginPacket(pcIP, pcPort);
  udp.write((const uint8_t *)msg, strlen(msg));
  udp.endPacket();
}

void sendTelemetry() {
  if (!hasPc) return;
  char line[400];
  float posL = stepperL ? stepperL->getCurrentPosition() / STEPS_PER_RAD : 0.0f;
  float posR = stepperR ? stepperR->getCurrentPosition() / STEPS_PER_RAD : 0.0f;
  (void)posL; (void)posR;
  snprintf(line, sizeof(line),
           "T,%.6f,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.3f,%.3f,%u,%u,"
           "%.4f,%.4f,%.2f,%.2f,%.6f,%.4f,%.6f,%.6f,%.6f,"
           "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.4f,%d,"
           "%.6f,%.6f,%.6f,%.6f,%u",
           imuPitch, imuRoll, imuGx, imuGy, imuGz,
           curLegL, curLegR, wCmdL, wCmdR,
           (unsigned)wheelTest, (unsigned)wheelTest,
           tgtLegL, tgtLegR, SERVO_L_TRIM, SERVO_R_TRIM,
           rollOffsetRad, k_ff_real,
           PITCH_REAL_EQ_LOW_RAD, PITCH_REAL_EQ_MID_RAD, PITCH_REAL_EQ_HIGH_RAD,
           imuSwapXY ? 1 : 0,
           (int)imuGyroSign[0], (int)imuGyroSign[1], (int)imuGyroSign[2],
           (int)imuAccSign[0], (int)imuAccSign[1], (int)imuAccSign[2],
           INVERT_WHEEL_L ? 1 : 0, INVERT_WHEEL_R ? 1 : 0,
           MICROSTEP, STEPS_PER_RAD, imuOk ? 1 : 0,
           gyroBiasX, gyroBiasY, gyroBiasZ, imuPitch, (unsigned)calibState);
  udp.beginPacket(pcIP, pcPort);
  udp.write((const uint8_t *)line, strlen(line));
  udp.endPacket();
}

void sendHello() {
  if (!wifiUp) return;
  char line[64];
  IPAddress ip = WiFi.localIP();
  snprintf(line, sizeof(line), "HELLO,%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  IPAddress bcast = WiFi.broadcastIP();
  if (bcast[0] == 0 && bcast[1] == 0 && bcast[2] == 0 && bcast[3] == 0) {
    bcast = IPAddress(255, 255, 255, 255);
  }
  udp.beginPacket(bcast, PC_BROADCAST_PORT);
  udp.write((const uint8_t *)line, strlen(line));
  udp.endPacket();
}

// tach token don gian (cach: ' ', ',', '\\t', '\\r', '\\n')
int tokenize(char *buf, char *tok[], int maxTok) {
  int n = 0;
  char *p = strtok(buf, " ,\t\r\n");
  while (p && n < maxTok) {
    tok[n++] = p;
    p = strtok(NULL, " ,\t\r\n");
  }
  return n;
}

void handleCommand(char *buf) {
  char *tok[8];
  int n = tokenize(buf, tok, 8);
  if (n <= 0) return;
  const char *cmd = tok[0];

  if (strcasecmp(cmd, "PING") == 0) {
    char line[64];
    IPAddress ip = WiFi.localIP();
    snprintf(line, sizeof(line), "PONG,%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    replyToPc(line);
    Serial.printf("[UDP] PING -> PONG %s\n", line);
    return;
  }
  if (strcasecmp(cmd, "IMUBIAS") == 0) { startImuBiasCapture(); return; }
  if (strcasecmp(cmd, "IMUSWAP") == 0 && n >= 2) { imuSwapXY = atoi(tok[1]) != 0; return; }
  if (strcasecmp(cmd, "GYS") == 0 && n >= 4) {
    imuGyroSign[0] = (atoi(tok[1]) < 0) ? -1 : 1;
    imuGyroSign[1] = (atoi(tok[2]) < 0) ? -1 : 1;
    imuGyroSign[2] = (atoi(tok[3]) < 0) ? -1 : 1;
    return;
  }
  if (strcasecmp(cmd, "ACS") == 0 && n >= 4) {
    imuAccSign[0] = (atoi(tok[1]) < 0) ? -1 : 1;
    imuAccSign[1] = (atoi(tok[2]) < 0) ? -1 : 1;
    imuAccSign[2] = (atoi(tok[3]) < 0) ? -1 : 1;
    return;
  }
  if (strcasecmp(cmd, "H") == 0 && n >= 2) {
    float h = clampf2(atof(tok[1]), 0.0f, 1.0f);
    tgtLegL = h; tgtLegR = h;
    if (h < 0.35f) pitchLevel = 0;
    else if (h < 0.65f) pitchLevel = 1;
    else pitchLevel = 2;
    return;
  }
  if (strcasecmp(cmd, "LEG") == 0 && n >= 3) {
    tgtLegL = clampf2(atof(tok[1]), 0.0f, 1.0f);
    tgtLegR = clampf2(atof(tok[2]), 0.0f, 1.0f);
    return;
  }
  if (strcasecmp(cmd, "TRIM") == 0 && n >= 3) {
    float d = atof(tok[2]);
    if (strcasecmp(tok[1], "L") == 0) SERVO_L_TRIM = constrain(SERVO_L_TRIM + d, -30.0f, 30.0f);
    else if (strcasecmp(tok[1], "R") == 0) SERVO_R_TRIM = constrain(SERVO_R_TRIM + d, -30.0f, 30.0f);
    return;
  }
  if (strcasecmp(cmd, "TRIMSET") == 0 && n >= 3) {
    SERVO_L_TRIM = constrain(atof(tok[1]), -30.0f, 30.0f);
    SERVO_R_TRIM = constrain(atof(tok[2]), -30.0f, 30.0f);
    return;
  }
  if (strcasecmp(cmd, "MICRO") == 0 && n >= 2) {
    int ms = atoi(tok[1]);
    if (ms == 4 || ms == 8 || ms == 16) { MICROSTEP = ms; applyStepSettings(); }
    return;
  }
  if (strcasecmp(cmd, "INV") == 0 && n >= 2) {
    if (strcasecmp(tok[1], "L") == 0) { INVERT_WHEEL_L = !INVERT_WHEEL_L; refreshWheelDir(); }
    else if (strcasecmp(tok[1], "R") == 0) { INVERT_WHEEL_R = !INVERT_WHEEL_R; refreshWheelDir(); }
    return;
  }
  if (strcasecmp(cmd, "WHEEL") == 0 && n >= 2) {
    const char *w = tok[1];
    float r = (n >= 3) ? atof(tok[2]) : 3.0f;
    if (strcasecmp(w, "L") == 0) startWheelTest(1, r);
    else if (strcasecmp(w, "R") == 0) startWheelTest(2, r);
    else if (strcasecmp(w, "BOTH") == 0) startWheelTest(3, r);
    else if (strcasecmp(w, "TURN") == 0) startWheelTest(4, r);
    else if (strcasecmp(w, "STOP") == 0) stopWheels();
    return;
  }
  if (strcasecmp(cmd, "SPIN360") == 0) { startFull360Test(); return; }
  if (strcasecmp(cmd, "RAMP") == 0) { startRampTest(); return; }
  if (strcasecmp(cmd, "ZEROROLL") == 0) { startZeroRollCapture(); return; }
  if (strcasecmp(cmd, "KFF") == 0) { startKffTest(); return; }
  if (strcasecmp(cmd, "PITCHLEVEL") == 0 && n >= 2) { setPitchLevelFromH(clampf2(atof(tok[1]), 0.0f, 1.0f)); return; }
  if (strcasecmp(cmd, "PITCHCAP") == 0) { startPitchCapture(); return; }
  if (strcasecmp(cmd, "GETCONFIG") == 0) { printConfigBlock(); return; }
  if (strcasecmp(cmd, "STOP") == 0) {
    emergencyStop();
    return;
  }
  Serial.printf("[UDP] lenh khong ho tro: %s\n", cmd);
}

void pollUdp() {
  int sz = udp.parsePacket();
  if (sz <= 0) return;
  char buf[160];
  int len = udp.read(buf, sizeof(buf) - 1);
  if (len <= 0) return;
  if (len >= (int)sizeof(buf)) len = (int)sizeof(buf) - 1;
  buf[len] = 0;
  lastPcPacketMs = millis();
  pcWatchdogTripped = false;
  // luu endpoint cua PC de gui telemetry ve
  pcIP = udp.remoteIP();
  pcPort = udp.remotePort();
  if (!hasPc || pcIP != udp.remoteIP() || pcPort != udp.remotePort()) {
    hasPc = true;
    Serial.printf("[UDP] PC endpoint = %u.%u.%u.%u:%u\n",
                  pcIP[0], pcIP[1], pcIP[2], pcIP[3], pcPort);
  }
  handleCommand(buf);
}

// ===== 14. WI-FI =====
void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.disconnect(true, true);
  delay(200);
  WiFi.setAutoReconnect(true);
  WiFi.setHostname(WIFI_HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) {
    delay(200);
  }
  if (WiFi.status() == WL_CONNECTED) {
    wifiUp = true;
    WiFi.setSleep(false);
    MDNS.end();
    MDNS.begin(WIFI_HOSTNAME);
    udp.begin(UDP_PORT);
    Serial.printf("[WIFI] CONNECTED | IP=%s | %s.local | UDP %u (cmd) / %u (hello)\n",
                  WiFi.localIP().toString().c_str(), WIFI_HOSTNAME, UDP_PORT, PC_BROADCAST_PORT);
  } else {
    wifiUp = false;
    Serial.printf("[WIFI] Chua vao duoc mang '%s' (status=%d) — se thu lai. Type 'x' de STOP.\n",
                  WIFI_SSID, (int)WiFi.status());
  }
}

// ===== 15. SETUP / LOOP =====
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("Calib_Robot8 (WIFI UDP) boot...");
  initIMU();
  initSteppers();
  ledcAttach(SERVO_PIN_L, SERVO_PWM_FREQ, SERVO_PWM_RES);
  ledcAttach(SERVO_PIN_R, SERVO_PWM_FREQ, SERVO_PWM_RES);
  ledcWrite(SERVO_PIN_L, 0);
  ledcWrite(SERVO_PIN_R, 0);
  servoWrite(curLegL, curLegR);
  Serial.printf("[BOOT] IMU=%s stL=%s stR=%s | INV L/R=%d/%d | STEPS_PER_RAD=%.4f | trimL/R=%.1f/%.1f\n",
                imuOk ? "OK" : "FAIL", stepperL ? "OK" : "FAIL", stepperR ? "OK" : "FAIL",
                INVERT_WHEEL_L ? 1 : 0, INVERT_WHEEL_R ? 1 : 0, STEPS_PER_RAD,
                SERVO_L_TRIM, SERVO_R_TRIM);
  connectWifi();
  lastWifiTryMs = millis();
  lastTelemetryMs = millis();
  lastHelloMs = millis();
}

void loop() {
  readIMU250();

  uint32_t now = millis();
  static uint32_t lastCtrlMs = 0;
  if (now - lastCtrlMs >= 10UL) {
    lastCtrlMs = now;
    applyImuFilter();         // 100 Hz (giong env)
    tickServoRamp(0.01f);
    tickWheelTests();
    tickCalib(0.01f);
  }

  // Wi-Fi: thu ket noi lai neu rot
  if (WiFi.status() != WL_CONNECTED) {
    wifiUp = false;
    if (now - lastWifiTryMs > 5000UL) {
      lastWifiTryMs = now;
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      if (WiFi.status() == WL_CONNECTED) {
        wifiUp = true;
        udp.begin(UDP_PORT);
        Serial.printf("[WIFI] reconnected IP=%s\n", WiFi.localIP().toString().c_str());
      }
    }
  } else {
    if (!wifiUp) {
      wifiUp = true;
      WiFi.setSleep(false);
      MDNS.begin(WIFI_HOSTNAME);
      udp.begin(UDP_PORT);
      Serial.printf("[WIFI] up IP=%s\n", WiFi.localIP().toString().c_str());
    }
    pollUdp();
    // watchdog: mat ket noi PC > 1.5 s trong khi banh dang chay -> dung banh
    if (hasPc && !pcWatchdogTripped && (now - lastPcPacketMs > 1500UL) &&
        (wheelTest != 0 || fabsf3(wCmdL) > 0.01f || fabsf3(wCmdR) > 0.01f)) {
      stopWheels();
      pcWatchdogTripped = true;
      Serial.println("[WATCHDOG] mat PC >1.5s -> dung banh");
    }
    if (now - lastTelemetryMs >= 50UL) {          // telemetry 20 Hz
      lastTelemetryMs = now;
      sendTelemetry();
    }
    if (now - lastHelloMs >= 2000UL) {            // hello broadcast 0.5 Hz
      lastHelloMs = now;
      sendHello();
    }
  }

  // Fallback Serial: 'x' = STOP khan, 'i' = in IP, 'c' = in config
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c < 0) break;
    if (c == 'x' || c == 'X') emergencyStop();
    else if (c == 'i' || c == 'I') Serial.printf("[IP] %s | %s.local | UDP %u\n",
                                                  WiFi.localIP().toString().c_str(), WIFI_HOSTNAME, UDP_PORT);
    else if (c == 'c' || c == 'C') printConfigBlock();
  }
}
