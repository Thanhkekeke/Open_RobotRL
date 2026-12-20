// robot_config.example.h — MAU SACH cho robot_config.h cua Robot8.
//
// FILE NAY CHI LA VI DU. Firmware chi include "robot_config.h" (ban that).
// Ban that duoc sinh boi calibration/calib_pc.py + calibration/Calib_Robot8/Calib_Robot8.ino
// (xem docs/04_wireless_calib.md). Muon bat dau: copy file nay thanh robot_config.h roi
// chay calib de do lai cac gia tri cho dung xe cua ban.
//
// CAC GIA TRI DUOI DAY LA MAU (dung cho xe goc) — KHONG phai so do cho xe ban.
#pragma once

// --- IMU GY-6500 (SPI): bias gyro (rad/s) do o Buoc 1 calib ---
#define GYRO_BIAS_X  0.00000f   // mau: do lai bang lenh IMUBIAS
#define GYRO_BIAS_Y  0.00000f
#define GYRO_BIAS_Z  0.00000f
#define IMU_SWAP_XY  false      // true neu truc X/Y bi doi cho
#define IMU_GYRO_SIGN_X  1      // +1/-1 — kiem tra chieu gyro (Buoc 1 calib)
#define IMU_GYRO_SIGN_Y  1
#define IMU_GYRO_SIGN_Z  1
#define IMU_ACC_SIGN_X  1       // +1/-1 — kiem tra chieu accel (Buoc 1 calib)
#define IMU_ACC_SIGN_Y  1
#define IMU_ACC_SIGN_Z  1

// --- 2 banh stepper (A4988, NEMA14) ---
#define INVERT_WHEEL_L  true    // dao chieu quay banh trai (Buoc 2 calib)
#define INVERT_WHEEL_R  true    // dao chieu quay banh phai
#define MICROSTEP  8            // 4 / 8 / 16 (Buoc 2 calib)
#define STEPS_PER_RAD  254.6479f // 200 * MICROSTEP / (2*pi) = 200*8/6.283 = 254.6479

// --- 2 servo chan (DS3225MG) / roll / K_ff ---
#define SERVO_L_TRIM  0.00f     // trim do (Buoc 3 calib)
#define SERVO_R_TRIM  0.00f
#define ROLL_OFFSET_RAD  0.00000f // do bang ZEROROLL (Buoc 3 calib)
#define K_FF_REAL  0.7100f      // nominal 0.71; do lai bang KFF (Buoc 3 calib). Neu ngoai [0.30,1.20] firmware dung 0.71

// --- 3 diem can bang pitch (rad) — do bang PITCHLEVEL/PITCHCAP (Buoc 4 calib) ---
// Gia tri mau: do tren xe goc (real) — hay do lai cho xe cua ban.
#define PITCH_REAL_EQ_LOW_RAD  0.22258f
#define PITCH_REAL_EQ_LOW_DEG  12.753f
#define PITCH_REAL_EQ_MID_RAD  0.22741f
#define PITCH_REAL_EQ_MID_DEG  13.029f
#define PITCH_REAL_EQ_HIGH_RAD  0.24255f
#define PITCH_REAL_EQ_HIGH_DEG  13.897f
