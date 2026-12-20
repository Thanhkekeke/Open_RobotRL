// robot_config.h — sinh boi calib_pc.py (Calib_Robot8.ino + calib_pc.py)
// 2026-12-15 23:18:16
#pragma once

// --- IMU GY-6500 (SPI) ---
#define GYRO_BIAS_X  -0.10065f
#define GYRO_BIAS_Y  0.05318f
#define GYRO_BIAS_Z  -0.01201f
#define IMU_SWAP_XY  false
#define IMU_GYRO_SIGN_X  1
#define IMU_GYRO_SIGN_Y  1
#define IMU_GYRO_SIGN_Z  1
#define IMU_ACC_SIGN_X  1
#define IMU_ACC_SIGN_Y  1
#define IMU_ACC_SIGN_Z  1

// --- 2 banh stepper ---
#define INVERT_WHEEL_L  true
#define INVERT_WHEEL_R  true
#define MICROSTEP  8
#define STEPS_PER_RAD  254.6479f

// --- 2 servo chan / roll / K_ff ---
#define SERVO_L_TRIM  0.00f
#define SERVO_R_TRIM  5.00f
#define ROLL_OFFSET_RAD  0.00000f
#define K_FF_REAL  0.0000f

// --- 3 diem can bang pitch ---
#define PITCH_REAL_EQ_LOW_RAD  0.22258f
#define PITCH_REAL_EQ_LOW_DEG  12.753f
#define PITCH_REAL_EQ_MID_RAD  0.22741f
#define PITCH_REAL_EQ_MID_DEG  13.029f
#define PITCH_REAL_EQ_HIGH_RAD  0.24255f
#define PITCH_REAL_EQ_HIGH_DEG  13.897f
