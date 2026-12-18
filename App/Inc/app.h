#ifndef FLY_APP_H
#define FLY_APP_H
#include "attitude.h"
#include "bmi088.h"
#include "openmv.h"
#include "servo.h"
#include <stdint.h>
typedef enum
{
    FLY_SELFTEST,
    FLY_IDLE,
    FLY_CALIBRATING,
    FLY_FAULT
} fly_state_t;
typedef enum
{
    FLY_FAULT_NONE,
    FLY_FAULT_IMU_INIT,
    FLY_FAULT_IMU_READ,
    FLY_FAULT_IMU_STALE,
    FLY_FAULT_SERVO
} fly_fault_t;
typedef struct
{
    fly_state_t state;
    fly_fault_t fault;
    bmi088_t imu;
    bmi088_sample_t sample;
    attitude_t attitude;
    openmv_t camera;
    servo_t servo;
    float body_accel_mps2[3], body_gyro_rad_s[3], gyro_bias_rad_s[3];
    uint32_t samples, imu_errors, missed_periods, rejected_attitude, last_sample_us;
    uint32_t console_drops, console_errors, calibration_restarts;
    uint16_t calibration_samples;
    int imu_result;
    bool bias_valid, attitude_needs_reset, att_reset_pending;
    uint32_t accel_sat_count, gyro_sat_count;
} fly_app_t;
/* Foreground-owned debug snapshot; no ISR mutates it. */
extern fly_app_t g_fly;
void app_init(void);
void app_poll(void);
/* Later application layer may consume snapshots here. Weak default has no
 * output and does not connect visual coordinates to servo commands. */
void app_on_sample(const fly_app_t *snapshot);
#endif
