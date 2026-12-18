#ifndef FLY_CONFIG_H
#define FLY_CONFIG_H
/* These are bench defaults. Confirm actual installation before changing. */
#define FLY_SAMPLE_PERIOD_US 5000U
#define FLY_IMU_STALE_US 100000U
#define FLY_ATT_RESET_TIMEOUT_US 50000U
#define FLY_GYRO_CAL_SAMPLES 200U
#define FLY_ENABLE_SERVO_1 0
#define FLY_ENABLE_SERVO_2 0
#define FLY_ENABLE_SERVO_3 0
#define FLY_ENABLE_SERVO_4 0
/* Sensor-to-body map, rows are body X/Y/Z in sensor coordinates.
 * Identity is a placeholder, NOT a confirmed physical mounting orientation. */
#define FLY_SENSOR_TO_BODY {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}
#endif
