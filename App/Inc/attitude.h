#ifndef FLY_ATTITUDE_H
#define FLY_ATTITUDE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* Right-handed body frame and right-handed world frame. q=[w,x,y,z] rotates
     * body vectors into world vectors. A stationary, level unit reports +Z
     * accelerometer specific force and has q=[1,0,0,0]. Euler order is Z-Y-X:
     * R=Rz(yaw)*Ry(pitch)*Rx(roll); all angles and gyro inputs are radians.
     * No magnetometer: yaw is relative to initialization and WILL drift.
     * Rotate/calibrate IMU data into body axes before calling this module.
     */
    typedef struct
    {
        float gravity_mps2;
        float accel_min_factor;
        float accel_max_factor;
        float gravity_correction_gain;
        float dt_min_s;
        float dt_max_s;
    } attitude_config_t;

    typedef struct
    {
        float q[4];
        float roll_rad;
        float pitch_rad;
        float yaw_rad;
        attitude_config_t config;
        bool initialized;
        /* valid means the LAST init/update passed numerical/input checks.
         * It does not certify observability, gyro calibration or flight accuracy.
         * Rejected updates preserve the previous quaternion but set valid=false.
         */
        bool valid;
        bool accel_used;
    } attitude_t;

    attitude_config_t attitude_default_config(void);

    /* Call only with a stationary/calibrated accelerometer for initial roll/pitch.
     * Sets relative yaw to zero. NULL config selects the documented defaults.
     * A failed init clears initialization and leaves identity as a placeholder.
     */
    bool attitude_init(attitude_t *state, const attitude_config_t *config,
                       const float accel_mps2[3]);

    /* Caller must have called attitude_init first (even if its first attempt
     * failed). If not yet initialized, valid gravity input seeds roll/pitch.
     * dt is the actual elapsed gyro interval in seconds. Gyro bias is supplied/
     * removed externally; no automatic stationary detection or bias learning.
     * Finite accel outside the gravity gate disables gravity correction, allowing
     * gyro-only propagation (freefall and dynamic acceleration need this).
     * A magnitude gate cannot prove that a measurement contains only gravity.
     * Any non-finite sample or out-of-range dt is rejected, without propagation.
     */
    bool attitude_update(attitude_t *state, const float gyro_rad_s[3], const float accel_mps2[3],
                         float dt_s);

#ifdef __cplusplus
}
#endif

#endif
