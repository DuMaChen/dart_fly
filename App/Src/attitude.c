#include "attitude.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool finite3(const float v[3])
{
    return v != NULL && isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static bool config_valid(const attitude_config_t *c)
{
    return isfinite(c->gravity_mps2) && c->gravity_mps2 > 0.0f && isfinite(c->accel_min_factor) &&
           c->accel_min_factor > 0.0f && isfinite(c->accel_max_factor) &&
           c->accel_max_factor >= c->accel_min_factor && isfinite(c->gravity_correction_gain) &&
           c->gravity_correction_gain >= 0.0f && isfinite(c->dt_min_s) && c->dt_min_s > 0.0f &&
           isfinite(c->dt_max_s) && c->dt_max_s >= c->dt_min_s;
}

static bool normalized_accel(const attitude_t *s, const float accel[3], float a[3])
{
    float norm;
    if (!finite3(accel))
    {
        return false;
    }
    norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
    if (!isfinite(norm) || norm <= 0.0f ||
        norm / s->config.gravity_mps2 < s->config.accel_min_factor ||
        norm / s->config.gravity_mps2 > s->config.accel_max_factor)
    {
        return false;
    }
    a[0] = accel[0] / norm;
    a[1] = accel[1] / norm;
    a[2] = accel[2] / norm;
    return true;
}

static bool normalize_quaternion(float q[4])
{
    const float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    unsigned int i;
    if (!isfinite(n) || n < 1.0e-12f)
    {
        return false;
    }
    for (i = 0U; i < 4U; ++i)
    {
        q[i] /= n;
    }
    return true;
}

static void update_euler(attitude_t *s)
{
    const float w = s->q[0];
    const float x = s->q[1];
    const float y = s->q[2];
    const float z = s->q[3];
    float sin_pitch = 2.0f * (w * y - z * x);
    if (sin_pitch > 1.0f)
    {
        sin_pitch = 1.0f;
    }
    else if (sin_pitch < -1.0f)
    {
        sin_pitch = -1.0f;
    }
    s->roll_rad = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    s->pitch_rad = asinf(sin_pitch);
    s->yaw_rad = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}

static bool seed_from_gravity(attitude_t *s, const float accel[3])
{
    float a[3];
    float half_roll;
    float half_pitch;
    if (!normalized_accel(s, accel, a))
    {
        return false;
    }
    half_roll = 0.5f * atan2f(a[1], a[2]);
    half_pitch = 0.5f * atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));
    s->q[0] = cosf(half_roll) * cosf(half_pitch);
    s->q[1] = sinf(half_roll) * cosf(half_pitch);
    s->q[2] = cosf(half_roll) * sinf(half_pitch);
    s->q[3] = -sinf(half_roll) * sinf(half_pitch);
    if (!normalize_quaternion(s->q))
    {
        return false;
    }
    update_euler(s);
    s->initialized = true;
    s->valid = true;
    s->accel_used = true;
    return true;
}

attitude_config_t attitude_default_config(void)
{
    /* Conservative starting settings for bench verification, not tuned flight
     * parameters. The caller may override every field before initialization.
     */
    const attitude_config_t c = {9.80665f, 0.8f, 1.2f, 2.0f, 1.0e-6f, 0.05f};
    return c;
}

bool attitude_init(attitude_t *s, const attitude_config_t *config, const float accel[3])
{
    attitude_config_t c;
    if (s == NULL)
    {
        return false;
    }
    c = (config != NULL) ? *config : attitude_default_config();
    memset(s, 0, sizeof(*s));
    s->q[0] = 1.0f;
    s->config = c;
    if (!config_valid(&s->config))
    {
        return false;
    }
    return seed_from_gravity(s, accel);
}

bool attitude_update(attitude_t *s, const float gyro[3], const float accel[3], float dt)
{
    float a[3];
    float omega[3];
    float q[4];
    float half_dt;
    float w;
    float x;
    float y;
    float z;
    unsigned int i;

    if (s == NULL)
    {
        return false;
    }
    s->valid = false;
    s->accel_used = false;
    if (!config_valid(&s->config) || !finite3(gyro) || !finite3(accel) || !isfinite(dt) ||
        dt < s->config.dt_min_s || dt > s->config.dt_max_s)
    {
        return false;
    }
    if (!s->initialized)
    {
        return seed_from_gravity(s, accel);
    }

    /* Check and normalize previous state before using it. Internal corruption
     * is not hidden by silently reinitializing orientation from acceleration.
     */
    memcpy(q, s->q, sizeof(q));
    if (!normalize_quaternion(q))
    {
        return false;
    }
    w = q[0];
    x = q[1];
    y = q[2];
    z = q[3];
    for (i = 0U; i < 3U; ++i)
    {
        omega[i] = gyro[i];
    }

    if (normalized_accel(s, accel, a))
    {
        /* Predicted world +Z in body coordinates, and measured x predicted
         * gravity error. No integral feedback/bias estimator is applied.
         */
        const float vx = 2.0f * (x * z - w * y);
        const float vy = 2.0f * (y * z + w * x);
        const float vz = 1.0f - 2.0f * (x * x + y * y);
        const float kp = s->config.gravity_correction_gain;
        omega[0] += kp * (a[1] * vz - a[2] * vy);
        omega[1] += kp * (a[2] * vx - a[0] * vz);
        omega[2] += kp * (a[0] * vy - a[1] * vx);
        s->accel_used = true;
    }

    /* Quaternion propagation qdot=0.5*q (x) [0,omega_body]. */
    half_dt = 0.5f * dt;
    q[0] = w + (-x * omega[0] - y * omega[1] - z * omega[2]) * half_dt;
    q[1] = x + (w * omega[0] + y * omega[2] - z * omega[1]) * half_dt;
    q[2] = y + (w * omega[1] - x * omega[2] + z * omega[0]) * half_dt;
    q[3] = z + (w * omega[2] + x * omega[1] - y * omega[0]) * half_dt;
    if (!normalize_quaternion(q))
    {
        s->accel_used = false;
        return false;
    }
    memcpy(s->q, q, sizeof(q));
    update_euler(s);
    s->valid = true;
    return true;
}
