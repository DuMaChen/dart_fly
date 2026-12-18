#include "attitude.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define TEST_PI 3.14159265358979323846f
#define TEST_G 9.80665f

static void near(float actual, float expected, float tolerance)
{
    assert(isfinite(actual));
    assert(fabsf(actual - expected) <= tolerance);
}

static void normalized(const attitude_t *s)
{
    near(s->q[0] * s->q[0] + s->q[1] * s->q[1] +
         s->q[2] * s->q[2] + s->q[3] * s->q[3], 1.0f, 2.0e-6f);
}

static void test_level_and_static(void)
{
    attitude_t s;
    const float accel[3] = {0.0f, 0.0f, TEST_G};
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    unsigned int i;
    assert(attitude_init(&s, NULL, accel));
    near(s.q[0], 1.0f, 1.0e-6f);
    for (i = 0U; i < 10000U; ++i) {
        assert(attitude_update(&s, gyro, accel, 0.001f));
    }
    assert(s.valid && s.accel_used && s.initialized);
    near(s.roll_rad, 0.0f, 1.0e-6f);
    near(s.pitch_rad, 0.0f, 1.0e-6f);
    near(s.yaw_rad, 0.0f, 1.0e-6f);
    normalized(&s);
}

static void test_tilt_initialization(void)
{
    attitude_t s;
    const float roll = 0.4f;
    const float pitch = -0.3f;
    const float accel[3] = {-TEST_G * sinf(pitch),
                           TEST_G * sinf(roll) * cosf(pitch),
                           TEST_G * cosf(roll) * cosf(pitch)};
    assert(attitude_init(&s, NULL, accel));
    near(s.roll_rad, roll, 1.0e-6f);
    near(s.pitch_rad, pitch, 1.0e-6f);
    near(s.yaw_rad, 0.0f, 1.0e-6f);
    normalized(&s);
}

static void test_known_yaw_rotation(void)
{
    attitude_t s;
    const float accel[3] = {0.0f, 0.0f, TEST_G};
    const float gyro[3] = {0.0f, 0.0f, TEST_PI * 0.5f};
    unsigned int i;
    assert(attitude_init(&s, NULL, accel));
    for (i = 0U; i < 1000U; ++i) {
        assert(attitude_update(&s, gyro, accel, 0.001f));
    }
    near(s.yaw_rad, TEST_PI * 0.5f, 5.0e-5f);
    near(s.q[0], sqrtf(0.5f), 3.0e-5f);
    near(s.q[3], sqrtf(0.5f), 3.0e-5f);
    normalized(&s);
}

static void test_non_gravity_gyro_only(void)
{
    attitude_t s;
    const float level[3] = {0.0f, 0.0f, TEST_G};
    const float dynamic[3] = {2.0f * TEST_G, 0.0f, 0.0f};
    const float freefall[3] = {0.0f, 0.0f, 0.0f};
    const float gyro[3] = {TEST_PI * 0.5f, 0.0f, 0.0f};
    unsigned int i;
    assert(attitude_init(&s, NULL, level));
    for (i = 0U; i < 1000U; ++i) {
        assert(attitude_update(&s, gyro, dynamic, 0.001f));
        assert(!s.accel_used);
    }
    near(s.roll_rad, TEST_PI * 0.5f, 5.0e-5f);
    assert(attitude_update(&s, gyro, freefall, 0.001f));
    assert(!s.accel_used && s.valid);
    normalized(&s);
}

static void test_rejections_preserve_state(void)
{
    attitude_t s;
    const float level[3] = {0.0f, 0.0f, TEST_G};
    float gyro[3] = {0.0f, 0.0f, 0.0f};
    float accel[3] = {0.0f, 0.0f, TEST_G};
    float previous[4];
    assert(attitude_init(&s, NULL, level));
    memcpy(previous, s.q, sizeof(previous));
    gyro[0] = NAN;
    assert(!attitude_update(&s, gyro, accel, 0.001f));
    assert(!s.valid && !s.accel_used && s.initialized);
    assert(memcmp(s.q, previous, sizeof(previous)) == 0);
    gyro[0] = 0.0f;
    accel[1] = INFINITY;
    assert(!attitude_update(&s, gyro, accel, 0.001f));
    accel[1] = 0.0f;
    assert(!attitude_update(&s, gyro, accel, 0.0f));
    assert(!attitude_update(&s, gyro, accel, -0.001f));
    assert(!attitude_update(&s, gyro, accel, 1.0f));
    assert(!attitude_update(&s, gyro, accel, NAN));
    assert(memcmp(s.q, previous, sizeof(previous)) == 0);
    assert(attitude_update(&s, gyro, accel, 0.001f));
    assert(s.valid);
}

static void test_initialization_failure_and_recovery(void)
{
    attitude_t s;
    attitude_config_t c = attitude_default_config();
    const float level[3] = {0.0f, 0.0f, TEST_G};
    const float zero[3] = {0.0f, 0.0f, 0.0f};
    const float bad[3] = {NAN, 0.0f, TEST_G};
    assert(!attitude_init(&s, NULL, bad));
    assert(!s.initialized && !s.valid);
    assert(!attitude_update(&s, zero, zero, 0.001f));
    assert(attitude_update(&s, zero, level, 0.001f));
    assert(s.initialized && s.valid);
    c.dt_max_s = -1.0f;
    assert(!attitude_init(&s, &c, level));
    assert(!attitude_update(&s, zero, level, 0.001f));
    assert(!attitude_init(NULL, NULL, level));
    assert(!attitude_update(NULL, zero, level, 0.001f));
}

static void test_correction_sign_and_normalization(void)
{
    attitude_t s;
    const float level[3] = {0.0f, 0.0f, TEST_G};
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float roll = 0.3f;
    unsigned int i;
    assert(attitude_init(&s, NULL, level));
    s.q[0] = 2.0f * cosf(roll * 0.5f);
    s.q[1] = 2.0f * sinf(roll * 0.5f);
    for (i = 0U; i < 3000U; ++i) {
        assert(attitude_update(&s, gyro, level, 0.001f));
        normalized(&s);
    }
    assert(fabsf(s.roll_rad) < 0.002f);
    /* A corrupted quaternion is rejected, never silently re-seeded. */
    s.q[0] = NAN;
    assert(!attitude_update(&s, gyro, level, 0.001f));
    assert(!s.valid);
}

int main(void)
{
    test_level_and_static();
    test_tilt_initialization();
    test_known_yaw_rotation();
    test_non_gravity_gyro_only();
    test_rejections_preserve_state();
    test_initialization_failure_and_recovery();
    test_correction_sign_and_normalization();
    puts("attitude tests passed (7 groups)");
    return 0;
}
