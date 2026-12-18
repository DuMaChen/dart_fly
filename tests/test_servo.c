#include "servo.h"

#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    bool on[SERVO_CHANNEL_COUNT];
    uint16_t pulse[SERVO_CHANNEL_COUNT];
    unsigned int apply_count;
    unsigned int disable_count;
    bool fail_apply;
    bool fail_start;
    bool fail_stop;
} mock_t;

static bool mock_apply(void *ctx, uint8_t channel, uint16_t pulse_us)
{
    mock_t *m = ctx;
    ++m->apply_count;
    if (m->fail_apply) {
        return false;
    }
    m->pulse[channel] = pulse_us;
    return true;
}

static bool mock_enable(void *ctx, uint8_t channel, bool on)
{
    mock_t *m = ctx;
    if (!on) {
        ++m->disable_count;
    }
    if ((on && m->fail_start) || (!on && m->fail_stop)) {
        return false;
    }
    if (on) {
        assert(m->pulse[channel] != 0U); /* Apply before enable. */
    }
    m->on[channel] = on;
    return true;
}

static void setup(servo_t *s, mock_t *m, bool enabled)
{
    servo_channel_config_t config[SERVO_CHANNEL_COUNT];
    servo_hw_t hw = {m, mock_apply, mock_enable};
    uint8_t i;
    memset(m, 0, sizeof(*m));
    memcpy(config, servo_bench_defaults, sizeof(config));
    for (i = 0U; i < SERVO_CHANNEL_COUNT; ++i) {
        config[i].enabled = enabled;
    }
    assert(servo_init(s, config, &hw) == SERVO_OK);
    assert(m->disable_count == SERVO_CHANNEL_COUNT);
    assert(m->apply_count == 0U);
}

static void test_default_and_authorization(void)
{
    servo_t s;
    mock_t m;
    setup(&s, &m, false);
    assert(servo_arm(&s, 0U, true, 0U) == SERVO_ERR_DISABLED);
    assert(servo_set_pulse(&s, 0U, 1600U, 0U) == SERVO_ERR_DISABLED);
    assert(m.apply_count == 0U);
    setup(&s, &m, true);
    assert(servo_arm(&s, 0U, false, 0U) == SERVO_ERR_NOT_AUTHORIZED);
    assert(servo_set_pulse(&s, 0U, 1600U, 0U) == SERVO_ERR_NOT_ARMED);
    assert(servo_arm(&s, 4U, true, 0U) == SERVO_ERR_ARGUMENT);
    assert(servo_arm(&s, 0U, true, 0U) == SERVO_OK);
    assert(m.on[0] && m.pulse[0] == 1500U);
    assert(s.channel[0].requested_us == 1500U && s.channel[0].applied_us == 1500U);
    assert(servo_disarm(&s) == SERVO_OK);
    assert(!m.on[0] && !s.channel[0].armed);
}

static void test_clamp_and_per_channel_timeout(void)
{
    servo_t s;
    mock_t m;
    setup(&s, &m, true);
    assert(servo_arm(&s, 0U, true, 0U) == SERVO_OK);
    assert(servo_arm(&s, 1U, true, 0U) == SERVO_OK);
    assert(servo_set_pulse(&s, 0U, 0U, 1U) == SERVO_OK);
    assert(s.channel[0].requested_us == 0U && s.channel[0].applied_us == 1000U);
    assert(servo_set_pulse(&s, 0U, UINT16_MAX, 400U) == SERVO_OK);
    assert(s.channel[0].requested_us == UINT16_MAX && s.channel[0].applied_us == 2000U);
    assert(servo_update(&s, 500U) == SERVO_OK);
    assert(servo_update(&s, 501U) == SERVO_ERR_TIMEOUT);
    assert(s.channel[0].armed && !s.channel[1].armed);
    assert(s.channel[1].timeout_count == 1U && !m.on[1]);
    assert(servo_set_pulse(&s, 1U, 1500U, 502U) == SERVO_ERR_NOT_ARMED);
    assert(servo_update(&s, 901U) == SERVO_ERR_TIMEOUT);
    assert(!s.channel[0].armed && !m.on[0]);
}

static void test_late_command_and_wraparound(void)
{
    servo_t s;
    mock_t m;
    setup(&s, &m, true);
    assert(servo_arm(&s, 0U, true, UINT32_MAX - 100U) == SERVO_OK);
    assert(servo_update(&s, 99U) == SERVO_OK);
    assert(servo_set_pulse(&s, 0U, 1600U, 99U) == SERVO_OK);
    assert(servo_set_pulse(&s, 0U, 1700U, 600U) == SERVO_ERR_TIMEOUT);
    assert(!m.on[0] && s.channel[0].timeout_count == 1U);
    assert(s.channel[0].applied_us == 1600U);
    assert(servo_arm(&s, 0U, true, 700U) == SERVO_OK);
    assert(servo_arm(&s, 0U, true, 1000U) == SERVO_OK);
    assert(servo_update(&s, 1201U) == SERVO_ERR_TIMEOUT);
}

static void test_callback_failures(void)
{
    servo_t s;
    mock_t m;
    unsigned int count;
    setup(&s, &m, true);
    assert(servo_arm(&s, 0U, true, 0U) == SERVO_OK);
    assert(servo_arm(&s, 1U, true, 0U) == SERVO_OK);
    count = m.disable_count;
    m.fail_apply = true;
    assert(servo_set_pulse(&s, 0U, 1600U, 100U) == SERVO_ERR_HARDWARE);
    assert(s.fault_latched && !m.on[0] && !m.on[1]);
    assert(m.disable_count == count + SERVO_CHANNEL_COUNT);
    assert(s.channel[0].requested_us == 1600U && s.channel[0].applied_us == 1500U);
    assert(servo_arm(&s, 0U, true, 101U) == SERVO_ERR_FAULT);
    assert(servo_disarm(&s) == SERVO_ERR_FAULT);
    setup(&s, &m, true);
    m.fail_start = true;
    assert(servo_arm(&s, 0U, true, 0U) == SERVO_ERR_HARDWARE);
    assert(s.fault_latched && !s.channel[0].armed);
    setup(&s, &m, true);
    assert(servo_arm(&s, 0U, true, 0U) == SERVO_OK);
    m.fail_stop = true;
    count = m.disable_count;
    assert(servo_disarm(&s) == SERVO_ERR_HARDWARE);
    assert(m.disable_count == count + SERVO_CHANNEL_COUNT);
    assert(s.fault_latched && s.channel[0].output_unknown);
    assert(s.channel[0].hw_enabled); /* Never claim failed disable worked. */
}

static void test_bad_config_and_init(void)
{
    servo_t s;
    mock_t m;
    servo_channel_config_t config[SERVO_CHANNEL_COUNT];
    servo_hw_t hw = {&m, mock_apply, mock_enable};
    memset(&m, 0, sizeof(m));
    memcpy(config, servo_bench_defaults, sizeof(config));
    config[2].neutral_us = config[2].max_us;
    assert(servo_init(&s, config, &hw) == SERVO_ERR_CONFIG);
    assert(m.disable_count == SERVO_CHANNEL_COUNT && !s.initialized);
    assert(servo_arm(&s, 0U, true, 0U) == SERVO_ERR_FAULT);
    assert(servo_init(NULL, config, &hw) == SERVO_ERR_ARGUMENT);
    assert(servo_init(&s, NULL, &hw) == SERVO_ERR_ARGUMENT);
    assert(servo_update(NULL, 0U) == SERVO_ERR_ARGUMENT);
    memcpy(config, servo_bench_defaults, sizeof(config));
    m.fail_stop = true;
    assert(servo_init(&s, config, &hw) == SERVO_ERR_HARDWARE);
    assert(s.fault_latched && !s.initialized);
}

int main(void)
{
    test_default_and_authorization();
    test_clamp_and_per_channel_timeout();
    test_late_command_and_wraparound();
    test_callback_failures();
    test_bad_config_and_init();
    puts("servo tests passed");
    return 0;
}
