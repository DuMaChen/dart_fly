#include "servo.h"

#include <stddef.h>
#include <string.h>

const servo_channel_config_t servo_bench_defaults[SERVO_CHANNEL_COUNT] = {
    {1000U, 1500U, 2000U, false},
    {1000U, 1500U, 2000U, false},
    {1000U, 1500U, 2000U, false},
    {1000U, 1500U, 2000U, false}};

static servo_status_t status(servo_t *s, servo_status_t result)
{
    s->last_error = result;
    return result;
}

static bool disable_channel(servo_t *s, uint8_t channel)
{
    bool ok = s->hw.enable(s->hw.ctx, channel, false);
    s->channel[channel].armed = false;
    if (ok)
    {
        s->channel[channel].hw_enabled = false;
        s->channel[channel].output_unknown = false;
    }
    else
    {
        s->channel[channel].output_unknown = true;
    }
    return ok;
}

static bool disable_all(servo_t *s)
{
    bool ok = true;
    uint8_t i;
    for (i = 0U; i < SERVO_CHANNEL_COUNT; ++i)
    {
        if (!disable_channel(s, i))
        {
            ok = false;
        }
    }
    return ok;
}

static servo_status_t hardware_fault(servo_t *s)
{
    s->fault_latched = true;
    (void)disable_all(s); /* Attempt every output even if another disable fails. */
    return status(s, SERVO_ERR_HARDWARE);
}

static bool configuration_valid(const servo_channel_config_t *c)
{
    return c->min_us > 0U && c->min_us < c->neutral_us && c->neutral_us < c->max_us;
}

servo_status_t servo_init(servo_t *s, const servo_channel_config_t config[SERVO_CHANNEL_COUNT],
                          const servo_hw_t *hw)
{
    uint8_t i;
    servo_hw_t hw_copy;
    servo_channel_config_t config_copy[SERVO_CHANNEL_COUNT];
    if (s == NULL || config == NULL || hw == NULL || hw->apply == NULL || hw->enable == NULL)
    {
        return SERVO_ERR_ARGUMENT;
    }
    /* Copies permit deliberate reinitialization using s->config and s->hw. */
    hw_copy = *hw;
    memcpy(config_copy, config, sizeof(config_copy));
    memset(s, 0, sizeof(*s));
    s->hw = hw_copy;
    memcpy(s->config, config_copy, sizeof(s->config));
    if (!disable_all(s))
    {
        s->fault_latched = true;
        return status(s, SERVO_ERR_HARDWARE);
    }
    for (i = 0U; i < SERVO_CHANNEL_COUNT; ++i)
    {
        if (!configuration_valid(&s->config[i]))
        {
            s->fault_latched = true;
            return status(s, SERVO_ERR_CONFIG);
        }
    }
    s->initialized = true;
    return status(s, SERVO_OK);
}

static servo_status_t check_channel(servo_t *s, uint8_t channel)
{
    if (s == NULL || channel >= SERVO_CHANNEL_COUNT)
    {
        return SERVO_ERR_ARGUMENT;
    }
    if (!s->initialized || s->fault_latched)
    {
        return status(s, SERVO_ERR_FAULT);
    }
    if (!s->config[channel].enabled)
    {
        return status(s, SERVO_ERR_DISABLED);
    }
    return SERVO_OK;
}

servo_status_t servo_arm(servo_t *s, uint8_t channel, bool explicit_request, uint32_t now_ms)
{
    servo_status_t result = check_channel(s, channel);
    if (result != SERVO_OK)
    {
        return result;
    }
    if (!explicit_request)
    {
        return status(s, SERVO_ERR_NOT_AUTHORIZED);
    }
    if (s->channel[channel].armed)
    {
        /* Repeated arm does not replace regular command heartbeats. */
        return status(s, SERVO_OK);
    }
    s->channel[channel].requested_us = s->config[channel].neutral_us;
    if (!s->hw.apply(s->hw.ctx, channel, s->config[channel].neutral_us))
    {
        return hardware_fault(s);
    }
    s->channel[channel].applied_us = s->config[channel].neutral_us;
    if (!s->hw.enable(s->hw.ctx, channel, true))
    {
        return hardware_fault(s);
    }
    s->channel[channel].armed = true;
    s->channel[channel].hw_enabled = true;
    s->channel[channel].last_command_ms = now_ms;
    return status(s, SERVO_OK);
}

servo_status_t servo_disarm(servo_t *s)
{
    if (s == NULL || s->hw.enable == NULL)
    {
        return SERVO_ERR_ARGUMENT;
    }
    if (!disable_all(s))
    {
        s->fault_latched = true;
        return status(s, SERVO_ERR_HARDWARE);
    }
    /* Deliberately does not clear a fault latch. Reinitialize to recover. */
    return status(s, s->fault_latched ? SERVO_ERR_FAULT : SERVO_OK);
}

servo_status_t servo_set_pulse(servo_t *s, uint8_t channel, uint16_t requested_us, uint32_t now_ms)
{
    uint16_t limited;
    servo_status_t result = check_channel(s, channel);
    if (result != SERVO_OK)
    {
        return result;
    }
    if (!s->channel[channel].armed)
    {
        return status(s, SERVO_ERR_NOT_ARMED);
    }
    /* A late write must not silently revive an expired channel if update was
     * delayed; an explicit new arm is required after a deadman expiration. */
    if ((uint32_t)(now_ms - s->channel[channel].last_command_ms) > SERVO_DEADMAN_MS)
    {
        ++s->channel[channel].timeout_count;
        if (!disable_channel(s, channel))
        {
            return hardware_fault(s);
        }
        return status(s, SERVO_ERR_TIMEOUT);
    }
    s->channel[channel].requested_us = requested_us;
    limited = requested_us;
    if (limited < s->config[channel].min_us)
    {
        limited = s->config[channel].min_us;
    }
    if (limited > s->config[channel].max_us)
    {
        limited = s->config[channel].max_us;
    }
    if (!s->hw.apply(s->hw.ctx, channel, limited))
    {
        return hardware_fault(s);
    }
    s->channel[channel].applied_us = limited;
    s->channel[channel].last_command_ms = now_ms;
    return status(s, SERVO_OK);
}

servo_status_t servo_update(servo_t *s, uint32_t now_ms)
{
    uint8_t i;
    bool expired = false;
    if (s == NULL)
    {
        return SERVO_ERR_ARGUMENT;
    }
    if (!s->initialized || s->fault_latched)
    {
        return status(s, SERVO_ERR_FAULT);
    }
    for (i = 0U; i < SERVO_CHANNEL_COUNT; ++i)
    {
        if (s->channel[i].armed &&
            (uint32_t)(now_ms - s->channel[i].last_command_ms) > SERVO_DEADMAN_MS)
        {
            ++s->channel[i].timeout_count;
            expired = true;
            if (!disable_channel(s, i))
            {
                return hardware_fault(s);
            }
        }
    }
    return status(s, expired ? SERVO_ERR_TIMEOUT : SERVO_OK);
}
