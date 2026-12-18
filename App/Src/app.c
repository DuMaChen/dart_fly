#include "app.h"
#include "board.h"
#include "fly_config.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
fly_app_t g_fly;
static uint32_t next_sample_us, next_status_ms, previous_us;
static uint32_t imu_started_us, att_reset_requested_us;
static bool status_stream_enabled;
static uint32_t rx_errors_seen, rx_overflows_seen, console_lost_seen;
static uint8_t pending_ready;
static float cal_sum[3], cal_min[3], cal_max[3];
static char line[80];
static size_t line_size;
static bool discard_line;
static const float rotation[3][3] = FLY_SENSOR_TO_BODY;
static float norm3(const float *v)
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}
static void reply(const char *s)
{
    if (!board_console_tx(s, strlen(s)))
        ++g_fly.console_drops;
}
static void remap(const float in[3], float out[3])
{
    for (unsigned i = 0; i < 3; i++)
        out[i] = rotation[i][0] * in[0] + rotation[i][1] * in[1] + rotation[i][2] * in[2];
}
static void reset_cal(void)
{
    g_fly.calibration_samples = 0;
    memset(cal_sum, 0, sizeof(cal_sum));
}
static void clear_att_reset(void)
{
    g_fly.att_reset_pending = false;
    att_reset_requested_us = 0U;
}
static bool sample_is_stationary(void)
{
    if (g_fly.sample.saturation_flags != 0U)
        return false;
    float corrected[3];
    for (unsigned i = 0; i < 3; i++)
        corrected[i] = g_fly.body_gyro_rad_s[i] - g_fly.gyro_bias_rad_s[i];
    float a = norm3(g_fly.body_accel_mps2);
    float w = norm3(corrected);
    return isfinite(a) && isfinite(w) && fabsf(a - 9.80665f) <= 0.5f && w <= 0.1f;
}
static void gyro_calibration(void)
{
    float a = norm3(g_fly.body_accel_mps2), w = norm3(g_fly.body_gyro_rad_s);
    if (!isfinite(a) || !isfinite(w) || fabsf(a - 9.80665f) > 0.5f || w > 0.1f ||
        g_fly.sample.saturation_flags != 0U)
    {
        reset_cal();
        ++g_fly.calibration_restarts;
        return;
    }
    for (unsigned i = 0; i < 3; i++)
    {
        float v = g_fly.body_gyro_rad_s[i];
        if (g_fly.calibration_samples == 0U)
        {
            cal_min[i] = v;
            cal_max[i] = v;
        }
        if (v < cal_min[i])
            cal_min[i] = v;
        if (v > cal_max[i])
            cal_max[i] = v;
        if (cal_max[i] - cal_min[i] > 0.03f)
        {
            reset_cal();
            ++g_fly.calibration_restarts;
            return;
        }
        cal_sum[i] += v;
    }
    if (++g_fly.calibration_samples >= FLY_GYRO_CAL_SAMPLES)
    {
        for (unsigned i = 0; i < 3; i++)
            g_fly.gyro_bias_rad_s[i] = cal_sum[i] / (float)FLY_GYRO_CAL_SAMPLES;
        g_fly.bias_valid = true;
        g_fly.state = FLY_IDLE;
        g_fly.attitude_needs_reset = !attitude_init(&g_fly.attitude, NULL, g_fly.body_accel_mps2);
        reply("gyro_cal done; relative attitude reset\r\n");
    }
}
static void init_imu(void)
{
    (void)servo_disarm(&g_fly.servo);
    g_fly.state = FLY_SELFTEST;
    g_fly.attitude_needs_reset = true;
    g_fly.attitude.valid = false;
    g_fly.bias_valid = false;
    g_fly.samples = 0;
    g_fly.last_sample_us = 0;
    clear_att_reset();
    reset_cal();
    memset(g_fly.gyro_bias_rad_s, 0, sizeof(g_fly.gyro_bias_rad_s));
    bmi088_bus_t bus = board_imu_bus();
    g_fly.imu_result = bmi088_init(&g_fly.imu, &bus);
    pending_ready = 0;
    (void)board_take_imu_ready();
    previous_us = 0;
    g_fly.state = g_fly.imu_result == BMI088_OK ? FLY_IDLE : FLY_FAULT;
    g_fly.fault = g_fly.imu_result == BMI088_OK ? FLY_FAULT_NONE : FLY_FAULT_IMU_INIT;
    imu_started_us = board_micros();
    next_sample_us = board_micros() + FLY_SAMPLE_PERIOD_US;
}
void app_init(void)
{
    memset(&g_fly, 0, sizeof(g_fly));
    next_sample_us = 0;
    next_status_ms = 0;
    status_stream_enabled = true;
    previous_us = 0;
    imu_started_us = 0;
    clear_att_reset();
    rx_errors_seen = 0;
    rx_overflows_seen = 0;
    console_lost_seen = 0;
    pending_ready = 0;
    line_size = 0;
    discard_line = false;
    memset(line, 0, sizeof(line));
    reset_cal();
    servo_channel_config_t cfg[4];
    memcpy(cfg, servo_bench_defaults, sizeof(cfg));
    cfg[0].enabled = FLY_ENABLE_SERVO_1 != 0;
    cfg[1].enabled = FLY_ENABLE_SERVO_2 != 0;
    cfg[2].enabled = FLY_ENABLE_SERVO_3 != 0;
    cfg[3].enabled = FLY_ENABLE_SERVO_4 != 0;
    servo_hw_t hw = {.ctx = NULL, .apply = board_servo_apply, .enable = board_servo_enable};
    if (servo_init(&g_fly.servo, cfg, &hw) != SERVO_OK)
    {
        g_fly.state = FLY_FAULT;
        g_fly.fault = FLY_FAULT_SERVO;
        return;
    }
    (void)attitude_init(&g_fly.attitude, NULL, NULL);
    openmv_init(&g_fly.camera, board_vision_tx, NULL);
    init_imu();
    (void)openmv_begin(&g_fly.camera, 0x11U, HAL_GetTick());
    reply("fly1 F411 bench ready; type help. PWM off; imu_cal while stationary.\r\n");
}
static void status(void)
{
    char s[250];
    int n =
        snprintf(s, sizeof(s),
                 "state=%u fault=%u imu=%d samples=%lu bias=%u att=%u roll_mdeg=%ld pitch_mdeg=%ld "
                 "yaw_mdeg=%ld cam=%u frames=%lu fresh=%u irq=%lu/%lu err=%lu/%lu\r\n",
                 (unsigned)g_fly.state, (unsigned)g_fly.fault, g_fly.imu_result,
                 (unsigned long)g_fly.samples, (unsigned)g_fly.bias_valid,
                 (unsigned)g_fly.attitude.valid, (long)(g_fly.attitude.roll_rad * 57295.7795f),
                 (long)(g_fly.attitude.pitch_rad * 57295.7795f),
                 (long)(g_fly.attitude.yaw_rad * 57295.7795f), (unsigned)g_fly.camera.state,
                 (unsigned long)g_fly.camera.packets, (unsigned)g_fly.camera.observation.fresh,
                 (unsigned long)g_board_stats.accel_irqs, (unsigned long)g_board_stats.gyro_irqs,
                 (unsigned long)g_fly.imu_errors, (unsigned long)g_board_stats.uart6_errors);
    if (n > 0 && (size_t)n < sizeof(s))
    {
        if (!board_console_tx(s, (size_t)n))
            ++g_fly.console_drops;
    }
}
static void imu_status(void)
{
    char age[16] = "NA";
    if (g_fly.samples != 0U)
    {
        const uint32_t age_us = board_micros() - g_fly.last_sample_us;
        (void)snprintf(age, sizeof(age), "%lu", (unsigned long)(age_us / 1000U));
    }

    char out[224];
    int n = snprintf(out, sizeof(out),
                     "imu=%d samples=%lu age_ms=%s att=%u errors=%lu missed=%lu accel_sat=%lu "
                     "gyro_sat=%lu tx_drops=%lu reset_pend=%u\r\n",
                     g_fly.imu_result, (unsigned long)g_fly.samples, age,
                     (unsigned)g_fly.attitude.valid, (unsigned long)g_fly.imu_errors,
                     (unsigned long)g_fly.missed_periods, (unsigned long)g_fly.accel_sat_count,
                     (unsigned long)g_fly.gyro_sat_count, (unsigned long)g_fly.console_drops,
                     (unsigned)g_fly.att_reset_pending);
    if (n > 0 && (size_t)n < sizeof(out))
        reply(out);
}
static bool parse_servo(const char *s, unsigned long *ch, unsigned long *pulse, bool two)
{
    char *end;
    *ch = strtoul(s, &end, 10);
    if (end == s || *ch < 1UL || *ch > 4UL)
        return false;
    if (!two)
        return *end == '\0';
    if (*end != ' ')
        return false;
    s = end + 1;
    *pulse = strtoul(s, &end, 10);
    return end != s && *end == '\0' && *pulse <= 65535UL;
}
static void camera_status(uint32_t ms)
{
    const openmv_t *c = &g_fly.camera;
    const openmv_observation_t *o = &c->observation;
    char out[250];
    uint32_t age = c->packets != 0U ? (uint32_t)(ms - o->received_ms) : UINT32_MAX;
    int n = snprintf(out, sizeof(out),
        "cam=%s rdy=%lu ignored=%lu frames=%lu bad=%lu gap=%lu txe=%lu rxe=%lu ovf=%lu "
        "fresh=%u rect=%u,%u,%u,%u age=%lu\r\n",
        openmv_state_name(c->state), (unsigned long)c->ready_packets,
        (unsigned long)c->ignored_ready_packets, (unsigned long)c->packets,
        (unsigned long)c->invalid_packets, (unsigned long)c->gap_resets,
        (unsigned long)c->tx_errors, (unsigned long)g_board_stats.uart6_errors,
        (unsigned long)g_board_stats.uart6_overflows, (unsigned)o->fresh,
        (unsigned)o->x, (unsigned)o->y, (unsigned)o->w, (unsigned)o->h, (unsigned long)age);
    if (n > 0 && (size_t)n < sizeof(out))
        reply(out);
}
static void command(const char *s, uint32_t ms)
{
    if (strcmp(s, "help") == 0)
    {
        reply("status | imu_status | imu_init | imu_cal | att_reset | stream on | stream off | "
              "cam_init | cam_start | cam_status | servo_arm N | servo N US | servo_off\r\n");
        return;
    }
    if (strcmp(s, "status") == 0)
    {
        status();
        return;
    }
    if (strcmp(s, "imu_status") == 0)
    {
        imu_status();
        return;
    }
    if (strcmp(s, "stream off") == 0)
    {
        status_stream_enabled = false;
        reply("stream off\r\n");
        return;
    }
    if (strcmp(s, "stream on") == 0)
    {
        status_stream_enabled = true;
        next_status_ms = ms + 1000U;
        reply("stream on\r\n");
        return;
    }
    if (strcmp(s, "imu_init") == 0)
    {
        init_imu();
        reply("IMU reinit completed; see status\r\n");
        return;
    }
    if (strcmp(s, "cam_init") == 0)
    {
        reply(openmv_begin(&g_fly.camera, 0x11, ms)
            ? "mode sent; wait for READY; run H743 main.py or uart_link_selftest.py\r\n"
            : "mode TX failed; inspect cam_status\r\n");
        return;
    }
    if (strcmp(s, "cam_status") == 0)
    {
        camera_status(ms);
        return;
    }
    if (strcmp(s, "cam_start") == 0)
    {
        if (g_fly.camera.state != OMV_READY)
            reply("camera not ready; inspect cam_status and run cam_init\r\n");
        else
            reply(openmv_start_capture(&g_fly.camera, ms) ? "capture requested\r\n"
                                                       : "AB TX failed; inspect cam_status\r\n");
        return;
    }
    if (strcmp(s, "servo_off") == 0)
    {
        (void)servo_disarm(&g_fly.servo);
        reply("PWM off\r\n");
        return;
    }
    if (strcmp(s, "imu_cal") == 0 && g_fly.state == FLY_IDLE)
    {
        (void)servo_disarm(&g_fly.servo);
        clear_att_reset();
        reset_cal();
        g_fly.bias_valid = false;
        g_fly.attitude.valid = false;
        g_fly.attitude_needs_reset = true;
        g_fly.state = FLY_CALIBRATING;
        reply("keep IMU stationary for 200 valid samples\r\n");
        return;
    }
    if (strcmp(s, "att_reset") == 0 && g_fly.state == FLY_IDLE && g_fly.bias_valid)
    {
        if (g_fly.att_reset_pending)
        {
            reply("att_reset already pending\r\n");
            return;
        }
        g_fly.att_reset_pending = true;
        att_reset_requested_us = board_micros();
        reply("att_reset waiting for stationary sample\r\n");
        return;
    }
    unsigned long ch = 0, pulse = 0;
    servo_status_t result;
    if (g_fly.state == FLY_IDLE && strncmp(s, "servo_arm ", 10) == 0 &&
        parse_servo(s + 10, &ch, &pulse, false))
    {
        result = servo_arm(&g_fly.servo, (uint8_t)(ch - 1U), true, ms);
    }
    else if (g_fly.state == FLY_IDLE && strncmp(s, "servo ", 6) == 0 &&
             parse_servo(s + 6, &ch, &pulse, true))
    {
        result = servo_set_pulse(&g_fly.servo, (uint8_t)(ch - 1U), (uint16_t)pulse, ms);
    }
    else
    {
        ++g_fly.console_errors;
        reply("invalid command/state; type help\r\n");
        return;
    }
    char out[60];
    int n = snprintf(out, sizeof(out), "servo result=%u (0=OK); 500ms per-channel timeout\r\n",
                     (unsigned)result);
    if (n > 0 && (size_t)n < sizeof(out))
        reply(out);
}
static void console_poll(uint32_t ms)
{
    uint32_t lost = g_board_stats.uart2_errors + g_board_stats.uart2_overflows;
    if (lost != console_lost_seen)
    {
        console_lost_seen = lost;
        discard_line = true;
        line_size = 0;
    }
    uint8_t b;
    unsigned budget = 128U;
    while (budget-- != 0U && board_console_pop(&b))
    {
        if (b == '\r' || b == '\n')
        {
            if (!discard_line && line_size != 0U)
            {
                line[line_size] = '\0';
                command(line, ms);
            }
            line_size = 0;
            discard_line = false;
        }
        else if (!discard_line)
        {
            if (b >= 32U && b < 127U && line_size < sizeof(line) - 1U)
                line[line_size++] = (char)b;
            else
            {
                line_size = 0;
                discard_line = true;
                ++g_fly.console_errors;
            }
        }
    }
}
static void sample_poll(uint32_t now)
{
    if ((int32_t)(now - next_sample_us) < 0)
        return;
    if ((uint32_t)(now - next_sample_us) >= FLY_SAMPLE_PERIOD_US)
        ++g_fly.missed_periods;
    next_sample_us = now + FLY_SAMPLE_PERIOD_US;
    if (g_fly.state == FLY_FAULT)
        return;
    pending_ready |= board_take_imu_ready();
    g_fly.imu_result = bmi088_read(&g_fly.imu, now, pending_ready, &g_fly.sample);
    if (g_fly.imu_result == BMI088_NOT_READY)
        return;
    pending_ready = 0;
    if (g_fly.imu_result != BMI088_OK)
    {
        ++g_fly.imu_errors;
        clear_att_reset();
        g_fly.state = FLY_FAULT;
        g_fly.fault = FLY_FAULT_IMU_READ;
        g_fly.attitude.valid = false;
        (void)servo_disarm(&g_fly.servo);
        return;
    }
    ++g_fly.samples;
    if (g_fly.sample.saturation_flags & BMI088_SATURATED_ACCEL)
        ++g_fly.accel_sat_count;
    if (g_fly.sample.saturation_flags & BMI088_SATURATED_GYRO)
        ++g_fly.gyro_sat_count;
    g_fly.last_sample_us = now;
    remap(g_fly.sample.accel_mps2, g_fly.body_accel_mps2);
    remap(g_fly.sample.gyro_rad_s, g_fly.body_gyro_rad_s);
    float dt = (float)(uint32_t)(now - previous_us) * 1e-6f;
    previous_us = now;
    if (g_fly.state == FLY_CALIBRATING)
    {
        gyro_calibration();
        return;
    }
    if (g_fly.att_reset_pending)
    {
        if ((uint32_t)(now - att_reset_requested_us) >= FLY_ATT_RESET_TIMEOUT_US)
        {
            clear_att_reset();
            reply("att_reset timeout; no stationary sample\r\n");
        }
        else if (sample_is_stationary())
        {
            bool ok = attitude_init(&g_fly.attitude, NULL, g_fly.body_accel_mps2);
            g_fly.attitude_needs_reset = !ok;
            clear_att_reset();
            reply(ok ? "relative attitude reset; stationary sample captured\r\n"
                     : "invalid gravity input\r\n");
            app_on_sample(&g_fly);
            return;
        }
    }
    if (g_fly.sample.saturation_flags != 0U)
    {
        g_fly.attitude.valid = false;
        g_fly.attitude_needs_reset = true;
        return;
    }
    if (!g_fly.attitude_needs_reset)
    {
        float corrected[3];
        for (unsigned i = 0; i < 3; i++)
            corrected[i] = g_fly.body_gyro_rad_s[i] - g_fly.gyro_bias_rad_s[i];
        if (!attitude_update(&g_fly.attitude, corrected, g_fly.body_accel_mps2, dt))
        {
            ++g_fly.rejected_attitude;
            g_fly.attitude_needs_reset = true;
        }
    }
    app_on_sample(&g_fly);
}
void app_poll(void)
{
    uint32_t now = board_micros(), ms = HAL_GetTick();
    if (g_board_stats.uart6_errors != rx_errors_seen ||
        g_board_stats.uart6_overflows != rx_overflows_seen)
    {
        rx_errors_seen = g_board_stats.uart6_errors;
        rx_overflows_seen = g_board_stats.uart6_overflows;
        uint8_t discard;
        unsigned drain = 512;
        while (drain-- != 0U && board_vision_pop(&discard, NULL))
        {
        }
        openmv_rx_gap(&g_fly.camera);
    }
    uint8_t byte;
    unsigned budget = 128U;
    uint32_t received_ms;
    while (budget-- != 0U && board_vision_pop(&byte, &received_ms))
        openmv_feed(&g_fly.camera, byte, received_ms);
    openmv_tick(&g_fly.camera, ms);
    sample_poll(now);
    console_poll(ms);
    (void)servo_update(&g_fly.servo, ms);
    /* Commands such as imu_init may block briefly; refresh clocks afterwards. */
    now = board_micros();
    ms = HAL_GetTick();
    uint32_t since = g_fly.samples != 0U ? (uint32_t)(now - g_fly.last_sample_us)
                                         : (uint32_t)(now - imu_started_us);
    uint32_t limit = g_fly.samples != 0U ? FLY_IMU_STALE_US : 500000U;
    if (g_fly.state != FLY_FAULT && since > limit)
    {
        clear_att_reset();
        g_fly.attitude.valid = false;
        g_fly.attitude_needs_reset = true;
        reset_cal();
        g_fly.state = FLY_FAULT;
        g_fly.fault = FLY_FAULT_IMU_STALE;
        (void)servo_disarm(&g_fly.servo);
    }
    if (g_fly.servo.fault_latched)
    {
        clear_att_reset();
        g_fly.state = FLY_FAULT;
        g_fly.fault = FLY_FAULT_SERVO;
    }
    if (g_fly.att_reset_pending &&
        (uint32_t)(now - att_reset_requested_us) >= FLY_ATT_RESET_TIMEOUT_US)
    {
        clear_att_reset();
        reply("att_reset timeout; no stationary sample\r\n");
    }
    if (status_stream_enabled && (int32_t)(ms - next_status_ms) >= 0)
    {
        next_status_ms = ms + 1000U;
        status();
    }
}
__attribute__((weak)) void app_on_sample(const fly_app_t *snapshot)
{
    (void)snapshot;
}
