#include "app.h"
#include "board.h"
#include "fly_config.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Real app/attitude/openmv/servo code is linked. Only board hardware, clock
 * and BMI088 bus-facing API are mocked; register-level BMI088 has its own test.
 */
board_stats_t g_board_stats;
static uint64_t clock_us;
static bool data_ready;
static int init_result;
static int read_result;
static bmi088_sample_t input_sample;
static unsigned int samples_read;
static unsigned int pwm_enable_calls;
static bool pwm_enabled[4];
static uint16_t pwm_pulse[4];
static char console_input[1024];
static size_t console_head, console_tail;
static char console_output[16384];
static size_t output_size;
static bool console_tx_blocked;
static uint8_t vision_input[512];
static uint32_t vision_time[512];
static size_t vision_head, vision_tail;
static uint8_t vision_output[64];
static size_t vision_output_size;

uint32_t HAL_GetTick(void) { return (uint32_t)(clock_us / 1000U); }
uint32_t board_micros(void) { return (uint32_t)clock_us; }
uint8_t board_take_imu_ready(void)
{
    return data_ready ? BMI088_READY_BOTH : 0U;
}
bool board_vision_pop(uint8_t *value, uint32_t *received_ms)
{
    if (vision_tail == vision_head) return false;
    *value = vision_input[vision_tail];
    if (received_ms != NULL) *received_ms = vision_time[vision_tail];
    ++vision_tail;
    return true;
}
bool board_console_pop(uint8_t *value)
{
    if (console_tail == console_head) return false;
    *value = (uint8_t)console_input[console_tail++];
    return true;
}
bool board_vision_tx(void *ctx, uint8_t value)
{
    (void)ctx;
    assert(vision_output_size < sizeof(vision_output));
    vision_output[vision_output_size++] = value;
    return true;
}
bool board_console_tx(const char *data, size_t n)
{
    if (console_tx_blocked) return false;
    assert(output_size + n < sizeof(console_output));
    memcpy(console_output + output_size, data, n);
    output_size += n;
    console_output[output_size] = '\0';
    return true;
}
bmi088_bus_t board_imu_bus(void)
{
    const bmi088_bus_t bus = {0};
    return bus;
}
bool board_servo_apply(void *ctx, uint8_t ch, uint16_t us)
{
    (void)ctx;
    assert(ch < 4U);
    pwm_pulse[ch] = us;
    return true;
}
bool board_servo_enable(void *ctx, uint8_t ch, bool on)
{
    (void)ctx;
    assert(ch < 4U);
    pwm_enabled[ch] = on;
    if (on) ++pwm_enable_calls;
    return true;
}
int bmi088_init(bmi088_t *d, const bmi088_bus_t *bus)
{
    memset(d, 0, sizeof(*d));
    d->bus = *bus;
    d->initialized = init_result == BMI088_OK;
    return init_result;
}
int bmi088_read(bmi088_t *d, uint32_t timestamp_us, uint8_t ready_mask,
                bmi088_sample_t *sample)
{
    if (!d->initialized) return BMI088_ERR_NOT_INITIALIZED;
    if (read_result != BMI088_OK) return read_result;
    if ((ready_mask & BMI088_READY_BOTH) != BMI088_READY_BOTH)
        return BMI088_NOT_READY;
    *sample = input_sample;
    sample->timestamp_us = timestamp_us;
    sample->sequence = ++d->sequence;
    ++samples_read;
    return BMI088_OK;
}

static void advance(uint32_t elapsed_us)
{
    clock_us += elapsed_us;
    app_poll();
}
static void queue_console(const char *s)
{
    const size_t n = strlen(s);
    assert(console_head + n <= sizeof(console_input));
    memcpy(console_input + console_head, s, n);
    console_head += n;
}
static void command(const char *s)
{
    queue_console(s);
    queue_console("\n");
    app_poll();
}
static void queue_vision(const uint8_t *bytes, size_t n, uint32_t received_ms)
{
    size_t i;
    assert(vision_head + n <= sizeof(vision_input));
    for (i = 0U; i < n; ++i) {
        vision_input[vision_head] = bytes[i];
        vision_time[vision_head++] = received_ms;
    }
}
static void setup(void)
{
    /* Keep wall clock monotonically increasing across simulated app restarts. */
    clock_us += 1000000U;
    memset(&g_board_stats, 0, sizeof(g_board_stats));
    memset(&input_sample, 0, sizeof(input_sample));
    input_sample.accel_mps2[2] = 9.80665f;
    input_sample.gyro_rad_s[0] = 0.01f;
    input_sample.gyro_rad_s[1] = -0.02f;
    input_sample.gyro_rad_s[2] = 0.005f;
    data_ready = true;
    init_result = BMI088_OK;
    read_result = BMI088_OK;
    samples_read = 0U;
    pwm_enable_calls = 0U;
    memset(pwm_enabled, 0, sizeof(pwm_enabled));
    memset(pwm_pulse, 0, sizeof(pwm_pulse));
    console_head = console_tail = output_size = 0U;
    console_tx_blocked = false;
    vision_head = vision_tail = vision_output_size = 0U;
    memset(console_output, 0, sizeof(console_output));
    app_init();
    assert(g_fly.state == FLY_IDLE);
    assert(g_fly.fault == FLY_FAULT_NONE);
    assert(!g_fly.bias_valid && !g_fly.attitude.valid);
    assert(g_fly.attitude_needs_reset);
    assert(vision_output_size == 1U && vision_output[0] == 0x11U);
}
static void calibrate(void)
{
    unsigned int i;
    command("imu_cal");
    assert(g_fly.state == FLY_CALIBRATING);
    for (i = 0U; i < FLY_GYRO_CAL_SAMPLES; ++i)
        advance(FLY_SAMPLE_PERIOD_US);
    assert(g_fly.state == FLY_IDLE);
    assert(g_fly.bias_valid && g_fly.attitude.valid);
    assert(!g_fly.attitude_needs_reset);
    assert(g_fly.calibration_samples == FLY_GYRO_CAL_SAMPLES);
}
static void assert_pwm_off(void)
{
    unsigned int i;
    assert(pwm_enable_calls == 0U);
    for (i = 0U; i < 4U; ++i) {
        assert(!pwm_enabled[i]);
        assert(!g_fly.servo.channel[i].armed);
    }
}

static void test_boot_calibration_and_default_outputs(void)
{
    unsigned int i;
    uint32_t errors;
    setup();
    advance(FLY_SAMPLE_PERIOD_US);
    assert(g_fly.samples == 1U && samples_read == 1U);
    assert(!g_fly.attitude.valid);
    errors = g_fly.console_errors;
    command("att_reset");
    assert(g_fly.console_errors == errors + 1U);
    command("servo_arm 1");
    /* servo_update also executes in this poll and refreshes last_error. */
    assert(strstr(console_output, "servo result=3 ") != NULL);
    assert_pwm_off();
    calibrate();
    for (i = 0U; i < 3U; ++i)
        assert(fabsf(g_fly.gyro_bias_rad_s[i] - input_sample.gyro_rad_s[i]) < 1.0e-6f);
    advance(FLY_SAMPLE_PERIOD_US);
    assert(g_fly.attitude.valid);
    assert(fabsf(g_fly.attitude.yaw_rad) < 1.0e-6f);
    assert_pwm_off();
}

static void test_bad_dt_saturation_and_manual_reset(void)
{
    setup();
    calibrate();
    advance(60000U); /* exceeds attitude's 50ms limit, below IMU stale limit */
    assert(g_fly.state == FLY_IDLE);
    assert(!g_fly.attitude.valid && g_fly.attitude_needs_reset);
    assert(g_fly.rejected_attitude == 1U);
    command("att_reset");
    assert(g_fly.att_reset_pending && !g_fly.attitude.valid);
    advance(FLY_SAMPLE_PERIOD_US);
    assert(!g_fly.att_reset_pending && g_fly.attitude.valid && !g_fly.attitude_needs_reset);
    advance(FLY_SAMPLE_PERIOD_US);
    assert(g_fly.attitude.valid);
    input_sample.saturation_flags = BMI088_SATURATED_GYRO;
    advance(FLY_SAMPLE_PERIOD_US);
    assert(!g_fly.attitude.valid && g_fly.attitude_needs_reset);
    input_sample.saturation_flags = 0U;
    advance(FLY_SAMPLE_PERIOD_US);
    assert(!g_fly.attitude.valid); /* clean data alone does not hide the gap */
    command("att_reset");
    assert(g_fly.att_reset_pending && !g_fly.attitude.valid);
    advance(FLY_SAMPLE_PERIOD_US);
    assert(!g_fly.att_reset_pending && g_fly.attitude.valid && !g_fly.attitude_needs_reset);
}

static void test_reinit_invalidates_previous_bias(void)
{
    unsigned int i;
    setup();
    calibrate();
    command("imu_init");
    assert(g_fly.state == FLY_IDLE && !g_fly.bias_valid);
    assert(!g_fly.attitude.valid && g_fly.attitude_needs_reset);
    assert(g_fly.samples == 0U);
    for (i = 0U; i < 3U; ++i) assert(g_fly.gyro_bias_rad_s[i] == 0.0f);
    advance(FLY_SAMPLE_PERIOD_US);
    command("att_reset");
    assert(!g_fly.attitude.valid && g_fly.attitude_needs_reset);
    assert_pwm_off();
}

static void test_first_sample_and_existing_sample_stale(void)
{
    setup();
    data_ready = false;
    advance(500000U);
    assert(g_fly.state == FLY_IDLE);
    advance(1U);
    assert(g_fly.state == FLY_FAULT && g_fly.fault == FLY_FAULT_IMU_STALE);
    assert(!g_fly.attitude.valid);
    assert_pwm_off();
    setup();
    calibrate();
    data_ready = false;
    advance(FLY_IMU_STALE_US);
    assert(g_fly.state == FLY_IDLE);
    advance(1U);
    assert(g_fly.state == FLY_FAULT && g_fly.fault == FLY_FAULT_IMU_STALE);
    assert(!g_fly.attitude.valid && g_fly.attitude_needs_reset);
    assert_pwm_off();
}

static void test_state_restrictions_and_read_error(void)
{
    uint32_t errors;
    setup();
    command("imu_cal");
    errors = g_fly.console_errors;
    command("servo_arm 1");
    command("att_reset");
    command("imu_cal");
    assert(g_fly.console_errors == errors + 3U);
    assert(g_fly.state == FLY_CALIBRATING);
    assert_pwm_off();
    read_result = BMI088_ERR_BUS;
    advance(FLY_SAMPLE_PERIOD_US);
    assert(g_fly.state == FLY_FAULT && g_fly.fault == FLY_FAULT_IMU_READ);
    assert(g_fly.imu_errors == 1U && !g_fly.attitude.valid);
    errors = g_fly.console_errors;
    command("imu_cal");
    command("servo 1 1500");
    assert(g_fly.console_errors == errors + 2U);
    read_result = BMI088_OK;
    command("imu_init");
    assert(g_fly.state == FLY_IDLE && g_fly.fault == FLY_FAULT_NONE);
    init_result = BMI088_ERR_ID;
    command("imu_init");
    assert(g_fly.state == FLY_FAULT && g_fly.fault == FLY_FAULT_IMU_INIT);
    assert_pwm_off();
}

static void test_vision_irq_timestamp_and_error_flush(void)
{
    const uint8_t ready[] = {0xFFU,'R','P','D','A','R','T'};
    const uint8_t blob[] = {0xFFU,0U,20U,0U,30U,10U,10U};
    setup();
    queue_vision(ready, sizeof(ready), HAL_GetTick());
    app_poll();
    assert(g_fly.camera.state == OMV_READY);
    command("cam_start");
    assert(g_fly.camera.state == OMV_WAKE_WAIT);
    advance(100000U);
    assert(g_fly.camera.state == OMV_STREAM);
    queue_vision(blob, sizeof(blob), HAL_GetTick());
    app_poll();
    assert(g_fly.camera.observation.fresh);
    /* A delayed foreground parse must retain the actual receive timestamp. */
    queue_vision(blob, sizeof(blob), HAL_GetTick());
    advance(151000U);
    assert(!g_fly.camera.observation.fresh);
    assert(g_fly.camera.packets == 2U);
    queue_vision(blob, sizeof(blob), HAL_GetTick());
    ++g_board_stats.uart6_errors;
    app_poll();
    assert(g_fly.camera.packets == 2U);
    assert(!g_fly.camera.observation.fresh && g_fly.camera.gap_resets != 0U);
}

static void test_app_restart_drops_partial_console_command(void)
{
    setup();
    queue_console("imu_");
    app_poll();
    app_init();
    queue_console("cal\n");
    app_poll();
    assert(g_fly.state == FLY_IDLE); /* must not concatenate into imu_cal */
    assert(g_fly.console_errors == 1U);
    assert_pwm_off();
}
static void test_camera_console_and_duplicate_ready(void)
{
    const uint8_t ready[] = {0xFFU,'R','P','D','A','R','T'};
    const uint8_t pattern[] = {0xFFU,0U,120U,0U,80U,20U,10U};
    setup();
    command("cam_status");
    assert(strstr(console_output, "cam=WAIT_READY") != NULL);
    queue_vision(ready, sizeof(ready), HAL_GetTick());
    app_poll();
    command("cam_start");
    queue_vision(ready, sizeof(ready), HAL_GetTick());
    app_poll();
    assert(g_fly.camera.state == OMV_WAKE_WAIT);
    assert(g_fly.camera.ignored_ready_packets == 1U);
    advance(100000U);
    assert(g_fly.camera.state == OMV_STREAM);
    queue_vision(pattern, sizeof(pattern), HAL_GetTick());
    app_poll();
    command("cam_status");
    assert(strstr(console_output, "cam=STREAM") != NULL);
    assert(strstr(console_output, "rect=120,80,20,10") != NULL);
    assert(g_fly.camera.observation.center_x == 130.0f);
    assert(g_fly.camera.observation.center_y == 85.0f);
    read_result = BMI088_ERR_BUS;
    advance(FLY_SAMPLE_PERIOD_US);
    assert(g_fly.state == FLY_FAULT);
    output_size = 0U;
    console_output[0] = '\0';
    command("cam_status");
    assert(strstr(console_output, "cam=STREAM") != NULL);
    assert_pwm_off();
}

static void test_console_diagnostics_and_stream(void)
{
    setup();
    command("stream off");
    assert(strstr(console_output, "stream off") != NULL);
    command("imu_status");
    assert(strstr(console_output, "samples=0 age_ms=NA att=0") != NULL);
    assert(strstr(console_output, "accel_sat=0 gyro_sat=0") != NULL);

    input_sample.saturation_flags = BMI088_SATURATED_ACCEL;
    advance(FLY_SAMPLE_PERIOD_US);
    input_sample.saturation_flags = BMI088_SATURATED_GYRO;
    advance(FLY_SAMPLE_PERIOD_US);
    input_sample.saturation_flags = 0U;
    const size_t stopped_size = output_size;
    advance(1000000U);
    assert(output_size == stopped_size);
    command("status");
    assert(strstr(console_output + stopped_size, "state=") != NULL);
    command("imu_status");
    assert(strstr(console_output + stopped_size, "accel_sat=1 gyro_sat=1") != NULL);
    assert(strstr(console_output + stopped_size, "samples=3 age_ms=0 att=0") != NULL);
    assert(g_fly.accel_sat_count == 1U && g_fly.gyro_sat_count == 1U);

    command("stream on");
    const size_t started_size = output_size;
    advance(999000U);
    assert(output_size == started_size);
    advance(1000U);
    assert(strstr(console_output + started_size, "state=") != NULL);
    assert_pwm_off();
}

static void test_console_sample_age_and_tx_drops(void)
{
    setup();
    command("stream off");
    calibrate();

    data_ready = false;
    advance(12000U);
    const size_t before_blocked = output_size;
    console_tx_blocked = true;
    command("status");
    assert(g_fly.console_drops == 1U);
    command("imu_status");
    assert(g_fly.console_drops == 2U);
    assert(output_size == before_blocked);

    console_tx_blocked = false;
    command("imu_status");
    assert(strstr(console_output + before_blocked, "age_ms=12 att=1") != NULL);
    assert(strstr(console_output + before_blocked, "tx_drops=2") != NULL);
    assert_pwm_off();
}

static void test_deferred_att_reset_timing_and_guards(void)
{
    /* 1) 40 ms gap before att_reset, then 15 ms later a fresh stationary sample
     * arrives: must wait for the fresh sample, capture once, and keep subsequent
     * 5 ms updates valid without failing dt > 50 ms. */
    setup();
    command("stream off");
    calibrate();
    g_fly.attitude.valid = false;
    g_fly.attitude_needs_reset = true;

    data_ready = false;
    advance(40000U);
    const size_t before_req = output_size;
    command("att_reset");
    assert(g_fly.att_reset_pending);
    assert(!g_fly.attitude.valid && g_fly.attitude_needs_reset);
    assert(strstr(console_output + before_req, "waiting for stationary sample") != NULL);
    assert(strstr(console_output + before_req, "stationary sample captured") == NULL);

    data_ready = true;
    advance(15000U);
    assert(!g_fly.att_reset_pending);
    assert(g_fly.attitude.valid && !g_fly.attitude_needs_reset);
    assert(strstr(console_output + before_req, "stationary sample captured") != NULL);
    const size_t after_capture = output_size;
    advance(FLY_SAMPLE_PERIOD_US);
    assert(g_fly.attitude.valid && !g_fly.attitude_needs_reset);
    assert(strstr(console_output + after_capture, "stationary sample captured") == NULL);

    /* 2) Moving, off-1g, and saturated samples are ignored while pending; a clean
     * stationary sample within 50 ms then completes the reset. */
    g_fly.attitude.valid = false;
    g_fly.attitude_needs_reset = true;
    command("att_reset");
    assert(g_fly.att_reset_pending);

    input_sample.gyro_rad_s[2] = g_fly.gyro_bias_rad_s[2] + 0.5f;
    advance(10000U);
    assert(g_fly.att_reset_pending && !g_fly.attitude.valid);

    input_sample.gyro_rad_s[2] = g_fly.gyro_bias_rad_s[2];
    input_sample.accel_mps2[2] = 12.0f;
    advance(10000U);
    assert(g_fly.att_reset_pending && !g_fly.attitude.valid);

    input_sample.accel_mps2[2] = 9.80665f;
    input_sample.saturation_flags = BMI088_SATURATED_ACCEL;
    advance(10000U);
    assert(g_fly.att_reset_pending && !g_fly.attitude.valid);

    input_sample.saturation_flags = 0U;
    advance(10000U); /* 40 ms since request (< 50 ms) */
    assert(!g_fly.att_reset_pending && g_fly.attitude.valid && !g_fly.attitude_needs_reset);

    /* 3) Duplicate request does not extend the 50 ms window; expiry clears request
     * so later stationary samples do not trigger a delayed reset. */
    g_fly.attitude.valid = false;
    g_fly.attitude_needs_reset = true;
    data_ready = false;
    command("att_reset");
    assert(g_fly.att_reset_pending);
    advance(30000U);
    const size_t before_dup = output_size;
    command("att_reset");
    assert(g_fly.att_reset_pending);
    assert(strstr(console_output + before_dup, "already pending") != NULL);

    advance(20000U); /* 50 ms since first request, only 20 ms since duplicate */
    assert(!g_fly.att_reset_pending && !g_fly.attitude.valid);
    assert(strstr(console_output + before_dup, "att_reset timeout") != NULL);

    data_ready = true;
    advance(FLY_SAMPLE_PERIOD_US);
    assert(!g_fly.attitude.valid && g_fly.attitude_needs_reset);

    /* 4) imu_cal and imu_init clear a pending request. */
    command("att_reset");
    assert(g_fly.att_reset_pending);
    command("imu_cal");
    assert(!g_fly.att_reset_pending && g_fly.state == FLY_CALIBRATING);
    for (unsigned int i = 0U; i < FLY_GYRO_CAL_SAMPLES; ++i)
        advance(FLY_SAMPLE_PERIOD_US);
    assert(g_fly.state == FLY_IDLE);
    command("att_reset");
    assert(g_fly.att_reset_pending);
    command("imu_init");
    assert(!g_fly.att_reset_pending && !g_fly.bias_valid);

    /* 5) 32-bit microsecond wrap-around across 0xFFFFFFFF -> 0x00000000. */
    clock_us = 0x100000000ULL - 2010000ULL;
    setup();
    command("stream off");
    calibrate();
    /* clock_us is now 10 ms before 32-bit wrap. */
    g_fly.attitude.valid = false;
    g_fly.attitude_needs_reset = true;
    command("att_reset");
    assert(g_fly.att_reset_pending);
    advance(15000U);
    assert(!g_fly.att_reset_pending && g_fly.attitude.valid && !g_fly.attitude_needs_reset);
    assert_pwm_off();
}

int main(void)
{
    test_boot_calibration_and_default_outputs();
    test_bad_dt_saturation_and_manual_reset();
    test_reinit_invalidates_previous_bias();
    test_first_sample_and_existing_sample_stale();
    test_state_restrictions_and_read_error();
    test_vision_irq_timestamp_and_error_flush();
    test_app_restart_drops_partial_console_command();
    test_camera_console_and_duplicate_ready();
    test_console_diagnostics_and_stream();
    test_console_sample_age_and_tx_drops();
    test_deferred_att_reset_timing_and_guards();
    puts("app integration tests passed (11 groups)");
    return 0;
}
