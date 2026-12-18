#include "board.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Special assembly firmware: locks all 4 servo channels at 1500 us (0 deg neutral)
 * immediately on power-up so horns and linkages can be aligned without drift.
 * Independent of IMU/OpenMV status.
 *
 * Channel mapping on RobotPilots F411 board:
 *   CH1 (index 0) -> PA0 / TIM2_CH1 -> U6
 *   CH2 (index 1) -> PA1 / TIM2_CH2 -> U4
 *   CH3 (index 2) -> PA6 / TIM3_CH1 -> U5
 *   CH4 (index 3) -> PA7 / TIM3_CH2 -> U1
 */

#define SERVO_CH_COUNT 4U
#define SERVO_CENTER_US 1500U
#define SERVO_SAFE_MIN_US 1000U
#define SERVO_SAFE_MAX_US 2000U
#define SERVO_WIGGLE_PLUS_US 1600U
#define SERVO_WIGGLE_MINUS_US 1400U
#define SERVO_WIGGLE_STEP_MS 400U
#define STATUS_PERIOD_MS 1000U

typedef enum
{
    CENTER_MODE_OFF = 0,
    CENTER_MODE_LOCK,
    CENTER_MODE_WIGGLE_PLUS,
    CENTER_MODE_WIGGLE_MINUS
} center_mode_t;

static center_mode_t g_mode = CENTER_MODE_OFF;
static bool g_pwm_enabled = false;
static uint16_t g_pulse_us = SERVO_CENTER_US;
static uint32_t g_step_start_ms = 0U;
static char g_cmd_line[64];
static size_t g_cmd_len = 0U;
static bool g_cmd_discard = false;

static void tx_str(const char *s)
{
    (void)board_console_tx(s, strlen(s));
}

static void apply_all_pulse(uint16_t pulse_us)
{
    for (uint8_t ch = 0U; ch < SERVO_CH_COUNT; ++ch)
    {
        if (!board_servo_apply(NULL, ch, pulse_us))
        {
            board_fatal();
        }
    }
    g_pulse_us = pulse_us;
}

static void set_all_pwm_enabled(bool enable)
{
    if (enable == g_pwm_enabled)
    {
        return;
    }
    for (uint8_t ch = 0U; ch < SERVO_CH_COUNT; ++ch)
    {
        if (!board_servo_enable(NULL, ch, enable))
        {
            board_fatal();
        }
    }
    g_pwm_enabled = enable;
}

static void enter_lock(uint16_t pulse_us)
{
    apply_all_pulse(pulse_us);
    set_all_pwm_enabled(true);
    g_mode = CENTER_MODE_LOCK;
}

static void enter_off(void)
{
    set_all_pwm_enabled(false);
    g_mode = CENTER_MODE_OFF;
}

static void enter_wiggle(uint32_t now_ms)
{
    apply_all_pulse(SERVO_WIGGLE_PLUS_US);
    set_all_pwm_enabled(true);
    g_mode = CENTER_MODE_WIGGLE_PLUS;
    g_step_start_ms = now_ms;
}

static const char *mode_name(center_mode_t mode)
{
    switch (mode)
    {
    case CENTER_MODE_OFF:
        return "OFF";
    case CENTER_MODE_LOCK:
        return "LOCK";
    case CENTER_MODE_WIGGLE_PLUS:
        return "TEST+";
    case CENTER_MODE_WIGGLE_MINUS:
        return "TEST-";
    default:
        return "UNKNOWN";
    }
}

static void print_status(void)
{
    char buf[128];
    int n = snprintf(buf, sizeof(buf),
                     "[SERVO_CENTER] mode=%s pulse=%uus (CH1/U6 CH2/U4 CH3/U5 CH4/U1)\r\n",
                     mode_name(g_mode), (unsigned)g_pulse_us);
    if (n > 0 && (size_t)n < sizeof(buf))
    {
        (void)board_console_tx(buf, (size_t)n);
    }
}

static void handle_command(const char *cmd, uint32_t now_ms)
{
    if (strcmp(cmd, "help") == 0)
    {
        tx_str("commands: lock | center | off | test | set <1000..2000> | status\r\n");
        return;
    }
    if (strcmp(cmd, "status") == 0)
    {
        print_status();
        return;
    }
    if (strcmp(cmd, "lock") == 0 || strcmp(cmd, "center") == 0 || strcmp(cmd, "0") == 0)
    {
        enter_lock(SERVO_CENTER_US);
        tx_str("[SERVO_CENTER] ALL 4 CH locked at 1500us (0 deg neutral)\r\n");
        return;
    }
    if (strcmp(cmd, "off") == 0)
    {
        enter_off();
        tx_str("[SERVO_CENTER] ALL 4 CH PWM OFF (torque released)\r\n");
        return;
    }
    if (strcmp(cmd, "test") == 0 || strcmp(cmd, "wiggle") == 0)
    {
        enter_wiggle(now_ms);
        tx_str("[SERVO_CENTER] testing: 1600us -> 1400us -> 1500us LOCK\r\n");
        return;
    }
    if (strncmp(cmd, "set ", 4U) == 0)
    {
        const char *arg = cmd + 4U;
        char *end = NULL;
        unsigned long val = strtoul(arg, &end, 10);
        if (end != arg && *end == '\0' && val >= SERVO_SAFE_MIN_US && val <= SERVO_SAFE_MAX_US)
        {
            enter_lock((uint16_t)val);
            print_status();
            return;
        }
        tx_str("[SERVO_CENTER] range error: use set <1000..2000>\r\n");
        return;
    }
    tx_str("[SERVO_CENTER] unknown command; type help\r\n");
}

static void console_poll(uint32_t now_ms)
{
    uint8_t byte = 0U;
    unsigned budget = 64U;
    while (budget-- != 0U && board_console_pop(&byte))
    {
        if (byte == '\r' || byte == '\n')
        {
            if (!g_cmd_discard && g_cmd_len != 0U)
            {
                g_cmd_line[g_cmd_len] = '\0';
                handle_command(g_cmd_line, now_ms);
            }
            g_cmd_len = 0U;
            g_cmd_discard = false;
        }
        else if (!g_cmd_discard)
        {
            if (byte >= 32U && byte < 127U && g_cmd_len < sizeof(g_cmd_line) - 1U)
            {
                g_cmd_line[g_cmd_len++] = (char)byte;
            }
            else
            {
                g_cmd_len = 0U;
                g_cmd_discard = true;
            }
        }
    }
}

static void wiggle_poll(uint32_t now_ms)
{
    if (g_mode == CENTER_MODE_WIGGLE_PLUS &&
        (uint32_t)(now_ms - g_step_start_ms) >= SERVO_WIGGLE_STEP_MS)
    {
        apply_all_pulse(SERVO_WIGGLE_MINUS_US);
        g_mode = CENTER_MODE_WIGGLE_MINUS;
        g_step_start_ms = now_ms;
    }
    else if (g_mode == CENTER_MODE_WIGGLE_MINUS &&
             (uint32_t)(now_ms - g_step_start_ms) >= SERVO_WIGGLE_STEP_MS)
    {
        enter_lock(SERVO_CENTER_US);
        tx_str("[SERVO_CENTER] test done -> LOCK 1500us\r\n");
    }
}

int main(void)
{
    if (!board_init())
    {
        board_fatal();
    }
    if (!board_watchdog_start())
    {
        board_fatal();
    }

    /* Immediately drive and hold all 4 servo channels at 1500 us neutral. */
    enter_lock(SERVO_CENTER_US);
    tx_str("fly1 SERVO CENTER LOCK firmware ready (ALL 4 CH = 1500us). Type help.\r\n");

    uint32_t next_status_ms = HAL_GetTick() + STATUS_PERIOD_MS;
    for (;;)
    {
        uint32_t now_ms = HAL_GetTick();
        console_poll(now_ms);
        wiggle_poll(now_ms);
        if ((int32_t)(now_ms - next_status_ms) >= 0)
        {
            next_status_ms = now_ms + STATUS_PERIOD_MS;
            print_status();
        }
        board_watchdog_feed();
    }
}
