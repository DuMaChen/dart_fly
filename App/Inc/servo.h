#ifndef FLY_SERVO_H
#define FLY_SERVO_H

#include <stdbool.h>
#include <stdint.h>

#define SERVO_CHANNEL_COUNT 4U
#define SERVO_DEADMAN_MS 500U

/* All calls must run in the same foreground context, not from interrupts.
 * Channel IDs are zero based. now_ms uses a monotonically increasing uint32_t
 * millisecond clock, with ordinary unsigned wraparound. Call update regularly.
 */
typedef enum
{
    SERVO_OK = 0,
    SERVO_ERR_ARGUMENT,
    SERVO_ERR_CONFIG,
    SERVO_ERR_DISABLED,
    SERVO_ERR_NOT_ARMED,
    SERVO_ERR_NOT_AUTHORIZED,
    SERVO_ERR_TIMEOUT,
    SERVO_ERR_HARDWARE,
    SERVO_ERR_FAULT
} servo_status_t;

typedef struct
{
    uint16_t min_us;
    uint16_t neutral_us;
    uint16_t max_us;
    bool enabled;
} servo_channel_config_t;

typedef struct
{
    void *ctx;
    /* apply must write the PWM compare/preload without enabling output.
     * enable(true) must make the most recently applied pulse effective before
     * exposing the signal, with no stale compare value. A timer shared with
     * another channel may start at a nonzero phase; any shortened first pulse
     * is a BSP-specific limitation to document, not actuator feedback.
     * enable(false) must
     * stop PWM and leave the signal inactive, also before the first arm.
     * A true return means the peripheral operation succeeded, not that the
     * physical servo or surface reached a measured position.
     */
    bool (*apply)(void *ctx, uint8_t channel, uint16_t pulse_us);
    bool (*enable)(void *ctx, uint8_t channel, bool on);
} servo_hw_t;

typedef struct
{
    uint16_t requested_us;
    uint16_t applied_us; /* Last successfully written command, NOT feedback. */
    uint32_t last_command_ms;
    uint32_t timeout_count;
    bool armed;
    bool hw_enabled;
    bool output_unknown; /* disable failed; do not assume physical output off. */
} servo_channel_state_t;

typedef struct
{
    servo_channel_config_t config[SERVO_CHANNEL_COUNT];
    servo_channel_state_t channel[SERVO_CHANNEL_COUNT];
    servo_hw_t hw;
    servo_status_t last_error;
    bool initialized;
    bool fault_latched;
} servo_t;

/* Tentative bench numbers only, NOT verified mechanical centers or servo
 * limits. All channels default disabled. Copy and explicitly review each
 * populated channel before setting enabled=true and calling servo_init.
 */
extern const servo_channel_config_t servo_bench_defaults[SERVO_CHANNEL_COUNT];

servo_status_t servo_init(servo_t *s, const servo_channel_config_t config[SERVO_CHANNEL_COUNT],
                          const servo_hw_t *hw);
servo_status_t servo_arm(servo_t *s, uint8_t channel, bool explicit_request, uint32_t now_ms);
servo_status_t servo_disarm(servo_t *s);
servo_status_t servo_set_pulse(servo_t *s, uint8_t channel, uint16_t requested_us, uint32_t now_ms);
servo_status_t servo_update(servo_t *s, uint32_t now_ms);

#endif
