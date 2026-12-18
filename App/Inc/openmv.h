#ifndef FLY_OPENMV_H
#define FLY_OPENMV_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef enum
{
    OMV_OFF,
    OMV_WAIT_READY,
    OMV_READY,
    OMV_WAKE_WAIT,
    OMV_STREAM,
    OMV_COMPLETE,
    OMV_TIMEOUT
} openmv_state_t;
typedef struct
{
    uint16_t x, y;
    uint8_t w, h;
    float center_x, center_y;
    uint32_t received_ms, local_sequence;
    bool fresh; /* Local receive freshness only; original protocol has no timestamp. */
} openmv_observation_t;
typedef bool (*openmv_tx_fn)(void *ctx, uint8_t value);
typedef struct
{
    openmv_state_t state;
    openmv_observation_t observation;
    uint32_t packets, invalid_packets, ready_packets, ignored_ready_packets, gap_resets, tx_errors;
    uint32_t state_ms, last_byte_ms, last_mode_ms;
    uint8_t frame[7], count, mode;
    openmv_tx_fn tx;
    void *tx_ctx;
} openmv_t;
void openmv_init(openmv_t *s, openmv_tx_fn tx, void *ctx);
bool openmv_begin(openmv_t *s, uint8_t mode, uint32_t now_ms);
bool openmv_start_capture(openmv_t *s, uint32_t now_ms);
void openmv_feed(openmv_t *s, uint8_t byte, uint32_t now_ms);
void openmv_tick(openmv_t *s, uint32_t now_ms);
void openmv_rx_gap(openmv_t *s);
const char *openmv_state_name(openmv_state_t state);
#endif
