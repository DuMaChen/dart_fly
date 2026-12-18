#include "openmv.h"
#include <string.h>
#define INTERBYTE_MS 30U
#define STALE_MS 150U
const char *openmv_state_name(openmv_state_t state)
{
    static const char *const names[] = {
        "OFF", "WAIT_READY", "READY", "WAKE_WAIT", "STREAM", "COMPLETE", "TIMEOUT"};
    return (unsigned)state < sizeof(names) / sizeof(names[0]) ? names[(unsigned)state] : "UNKNOWN";
}
static bool send_byte(openmv_t *s, uint8_t b)
{
    if (s->tx == NULL || !s->tx(s->tx_ctx, b))
    {
        ++s->tx_errors;
        return false;
    }
    return true;
}
void openmv_init(openmv_t *s, openmv_tx_fn tx, void *ctx)
{
    memset(s, 0, sizeof(*s));
    s->tx = tx;
    s->tx_ctx = ctx;
}
void openmv_rx_gap(openmv_t *s)
{
    s->count = 0U;
    s->observation.fresh = false;
    ++s->gap_resets;
}
bool openmv_begin(openmv_t *s, uint8_t mode, uint32_t now)
{
    if (mode != 0x11U && mode != 0x22U)
        return false;
    s->count = 0U;
    s->mode = mode;
    s->state_ms = now;
    s->last_mode_ms = now;
    s->observation.fresh = false;
    s->state = OMV_WAIT_READY;
    return send_byte(s, mode);
}
bool openmv_start_capture(openmv_t *s, uint32_t now)
{
    if (s->state != OMV_READY)
        return false;
    if (!send_byte(s, 0xABU))
        return false;
    s->state = OMV_WAKE_WAIT;
    s->state_ms = now;
    return true;
}
void openmv_tick(openmv_t *s, uint32_t now)
{
    if (s->count != 0U && (uint32_t)(now - s->last_byte_ms) > INTERBYTE_MS)
        openmv_rx_gap(s);
    if ((uint32_t)(now - s->observation.received_ms) > STALE_MS)
        s->observation.fresh = false;
    if (s->state == OMV_WAIT_READY)
    {
        if ((uint32_t)(now - s->state_ms) > 8000U)
            s->state = OMV_TIMEOUT;
        else if ((uint32_t)(now - s->last_mode_ms) >= 500U)
        {
            (void)send_byte(s, s->mode);
            s->last_mode_ms = now;
        }
    }
    else if (s->state == OMV_WAKE_WAIT && (uint32_t)(now - s->state_ms) >= 100U)
    {
        if (send_byte(s, 0x55U))
        {
            s->state = OMV_STREAM;
            s->state_ms = now;
        }
        else
            s->state = OMV_TIMEOUT;
    }
    else if (s->state == OMV_STREAM && (uint32_t)(now - s->state_ms) > 2500U)
    {
        s->state = OMV_COMPLETE;
        s->observation.fresh = false;
    }
}
void openmv_feed(openmv_t *s, uint8_t b, uint32_t now)
{
    static const uint8_t ready[7] = {0xFF, 'R', 'P', 'D', 'A', 'R', 'T'};
    if (s->count != 0U && (uint32_t)(now - s->last_byte_ms) > INTERBYTE_MS)
        openmv_rx_gap(s);
    s->last_byte_ms = now;
    if (s->count == 0U && b != 0xFFU)
        return;
    s->frame[s->count++] = b;
    if (s->count < 7U)
        return;
    if (memcmp(s->frame, ready, 7U) == 0)
    {
        ++s->ready_packets;
        /* Initialization retries can leave duplicate READY packets in flight.
         * Once AB was sent, they must not cancel the 100ms wake timer or the
         * active capture. TIMEOUT/COMPLETE require an explicit new begin. */
        if (s->state == OMV_WAIT_READY || s->state == OMV_READY)
        {
            s->state = OMV_READY;
            s->state_ms = now;
        }
        else
            ++s->ignored_ready_packets;
        s->observation.fresh = false;
        s->count = 0U;
        return;
    }
    uint16_t x = (uint16_t)(((uint16_t)s->frame[1] << 8U) | s->frame[2]);
    uint16_t y = (uint16_t)(((uint16_t)s->frame[3] << 8U) | s->frame[4]);
    uint8_t w = s->frame[5], h = s->frame[6];
    if (x < 320U && y < 240U && w != 0U && h != 0U && x + w <= 320U && y + h <= 240U)
    {
        ++s->packets;
        s->observation = (openmv_observation_t){.x = x,
                                                .y = y,
                                                .w = w,
                                                .h = h,
                                                .center_x = (float)x + 0.5f * (float)w,
                                                .center_y = (float)y + 0.5f * (float)h,
                                                .received_ms = now,
                                                .local_sequence = s->packets,
                                                .fresh = (s->state == OMV_STREAM)};
        s->count = 0U;
    }
    else
    {
        ++s->invalid_packets;
        /* Sliding resync is best-effort: FF may occur inside the payload. */
        uint8_t i;
        for (i = 1U; i < 7U; ++i)
            if (s->frame[i] == 0xFFU)
                break;
        s->count = (uint8_t)(7U - i);
        if (s->count != 0U)
            memmove(s->frame, s->frame + i, s->count);
    }
}
