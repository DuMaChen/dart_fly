#ifndef FLY_CONSOLE_TX_H
#define FLY_CONSOLE_TX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CONSOLE_TX_STORAGE_SIZE 512U

/* Leave one slot empty to distinguish full and empty. Callers serialize
 * concurrent access. A write either enqueues the complete message or fails. */
typedef struct
{
    uint8_t data[CONSOLE_TX_STORAGE_SIZE];
    uint16_t head;
    uint16_t tail;
} console_tx_queue_t;

bool console_tx_enqueue(console_tx_queue_t *queue, const uint8_t *data, size_t count);
bool console_tx_take(console_tx_queue_t *queue, uint8_t *byte);

#endif
