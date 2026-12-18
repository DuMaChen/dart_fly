#include "console_tx.h"

#include <string.h>

bool console_tx_enqueue(console_tx_queue_t *queue, const uint8_t *data, size_t count)
{
    const size_t mask = CONSOLE_TX_STORAGE_SIZE - 1U;
    const size_t available = (queue->tail + mask - queue->head) & mask;
    if (count == 0U || count > available)
        return false;

    size_t first = CONSOLE_TX_STORAGE_SIZE - queue->head;
    if (count < first)
        first = count;
    memcpy(queue->data + queue->head, data, first);
    if (count > first)
        memcpy(queue->data, data + first, count - first);
    queue->head = (uint16_t)((queue->head + count) & mask);
    return true;
}

bool console_tx_take(console_tx_queue_t *queue, uint8_t *byte)
{
    if (queue->tail == queue->head)
        return false;

    *byte = queue->data[queue->tail];
    queue->tail = (uint16_t)((queue->tail + 1U) & (CONSOLE_TX_STORAGE_SIZE - 1U));
    return true;
}
