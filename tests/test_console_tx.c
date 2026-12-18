#include "console_tx.h"

#include <assert.h>
#include <stdio.h>

static void test_queue(void)
{
    console_tx_queue_t queue = {0};
    uint8_t original[CONSOLE_TX_STORAGE_SIZE - 1U];
    const uint8_t later[] = {73, 52, 91, 26};
    uint8_t byte = 0;

    for (size_t i = 0; i < sizeof(original); ++i)
        original[i] = (uint8_t)(i & 0xffU);

    assert(!console_tx_take(&queue, &byte));
    assert(!console_tx_enqueue(&queue, later, 0U));
    assert(!console_tx_enqueue(&queue, original, CONSOLE_TX_STORAGE_SIZE));
    assert(console_tx_enqueue(&queue, original, sizeof(original)));
    assert(!console_tx_enqueue(&queue, later, sizeof(later)));
    for (size_t i = 0; i < 3U; ++i)
        assert(console_tx_take(&queue, &byte) && byte == original[i]);

    /* Three free bytes cannot hold the four-byte message. */
    assert(!console_tx_enqueue(&queue, later, sizeof(later)));
    assert(console_tx_take(&queue, &byte) && byte == original[3]);
    assert(console_tx_enqueue(&queue, later, sizeof(later)));
    for (size_t i = 4; i < sizeof(original); ++i)
        assert(console_tx_take(&queue, &byte) && byte == original[i]);
    for (size_t i = 0; i < sizeof(later); ++i)
        assert(console_tx_take(&queue, &byte) && byte == later[i]);

    assert(!console_tx_take(&queue, &byte));
    assert(console_tx_enqueue(&queue, later, 1U));
    assert(console_tx_take(&queue, &byte) && byte == later[0]);
}

int main(void)
{
    test_queue();
    puts("console TX queue tests passed");
    return 0;
}
