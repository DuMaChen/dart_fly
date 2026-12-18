#include "board.h"
#include "app.h"
int main(void)
{
    if (!board_init())
        board_fatal();
    app_init();
    if (!board_watchdog_start())
        board_fatal();
    for (;;)
    {
        app_poll();
        board_watchdog_feed();
    }
}
