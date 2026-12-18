#ifndef FLY_BOARD_H
#define FLY_BOARD_H
#include "stm32f4xx_hal.h"
#include "bmi088.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef enum
{
    BOARD_BOOT_NONE = 0,
    BOARD_BOOT_HAL,
    BOARD_BOOT_SYSTICK_PRE,
    BOARD_BOOT_HSE_PLL,
    BOARD_BOOT_SYSCLK,
    BOARD_BOOT_SYSTICK_POST,
    BOARD_BOOT_GPIO,
    BOARD_BOOT_SPI1,
    BOARD_BOOT_USART6,
    BOARD_BOOT_USART2,
    BOARD_BOOT_TIM2,
    BOARD_BOOT_TIM3,
    BOARD_BOOT_TIM5,
    BOARD_BOOT_READY
} board_boot_stage_t;
typedef struct
{
    volatile uint32_t uart6_overflows, uart6_errors, uart2_overflows, uart2_errors;
    volatile uint32_t accel_irqs, gyro_irqs;
    uint32_t reset_flags;
    volatile board_boot_stage_t boot_stage;
    volatile uint32_t boot_hal_status;
} board_stats_t;
extern board_stats_t g_board_stats;
bool board_init(void);
uint32_t board_micros(void);
void board_delay_us(uint32_t us);
uint8_t board_take_imu_ready(void);
bool board_vision_pop(uint8_t *value, uint32_t *received_ms);
bool board_console_pop(uint8_t *value);
bool board_vision_tx(void *ctx, uint8_t value);
bool board_console_tx(const char *data, size_t n);
bmi088_bus_t board_imu_bus(void);
bool board_servo_apply(void *ctx, uint8_t ch, uint16_t us);
bool board_servo_enable(void *ctx, uint8_t ch, bool on);
void board_servo_all_off(void);
bool board_watchdog_start(void);
void board_watchdog_feed(void);
void board_fatal(void);
#endif
