#include "board.h"
#include "console_tx.h"
#include <string.h>
static SPI_HandleTypeDef spi;
static UART_HandleTypeDef vision_uart, console_uart;
static TIM_HandleTypeDef tim2, tim3, tim5;
static IWDG_HandleTypeDef watchdog;
static bool watchdog_active;
board_stats_t g_board_stats;
static volatile uint8_t imu_ready;
typedef struct
{
    uint8_t data[512];
    uint32_t received_ms[512];
    volatile uint16_t head, tail;
} rx_ring_t;
static rx_ring_t vision_rx, console_rx;
static console_tx_queue_t console_tx;
static uint32_t lock(void)
{
    uint32_t p = __get_PRIMASK();
    __disable_irq();
    return p;
}
static void unlock(uint32_t p)
{
    __set_PRIMASK(p);
}
static void push(rx_ring_t *r, uint8_t b, volatile uint32_t *overflow)
{
    uint16_t next = (uint16_t)((r->head + 1U) & 511U);
    if (next == r->tail)
    {
        ++*overflow;
        return;
    }
    r->data[r->head] = b;
    r->received_ms[r->head] = HAL_GetTick();
    __DMB();
    r->head = next;
}
static bool pop(rx_ring_t *r, uint8_t *b, uint32_t *received_ms)
{
    uint16_t tail = r->tail;
    if (tail == r->head)
        return false;
    *b = r->data[tail];
    if (received_ms != NULL)
        *received_ms = r->received_ms[tail];
    __DMB();
    r->tail = (uint16_t)((tail + 1U) & 511U);
    return true;
}
bool board_vision_pop(uint8_t *b, uint32_t *ms)
{
    return pop(&vision_rx, b, ms);
}
bool board_console_pop(uint8_t *b)
{
    return pop(&console_rx, b, NULL);
}
static bool boot_check_hal(HAL_StatusTypeDef status)
{
    g_board_stats.boot_hal_status = (uint32_t)status;
    return status == HAL_OK;
}
static bool systick_ready(void)
{
    const uint32_t mask = SysTick_CTRL_ENABLE_Msk | SysTick_CTRL_TICKINT_Msk;
    return (SysTick->CTRL & mask) == mask && SysTick->LOAD != 0U && __get_PRIMASK() == 0U;
}
static bool clock_init(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    g_board_stats.boot_stage = BOARD_BOOT_HSE_PLL;
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 25;
    osc.PLL.PLLN = 200;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 4;
    if (!boot_check_hal(HAL_RCC_OscConfig(&osc)))
        return false;
    g_board_stats.boot_stage = BOARD_BOOT_SYSCLK;
    clk.ClockType =
        RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (!boot_check_hal(HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3)))
        return false;
    if (SystemCoreClock != 100000000U)
        return boot_check_hal(HAL_ERROR);
    g_board_stats.boot_stage = BOARD_BOOT_SYSTICK_POST;
    return boot_check_hal(systick_ready() ? HAL_OK : HAL_ERROR);
}
static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    /* PB0 is HIGH-active shutdown, despite schematic name #CLR. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    g.Pin = GPIO_PIN_0;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_1;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET);
    g.Pin = GPIO_PIN_3;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_2;
    HAL_GPIO_Init(GPIOD, &g);
    g.Mode = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF5_SPI1;
    g.Pin = GPIO_PIN_5;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOB, &g);
    g.Alternate = GPIO_AF8_USART6;
    g.Pull = GPIO_PULLUP;
    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOC, &g);
    g.Alternate = GPIO_AF7_USART2;
    g.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pull = GPIO_NOPULL;
    g.Alternate = GPIO_AF1_TIM2;
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOA, &g);
    g.Alternate = GPIO_AF2_TIM3;
    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOA, &g);
    g.Mode = GPIO_MODE_IT_RISING;
    g.Pin = GPIO_PIN_11 | GPIO_PIN_12;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &g);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}
static bool uart_init(UART_HandleTypeDef *u, USART_TypeDef *instance)
{
    u->Instance = instance;
    u->Init.BaudRate = 115200;
    u->Init.WordLength = UART_WORDLENGTH_8B;
    u->Init.StopBits = UART_STOPBITS_1;
    u->Init.Parity = UART_PARITY_NONE;
    u->Init.Mode = UART_MODE_TX_RX;
    u->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    u->Init.OverSampling = UART_OVERSAMPLING_16;
    if (!boot_check_hal(HAL_UART_Init(u)))
        return false;
    __HAL_UART_ENABLE_IT(u, UART_IT_RXNE);
    __HAL_UART_ENABLE_IT(u, UART_IT_ERR);
    return true;
}
static bool pwm_init(TIM_HandleTypeDef *t, TIM_TypeDef *instance)
{
    TIM_OC_InitTypeDef oc = {0};
    t->Instance = instance;
    t->Init.Prescaler = 99;
    t->Init.CounterMode = TIM_COUNTERMODE_UP;
    t->Init.Period = 19999;
    t->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    t->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (!boot_check_hal(HAL_TIM_PWM_Init(t)))
        return false;
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 1500;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (!boot_check_hal(HAL_TIM_PWM_ConfigChannel(t, &oc, TIM_CHANNEL_1)) ||
        !boot_check_hal(HAL_TIM_PWM_ConfigChannel(t, &oc, TIM_CHANNEL_2)))
        return false;
    /* All channels disabled. Keep preload for glitch-free updates while enabled. */
    t->Instance->EGR = TIM_EGR_UG;
    return true;
}
bool board_init(void)
{
    g_board_stats.reset_flags = RCC->CSR;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    g_board_stats.boot_stage = BOARD_BOOT_HAL;
    if (!boot_check_hal(HAL_Init()))
        return false;
    g_board_stats.boot_stage = BOARD_BOOT_SYSTICK_PRE;
    if (!boot_check_hal(systick_ready() ? HAL_OK : HAL_ERROR))
        return false;
    if (!clock_init())
        return false;
    g_board_stats.boot_stage = BOARD_BOOT_GPIO;
    gpio_init();
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM5_CLK_ENABLE();
    g_board_stats.boot_stage = BOARD_BOOT_SPI1;
    spi.Instance = SPI1;
    spi.Init.Mode = SPI_MODE_MASTER;
    spi.Init.Direction = SPI_DIRECTION_2LINES;
    spi.Init.DataSize = SPI_DATASIZE_8BIT;
    spi.Init.CLKPolarity = SPI_POLARITY_HIGH;
    spi.Init.CLKPhase = SPI_PHASE_2EDGE;
    spi.Init.NSS = SPI_NSS_SOFT;
    spi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    spi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    spi.Init.TIMode = SPI_TIMODE_DISABLE;
    spi.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    spi.Init.CRCPolynomial = 7;
    if (!boot_check_hal(HAL_SPI_Init(&spi)))
        return false;
    g_board_stats.boot_stage = BOARD_BOOT_USART6;
    if (!uart_init(&vision_uart, USART6))
        return false;
    g_board_stats.boot_stage = BOARD_BOOT_USART2;
    if (!uart_init(&console_uart, USART2))
        return false;
    HAL_NVIC_SetPriority(USART6_IRQn, 4, 0);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
    HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    g_board_stats.boot_stage = BOARD_BOOT_TIM2;
    if (!pwm_init(&tim2, TIM2))
        return false;
    g_board_stats.boot_stage = BOARD_BOOT_TIM3;
    if (!pwm_init(&tim3, TIM3))
        return false;
    g_board_stats.boot_stage = BOARD_BOOT_TIM5;
    tim5.Instance = TIM5;
    tim5.Init.Prescaler = 99;
    tim5.Init.CounterMode = TIM_COUNTERMODE_UP;
    tim5.Init.Period = UINT32_MAX;
    tim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (!boot_check_hal(HAL_TIM_Base_Init(&tim5)) || !boot_check_hal(HAL_TIM_Base_Start(&tim5)))
        return false;
    g_board_stats.boot_stage = BOARD_BOOT_READY;
    return true;
}
uint32_t board_micros(void)
{
    return __HAL_TIM_GET_COUNTER(&tim5);
}
void board_delay_us(uint32_t us)
{
    uint32_t start = board_micros();
    while ((uint32_t)(board_micros() - start) < us)
    {
        __NOP();
    }
}
uint8_t board_take_imu_ready(void)
{
    uint32_t p = lock();
    uint8_t v = imu_ready;
    imu_ready = 0;
    unlock(p);
    return v;
}
static void select_chip(bmi088_chip_t chip, bool active)
{
    HAL_GPIO_WritePin(chip == BMI088_ACCEL ? GPIOD : GPIOB,
                      chip == BMI088_ACCEL ? GPIO_PIN_2 : GPIO_PIN_3,
                      active ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
static int imu_read(void *ctx, bmi088_chip_t chip, uint8_t reg, uint8_t *data, size_t len)
{
    (void)ctx;
    if (len > 32U)
        return -1;
    uint8_t tx[34] = {0}, rx[34] = {0};
    size_t skip = chip == BMI088_ACCEL ? 2U : 1U;
    tx[0] = (uint8_t)(reg | 0x80U);
    select_chip(chip, true);
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(&spi, tx, rx, (uint16_t)(len + skip), 2U);
    select_chip(chip, false);
    board_delay_us(2);
    if (result != HAL_OK)
        return -1;
    memcpy(data, rx + skip, len);
    return 0;
}
static int imu_write(void *ctx, bmi088_chip_t chip, uint8_t reg, const uint8_t *data, size_t len)
{
    (void)ctx;
    if (len > 32U)
        return -1;
    uint8_t tx[33];
    tx[0] = (uint8_t)(reg & 0x7FU);
    memcpy(tx + 1, data, len);
    select_chip(chip, true);
    HAL_StatusTypeDef result = HAL_SPI_Transmit(&spi, tx, (uint16_t)(len + 1U), 2U);
    select_chip(chip, false);
    board_delay_us(2);
    return result == HAL_OK ? 0 : -1;
}
static void imu_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    HAL_Delay(ms);
}
bmi088_bus_t board_imu_bus(void)
{
    return (bmi088_bus_t){.ctx = NULL, .read = imu_read, .write = imu_write, .delay_ms = imu_delay};
}
bool board_vision_tx(void *ctx, uint8_t b)
{
    (void)ctx;
    return HAL_UART_Transmit(&vision_uart, &b, 1, 2) == HAL_OK;
}
bool board_console_tx(const char *data, size_t n)
{
    uint32_t p = lock();
    bool queued = console_tx_enqueue(&console_tx, (const uint8_t *)data, n);
    if (queued)
    {
        __DMB();
        SET_BIT(USART2->CR1, USART_CR1_TXEIE);
    }
    unlock(p);
    return queued;
}
static TIM_HandleTypeDef *servo_timer(uint8_t ch)
{
    return ch < 2U ? &tim2 : &tim3;
}
static uint32_t servo_channel(uint8_t ch)
{
    return (ch & 1U) == 0U ? TIM_CHANNEL_1 : TIM_CHANNEL_2;
}
bool board_servo_apply(void *ctx, uint8_t ch, uint16_t us)
{
    (void)ctx;
    if (ch >= 4U || us == 0U || us >= 20000U)
        return false;
    TIM_HandleTypeDef *t = servo_timer(ch);
    uint32_t channel = servo_channel(ch);
    /* If disabled, set active compare immediately without generating a group UG. */
    uint32_t en = (ch & 1U) == 0U ? TIM_CCER_CC1E : TIM_CCER_CC2E;
    if ((t->Instance->CCER & en) == 0U)
    {
        if (channel == TIM_CHANNEL_1)
            CLEAR_BIT(t->Instance->CCMR1, TIM_CCMR1_OC1PE);
        else
            CLEAR_BIT(t->Instance->CCMR1, TIM_CCMR1_OC2PE);
        __HAL_TIM_SET_COMPARE(t, channel, us);
        if (channel == TIM_CHANNEL_1)
            SET_BIT(t->Instance->CCMR1, TIM_CCMR1_OC1PE);
        else
            SET_BIT(t->Instance->CCMR1, TIM_CCMR1_OC2PE);
    }
    else
        __HAL_TIM_SET_COMPARE(t, channel, us);
    return true;
}
bool board_servo_enable(void *ctx, uint8_t ch, bool on)
{
    (void)ctx;
    if (ch >= 4U)
        return false;
    TIM_HandleTypeDef *t = servo_timer(ch);
    uint32_t c = servo_channel(ch);
    if (on && (t->Instance->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) == 0U)
        __HAL_TIM_SET_COUNTER(t, 0U);
    return (on ? HAL_TIM_PWM_Start(t, c) : HAL_TIM_PWM_Stop(t, c)) == HAL_OK;
}
void board_servo_all_off(void)
{
    TIM2->CCER = 0;
    TIM3->CCER = 0;
}
bool board_watchdog_start(void)
{
    watchdog.Instance = IWDG;
    watchdog.Init.Prescaler = IWDG_PRESCALER_64;
    watchdog.Init.Reload = 999;
    watchdog_active = HAL_IWDG_Init(&watchdog) == HAL_OK;
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_TIM5_STOP;
    return watchdog_active;
}
void board_watchdog_feed(void)
{
    if (watchdog_active)
        (void)HAL_IWDG_Refresh(&watchdog);
}
void board_fatal(void)
{
    __disable_irq();
    board_servo_all_off();
    while (1)
    {
        __NOP();
    }
}
void SysTick_Handler(void)
{
    HAL_IncTick();
}
void EXTI15_10_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_11) != RESET)
    {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_11);
        imu_ready |= BMI088_READY_ACCEL;
        ++g_board_stats.accel_irqs;
    }
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_12) != RESET)
    {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_12);
        imu_ready |= BMI088_READY_GYRO;
        ++g_board_stats.gyro_irqs;
    }
}
void USART6_IRQHandler(void)
{
    uint32_t sr = USART6->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        uint8_t b = (uint8_t)USART6->DR;
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
            ++g_board_stats.uart6_errors;
        else if (sr & USART_SR_RXNE)
            push(&vision_rx, b, &g_board_stats.uart6_overflows);
    }
}
void USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        uint8_t b = (uint8_t)USART2->DR;
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
            ++g_board_stats.uart2_errors;
        else if (sr & USART_SR_RXNE)
            push(&console_rx, b, &g_board_stats.uart2_overflows);
    }
    if ((sr & USART_SR_TXE) && (USART2->CR1 & USART_CR1_TXEIE))
    {
        uint8_t byte;
        if (console_tx_take(&console_tx, &byte))
            USART2->DR = byte;
        else
            CLEAR_BIT(USART2->CR1, USART_CR1_TXEIE);
    }
}
void HardFault_Handler(void)
{
    board_fatal();
}
void MemManage_Handler(void)
{
    board_fatal();
}
void BusFault_Handler(void)
{
    board_fatal();
}
void UsageFault_Handler(void)
{
    board_fatal();
}
