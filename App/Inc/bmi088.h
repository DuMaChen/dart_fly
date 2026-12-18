#ifndef FLY_BMI088_H
#define FLY_BMI088_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Register-level driver, written for this project from Bosch BMI088 DS Rev 1.9.
 * All functions are called from one foreground context, never from an ISR.
 * Bus functions return zero on success, nonzero on failure. The bus adapter owns
 * SPI addressing, CS timing and the accelerometer's extra read dummy byte.
 */
typedef enum
{
    BMI088_ACCEL = 0,
    BMI088_GYRO = 1
} bmi088_chip_t;

typedef struct
{
    void *ctx;
    int (*read)(void *ctx, bmi088_chip_t chip, uint8_t reg, uint8_t *data, size_t length);
    int (*write)(void *ctx, bmi088_chip_t chip, uint8_t reg, const uint8_t *data, size_t length);
    void (*delay_ms)(void *ctx, uint32_t milliseconds);
} bmi088_bus_t;

enum
{
    BMI088_OK = 0,
    BMI088_NOT_READY = 1,
    BMI088_ERR_ARGUMENT = -1,
    BMI088_ERR_BUS = -2,
    BMI088_ERR_ID = -3,
    BMI088_ERR_CONFIG = -4,
    BMI088_ERR_NOT_INITIALIZED = -5
};

enum
{
    BMI088_READY_ACCEL = 1U,
    BMI088_READY_GYRO = 2U,
    BMI088_READY_BOTH = 3U
};

enum
{
    BMI088_SATURATED_ACCEL = 1U,
    BMI088_SATURATED_GYRO = 2U
};

typedef struct
{
    int16_t raw_accel[3];
    int16_t raw_gyro[3];
    float accel_mps2[3];
    float gyro_rad_s[3];
    float temperature_c;
    uint32_t timestamp_us;      /* Caller time: host acquisition, not sensor DRDY. */
    uint32_t accel_sensor_time; /* 24-bit counter; one tick = 39.0625 us. */
    uint32_t sequence;
    uint8_t saturation_flags;
} bmi088_sample_t;

typedef struct
{
    bmi088_bus_t bus;
    bool initialized;
    uint32_t sequence;
    uint32_t bus_errors;
    bmi088_chip_t last_error_chip;
    uint8_t last_error_reg;
} bmi088_t;

/* Fixed initial configuration:
 * accel +/-24 g, 400 Hz, normal BWP (145 Hz -3 dB); INT1 high push-pull.
 * gyro +/-2000 deg/s, 400 Hz / 47 Hz BW; INT3 high push-pull.
 * No FIFO, self-test excitation, external sensor sync, bias or axis remap.
 * Identity/configuration checks are not the sensor's electromechanical self-test.
 */
int bmi088_init(bmi088_t *device, const bmi088_bus_t *bus);

/* Supply foreground-consumed DRDY event flags latched by the board EXTI layer.
 * Gyro status 0x0A is a 280-400 us pulse, not a latched "new data" indication;
 * polling it at 200 Hz is unreliable. This function requires BOTH event flags,
 * and checks accel ACC_STATUS as an additional freshness check.
 * The board may retain its pending mask on NOT_READY, clear consumed flags on
 * OK, and discard flags on bus errors. Preserve IRQs arriving during the read.
 * Both sensors are free-running; the returned pair is not hardware synchronized.
 * Output is unchanged unless OK. Saturated samples are reported, not hidden.
 */
int bmi088_read(bmi088_t *device, uint32_t timestamp_us, uint8_t ready_mask,
                bmi088_sample_t *sample);

#endif
