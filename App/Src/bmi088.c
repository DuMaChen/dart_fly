#include "bmi088.h"

#include <string.h>

#define ACC_CHIP_ID 0x00U
#define ACC_ERR 0x02U
#define ACC_STATUS 0x03U
#define ACC_DATA 0x12U
#define ACC_TEMP 0x22U
#define ACC_CONF 0x40U
#define ACC_RANGE 0x41U
#define ACC_INT1_IO 0x53U
#define ACC_INT_MAP 0x58U
#define ACC_PWR_CONF 0x7CU
#define ACC_PWR_CTRL 0x7DU
#define ACC_RESET 0x7EU

#define GYRO_CHIP_ID 0x00U
#define GYRO_DATA 0x02U
#define GYRO_RANGE 0x0FU
#define GYRO_BANDWIDTH 0x10U
#define GYRO_LPM 0x11U
#define GYRO_RESET 0x14U
#define GYRO_INT_CTRL 0x15U
#define GYRO_INT_IO 0x16U
#define GYRO_INT_MAP 0x18U

static int read_register(bmi088_t *d, bmi088_chip_t chip, uint8_t reg, uint8_t *data, size_t length)
{
    if (d->bus.read(d->bus.ctx, chip, reg, data, length) != 0)
    {
        d->bus_errors++;
        d->last_error_chip = chip;
        d->last_error_reg = reg;
        return BMI088_ERR_BUS;
    }
    return BMI088_OK;
}

static int write_register(bmi088_t *d, bmi088_chip_t chip, uint8_t reg, uint8_t value)
{
    if (d->bus.write(d->bus.ctx, chip, reg, &value, 1U) != 0)
    {
        d->bus_errors++;
        d->last_error_chip = chip;
        d->last_error_reg = reg;
        return BMI088_ERR_BUS;
    }
    /* DS section 6: wait >=2 us normal / >=1000 us suspend after writes.
     * Millisecond callback deliberately uses the conservative 1 ms delay.
     */
    d->bus.delay_ms(d->bus.ctx, 1U);
    return BMI088_OK;
}

static int set_and_check(bmi088_t *d, bmi088_chip_t chip, uint8_t reg, uint8_t value, uint8_t mask)
{
    uint8_t actual = 0U;
    int status = write_register(d, chip, reg, value);
    if (status != BMI088_OK)
    {
        return status;
    }
    status = read_register(d, chip, reg, &actual, 1U);
    if (status != BMI088_OK)
    {
        return status;
    }
    if ((actual & mask) != (value & mask))
    {
        d->last_error_chip = chip;
        d->last_error_reg = reg;
        return BMI088_ERR_CONFIG;
    }
    return BMI088_OK;
}

static int check_ids(bmi088_t *d)
{
    uint8_t id = 0U;
    int status = read_register(d, BMI088_ACCEL, ACC_CHIP_ID, &id, 1U);
    if (status != BMI088_OK)
    {
        return status;
    }
    if (id != 0x1EU)
    {
        d->last_error_chip = BMI088_ACCEL;
        d->last_error_reg = ACC_CHIP_ID;
        return BMI088_ERR_ID;
    }
    status = read_register(d, BMI088_GYRO, GYRO_CHIP_ID, &id, 1U);
    if (status != BMI088_OK)
    {
        return status;
    }
    if (id != 0x0FU)
    {
        d->last_error_chip = BMI088_GYRO;
        d->last_error_reg = GYRO_CHIP_ID;
        return BMI088_ERR_ID;
    }
    return BMI088_OK;
}

int bmi088_init(bmi088_t *d, const bmi088_bus_t *bus)
{
    static const struct
    {
        bmi088_chip_t chip;
        uint8_t reg;
        uint8_t value;
        uint8_t mask;
    } config[] = {{BMI088_ACCEL, ACC_PWR_CTRL, 0x04U, 0xFFU},
                  {BMI088_ACCEL, ACC_PWR_CONF, 0x00U, 0xFFU},
                  {BMI088_ACCEL, ACC_CONF, 0xAAU, 0xFFU},
                  {BMI088_ACCEL, ACC_RANGE, 0x03U, 0x03U},
                  {BMI088_ACCEL, ACC_INT1_IO, 0x0AU, 0x0FU},
                  {BMI088_ACCEL, ACC_INT_MAP, 0x04U, 0x44U},
                  {BMI088_GYRO, GYRO_LPM, 0x00U, 0xA0U},
                  {BMI088_GYRO, GYRO_RANGE, 0x00U, 0x07U},
                  /* Bit 7 of GYRO_BANDWIDTH reads 1 and is read-only, ignore it. */
                  {BMI088_GYRO, GYRO_BANDWIDTH, 0x03U, 0x07U},
                  {BMI088_GYRO, GYRO_INT_IO, 0x01U, 0x0FU},
                  {BMI088_GYRO, GYRO_INT_MAP, 0x01U, 0x81U},
                  {BMI088_GYRO, GYRO_INT_CTRL, 0x80U, 0xC0U}};
    bmi088_bus_t copy;
    uint8_t scratch[9] = {0};
    int status;
    size_t i;

    if (d == NULL || bus == NULL || bus->read == NULL || bus->write == NULL ||
        bus->delay_ms == NULL)
    {
        return BMI088_ERR_ARGUMENT;
    }
    copy = *bus;
    memset(d, 0, sizeof(*d));
    d->bus = copy;
    d->bus.delay_ms(d->bus.ctx, 50U);
    /* First transaction produces a CS rising edge selecting accelerometer SPI.
     * Its returned byte is intentionally ignored, but transport errors are not.
     */
    status = read_register(d, BMI088_ACCEL, ACC_CHIP_ID, scratch, 1U);
    if (status != BMI088_OK)
    {
        return status;
    }
    d->bus.delay_ms(d->bus.ctx, 1U);
    status = check_ids(d);
    if (status != BMI088_OK)
    {
        return status;
    }
    status = write_register(d, BMI088_ACCEL, ACC_RESET, 0xB6U);
    if (status != BMI088_OK)
    {
        return status;
    }
    d->bus.delay_ms(d->bus.ctx, 2U);
    status = write_register(d, BMI088_GYRO, GYRO_RESET, 0xB6U);
    if (status != BMI088_OK)
    {
        return status;
    }
    d->bus.delay_ms(d->bus.ctx, 30U);
    status = read_register(d, BMI088_ACCEL, ACC_CHIP_ID, scratch, 1U);
    if (status != BMI088_OK)
    {
        return status;
    }
    d->bus.delay_ms(d->bus.ctx, 1U);
    status = check_ids(d);
    if (status != BMI088_OK)
    {
        return status;
    }
    for (i = 0U; i < sizeof(config) / sizeof(config[0]); i++)
    {
        status = set_and_check(d, config[i].chip, config[i].reg, config[i].value, config[i].mask);
        if (status != BMI088_OK)
        {
            return status;
        }
    }
    d->bus.delay_ms(d->bus.ctx, 30U);
    status = read_register(d, BMI088_ACCEL, ACC_ERR, scratch, 1U);
    if (status != BMI088_OK)
    {
        return status;
    }
    if ((scratch[0] & 0x1DU) != 0U)
    {
        d->last_error_chip = BMI088_ACCEL;
        d->last_error_reg = ACC_ERR;
        return BMI088_ERR_CONFIG;
    }
    /* Discard power-up samples. Caller clears EXTI pending flags after init. */
    status = read_register(d, BMI088_ACCEL, ACC_DATA, scratch, 9U);
    if (status != BMI088_OK)
    {
        return status;
    }
    status = read_register(d, BMI088_GYRO, GYRO_DATA, scratch, 6U);
    if (status != BMI088_OK)
    {
        return status;
    }
    d->initialized = true;
    return BMI088_OK;
}

static int16_t signed_le16(const uint8_t *p)
{
    uint16_t u = (uint16_t)p[0] | ((uint16_t)p[1] << 8U);
    /* Explicit sign extension avoids implementation-defined uint16->int16. */
    int32_t value = (u < 0x8000U) ? (int32_t)u : (int32_t)u - 65536;
    return (int16_t)value;
}

int bmi088_read(bmi088_t *d, uint32_t timestamp_us, uint8_t ready_mask, bmi088_sample_t *sample)
{
    bmi088_sample_t next;
    uint8_t status_byte;
    uint8_t accel[9];
    uint8_t gyro[6];
    uint8_t temperature[2];
    int32_t raw_temp;
    int status;
    unsigned int i;
    const float accel_scale = 24.0f * 9.80665f / 32768.0f;
    const float gyro_scale = (2000.0f / 32768.0f) * 0.017453292519943295f;

    if (d == NULL || sample == NULL)
    {
        return BMI088_ERR_ARGUMENT;
    }
    if (!d->initialized)
    {
        return BMI088_ERR_NOT_INITIALIZED;
    }
    if ((ready_mask & BMI088_READY_BOTH) != BMI088_READY_BOTH)
    {
        return BMI088_NOT_READY;
    }
    status = read_register(d, BMI088_ACCEL, ACC_STATUS, &status_byte, 1U);
    if (status != BMI088_OK)
    {
        return status;
    }
    if ((status_byte & 0x80U) == 0U)
    {
        return BMI088_NOT_READY;
    }
    status = read_register(d, BMI088_ACCEL, ACC_DATA, accel, sizeof(accel));
    if (status != BMI088_OK)
    {
        return status;
    }
    status = read_register(d, BMI088_GYRO, GYRO_DATA, gyro, sizeof(gyro));
    if (status != BMI088_OK)
    {
        return status;
    }
    status = read_register(d, BMI088_ACCEL, ACC_TEMP, temperature, sizeof(temperature));
    if (status != BMI088_OK)
    {
        return status;
    }
    memset(&next, 0, sizeof(next));
    for (i = 0U; i < 3U; i++)
    {
        next.raw_accel[i] = signed_le16(&accel[2U * i]);
        next.raw_gyro[i] = signed_le16(&gyro[2U * i]);
        next.accel_mps2[i] = (float)next.raw_accel[i] * accel_scale;
        next.gyro_rad_s[i] = (float)next.raw_gyro[i] * gyro_scale;
        if (next.raw_accel[i] >= 32760 || next.raw_accel[i] <= -32760)
        {
            next.saturation_flags |= BMI088_SATURATED_ACCEL;
        }
        if (next.raw_gyro[i] >= 32760 || next.raw_gyro[i] <= -32760)
        {
            next.saturation_flags |= BMI088_SATURATED_GYRO;
        }
    }
    raw_temp = ((int32_t)temperature[0] << 3U) | ((int32_t)temperature[1] >> 5U);
    if (raw_temp >= 1024)
    {
        raw_temp -= 2048;
    }
    next.temperature_c = (float)raw_temp * 0.125f + 23.0f;
    next.accel_sensor_time =
        (uint32_t)accel[6] | ((uint32_t)accel[7] << 8U) | ((uint32_t)accel[8] << 16U);
    next.timestamp_us = timestamp_us;
    d->sequence++;
    next.sequence = d->sequence;
    *sample = next;
    return BMI088_OK;
}
