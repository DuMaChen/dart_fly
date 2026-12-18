#include "bmi088.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint8_t reg[2][256];
    uint32_t delay_total;
    int reads;
    int fail_read;
    int fail_write;
    int bad_readback;
    int bad_id;
    int activate_spi_once;
    int initial_dummy_done;
    int32_t reset_count;
} mock_t;

static void mock_defaults(mock_t *m)
{
    m->reg[BMI088_ACCEL][0] = 0x1EU;
    m->reg[BMI088_GYRO][0] = 0x0FU;
    m->reg[BMI088_GYRO][0x10] = 0x80U;
}

static int mock_read(void *ctx, bmi088_chip_t chip, uint8_t reg,
                      uint8_t *data, size_t length)
{
    mock_t *m = ctx;
    m->reads++;
    if (m->fail_read) {
        return -1;
    }
    memcpy(data, &m->reg[chip][reg], length);
    if (chip == BMI088_ACCEL && reg == 0U && m->activate_spi_once &&
        !m->initial_dummy_done) {
        data[0] = 0xFFU;
        m->initial_dummy_done = 1;
    } else if (reg == 0U && m->bad_id) {
        data[0] = 0xFFU;
    }
    if (chip == BMI088_ACCEL && reg == 0x41U && m->bad_readback) {
        data[0] ^= 1U;
    }
    if (chip == BMI088_ACCEL && reg == 0x12U) {
        m->reg[BMI088_ACCEL][0x03] &= (uint8_t)~0x80U;
    }
    return 0;
}

static int mock_write(void *ctx, bmi088_chip_t chip, uint8_t reg,
                       const uint8_t *data, size_t length)
{
    mock_t *m = ctx;
    if (m->fail_write) {
        return -1;
    }
    if ((chip == BMI088_ACCEL && reg == 0x7EU) ||
        (chip == BMI088_GYRO && reg == 0x14U)) {
        assert(length == 1U && data[0] == 0xB6U);
        memset(m->reg[chip], 0, sizeof(m->reg[chip]));
        mock_defaults(m);
        m->reset_count++;
    } else {
        memcpy(&m->reg[chip][reg], data, length);
        if (chip == BMI088_GYRO && reg == 0x10U) {
            m->reg[chip][reg] |= 0x80U; /* read-only bit */
        }
    }
    return 0;
}

static void mock_delay(void *ctx, uint32_t ms)
{
    mock_t *m = ctx;
    m->delay_total += ms;
}

static bmi088_bus_t bus_for(mock_t *m)
{
    bmi088_bus_t bus = { m, mock_read, mock_write, mock_delay };
    return bus;
}

static void put16(uint8_t *dst, int16_t x)
{
    uint16_t value = (uint16_t)x;
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8U);
}

int main(void)
{
    mock_t m;
    bmi088_t device;
    bmi088_sample_t sample, before;
    bmi088_bus_t bus;
    int old_reads;

    memset(&m, 0, sizeof(m));
    mock_defaults(&m);
    m.activate_spi_once = 1;
    bus = bus_for(&m);
    assert(bmi088_init(NULL, &bus) == BMI088_ERR_ARGUMENT);
    assert(bmi088_init(&device, NULL) == BMI088_ERR_ARGUMENT);
    assert(bmi088_init(&device, &bus) == BMI088_OK);
    assert(device.initialized && m.reset_count == 2);
    assert(m.delay_total >= 100U);
    assert(m.reg[BMI088_ACCEL][0x40] == 0xAAU);
    assert(m.reg[BMI088_ACCEL][0x41] == 0x03U);
    assert(m.reg[BMI088_ACCEL][0x53] == 0x0AU);
    assert(m.reg[BMI088_ACCEL][0x58] == 0x04U);
    assert(m.reg[BMI088_GYRO][0x0F] == 0x00U);
    assert(m.reg[BMI088_GYRO][0x10] == 0x83U);
    assert(m.reg[BMI088_GYRO][0x15] == 0x80U);
    assert(m.reg[BMI088_GYRO][0x18] == 0x01U);

    memset(&sample, 0x5A, sizeof(sample));
    before = sample;
    old_reads = m.reads;
    assert(bmi088_read(&device, 123U, 0U, &sample) == BMI088_NOT_READY);
    assert(bmi088_read(&device, 123U, BMI088_READY_ACCEL, &sample) == BMI088_NOT_READY);
    assert(bmi088_read(&device, 123U, BMI088_READY_GYRO, &sample) == BMI088_NOT_READY);
    assert(m.reads == old_reads);
    assert(memcmp(&sample, &before, sizeof(sample)) == 0);
    assert(bmi088_read(&device, 123U, BMI088_READY_BOTH, &sample) == BMI088_NOT_READY);
    assert(memcmp(&sample, &before, sizeof(sample)) == 0);

    m.reg[BMI088_ACCEL][0x03] = 0x80U;
    put16(&m.reg[BMI088_ACCEL][0x12], 16384);
    put16(&m.reg[BMI088_ACCEL][0x14], -16384);
    put16(&m.reg[BMI088_ACCEL][0x16], -32768);
    put16(&m.reg[BMI088_GYRO][0x02], 16384);
    put16(&m.reg[BMI088_GYRO][0x04], -16384);
    put16(&m.reg[BMI088_GYRO][0x06], 32767);
    m.reg[BMI088_ACCEL][0x18] = 0x56U;
    m.reg[BMI088_ACCEL][0x19] = 0x34U;
    m.reg[BMI088_ACCEL][0x1A] = 0x12U;
    m.reg[BMI088_ACCEL][0x22] = 0xFFU;
    m.reg[BMI088_ACCEL][0x23] = 0xE0U; /* 11-bit -1 */
    assert(bmi088_read(&device, 123456U, BMI088_READY_BOTH, &sample) == BMI088_OK);
    assert(sample.raw_accel[0] == 16384 && sample.raw_accel[2] == -32768);
    assert(fabsf(sample.accel_mps2[0] - 12.0f * 9.80665f) < 0.0001f);
    assert(fabsf(sample.accel_mps2[1] + 12.0f * 9.80665f) < 0.0001f);
    assert(fabsf(sample.gyro_rad_s[0] - 17.45329252f) < 0.00001f);
    assert(fabsf(sample.gyro_rad_s[1] + 17.45329252f) < 0.00001f);
    assert(fabsf(sample.temperature_c - 22.875f) < 0.00001f);
    assert(sample.saturation_flags == (BMI088_SATURATED_ACCEL | BMI088_SATURATED_GYRO));
    assert(sample.timestamp_us == 123456U && sample.sequence == 1U);
    assert(sample.accel_sensor_time == 0x123456U);

    before = sample;
    assert(bmi088_read(&device, 123457U, BMI088_READY_BOTH, &sample) == BMI088_NOT_READY);
    assert(memcmp(&sample, &before, sizeof(sample)) == 0);
    m.fail_read = 1;
    assert(bmi088_read(&device, 123458U, BMI088_READY_BOTH, &sample) == BMI088_ERR_BUS);
    assert(device.bus_errors == 1U && device.last_error_reg == 0x03U);
    assert(memcmp(&sample, &before, sizeof(sample)) == 0);
    m.fail_read = 0;
    device.initialized = false;
    assert(bmi088_read(&device, 0U, BMI088_READY_BOTH, &sample) == BMI088_ERR_NOT_INITIALIZED);

    memset(&m, 0, sizeof(m));
    mock_defaults(&m);
    m.bad_id = 1;
    assert(bmi088_init(&device, &bus) == BMI088_ERR_ID);
    assert(!device.initialized);
    m.bad_id = 0;
    m.bad_readback = 1;
    assert(bmi088_init(&device, &bus) == BMI088_ERR_CONFIG);
    assert(!device.initialized && device.last_error_reg == 0x41U);
    m.bad_readback = 0;
    m.fail_write = 1;
    assert(bmi088_init(&device, &bus) == BMI088_ERR_BUS);
    assert(!device.initialized && device.bus_errors == 1U);

    puts("BMI088 register/mock tests passed");
    return 0;
}
