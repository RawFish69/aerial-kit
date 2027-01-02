/*
 * Host fault-injection tests for sensor drivers, core sensor wrappers, and
 * ak_bus_t null/error boundaries.
 */

#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ak_baro.h"
#include "ak_gps.h"
#include "ak_gps_config.h"
#include "ak_imu.h"
#include "ak_imu_bmi270_config.h"
#include "ak_imu_bno055.h"
#include "ak_rangefinder.h"
#include "tests.h"
#include "ubx_reference.h"

typedef struct {
    uint8_t  regs[256];
    uint8_t  swap_whoami_reg;
    uint8_t  swap_whoami_val;
    int      swap_after_reset_write;
    uint8_t  reset_reg;
    uint8_t  reset_val;
    int      saw_reset;
    int      fail_write_reg;
    int      fail_reads;
    int      fail_writes;
    unsigned reads;
    unsigned writes;
    uint8_t  last_bank;
    uint8_t  last_bank_on_odr;
    unsigned burst_bytes;
} fault_bus_t;

static fault_bus_t fbus;

static int fbus_read(void *ctx, uint8_t reg, uint8_t *buf, unsigned len)
{
    fault_bus_t *b = ctx;
    b->reads++;
    if (b->fail_reads) {
        return -1;
    }
    for (unsigned i = 0; i < len; i++) {
        uint8_t addr = (uint8_t)((reg + i) & 0xFFu);
        if (b->swap_after_reset_write && b->saw_reset &&
            addr == b->swap_whoami_reg) {
            buf[i] = b->swap_whoami_val;
        } else {
            buf[i] = b->regs[addr];
        }
    }
    return 0;
}

static int fbus_write(void *ctx, uint8_t reg, uint8_t value)
{
    fault_bus_t *b = ctx;
    if (b->fail_writes || (b->fail_write_reg >= 0 && (int)reg == b->fail_write_reg)) {
        return -1;
    }
    b->writes++;
    if (reg == 0x76u) {
        b->last_bank = value;
    }
    if (reg == 0x4Fu) {
        b->last_bank_on_odr = b->last_bank;
    }
    if (reg == b->reset_reg && value == b->reset_val) {
        b->saw_reset = 1;
    }
    if (reg == 0x12u && (value & 0x01u) != 0u) {
        /* LSM6DSO soft-reset strobe self-clears. */
        b->regs[reg] = (uint8_t)(value & ~0x01u);
        return 0;
    }
    b->regs[reg] = value;
    return 0;
}

static int fbus_write_burst(void *ctx, uint8_t reg, const uint8_t *buf,
                            unsigned len)
{
    fault_bus_t *b = ctx;
    (void)reg;
    (void)buf;
    if (b->fail_writes) {
        return -1;
    }
    b->burst_bytes += len;
    return 0;
}

static void fbus_delay(void *ctx, unsigned ms)
{
    (void)ctx;
    (void)ms;
}

static const ak_bus_t fault_bus = {
    .read = fbus_read,
    .write = fbus_write,
    .write_burst = fbus_write_burst,
    .delay_ms = fbus_delay,
    .ctx = &fbus,
};

static void fbus_reset(void)
{
    memset(&fbus, 0, sizeof fbus);
    fbus.fail_write_reg = -1;
    fbus.last_bank = 0xFFu;
    fbus.last_bank_on_odr = 0xFFu;
}

/* --- ak_bus null guards --------------------------------------------------- */

static void test_bus_null_guards(void)
{
    uint8_t byte = 0;
    ak_bus_t empty;

    memset(&empty, 0, sizeof empty);
    expect("null bus read fails cleanly", ak_bus_read(0, 0x00u, &byte, 1u) < 0);
    expect("null buffer read fails cleanly",
           ak_bus_read(&fault_bus, 0x00u, 0, 1u) < 0);
    expect("null bus read callback fails cleanly",
           ak_bus_read(&empty, 0x00u, &byte, 1u) < 0);
    expect("null bus write fails cleanly", ak_bus_write(0, 0x00u, 1u) < 0);
    expect("null bus write callback fails cleanly",
           ak_bus_write(&empty, 0x00u, 1u) < 0);
    expect("null bus burst fails cleanly",
           ak_bus_write_burst(0, 0x00u, &byte, 1u) < 0);
    expect("null buffer burst fails cleanly",
           ak_bus_write_burst(&fault_bus, 0x00u, 0, 1u) < 0);
    expect("null bus burst fallback fails cleanly",
           ak_bus_write_burst(&empty, 0x00u, &byte, 1u) < 0);
    ak_bus_delay_ms(0, 5u);
    expect("null bus address returns zero", ak_bus_address(0) == 0u);
}

/* --- IMU fault injection -------------------------------------------------- */

static ak_imu_sample_t injected_imu;

static int bad_imu_read(const ak_bus_t *bus, ak_imu_sample_t *sample)
{
    (void)bus;
    *sample = injected_imu;
    return 0;
}

static const ak_imu_driver_t bad_imu_driver = {
    .name = "fault-imu",
    .whoami_reg = 0,
    .whoami_value = 0,
    .init = 0,
    .read = bad_imu_read,
    .configure_drdy = 0,
    .set_rate = 0,
};

static void test_imu_faults(void)
{
    ak_imu_t imu;
    ak_imu_sample_t sample;
    uint8_t seen = 0xAAu;

    expect("imu detect rejects null bus and clears whoami_seen",
           ak_imu_detect(0, &seen) == 0 && seen == 0u);
    expect("imu open rejects null imu", ak_imu_open(0, &fault_bus, 0) < 0);
    expect("imu open rejects null bus",
           ak_imu_open(&imu, 0, 0) < 0 && ak_imu_last_result() == AK_IMU_NOBODY);
    expect("imu read rejects null args",
           ak_imu_read(0, &sample) < 0 && ak_imu_read(&imu, 0) < 0);

    /* Non-finite gyro and accel values are rejected by ak_imu_read. */
    memset(&imu, 0, sizeof imu);
    imu.bus = &fault_bus;
    imu.driver = &bad_imu_driver;
    imu.present = 1;

    memset(&injected_imu, 0, sizeof injected_imu);
    injected_imu.accel[0] = NAN;
    expect("imu read rejects NaN accel",
           ak_imu_read(&imu, &sample) < 0 && !sample.valid &&
               imu.errors == 1u && imu.samples == 0u);

    memset(&injected_imu, 0, sizeof injected_imu);
    injected_imu.gyro[2] = INFINITY;
    expect("imu read rejects +Inf gyro",
           ak_imu_read(&imu, &sample) < 0 && !sample.valid &&
               imu.errors == 2u && imu.samples == 0u);

    memset(&injected_imu, 0, sizeof injected_imu);
    injected_imu.accel[1] = -INFINITY;
    expect("imu read rejects -Inf accel",
           ak_imu_read(&imu, &sample) < 0 && !sample.valid &&
               imu.errors == 3u && imu.samples == 0u);

    memset(&injected_imu, 0, sizeof injected_imu);
    injected_imu.accel[2] = -1.0f;
    expect("imu read accepts finite sample after rejections",
           ak_imu_read(&imu, &sample) == 0 && sample.valid &&
               imu.samples == 1u && imu.errors == 3u);

    /* ICM-42688-P: set_rate selects bank 0, and direct read sets valid flag. */
    fbus_reset();
    fbus.regs[0x75] = 0x47u;
    expect("icm42688 opens", ak_imu_open(&imu, &fault_bus, 0) == 0);
    fbus.last_bank = 0x02u;
    fbus.last_bank_on_odr = 0xFFu;
    expect("icm set_rate selects bank 0 before writing ODR",
           ak_imu_set_rate(&imu, 2000u, 0) == 2000u &&
               fbus.last_bank_on_odr == 0x00u);
    sample.valid = 0;
    expect("icm direct driver read sets valid on success",
           imu.driver->read(&fault_bus, &sample) == 0 && sample.valid == 1);
    fbus.fail_reads = 1;
    expect("icm direct driver read clears valid on bus failure",
           imu.driver->read(&fault_bus, &sample) < 0 && sample.valid == 0);

    /* LSM6DSO: WHO_AM_I lost after soft reset is rejected. */
    fbus_reset();
    fbus.regs[0x0F] = 0x6Cu;
    fbus.reset_reg = 0x12u;
    fbus.reset_val = 0x01u;
    fbus.swap_after_reset_write = 1;
    fbus.swap_whoami_reg = 0x0Fu;
    fbus.swap_whoami_val = 0x00u;
    expect("lsm6dso rejects part that disappears after soft reset",
           ak_imu_open(&imu, &fault_bus, 0) < 0 &&
               ak_imu_last_result() == AK_IMU_NO_CONFIG);

    /* BMI270: CHIP_ID lost after soft reset aborts before 8 KiB upload. */
    fbus_reset();
    fbus.regs[0x00] = 0x24u;
    fbus.regs[0x21] = 0x01u;
    fbus.reset_reg = 0x7Eu;
    fbus.reset_val = 0xB6u;
    fbus.swap_after_reset_write = 1;
    fbus.swap_whoami_reg = 0x00u;
    fbus.swap_whoami_val = 0xFFu;
    expect("bmi270 rejects part that loses chip id after reset without upload",
           ak_imu_open(&imu, &fault_bus, 0) < 0 && fbus.burst_bytes == 0u);

    /* MPU-6000: WHO_AM_I mismatch after configuration is rejected. */
    fbus_reset();
    fbus.regs[0x75] = 0x68u;
    fbus.reset_reg = 0x38u;
    fbus.reset_val = 0x01u;
    fbus.swap_after_reset_write = 1;
    fbus.swap_whoami_reg = 0x75u;
    fbus.swap_whoami_val = 0xFFu;
    expect("mpu6000 rejects part that vanishes during init",
           ak_imu_open(&imu, &fault_bus, 0) < 0 &&
               ak_imu_last_result() == AK_IMU_NO_CONFIG);

    /* BNO055 helpers reject null pointers and direct read manages valid. */
    uint8_t mode = 0, st = 0, err = 0;
    ak_bno055_calib_t cal;
    ak_bno055_selftest_t self;
    expect("bno055 helpers reject null pointers",
           ak_bno055_read_mode(0, &mode) < 0 &&
               ak_bno055_read_mode(&fault_bus, 0) < 0 &&
               ak_bno055_read_status(0, &st, &err) < 0 &&
               ak_bno055_read_status(&fault_bus, &st, 0) < 0 &&
               ak_bno055_read_calib(0, &cal) < 0 &&
               ak_bno055_read_calib(&fault_bus, 0) < 0 &&
               ak_bno055_read_selftest(0, &self) < 0 &&
               ak_bno055_read_selftest(&fault_bus, 0) < 0);
    fbus_reset();
    sample.valid = 0;
    expect("bno055 direct driver read sets valid on success",
           ak_imu_bno055.read(&fault_bus, &sample) == 0 && sample.valid == 1);
    fbus.fail_reads = 1;
    expect("bno055 direct driver read clears valid on failure",
           ak_imu_bno055.read(&fault_bus, &sample) < 0 && sample.valid == 0);
}

/* --- Barometer fault injection -------------------------------------------- */

static ak_baro_sample_t injected_baro;

static int bad_baro_read(const ak_bus_t *bus, ak_baro_sample_t *sample)
{
    (void)bus;
    *sample = injected_baro;
    return 1;
}

static const ak_baro_driver_t bad_baro_driver = {
    .name = "fault-baro",
    .whoami_reg = 0,
    .whoami_value = 0,
    .init = 0,
    .read = bad_baro_read,
};

static void put_u16_le(unsigned at, uint16_t val)
{
    fbus.regs[at] = (uint8_t)(val & 0xFFu);
    fbus.regs[at + 1u] = (uint8_t)(val >> 8);
}

static void load_bmp280_datasheet_cal(void)
{
    put_u16_le(0x88u, 27504u);
    put_u16_le(0x8Au, (uint16_t)26435);
    put_u16_le(0x8Cu, (uint16_t)-1000);
    put_u16_le(0x8Eu, 36477u);
    put_u16_le(0x90u, (uint16_t)-10685);
    put_u16_le(0x92u, (uint16_t)3024);
    put_u16_le(0x94u, (uint16_t)2855);
    put_u16_le(0x96u, (uint16_t)140);
    put_u16_le(0x98u, (uint16_t)-7);
    put_u16_le(0x9Au, (uint16_t)15500);
    put_u16_le(0x9Cu, (uint16_t)-14600);
    put_u16_le(0x9Eu, (uint16_t)6000);
}

static void load_bmp280_adc(int32_t adc_p, int32_t adc_t)
{
    fbus.regs[0xF7u] = (uint8_t)((uint32_t)adc_p >> 12);
    fbus.regs[0xF8u] = (uint8_t)((uint32_t)adc_p >> 4);
    fbus.regs[0xF9u] = (uint8_t)(((uint32_t)adc_p << 4) & 0xF0u);
    fbus.regs[0xFAu] = (uint8_t)((uint32_t)adc_t >> 12);
    fbus.regs[0xFBu] = (uint8_t)((uint32_t)adc_t >> 4);
    fbus.regs[0xFCu] = (uint8_t)(((uint32_t)adc_t << 4) & 0xF0u);
}

static void load_bmp388_cal(void)
{
    put_u16_le(0x31u, 27200u);
    put_u16_le(0x33u, 26500u);
    fbus.regs[0x35u] = 0xFEu;
    put_u16_le(0x36u, 20000u);
    put_u16_le(0x38u, 13100u);
    fbus.regs[0x3Au] = 0u;
    fbus.regs[0x3Bu] = 0u;
    put_u16_le(0x3Cu, 7833u);
    put_u16_le(0x3Eu, 26000u);
    fbus.regs[0x40u] = 0u;
    fbus.regs[0x41u] = 0u;
    put_u16_le(0x42u, 8500u);
    fbus.regs[0x44u] = 0u;
    fbus.regs[0x45u] = 0u;
}

static void load_bmp388_adc(uint32_t p, uint32_t t)
{
    for (unsigned i = 0; i < 3u; i++) {
        fbus.regs[0x04u + i] = (uint8_t)((p >> (8u * i)) & 0xFFu);
        fbus.regs[0x07u + i] = (uint8_t)((t >> (8u * i)) & 0xFFu);
    }
}

static void test_baro_faults(void)
{
    ak_baro_t baro;
    ak_baro_sample_t sample;
    uint8_t seen = 0xAAu;

    expect("baro detect rejects null bus and clears whoami_seen",
           ak_baro_detect(0, &seen) == 0 && seen == 0u);
    expect("baro open rejects null baro", ak_baro_open(0, &fault_bus, 0) < 0);
    expect("baro read rejects null args",
           ak_baro_read(0, &sample) < 0 && ak_baro_read(&baro, 0) < 0);

    memset(&baro, 0, sizeof baro);
    baro.bus = &fault_bus;
    baro.driver = &bad_baro_driver;
    baro.present = 1;

    injected_baro = (ak_baro_sample_t){ .pressure_pa = 0.0f,
                                        .temperature_c = 25.0f,
                                        .valid = 1 };
    expect("baro read rejects zero pressure",
           ak_baro_read(&baro, &sample) < 0 && !sample.valid &&
               baro.errors == 1u);

    injected_baro = (ak_baro_sample_t){ .pressure_pa = -100.0f,
                                        .temperature_c = 25.0f,
                                        .valid = 1 };
    expect("baro read rejects negative pressure",
           ak_baro_read(&baro, &sample) < 0 && !sample.valid &&
               baro.errors == 2u);

    injected_baro = (ak_baro_sample_t){ .pressure_pa = NAN,
                                        .temperature_c = 25.0f,
                                        .valid = 1 };
    expect("baro read rejects NaN pressure",
           ak_baro_read(&baro, &sample) < 0 && !sample.valid &&
               baro.errors == 3u);

    injected_baro = (ak_baro_sample_t){ .pressure_pa = 101325.0f,
                                        .temperature_c = INFINITY,
                                        .valid = 1 };
    expect("baro read rejects Inf temperature",
           ak_baro_read(&baro, &sample) < 0 && !sample.valid &&
               baro.errors == 4u);

    /* BMP280 fault injection. */
    fbus_reset();
    fbus.regs[0xD0u] = 0x58u;
    load_bmp280_datasheet_cal();
    fbus.reset_reg = 0xE0u;
    fbus.reset_val = 0xB6u;
    fbus.swap_after_reset_write = 1;
    fbus.swap_whoami_reg = 0xD0u;
    fbus.swap_whoami_val = 0x00u;
    expect("bmp280 rejects missing chip id after reset",
           ak_baro_open(&baro, &fault_bus, 0) < 0);

    fbus_reset();
    fbus.regs[0xD0u] = 0x58u;
    expect("bmp280 rejects all-zero calibration",
           ak_baro_open(&baro, &fault_bus, 0) < 0);

    fbus_reset();
    fbus.regs[0xD0u] = 0x58u;
    load_bmp280_datasheet_cal();
    expect("bmp280 opens with valid calibration",
           ak_baro_open(&baro, &fault_bus, 0) == 0);
    load_bmp280_adc(0x80000, 519888);
    expect("bmp280 rejects skipped ADC sentinel and retriggers",
           ak_baro_read(&baro, &sample) < 0 && !sample.valid &&
               fbus.regs[0xF4u] == 0x31u);
    load_bmp280_adc(415148, 519888);
    fbus.fail_write_reg = 0xF4;
    expect("bmp280 direct read clears valid when retrigger write fails",
           baro.driver->read(&fault_bus, &sample) < 0 && !sample.valid);
    fbus.fail_write_reg = -1;
    expect("bmp280 recovers on next valid sample",
           ak_baro_read(&baro, &sample) == 1 && sample.valid);

    /* Failed re-init must not clobber previously loaded BMP280 calibration. */
    fbus_reset();
    fbus.regs[0xD0u] = 0x58u;
    load_bmp280_datasheet_cal();
    expect("bmp280 opens cleanly before failed re-init",
           ak_baro_open(&baro, &fault_bus, 0) == 0);
    fbus.fail_write_reg = 0xF5;
    put_u16_le(0x88u, 1234u);
    expect("bmp280 failed re-init returns error",
           ak_baro_bmp280.init(&fault_bus, 0) < 0);
    fbus.fail_write_reg = -1;
    load_bmp280_adc(415148, 519888);
    expect("bmp280 keeps prior calibration after failed re-init",
           ak_baro_read(&baro, &sample) == 1 &&
               fabsf(sample.pressure_pa - 100653.25f) < 1.0f);

    /* Extreme BMP280 calibration must not overflow or wrap negative. */
    fbus_reset();
    fbus.regs[0xD0u] = 0x58u;
    put_u16_le(0x88u, 1u);
    put_u16_le(0x8Au, 0x7FFFu);
    put_u16_le(0x8Cu, 0x7FFFu);
    put_u16_le(0x8Eu, 0xFFFFu);
    put_u16_le(0x90u, 0x7FFFu);
    put_u16_le(0x92u, 0x7FFFu);
    put_u16_le(0x94u, 0x7FFFu);
    put_u16_le(0x96u, 0x7FFFu);
    put_u16_le(0x98u, 0x7FFFu);
    put_u16_le(0x9Au, 0x7FFFu);
    put_u16_le(0x9Cu, 0x7FFFu);
    put_u16_le(0x9Eu, 0x7FFFu);
    expect("bmp280 opens with extreme calibration coefficients",
           ak_baro_open(&baro, &fault_bus, 0) == 0);
    load_bmp280_adc(0xFFFFF, 0xFFFFF);
    expect("bmp280 extreme arithmetic rejects overflow cleanly",
           ak_baro_read(&baro, &sample) < 0 && !sample.valid);

    /* BMP388 fault injection. */
    fbus_reset();
    fbus.regs[0x00u] = 0x50u;
    load_bmp388_cal();
    fbus.reset_reg = 0x7Eu;
    fbus.reset_val = 0xB6u;
    fbus.swap_after_reset_write = 1;
    fbus.swap_whoami_reg = 0x00u;
    fbus.swap_whoami_val = 0xFFu;
    expect("bmp388 rejects missing chip id after reset",
           ak_baro_open(&baro, &fault_bus, 0) < 0);

    fbus_reset();
    fbus.regs[0x00u] = 0x50u;
    expect("bmp388 rejects all-zero calibration",
           ak_baro_open(&baro, &fault_bus, 0) < 0);

    fbus_reset();
    fbus.regs[0x00u] = 0x50u;
    load_bmp388_cal();
    fbus.regs[0x03u] = 0x60u;
    expect("bmp388 opens with valid calibration",
           ak_baro_open(&baro, &fault_bus, 0) == 0);
    load_bmp388_adc(8000000u, 8000000u);
    fbus.fail_write_reg = 0x1B;
    expect("bmp388 direct read clears valid when retrigger write fails",
           baro.driver->read(&fault_bus, &sample) < 0 && !sample.valid);
    fbus.fail_write_reg = -1;

    /* Failed re-init must not clobber previously loaded BMP388 calibration. */
    fbus_reset();
    fbus.regs[0x00u] = 0x50u;
    load_bmp388_cal();
    fbus.regs[0x03u] = 0x60u;
    expect("bmp388 opens cleanly before failed re-init",
           ak_baro_open(&baro, &fault_bus, 0) == 0);
    fbus.fail_write_reg = 0x1F;
    put_u16_le(0x31u, 1234u);
    expect("bmp388 failed re-init returns error",
           ak_baro_bmp388.init(&fault_bus, 0) < 0);
    fbus.fail_write_reg = -1;
    load_bmp388_adc(8000000u, 8000000u);
    expect("bmp388 keeps prior calibration after failed re-init",
           ak_baro_read(&baro, &sample) == 1 &&
               fabsf(sample.pressure_pa - 101324.89f) < 1.0f);

    /* Extreme BMP388 calibration causing large |t_lin| must not overflow. */
    fbus_reset();
    fbus.regs[0x00u] = 0x50u;
    put_u16_le(0x31u, 1u);
    put_u16_le(0x33u, 0xFFFFu);
    fbus.regs[0x35u] = 0x7Fu;
    put_u16_le(0x36u, 0x7FFFu);
    put_u16_le(0x38u, 0x7FFFu);
    fbus.regs[0x3Au] = 0x7Fu;
    fbus.regs[0x3Bu] = 0x7Fu;
    put_u16_le(0x3Cu, 0xFFFFu);
    put_u16_le(0x3Eu, 0xFFFFu);
    fbus.regs[0x40u] = 0x7Fu;
    fbus.regs[0x41u] = 0x7Fu;
    put_u16_le(0x42u, 0x7FFFu);
    fbus.regs[0x44u] = 0x7Fu;
    fbus.regs[0x45u] = 0x7Fu;
    fbus.regs[0x03u] = 0x60u;
    expect("bmp388 opens with extreme calibration",
           ak_baro_open(&baro, &fault_bus, 0) == 0);
    load_bmp388_adc(0xFFFFFFu, 0xFFFFFFu);
    expect("bmp388 extreme arithmetic rejects overflow cleanly",
           ak_baro_read(&baro, &sample) < 0 && !sample.valid);

    /* DPS310 fault injection: post-reset ID swap and zero-vacuum reading. */
    fbus_reset();
    fbus.regs[0x0Du] = 0x10u;
    fbus.regs[0x08u] = 0xF0u;
    fbus.reset_reg = 0x0Cu;
    fbus.reset_val = 0x09u;
    fbus.swap_after_reset_write = 1;
    fbus.swap_whoami_reg = 0x0Du;
    fbus.swap_whoami_val = 0x11u;
    expect("dps310 rejects id change after soft reset",
           ak_baro_open(&baro, &fault_bus, 0) < 0);

    fbus_reset();
    fbus.regs[0x0Du] = 0x10u;
    fbus.regs[0x08u] = 0xF0u;
    expect("dps310 opens even with zeroed registers before read rejects vacuum",
           ak_baro_open(&baro, &fault_bus, 0) == 0);
    expect("dps310 rejects 0 Pa vacuum sample",
           ak_baro_read(&baro, &sample) < 0 && !sample.valid &&
               baro.errors == 1u);

    /* Invalid ID on direct init is rejected without touching cached state. */
    fbus_reset();
    fbus.regs[0x0Du] = 0x10u;
    fbus.regs[0x08u] = 0xF0u;
    fbus.regs[0x13u] = 0x18u;
    fbus.regs[0x14u] = 0xBCu;
    fbus.regs[0x15u] = 0xD0u;
    expect("dps310 opens with sea-level c00",
           ak_baro_open(&baro, &fault_bus, 0) == 0);
    fbus.regs[0x0Du] = 0x99u;
    expect("dps310 direct init rejects unknown chip id",
           ak_baro_dps310.init(&fault_bus, 0) < 0);
    fbus.regs[0x0Du] = 0x10u;
    expect("dps310 keeps prior state after rejected init",
           ak_baro_read(&baro, &sample) == 1 &&
               fabsf(sample.pressure_pa - 101325.0f) < 1.0f);
}

/* --- Rangefinder fault injection ------------------------------------------ */

static int32_t injected_range_mm;
static int injected_range_rc;

static int bad_range_probe(const ak_bus_t *bus)
{
    (void)bus;
    return 0;
}

static int bad_range_read(const ak_bus_t *bus, int32_t *distance_mm)
{
    (void)bus;
    *distance_mm = injected_range_mm;
    return injected_range_rc;
}

static const ak_rangefinder_driver_t bad_range_driver = {
    .name = "fault-rgf",
    .address = 0x52u,
    .period_ms = 50u,
    .max_mm = 2000,
    .min_mm = 30,
    .probe = bad_range_probe,
    .read = bad_range_read,
};

static void test_rangefinder_faults(void)
{
    ak_rangefinder_t rgf;
    int32_t mm = 0;

    expect("rangefinder open/read/valid handle null safely",
           ak_rangefinder_open(0, &fault_bus, 0) < 0 &&
               ak_rangefinder_read(0, 100u, &mm) == AK_RANGE_IDLE &&
               ak_rangefinder_valid(0, 100u, 500u) == 0);

    /* TOF10120 rejects pulled-up 0xFF floating address register. */
    fbus_reset();
    fbus.regs[0x0Fu] = 0xFFu;
    expect("tof10120 rejects 0xFF floating address register",
           ak_rangefinder_open(&rgf, &fault_bus, 0) < 0 && !rgf.present);
    expect("tof10120 direct read rejects null output pointer",
           ak_range_tof10120.read(&fault_bus, 0) < 0);

    /* reject_streak is cleared on open and tracks consecutive spikes. */
    memset(&rgf, 0xA5, sizeof rgf);
    fbus_reset();
    fbus.regs[0x0Fu] = 0x52u;
    expect("rangefinder open resets reject_streak",
           ak_rangefinder_open(&rgf, &fault_bus, 0) == 0 &&
               rgf.reject_streak == 0);

    memset(&rgf, 0, sizeof rgf);
    rgf.bus = &fault_bus;
    rgf.driver = &bad_range_driver;
    rgf.present = 1;

    injected_range_rc = 1;
    injected_range_mm = 1000;
    expect("baseline reading accepted",
           ak_rangefinder_read(&rgf, 1000u, &mm) == AK_RANGE_READING &&
               mm == 1000 && rgf.reject_streak == 0);

    injected_range_mm = 100;
    expect("spike increments reject_streak",
           ak_rangefinder_read(&rgf, 1050u, &mm) == AK_RANGE_NOTHING &&
               rgf.reject_streak == 1 && rgf.distance_mm == 1000);

    /* Negative distance (including INT32_MIN) is a fault without overflow. */
    injected_range_mm = INT32_MIN;
    expect("INT32_MIN distance is a fault and clears state",
           ak_rangefinder_read(&rgf, 1100u, &mm) == AK_RANGE_FAULT &&
               rgf.distance_mm == AK_RANGE_NONE && rgf.faults == 1u &&
               rgf.reject_streak == 0);

    injected_range_mm = -5;
    expect("small negative distance is a fault, not clamped to min_mm",
           ak_rangefinder_read(&rgf, 1150u, &mm) == AK_RANGE_FAULT &&
               rgf.distance_mm == AK_RANGE_NONE && rgf.faults == 2u);

    /* Distance >= max_mm from driver is treated as out-of-range. */
    injected_range_mm = 2500;
    expect("distance >= max_mm is treated as out of range",
           ak_rangefinder_read(&rgf, 1200u, &mm) == AK_RANGE_NOTHING &&
               rgf.out_of_range == 1u && rgf.distance_mm == AK_RANGE_NONE);
}

/* --- GPS fault injection -------------------------------------------------- */

static char gps_buf[512];

static int gps_sink(const char *fmt, ...)
{
    va_list args;
    size_t used = strlen(gps_buf);
    if (used >= sizeof gps_buf - 1u) {
        return 0;
    }
    va_start(args, fmt);
    int n = vsnprintf(gps_buf + used, sizeof gps_buf - used, fmt, args);
    va_end(args);
    return n;
}

static uint16_t build_nav_pvt(uint8_t *frame, const ak_ubx_nav_pvt_t *pvt)
{
    uint8_t payload[AK_GPS_UBX_NAV_PVT_LENGTH];
    uint8_t a = 0, b = 0;

    memset(payload, 0, sizeof payload);
    memcpy(payload, pvt, sizeof *pvt);

    frame[0] = AK_GPS_UBX_SYNC1;
    frame[1] = AK_GPS_UBX_SYNC2;
    frame[2] = 0x01u;
    frame[3] = 0x07u;
    frame[4] = (uint8_t)(AK_GPS_UBX_NAV_PVT_LENGTH & 0xFFu);
    frame[5] = (uint8_t)(AK_GPS_UBX_NAV_PVT_LENGTH >> 8);
    memcpy(&frame[6], payload, sizeof payload);
    ak_gps_ubx_checksum(&frame[2], (uint16_t)(4u + sizeof payload), &a, &b);
    frame[6 + sizeof payload] = a;
    frame[7 + sizeof payload] = b;
    return (uint16_t)(8u + sizeof payload);
}

static int feed_bytes(ak_gps_t *gps, const uint8_t *data, uint16_t len,
                      uint32_t now_ms)
{
    int got = 0;
    for (uint16_t i = 0; i < len; i++) {
        got = ak_gps_feed(gps, data[i], now_ms) || got;
    }
    return got;
}

static void test_gps_faults(void)
{
    ak_gps_t gps;
    ak_ubx_nav_pvt_t pvt;
    uint8_t frame[8 + AK_GPS_UBX_NAV_PVT_LENGTH];
    uint8_t a = 0xAAu, b = 0xBBu;

    ak_gps_init(0);
    ak_gps_report(0, gps_sink);
    ak_gps_ubx_checksum(0, 10u, &a, &b);
    expect("gps null guards hold across API",
           ak_gps_feed(0, 0xB5u, 0u) == 0 &&
               ak_gps_fix_valid(0, 0u, 1000u) == 0 &&
               a == 0u && b == 0u &&
               ak_gps_config_frame(100u, 0, 256u) == 0u);

    /* Doubled sync byte (0xB5 0xB5 0x62 ...) must still decode. */
    ak_gps_init(&gps);
    memset(&pvt, 0, sizeof pvt);
    pvt.fix_type = AK_GPS_FIX_3D;
    pvt.flags = 0x01u;
    pvt.satellites = 9u;
    pvt.latitude = -337123456;
    pvt.longitude = -5000000;
    pvt.speed_2d = 1200;
    uint16_t len = build_nav_pvt(frame, &pvt);
    expect("doubled sync byte 0xB5 0xB5 0x62 recovers and decodes",
           ak_gps_feed(&gps, AK_GPS_UBX_SYNC1, 1000u) == 0 &&
               feed_bytes(&gps, frame, len, 1000u) == 1 &&
               ak_gps_fix_valid(&gps, 1000u, 1000u) == 1);

    /* Negative fractional lat/lon must format without double minus signs. */
    gps_buf[0] = '\0';
    ak_gps_report(&gps, gps_sink);
    expect("negative coordinates format cleanly",
           strstr(gps_buf, "-33.7123456, -0.5000000") != 0);

    /* TIME_ONLY (5) and reserved fix_type values must be rejected. */
    pvt.fix_type = AK_GPS_FIX_TIME_ONLY;
    len = build_nav_pvt(frame, &pvt);
    (void)feed_bytes(&gps, frame, len, 2000u);
    gps_buf[0] = '\0';
    ak_gps_report(&gps, gps_sink);
    expect("TIME_ONLY fix is rejected by fix_valid and report",
           ak_gps_fix_valid(&gps, 2000u, 1000u) == 0 &&
               strstr(gps_buf, "usable:    no") != 0);

    pvt.fix_type = 6u;
    len = build_nav_pvt(frame, &pvt);
    (void)feed_bytes(&gps, frame, len, 2500u);
    expect("reserved fix_type is rejected",
           ak_gps_fix_valid(&gps, 2500u, 1000u) == 0);

    pvt.fix_type = AK_GPS_FIX_GNSS_DR;
    len = build_nav_pvt(frame, &pvt);
    (void)feed_bytes(&gps, frame, len, 3000u);
    expect("GNSS+DR 3D fix is accepted",
           ak_gps_fix_valid(&gps, 3000u, 1000u) == 1);

    /* Out-of-range coordinates and negative ground speed are rejected. */
    pvt.fix_type = AK_GPS_FIX_3D;
    pvt.latitude = 950000000;
    len = build_nav_pvt(frame, &pvt);
    (void)feed_bytes(&gps, frame, len, 3500u);
    expect("out-of-range latitude is rejected",
           ak_gps_fix_valid(&gps, 3500u, 1000u) == 0);

    pvt.latitude = 521234567;
    pvt.longitude = -1850000000;
    len = build_nav_pvt(frame, &pvt);
    (void)feed_bytes(&gps, frame, len, 4000u);
    expect("out-of-range longitude is rejected",
           ak_gps_fix_valid(&gps, 4000u, 1000u) == 0);

    pvt.longitude = 49876543;
    pvt.speed_2d = -100;
    len = build_nav_pvt(frame, &pvt);
    (void)feed_bytes(&gps, frame, len, 4500u);
    expect("negative ground speed is rejected",
           ak_gps_fix_valid(&gps, 4500u, 1000u) == 0);
}

void test_sensor_faults(void)
{
    test_bus_null_guards();
    test_imu_faults();
    test_baro_faults();
    test_rangefinder_faults();
    test_gps_faults();
}
