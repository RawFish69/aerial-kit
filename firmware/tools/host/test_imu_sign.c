/*
 * The accelerometer's sign, from a chip's registers to the attitude.
 *
 *     make -C firmware check-imu
 *
 * A chip measures specific force: +1 g on the axis that points up. The flight
 * core reads `accel` as the gravity direction, the opposite sign, so every
 * driver has to negate it. Tests that hand the estimator a vector directly
 * cannot see a driver that forgets to, so this one writes what a chip would
 * hold into each driver's data registers and reads them back through the driver,
 * the alignment and the estimator.
 *
 * The register numbers and scales are the datasheets', stated here rather than
 * taken from the drivers.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ak_align.h"
#include "ak_estimator.h"
#include "ak_imu.h"

#define RAD  0.01745329252f
#define DT   0.001f

typedef struct {
    const char *driver;
    uint8_t     accel_reg;
    uint8_t     gyro_reg;
    int         big_endian;
    float       lsb_per_g;
} part_t;

static const part_t parts[] = {
    { "icm42688p", 0x1Fu, 0x25u, 1, 2048.0f },
    { "icm42605",  0x1Fu, 0x25u, 1, 2048.0f },
    { "mpu6000",   0x3Bu, 0x43u, 1, 2048.0f },
    { "mpu6500",   0x3Bu, 0x43u, 1, 2048.0f },
    { "mpu9250",   0x3Bu, 0x43u, 1, 2048.0f },
    { "bmi270",    0x0Cu, 0x12u, 0, 2048.0f },
    { "lsm6dso",   0x28u, 0x22u, 0, 1000.0f / 0.488f },
    { "bno055",    0x08u, 0x14u, 0, 1000.0f },
};

static uint8_t regs[256];
static int failures;

static int reg_read(void *ctx, uint8_t reg, uint8_t *buf, unsigned len)
{
    (void)ctx;
    for (unsigned i = 0; i < len; i++) {
        buf[i] = regs[(uint8_t)(reg + i)];
    }
    return 0;
}

static int reg_write(void *ctx, uint8_t reg, uint8_t value)
{
    (void)ctx;
    regs[reg] = value;
    return 0;
}

static const ak_bus_t bus = { .read = reg_read, .write = reg_write };

static void put(const part_t *part, uint8_t reg, const float v[3], float scale)
{
    for (int i = 0; i < 3; i++) {
        uint16_t n = (uint16_t)(int16_t)lrintf(v[i] * scale);
        uint8_t hi = (uint8_t)(n >> 8), lo = (uint8_t)(n & 0xFFu);

        regs[(uint8_t)(reg + 2 * i)] = part->big_endian ? hi : lo;
        regs[(uint8_t)(reg + 2 * i + 1)] = part->big_endian ? lo : hi;
    }
}

static const part_t *find_part(const char *name)
{
    for (unsigned i = 0; i < sizeof parts / sizeof parts[0]; i++) {
        if (strcmp(parts[i].driver, name) == 0) {
            return &parts[i];
        }
    }
    return 0;
}

static void check(const char *driver, const char *name, int ok)
{
    printf("%s %-10s %s\n", ok ? "ok  " : "FAIL", driver, name);
    failures += !ok;
}

/*
 * One pose. `force` is what the chip measures, in its own axes: x toward the
 * nose, y to the left, z out of its face. Turning that into forward, right,
 * down is a half turn about x.
 */
static void pose(const ak_imu_driver_t *driver, const part_t *part,
                 const char *name, const float force[3], float roll_deg,
                 float pitch_deg)
{
    const float still[3] = { 0.0f, 0.0f, 0.0f };
    ak_imu_t imu = { .bus = &bus, .driver = driver, .present = 1 };
    ak_imu_sample_t sample;
    ak_align_t align;
    ak_estimator_t est;
    int read_ok = 1;

    memset(regs, 0, sizeof regs);
    put(part, part->accel_reg, force, part->lsb_per_g);
    put(part, part->gyro_reg, still, 1.0f);
    ak_align_set(&align, 180.0f, 0.0f, 0.0f);
    ak_estimator_init(&est, 0.1f);

    for (int i = 0; i < 3000; i++) {
        memset(&sample, 0, sizeof sample);
        read_ok &= ak_imu_read(&imu, &sample) == 0 && sample.valid;
        ak_align_apply(&align, &sample);
        ak_estimator_update(&est, &sample, DT);
    }

    /* The level pose needs the vector itself: an exactly inverted accelerometer
     * exerts no correction, and the estimate stays level by accident. */
    check(driver->name, name,
          read_ok &&
              ak_estimator_innovation_deg(&est, sample.accel) < 1.0f &&
              fabsf(est.roll - roll_deg * RAD) < 1.0f * RAD &&
              fabsf(est.pitch - pitch_deg * RAD) < 1.0f * RAD);
}

int main(void)
{
    const float s = sinf(30.0f * RAD), c = cosf(30.0f * RAD);
    const float level[3] = { 0.0f, 0.0f, 1.0f };
    const float nose_up[3] = { s, 0.0f, c };
    const float right_down[3] = { 0.0f, s, c };

    for (int i = 0; ak_imu_drivers[i] != 0; i++) {
        const ak_imu_driver_t *driver = ak_imu_drivers[i];
        const part_t *part = find_part(driver->name);

        if (part == 0) {
            check(driver->name, "has no entry in this test", 0);
            continue;
        }
        pose(driver, part, "face up, flat, reads level", level, 0.0f, 0.0f);
        pose(driver, part, "nose lifted 30 deg reads pitch +30", nose_up, 0.0f,
             30.0f);
        pose(driver, part, "right edge lowered 30 deg reads roll +30",
             right_down, 30.0f, 0.0f);
    }

    printf("%s\n", failures == 0 ? "imu sign: all ok" : "imu sign: FAILED");
    return failures != 0;
}
