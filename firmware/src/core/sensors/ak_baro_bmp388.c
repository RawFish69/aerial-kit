#include "ak_baro.h"

#include <float.h>
#include <limits.h>

/*
 * Bosch BMP388, and the BMP390 that is the same part with a different chip id.
 *
 * The fourth barometer this firmware knows, and the last one the plan names.
 * It is a different arithmetic from the BMP280 in a way worth stating: the
 * BMP388's compensation comes in two variants - a float one with scaled
 * coefficients, and a fixed-point one in 64-bit integers - and this driver is
 * the fixed-point one, because the target has no double precision unit and the
 * core links no libm. The result of the integer variant is in *hundredths* of
 * a pascal, which is not a detail: the Bosch API's own comment says "if
 * pressure is 9528709 which is 9528709/100 = 95287.09 Pascal", and its limits
 * for that variant are 3000000 and 12500000 where the float variant's are
 * 30000.0 and 125000.0. A hundredfold error here is an altitude out by about
 * eleven kilometres, in the right units, and nothing downstream would notice.
 *
 * Register map, chip ids, trimming data, and the compensation arithmetic:
 * INAV 9.1.0 src/main/drivers/barometer/barometer_bmp388.c @ e519b69 - which
 * follows the BMP388 datasheet's sections 3.11 and 9.1 - checked against
 * Bosch's own BMP3-Sensor-API bmp3.c, whose integer variant has the same
 * operations and the units comment quoted above. No code was copied; the
 * attribution table has the entry.
 *
 * The two references disagree about one thing, and the datasheet settles it:
 * trimming words P5 and P6 are *unsigned* (both INAV and the Bosch API say so;
 * ArduPilot's float driver reads them signed, which is harmless for the values
 * real parts have). They are unsigned here.
 */

#define BMP388_REG_CHIP_ID 0x00u
#define BMP388_REG_STATUS  0x03u
#define BMP388_REG_DATA    0x04u /* pressure then temperature, 3 bytes each */
#define BMP388_REG_PWR_CTRL 0x1Bu
#define BMP388_REG_OSR     0x1Cu
#define BMP388_REG_ODR     0x1Du
#define BMP388_REG_CONFIG  0x1Fu
#define BMP388_REG_CMD     0x7Eu

#define BMP388_WHOAMI_388  0x50u
#define BMP388_WHOAMI_390  0x60u
#define BMP388_CMD_RESET   0xB6u

/* The trimming data: temperature from 0x31 (five bytes), pressure from 0x36
 * (sixteen), which is the packing the datasheet's memory map describes and
 * both references read in one go. */
#define BMP388_REG_CAL_T   0x31u
#define BMP388_CAL_T_LENGTH 5u
#define BMP388_REG_CAL_P   0x36u
#define BMP388_CAL_P_LENGTH 16u

/* STATUS: bit 5 says pressure data is ready, bit 6 temperature. In forced mode
 * the part measures once and goes back to sleep, which is what a polled driver
 * wants - the same shape as the BMP280 driver next door. */
#define BMP388_STATUS_PRESS 0x20u
#define BMP388_STATUS_TEMP  0x40u

/* Oversampling ×8 on pressure and ×1 on temperature, forced mode: the
 * temperature is the slow-moving half of the compensation and the pressure is
 * the one worth averaging. The OSR field is 0 for ×1, 1 for ×2 and so on. */
#define BMP388_OSR_P_8X    0x03u
#define BMP388_OSR_T_1X    0x00u
#define BMP388_OSR         (BMP388_OSR_P_8X | (BMP388_OSR_T_1X << 3))

/* PWR_CTRL: enable pressure, enable temperature, and the mode in bits 4-5.
 * Forced is 01; normal mode (10) would convert forever behind the driver's
 * back and draw current the aircraft does not need. */
#define BMP388_MODE_FORCED 0x01u
#define BMP388_PWR_CTRL    ((BMP388_MODE_FORCED << 4) | 0x02u | 0x01u)

/* IIR filter ×4 and a standby time that only matters in normal mode. */
#define BMP388_CONFIG      0x04u

/* The Bosch API's own limits for the compensated value, in hundredths of a
 * pascal: 30000.0 to 125000.0 Pa. Outside them the part is not telling us
 * about this atmosphere, and a reading that passes them into the altitude
 * arithmetic is worse than no reading. */
#define BMP388_MIN_HUNDREDTHS 3000000
#define BMP388_MAX_HUNDREDTHS 12500000

typedef struct {
    uint16_t t1;
    uint16_t t2;
    int8_t   t3;
    int16_t  p1;
    int16_t  p2;
    int8_t   p3;
    int8_t   p4;
    uint16_t p5; /* unsigned, see the note at the top */
    uint16_t p6;
    int8_t   p7;
    int8_t   p8;
    int16_t  p9;
    int8_t   p10;
    int8_t   p11;
} bmp388_calib_t;

/* One part per bus, like the other barometer drivers: a board has one. */
static bmp388_calib_t bmp388_cal;

static int bmp388_mul_i64_ok(int64_t a, int64_t b, int64_t *out)
{
    if (a == 0 || b == 0) {
        *out = 0;
        return 1;
    }
    if (a > 0) {
        if (b > 0) {
            if (a > INT64_MAX / b) {
                return 0;
            }
        } else if (b < INT64_MIN / a) {
            return 0;
        }
    } else if (b > 0) {
        if (a < INT64_MIN / b) {
            return 0;
        }
    } else if (a < INT64_MAX / b) {
        return 0;
    }
    *out = a * b;
    return 1;
}

static int bmp388_add_i64_ok(int64_t a, int64_t b, int64_t *out)
{
    if ((b > 0 && a > INT64_MAX - b) || (b < 0 && a < INT64_MIN - b)) {
        return 0;
    }
    *out = a + b;
    return 1;
}

static uint16_t u16_le(const uint8_t *b)
{
    return (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

static int16_t i16_le(const uint8_t *b)
{
    return (int16_t)u16_le(b);
}

static int bmp388_read_calibration(const ak_bus_t *bus, bmp388_calib_t *out)
{
    uint8_t t[BMP388_CAL_T_LENGTH];
    uint8_t p[BMP388_CAL_P_LENGTH];

    if (ak_bus_read(bus, BMP388_REG_CAL_T, t, sizeof t) != 0) {
        return -1;
    }
    if (ak_bus_read(bus, BMP388_REG_CAL_P, p, sizeof p) != 0) {
        return -1;
    }

    out->t1 = u16_le(&t[0]);
    out->t2 = u16_le(&t[2]);
    out->t3 = (int8_t)t[4];

    out->p1 = i16_le(&p[0]);
    out->p2 = i16_le(&p[2]);
    out->p3 = (int8_t)p[4];
    out->p4 = (int8_t)p[5];
    out->p5 = u16_le(&p[6]);
    out->p6 = u16_le(&p[8]);
    out->p7 = (int8_t)p[10];
    out->p8 = (int8_t)p[11];
    out->p9 = i16_le(&p[12]);
    out->p10 = (int8_t)p[14];
    out->p11 = (int8_t)p[15];

    /* Reject all-zero or floating all-0xFF temperature trimming words. */
    if (out->t1 == 0u || out->t2 == 0u ||
        (out->t1 == 0xFFFFu && out->t2 == 0xFFFFu)) {
        return -1;
    }
    return 0;
}

/*
 * The datasheet's fixed-point temperature: hundredths of a degree, and a
 * `t_lin` the pressure formula needs as well.
 */
static int64_t bmp388_compensate_temperature(uint32_t raw, int64_t *t_lin_out)
{
    int64_t partial1 = (int64_t)raw - (256 * (int64_t)bmp388_cal.t1);
    int64_t partial2 = (int64_t)bmp388_cal.t2 * partial1;
    int64_t partial3 = partial1 * partial1;
    int64_t partial4 = partial3 * (int64_t)bmp388_cal.t3;
    int64_t partial5 = (partial2 * 262144) + partial4;

    *t_lin_out = partial5 / 4294967296;
    return (*t_lin_out * 25) / 16384;
}

/*
 * And the pressure, in hundredths of a pascal. Every multiplication and
 * addition is guarded so extreme raw readings or corrupt coefficients cannot
 * trigger signed overflow or wrap silently into [3000000, 12500000].
 */
static int64_t bmp388_compensate_pressure(uint32_t raw, int64_t t)
{
    int64_t partial1;
    int64_t partial2;
    int64_t partial3;
    int64_t partial4;
    int64_t partial5;
    int64_t partial6;
    int64_t offset;
    int64_t sensitivity;
    int64_t term;

    if (!bmp388_mul_i64_ok(t, t, &partial1)) {
        return 0;
    }
    partial2 = partial1 / 64;
    if (!bmp388_mul_i64_ok(partial2, t, &partial3)) {
        return 0;
    }
    partial3 /= 256;
    if (!bmp388_mul_i64_ok((int64_t)bmp388_cal.p8, partial3, &partial4)) {
        return 0;
    }
    partial4 /= 32;
    if (!bmp388_mul_i64_ok((int64_t)bmp388_cal.p7, partial1, &partial5) ||
        !bmp388_mul_i64_ok(partial5, 16, &partial5) ||
        !bmp388_mul_i64_ok((int64_t)bmp388_cal.p6, t, &partial6) ||
        !bmp388_mul_i64_ok(partial6, 4194304, &partial6) ||
        !bmp388_mul_i64_ok((int64_t)bmp388_cal.p5, 140737488355328, &offset) ||
        !bmp388_add_i64_ok(offset, partial4, &offset) ||
        !bmp388_add_i64_ok(offset, partial5, &offset) ||
        !bmp388_add_i64_ok(offset, partial6, &offset)) {
        return 0;
    }

    if (!bmp388_mul_i64_ok((int64_t)bmp388_cal.p4, partial3, &partial2)) {
        return 0;
    }
    partial2 /= 32;
    if (!bmp388_mul_i64_ok((int64_t)bmp388_cal.p3, partial1, &partial4) ||
        !bmp388_mul_i64_ok(partial4, 4, &partial4) ||
        !bmp388_mul_i64_ok((int64_t)bmp388_cal.p2 - 16384, t, &partial5) ||
        !bmp388_mul_i64_ok(partial5, 2097152, &partial5) ||
        !bmp388_mul_i64_ok((int64_t)bmp388_cal.p1 - 16384, 70368744177664,
                           &sensitivity) ||
        !bmp388_add_i64_ok(sensitivity, partial2, &sensitivity) ||
        !bmp388_add_i64_ok(sensitivity, partial4, &sensitivity) ||
        !bmp388_add_i64_ok(sensitivity, partial5, &sensitivity)) {
        return 0;
    }

    if (!bmp388_mul_i64_ok(sensitivity / 16777216, (int64_t)raw, &partial1) ||
        !bmp388_mul_i64_ok((int64_t)bmp388_cal.p10, t, &partial2) ||
        !bmp388_add_i64_ok(partial2, 65536 * (int64_t)bmp388_cal.p9,
                           &partial3) ||
        !bmp388_mul_i64_ok(partial3, (int64_t)raw, &partial4)) {
        return 0;
    }
    partial4 /= 8192;

    if (!bmp388_mul_i64_ok(partial4, (int64_t)raw, &partial5)) {
        return 0;
    }
    partial5 /= 512;
    partial6 = (int64_t)raw * (int64_t)raw;
    partial2 = ((int64_t)bmp388_cal.p11 * partial6) / 65536;
    partial3 = (partial2 * (int64_t)raw) / 128;

    if (!bmp388_add_i64_ok(offset / 4, partial1, &term) ||
        !bmp388_add_i64_ok(term, partial5, &term) ||
        !bmp388_add_i64_ok(term, partial3, &partial4)) {
        return 0;
    }

    /*
     * Reject non-positive values and values that would wrap uint64_t when
     * multiplied by 25 (INT64_MAX exceeds UINT64_MAX / 25).
     */
    if (partial4 <= 0 || (uint64_t)partial4 > UINT64_MAX / 25u) {
        return 0;
    }
    return (int64_t)(((uint64_t)partial4 * 25u) / 1099511627776u);
}

static int bmp388_trigger(const ak_bus_t *bus)
{
    return ak_bus_write(bus, BMP388_REG_PWR_CTRL, BMP388_PWR_CTRL) == 0 ? 0
                                                                       : -1;
}

static int bmp388_init(const ak_bus_t *bus, ak_printf_fn out)
{
    uint8_t chip_id = 0;
    bmp388_calib_t cal;

    /* The soft reset first, so a part that was mid-conversion when the flight
     * controller reset starts from a known state. */
    if (ak_bus_write(bus, BMP388_REG_CMD, BMP388_CMD_RESET) != 0) {
        return -1;
    }
    ak_bus_delay_ms(bus, 10);

    if (ak_bus_read(bus, BMP388_REG_CHIP_ID, &chip_id, 1) != 0 ||
        (chip_id != BMP388_WHOAMI_388 && chip_id != BMP388_WHOAMI_390)) {
        return -1;
    }

    if (bmp388_read_calibration(bus, &cal) != 0) {
        return -1;
    }
    if (ak_bus_write(bus, BMP388_REG_CONFIG, BMP388_CONFIG) != 0) {
        return -1;
    }
    if (ak_bus_write(bus, BMP388_REG_ODR, 0x00u) != 0) {
        return -1;
    }
    if (ak_bus_write(bus, BMP388_REG_OSR, BMP388_OSR) != 0) {
        return -1;
    }
    if (bmp388_trigger(bus) != 0) {
        return -1;
    }

    bmp388_cal = cal;
    if (out != 0) {
        out("baro:      configured for 8x pressure, 1x temperature, forced mode\n");
    }
    return 0;
}

static int bmp388_read(const ak_bus_t *bus, ak_baro_sample_t *sample)
{
    uint8_t status = 0;
    uint8_t raw[6];
    int64_t t_lin = 0;

    if (bus == 0 || sample == 0) {
        return -1;
    }
    sample->valid = 0;

    if (ak_bus_read(bus, BMP388_REG_STATUS, &status, 1) != 0) {
        return -1;
    }
    if ((status & (BMP388_STATUS_PRESS | BMP388_STATUS_TEMP)) !=
        (BMP388_STATUS_PRESS | BMP388_STATUS_TEMP)) {
        /* Still converting. Not an error and not a sample: a part asked while
         * it is measuring would hand back the frame before this one. */
        return 0;
    }

    if (ak_bus_read(bus, BMP388_REG_DATA, raw, sizeof raw) != 0) {
        return -1;
    }

    /* Three bytes each, least significant first, in the order the part writes
     * them: pressure at 0x04, temperature at 0x07. */
    uint32_t adc_p = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8) |
                     ((uint32_t)raw[2] << 16);
    uint32_t adc_t = (uint32_t)raw[3] | ((uint32_t)raw[4] << 8) |
                     ((uint32_t)raw[5] << 16);

    int64_t temperature_hundredths = bmp388_compensate_temperature(adc_t, &t_lin);
    int64_t pressure_hundredths = bmp388_compensate_pressure(adc_p, t_lin);

    if (pressure_hundredths < BMP388_MIN_HUNDREDTHS ||
        pressure_hundredths > BMP388_MAX_HUNDREDTHS) {
        /* Re-trigger so forced mode does not stay asleep after one bad frame. */
        (void)bmp388_trigger(bus);
        return -1;
    }

    float pressure_pa = (float)pressure_hundredths / 100.0f;
    float temperature_c = (float)temperature_hundredths / 100.0f;

    if (!(pressure_pa > 0.0f && pressure_pa <= FLT_MAX) ||
        !(temperature_c >= -FLT_MAX && temperature_c <= FLT_MAX)) {
        (void)bmp388_trigger(bus);
        return -1;
    }

    /* And start the next one, so the part measures while the aircraft does
     * something else rather than while this driver waits. */
    if (bmp388_trigger(bus) != 0) {
        return -1;
    }

    sample->pressure_pa = pressure_pa;
    sample->temperature_c = temperature_c;
    sample->valid = 1;
    return 1;
}

const ak_baro_driver_t ak_baro_bmp388 = {
    "bmp388", BMP388_REG_CHIP_ID, BMP388_WHOAMI_388, bmp388_init, bmp388_read,
};

/* The BMP390 is the same part with a different chip id - the register map, the
 * trimming data and the arithmetic are identical, and the datasheet is the
 * same document. */
const ak_baro_driver_t ak_baro_bmp390 = {
    "bmp390", BMP388_REG_CHIP_ID, BMP388_WHOAMI_390, bmp388_init, bmp388_read,
};
