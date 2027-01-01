/*
 * The BNO055, over a simulated bus.
 *
 * The part is modelled the way the datasheet describes it rather than as a
 * page of memory, because the three things this driver can get wrong are all
 * behaviours and not values:
 *
 *   - **It does not answer while it boots.** For a while after a reset the part
 *     does not acknowledge its address at all, so every read fails. A driver
 *     that treats the first failed read as an error never configures a part
 *     that is merely slow; one that sleeps a fixed time and then trusts the
 *     part configures one that never came back. The model fails a set number
 *     of reads after the reset write and the driver has to poll through them.
 *   - **It has two register pages.** The sensor configuration lives on page 1
 *     and everything else on page 0, at overlapping numbers. A write to 0x08
 *     on page 0 is a write to the accelerometer's data register, which the
 *     part ignores; the model keeps the pages apart so that a driver which
 *     forgets to switch pages leaves page 1 unconfigured and the test sees it.
 *   - **It reports the mode it is actually in, and OPR_MODE is not that
 *     report.** A part that echoed every write and is still in CONFIG streams
 *     zeros - a plausible reading for a level aircraft on a bench. The model
 *     can echo a mode write without acting on it, so OPR_MODE reads back the
 *     new mode while SYS_STATUS still says CONFIG; the driver has to believe
 *     SYS_STATUS, and the open has to fail when the two disagree.
 *
 * The sample values pin the scaling: one LSB of each unit (1 mg, 1/900 rad/s),
 * a negative value where a missing sign extension shows, and a gyro reading at
 * a known rate.
 */

#include <stdio.h>
#include <string.h>

#include "ak_imu.h"
#include "ak_imu_bno055.h"
#include "tests.h"

typedef struct {
    uint8_t  page0[128];
    uint8_t  page1[128];
    uint8_t  page;
    unsigned boot_failures;    /* reads still to fail after a reset */
    unsigned boot_failures_on_reset;
    unsigned resets;
    unsigned reads_failed;     /* reads the part refused during boot */
    unsigned waited_after_reset;
    int      pending_reset;
    /* The mode write lands in OPR_MODE and the part stays in CONFIG: the
     * register echoes, SYS_STATUS does not follow. See fake_write. */
    int      stay_in_config;
    int      fail_all;
} fake_bno_t;

static fake_bno_t fake;

static uint8_t *reg_of(fake_bno_t *part, uint8_t reg)
{
    /* PAGE_ID is on both pages, at the same number. */
    if (reg == 0x07u) {
        return &part->page;
    }
    return part->page == 1u ? &part->page1[reg & 0x7Fu]
                            : &part->page0[reg & 0x7Fu];
}

static int fake_read(void *ctx, uint8_t reg, uint8_t *buf, unsigned len)
{
    fake_bno_t *part = ctx;
    if (part->fail_all) {
        return -1;
    }
    if (part->boot_failures > 0u) {
        part->boot_failures--;
        part->reads_failed++;
        return -1;
    }
    for (unsigned i = 0; i < len; i++) {
        buf[i] = *reg_of(part, (uint8_t)(reg + i));
    }
    return 0;
}

static int fake_write(void *ctx, uint8_t reg, uint8_t value)
{
    fake_bno_t *part = ctx;
    if (part->fail_all || part->boot_failures > 0u) {
        return -1;
    }
    if (part->page == 0u && reg == 0x3Fu && (value & 0x20u) != 0u) {
        /* SYS_TRIGGER's reset bit: a full boot. Back to CONFIG on page 0, and
         * the part goes quiet for a while. */
        part->resets++;
        part->page = 0u;
        part->page0[0x3D] = 0x00u;
        part->page0[0x3B] = 0x80u; /* a non-reset unit selection is cleared */
        memset(part->page1, 0, sizeof part->page1);
        part->pending_reset = 1;
        return 0;
    }
    *reg_of(part, reg) = value;
    if (part->page == 0u && reg == 0x3Du && !part->stay_in_config) {
        /* SYS_STATUS follows the mode: 6 is "running without fusion". */
        part->page0[0x39] = value == AK_BNO055_MODE_AMG ? 0x06u : 0x00u;
    }
    return 0;
}

static void fake_delay(void *ctx, unsigned ms)
{
    fake_bno_t *part = ctx;
    if (part->pending_reset) {
        part->pending_reset = 0;
        part->waited_after_reset = ms;
        part->boot_failures = part->boot_failures_on_reset;
    }
}

static const ak_bus_t bus = {
    .read = fake_read,
    .write = fake_write,
    .write_burst = 0,
    .delay_ms = fake_delay,
    .ctx = &fake,
};

static void fake_reset(void)
{
    memset(&fake, 0, sizeof fake);
    fake.page0[0x00] = 0xA0u; /* CHIP_ID */
    fake.page0[0x36] = 0x0Fu; /* every block of the self test passed */
    /* Left over from whatever spoke to the part last: page 1 selected, a fusion
     * mode, and units that are not this driver's. The reset has to undo all
     * three, and the page select has to come first or the reset write lands on
     * page 1. */
    fake.page = 1u;
    fake.page0[0x3D] = 0x0Cu;
    fake.page0[0x3B] = 0x80u;
}

static void put16(uint8_t *at, int16_t v)
{
    at[0] = (uint8_t)((uint16_t)v & 0xFFu);
    at[1] = (uint8_t)((uint16_t)v >> 8);
}

static int near(float a, float b, float tol)
{
    float d = a - b;
    return d < tol && d > -tol;
}

void test_bno055(void)
{
    ak_imu_t imu;

    /* --- detection ------------------------------------------------------- */

    fake_reset();
    fake.page = 0u;
    const ak_imu_driver_t *found = ak_imu_detect(&bus, 0);
    expect("a bno055 is detected by its chip id",
           found != 0 && strcmp(found->name, "bno055") == 0);

    /* A BNO055 whose magnetometer x high byte happens to read 0x6C - the
     * LSM6DSO's who-am-i value at the LSM6DSO's who-am-i register - must still
     * be detected as itself, which is what the probe order is for. */
    fake_reset();
    fake.page = 0u;
    fake.page0[0x0F] = 0x6Cu;
    found = ak_imu_detect(&bus, 0);
    expect("and is not mistaken for an lsm6dso by its magnetometer's 0x6C",
           found != 0 && strcmp(found->name, "bno055") == 0);

    /* --- the configuration ----------------------------------------------- */

    fake_reset();
    fake.boot_failures_on_reset = 30u; /* ~300 ms of not answering */
    /* Detection reads page 0's chip id; the part was left on page 1 above, so
     * detection is given a page-0 part and the driver's init is what has to
     * cope with page 1. */
    fake.page = 0u;
    found = ak_imu_detect(&bus, 0);
    fake.page = 1u;
    expect("the part left on page 1 by someone else still opens",
           found != 0 && found->init(&bus, 0) == 0);
    expect("it was reset once", fake.resets == 1u);
    expect("and the wait after the reset is the datasheet's boot time",
           fake.waited_after_reset >= 650u);
    expect("and the driver polled through the reads a booting part refuses",
           fake.reads_failed == 30u);
    expect("page 1: accelerometer at 16 g with a 250 Hz bandwidth",
           fake.page1[0x08] == 0x17u);
    expect("page 1: gyro at 2000 dps with a 523 Hz bandwidth, normal power",
           fake.page1[0x0A] == 0x00u && fake.page1[0x0B] == 0x00u);
    expect("units are mg and rad/s", fake.page0[0x3B] == 0x03u);
    expect("the part is left in AMG (raw, no fusion) on page 0",
           fake.page0[0x3D] == AK_BNO055_MODE_AMG && fake.page == 0u);

    /* --- a part that does not come back from its reset ------------------- */

    fake_reset();
    fake.page = 0u;
    fake.boot_failures_on_reset = 100000u;
    expect("a part that never answers after its reset is refused, in bounded "
           "time", found->init(&bus, 0) != 0);

    /* --- a part that stays in CONFIG ------------------------------------- */

    /* The fitted part's failure, and the reason this fixture echoes rather than
     * swallows the write: OPR_MODE reads back whatever was last written to it,
     * immediately, whether or not the part acted on it. A read-back of that
     * register is therefore not evidence the mode took - which is what the
     * driver believed, and why a part streaming zeros was reported as healthy.
     * A fixture that dropped the write instead would be caught by the read-back
     * alone and would pass the driver that never waited on SYS_STATUS. */
    fake_reset();
    fake.page = 0u;
    fake.stay_in_config = 1;
    expect("a part that echoes the mode write and stays in CONFIG is refused",
           found->init(&bus, 0) != 0);

    /* --- a part that reports a system error ------------------------------ */

    fake_reset();
    fake.page = 0u;
    expect("a good part opens through the table", ak_imu_open(&imu, &bus, 0) == 0);
    fake.page0[0x39] = 0x01u;
    fake.page0[0x3A] = 0x03u;
    uint8_t status = 0, error = 0, mode = 0;
    expect("status and error read back raw",
           ak_bno055_read_status(&bus, &status, &error) == 0 &&
               status == 0x01u && error == 0x03u);
    expect("and the mode reads as AMG",
           ak_bno055_read_mode(&bus, &mode) == 0 && mode == AK_BNO055_MODE_AMG);

    /* --- a sample -------------------------------------------------------- */

    fake_reset();
    fake.page = 0u;
    expect("the part opens", ak_imu_open(&imu, &bus, 0) == 0);
    put16(&fake.page0[0x08], 1);     /* accel x: 1 mg */
    put16(&fake.page0[0x0A], -1000); /* accel y: -1 g */
    put16(&fake.page0[0x0C], 1000);  /* accel z: +1 g, level */
    put16(&fake.page0[0x0E], 0x6C6C); /* magnetometer: never read as gyro */
    put16(&fake.page0[0x14], 900);   /* gyro x: 1 rad/s */
    put16(&fake.page0[0x16], -1);    /* gyro y: one LSB, negative */
    put16(&fake.page0[0x18], 0);     /* gyro z */
    ak_imu_sample_t sample;
    memset(&sample, 0, sizeof sample);
    expect("a sample reads", ak_imu_read(&imu, &sample) == 0 && sample.valid);
    /* mg to g, and flipped to the gravity direction (ak_imu.h). */
    expect("accel is in g, from mg",
           near(sample.accel[0], -0.001f, 1e-6f) &&
               near(sample.accel[1], 1.0f, 1e-6f) &&
               near(sample.accel[2], -1.0f, 1e-6f));
    expect("gyro is in rad/s at 900 LSB per rad/s, signed",
           near(sample.gyro[0], 1.0f, 1e-6f) &&
               near(sample.gyro[1], -1.0f / 900.0f, 1e-7f) &&
               near(sample.gyro[2], 0.0f, 1e-9f));

    fake.fail_all = 1;
    expect("a read the bus refuses is not a sample",
           ak_imu_read(&imu, &sample) != 0 && !sample.valid &&
               imu.errors == 1u);
    fake.fail_all = 0;

    /* --- calibration and self test --------------------------------------- */

    ak_bno055_calib_t calib;
    fake.page0[0x35] = 0xE4u; /* sys 3, gyro 2, accel 1, mag 0 */
    expect("calibration status splits into its four fields",
           ak_bno055_read_calib(&bus, &calib) == 0 && calib.sys == 3u &&
               calib.gyro == 2u && calib.accel == 1u && calib.mag == 0u);
    ak_bno055_selftest_t st;
    fake.page0[0x36] = 0x0Bu; /* accel, mag and mcu passed; gyro failed */
    expect("the self test splits into its four blocks",
           ak_bno055_read_selftest(&bus, &st) == 0 && st.accel == 1u &&
               st.mag == 1u && st.gyro == 0u && st.mcu == 1u);

    /* --- the interrupt hook ---------------------------------------------- */

    expect("turning the data-ready line off is already true",
           imu.driver->configure_drdy(&bus, 0) == 0);
    expect("and asking for a data-ready line the part does not have is refused",
           imu.driver->configure_drdy(&bus, 1) != 0);
    expect("the part cannot be re-rated, and says so with a null hook",
           imu.driver->set_rate == 0);

    /* --- a dead bus ------------------------------------------------------ */

    fake_reset();
    fake.fail_all = 1;
    expect("nothing on the bus opens nothing", ak_imu_open(&imu, &bus, 0) != 0);
    expect("and the helpers say the bus refused",
           ak_bno055_read_calib(&bus, &calib) != 0 &&
               ak_bno055_read_selftest(&bus, &st) != 0 &&
               ak_bno055_read_status(&bus, &status, &error) != 0 &&
               ak_bno055_read_mode(&bus, &mode) != 0);
}
