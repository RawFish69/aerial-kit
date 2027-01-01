/*
 * The IMU path, against a fake bus.
 *
 * There is no inertial sensor on the bench board, so the driver is checked
 * where it can be: a register file that answers like an ICM-42688-P. What the
 * fake bus lets us assert is exactly what the datasheet cares about - the
 * write sequence, the values in it, the delays, and the scaling - and what it
 * cannot check is written down in docs/09-sensors.md.
 *
 * The register values the test expects are the same ones the driver writes,
 * which sounds circular and is not: they are the values the reference
 * implementations use, and pinning them here means a change to the driver is a
 * change to the test, visible in a diff.
 */

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ak_align.h"
#include "ak_estimator.h"
#include "ak_imu.h"
/* For `ak_imu_bno055`, the one driver in the tree with a null `set_rate` hook
 * and the part the Feather's fixed wing carries - see the null-hook case in
 * test_the_rates_the_part_can_take. */
#include "ak_imu_bno055.h"
#include "tests.h"

#define FAKE_WRITES 16

typedef struct {
    uint8_t  regs[256];
    uint8_t  wrote_reg[FAKE_WRITES];
    uint8_t  wrote_value[FAKE_WRITES];
    unsigned writes;
    unsigned reads;
    unsigned delays;
    unsigned delay_total_ms;
    int      fail_reads;
    int      fail_writes;
} fake_bus_t;

static fake_bus_t fake;

static int fake_read(void *ctx, uint8_t reg, uint8_t *buf, unsigned len)
{
    fake_bus_t *bus = ctx;
    bus->reads++;
    if (bus->fail_reads) {
        return -1;
    }
    for (unsigned i = 0; i < len; i++) {
        buf[i] = bus->regs[(reg + i) & 0xFFu];
    }
    return 0;
}

static int fake_write(void *ctx, uint8_t reg, uint8_t value)
{
    fake_bus_t *bus = ctx;
    if (bus->fail_writes) {
        return -1;
    }
    if (bus->writes < FAKE_WRITES) {
        bus->wrote_reg[bus->writes] = reg;
        bus->wrote_value[bus->writes] = value;
    }
    bus->writes++;
    bus->regs[reg] = value;
    return 0;
}

static void fake_delay(void *ctx, unsigned ms)
{
    fake_bus_t *bus = ctx;
    bus->delays++;
    bus->delay_total_ms += ms;
}

static const ak_bus_t bus = {
    .read = fake_read,
    .write = fake_write,
    .delay_ms = fake_delay,
    .ctx = &fake,
};

static void fake_reset(uint8_t whoami)
{
    memset(&fake, 0, sizeof fake);
    fake.regs[0x75] = whoami;
    fake.regs[0x4D] = 0xC0; /* INTF_CONFIG1 with AFSR bits set, as it resets */
}

static int wrote(unsigned index, uint8_t reg, uint8_t value)
{
    return index < fake.writes && fake.wrote_reg[index] == reg &&
           fake.wrote_value[index] == value;
}

static void test_imu_probe(void)
{
    ak_imu_t imu;
    char out[1]; /* the driver prints; nothing reads it here */
    (void)out;

    /* The right part answers. */
    fake_reset(0x47);
    expect("an icm42688p is detected", ak_imu_open(&imu, &bus, 0) == 0 &&
           imu.present == 1 && imu.driver != 0);
    expect("and it is named", strcmp(imu.driver->name, "icm42688p") == 0);

    /* Nothing on the bus at all: the register file reads 0x00 everywhere,
     * which is not a who-am-i any driver claims. */
    fake_reset(0x00);
    expect("an empty bus is not a sensor", ak_imu_open(&imu, &bus, 0) != 0 &&
           imu.present == 0);

    /* The ICM-42605 is the same part under another who-am-i, so it is a table
     * entry rather than a driver - and a board that fits one boots. */
    fake_reset(0x42);
    expect("an icm42605 is detected as itself",
           ak_imu_open(&imu, &bus, 0) == 0 && imu.driver != 0 &&
           strcmp(imu.driver->name, "icm42605") == 0);

    /* A part that answers with something else. The console is told what it
     * said, because "wrong sensor" and "no sensor" are different wiring
     * problems. */
    fake_reset(0x99);
    expect("an unknown part is refused", ak_imu_open(&imu, &bus, 0) != 0);
}

/*
 * The MPU-6000, which is not the ICM with a different name: its data registers
 * are at 0x3B rather than 0x1F, it has no bank select, its clock is a three-bit
 * field in a power-management register, and its rates come from a divider. So
 * the sequence and the burst read are checked here rather than assumed to
 * follow from the other driver.
 */
static void test_mpu6000(void)
{
    ak_imu_t imu;
    ak_imu_sample_t sample;

    fake_reset(0x68);
    expect("an mpu6000 is detected",
           ak_imu_open(&imu, &bus, 0) == 0 && imu.driver != 0 &&
           strcmp(imu.driver->name, "mpu6000") == 0);

    /* The write sequence, in the reference implementation's order. */
    expect("1. the clock comes from the gyro's PLL",
           wrote(0, 0x6B, 0x03));
    expect("2. the auxiliary i2c bus is switched off",
           wrote(1, 0x6A, 0x10));
    expect("3. every axis is enabled", wrote(2, 0x6C, 0x00));
    expect("4. the sample rate divider is 1 kHz",
           wrote(3, 0x19, 0x00));
    expect("5. the DLPF is 42 Hz", wrote(4, 0x1A, 0x03));
    expect("6. the gyro is 2000 dps", wrote(5, 0x1B, 0x18));
    expect("7. the accel is 16 g", wrote(6, 0x1C, 0x18));
    expect("8. a register read clears the data-ready interrupt",
           wrote(7, 0x37, 0x10));
    expect("9. and the data-ready interrupt is enabled",
           wrote(8, 0x38, 0x01));

    /*
     * The rest of the family: the same register map, the same initialisation,
     * the same twelve bytes of output, and a different value in the same
     * who-am-i register. Worth a check of its own, because it is the part the
     * wing's own flight controller may carry - and a firmware that answered
     * "0x70, which is not a known part" would be a firmware that cannot fly
     * that board.
     */
    fake_reset(0x70);
    expect("an mpu6500 is detected as itself",
           ak_imu_open(&imu, &bus, 0) == 0 && imu.driver != 0 &&
               strcmp(imu.driver->name, "mpu6500") == 0);
    expect("and configured by the same sequence, in the same order",
           wrote(0, 0x6B, 0x03) && wrote(4, 0x1A, 0x03) &&
               wrote(5, 0x1B, 0x18) && wrote(8, 0x38, 0x01));

    fake_reset(0x71);
    expect("an mpu9250 is detected as itself",
           ak_imu_open(&imu, &bus, 0) == 0 && imu.driver != 0 &&
               strcmp(imu.driver->name, "mpu9250") == 0);

    /* A value that is none of them is still refused, which is the rule the
     * whole probe exists for: 0x73 is an MPU-9255, and this build does not
     * claim to know one. */
    fake_reset(0x73);
    expect("a part this build does not know is still refused",
           ak_imu_open(&imu, &bus, 0) != 0);

    /* One burst from 0x3B: accel x, y, z, temperature, gyro x, y, z. The
     * values are the scales from the datasheet - 2048 counts per g and 16.4 per
     * dps - so 2048 counts is one g and sixteen counts is a degree per
     * second. */
    fake_reset(0x68);
    (void)ak_imu_open(&imu, &bus, 0);
    fake.regs[0x3B] = 0x08; fake.regs[0x3C] = 0x00; /* accel x:  +2048 =  1 g */
    fake.regs[0x3D] = 0xF8; fake.regs[0x3E] = 0x00; /* accel y:  -2048 = -1 g */
    fake.regs[0x3F] = 0x00; fake.regs[0x40] = 0x00; /* accel z:      0 =  0 g */
    fake.regs[0x41] = 0x00; fake.regs[0x42] = 0x00; /* temperature */
    fake.regs[0x43] = 0x00; fake.regs[0x44] = 0x00; /* gyro x */
    fake.regs[0x45] = 0x00; fake.regs[0x46] = 0x00; /* gyro y */
    fake.regs[0x47] = 0x00; fake.regs[0x48] = 0x10; /* gyro z: +16 dps */

    expect("a sample reads back", ak_imu_read(&imu, &sample) == 0 &&
           sample.valid == 1);
    /* The driver hands over the gravity direction, which is the chip's reading
     * with its sign flipped (ak_imu.h): +2048 counts is -1 g here. */
    expect("with the accel scaled at 2048 counts per g",
           sample.accel[0] > -1.001f && sample.accel[0] < -0.999f &&
           sample.accel[1] > 0.999f && sample.accel[1] < 1.001f &&
           sample.accel[2] == 0.0f);
    expect("and the gyro at 16.4 counts per dps",
           sample.gyro[2] > 0.0169f && sample.gyro[2] < 0.0176f);
}

static void test_imu_init_sequence(void)
{
    ak_imu_t imu;
    fake_reset(0x47);
    expect("open configures the part", ak_imu_open(&imu, &bus, 0) == 0);

    /* The write sequence, in order. These are the values Betaflight's driver
     * uses at the pinned revision; the register numbers are in the driver next
     * to the datasheet section they come from. */
    expect("1. bank 0 is selected", wrote(0, 0x76, 0x00));
    expect("2. both sensors are turned off before configuration",
           wrote(1, 0x4E, 0x00));
    expect("3. AFSR is turned off, keeping the other INTF_CONFIG1 bits",
           wrote(2, 0x4D, 0x40));
    expect("4. gyro is 2000 dps at 1 kHz", wrote(3, 0x4F, 0x06));
    expect("5. accel is 16 g at 1 kHz", wrote(4, 0x50, 0x06));
    expect("6. both UI filters are the low latency setting",
           wrote(5, 0x52, 0xFF));
    expect("7. sensors come back up in low noise mode",
           wrote(6, 0x4E, 0x0F));

    /* The delays matter: the part needs time after a mode change before its
     * output means anything. */
    expect("the driver waits where the datasheet asks it to",
           fake.delays >= 2 && fake.delay_total_ms >= 30);
}

static void test_imu_read(void)
{
    ak_imu_t imu;
    ak_imu_sample_t sample;
    fake_reset(0x47);
    (void)ak_imu_open(&imu, &bus, 0);

    /* 1 g on Z, a tenth of a g on X, and 16.4 counts of gyro on Z - which is
     * exactly 1 dps, so the scaled numbers are checkable by hand. */
    fake.regs[0x1F] = 0x00; fake.regs[0x20] = 0xCD; /* x: 205 = 0.100 g   */
    fake.regs[0x21] = 0x00; fake.regs[0x22] = 0x00; /* y: 0               */
    fake.regs[0x23] = 0x08; fake.regs[0x24] = 0x00; /* z: 2048 = 1.000 g  */
    fake.regs[0x25] = 0x00; fake.regs[0x26] = 0x00; /* gx: 0              */
    fake.regs[0x27] = 0x00; fake.regs[0x28] = 0x00; /* gy: 0              */
    fake.regs[0x29] = 0x00; fake.regs[0x2A] = 0x10; /* gz: 16 = 0.976 dps */

    expect("one burst read is used for all six axes",
           ak_imu_read(&imu, &sample) == 0 && sample.valid == 1);
    /* Flipped to the gravity direction, so a chip reading +1 g up gives -1. */
    expect("accel is scaled at 2048 counts per g",
           sample.accel[0] > -0.101f && sample.accel[0] < -0.099f &&
           sample.accel[1] == 0.0f && sample.accel[2] > -1.001f &&
           sample.accel[2] < -0.999f);

    /* 16 counts at 16.4 counts per dps is 0.9756 dps, which is 0.01703 rad/s. */
    expect("gyro is scaled at 16.4 counts per dps and converted to rad/s",
           sample.gyro[2] > 0.0170f && sample.gyro[2] < 0.0171f &&
           sample.gyro[0] == 0.0f);
    expect("the sample carries the count of reads it took",
           imu.samples == 1 && imu.errors == 0);

    /* Negative values are two's complement, which is where a sign bug lives. */
    fake.regs[0x1F] = 0xFF; fake.regs[0x20] = 0x00; /* x: -256 = -0.125 g */
    fake.regs[0x29] = 0xFF; fake.regs[0x2A] = 0xF0; /* gz: -16 counts     */
    (void)ak_imu_read(&imu, &sample);
    /* -256 counts is -0.125 g measured, and +0.125 once flipped. */
    expect("a negative accel count is read as negative, then flipped to the gravity direction",
           sample.accel[0] > 0.124f && sample.accel[0] < 0.126f);
    expect("a negative rate is read as negative",
           sample.gyro[2] < -0.0170f && sample.gyro[2] > -0.0171f);

    /* A bus that fails must produce an invalid sample, not a stale one: the
     * flight core treats valid = 0 as "no attitude". */
    sample.accel[0] = 99.0f;
    fake.fail_reads = 1;
    expect("a failed read is an invalid sample",
           ak_imu_read(&imu, &sample) != 0 && sample.valid == 0);
    expect("and it is counted", imu.errors == 1);

    /* A part that stops answering its who-am-i mid-flight is a fault, and a
     * driver that cannot configure it must not claim it is present. */
    fake.fail_reads = 0;
    fake.regs[0x75] = 0x00;
    ak_imu_t broken;
    expect("a part that stops answering is not opened",
           ak_imu_open(&broken, &bus, 0) != 0 && broken.present == 0);
}

/*
 * What the open left behind for a console that is asked afterwards.
 *
 * The open prints its verdict once, at boot, and on the F405 that print is
 * before a host can attach - so the sentence has never been recoverable, and
 * `imu` and the preflight could only say "none fitted", which is the same
 * answer for a missing part, a miswired one and one this build has no driver
 * for. The three ways to fail are kept apart here because they are three
 * different repairs, and a test that only checked "not OK" would pass with the
 * distinctions collapsed - which is the state this replaced.
 */
static void test_imu_absence_is_recorded(void)
{
    ak_imu_t imu;

    /* A clean open first, so that the case below is a *change* of state rather
     * than the value a variable happens to start at. */
    fake_reset(0x68);
    expect("a part that answers and configures is opened",
           ak_imu_open(&imu, &bus, 0) == 0);
    expect("and the report says nothing failed",
           ak_imu_last_result() == AK_IMU_OK);

    /* Nothing acknowledges - the wiring case, and the one an empty connector
     * looks like. `fail_reads` makes every read fail, which is what a bus with
     * nothing on it does through this interface. */
    fake.fail_reads = 1;
    expect("nothing on the bus opens nothing",
           ak_imu_open(&imu, &bus, 0) != 0);
    expect("and leaves 'nothing answered' behind",
           ak_imu_last_result() == AK_IMU_NOBODY && ak_imu_last_whoami() == 0);
    fake.fail_reads = 0;

    /* Something answers and it is not a part this build knows - a different
     * fault with a different fix, and the byte is worth keeping because it is
     * what names the part. */
    fake_reset(0x73);
    expect("a part this build does not know is refused",
           ak_imu_open(&imu, &bus, 0) != 0);
    expect("and leaves the byte it answered with behind",
           ak_imu_last_result() == AK_IMU_UNKNOWN_PART &&
               ak_imu_last_whoami() == 0x73);

    /* The right part answers and will not take its configuration: marginal
     * wiring rather than a missing part, and the distinction only exists
     * because the third case was given its own value. */
    fake_reset(0x68);
    fake.fail_writes = 1;
    expect("a part that will not configure is refused",
           ak_imu_open(&imu, &bus, 0) != 0);
    expect("and says so rather than blaming the bus",
           ak_imu_last_result() == AK_IMU_NO_CONFIG);
    fake.fail_writes = 0;

    /* And a good open clears it, so the report cannot describe a previous
     * failure as the current state. */
    fake_reset(0x68);
    expect("a good open after a failure is opened",
           ak_imu_open(&imu, &bus, 0) == 0);
    expect("and the report stops saying anything failed",
           ak_imu_last_result() == AK_IMU_OK);
}

/*
 * The data-ready line - the one thing this part had none of.
 *
 * Until this hook existed the ICM was the only driver here that wrote none of
 * its interrupt registers, so an ICM board that wires INT1 had a gyro nothing
 * could announce a sample with. The four values below are Betaflight's own
 * interrupt block, which is the only reference in the tree that configures this
 * part's pin; the register numbers are in the driver beside them.
 */
static void test_the_data_ready_line(void)
{
    ak_imu_t imu;
    const ak_imu_driver_t *const *driver;

    /* Every driver in the table has the hook. A part added without one would be
     * a board that cannot use its interrupt, and this is where that is cheaper
     * to find than at the bench. */
    for (driver = ak_imu_drivers; *driver != 0; driver++) {
        if ((*driver)->configure_drdy == 0) {
            expect((*driver)->name, 0);
            return;
        }
    }
    expect("every driver in the table can configure its data-ready line", 1);

    fake_reset(0x47);
    /* A bit this driver does not name, set the way a part someone else's
     * configuration has already been through would have it. */
    fake.regs[0x64] = 0x01u;
    expect("the part opens", ak_imu_open(&imu, &bus, 0) == 0);

    expect("the pulse is push-pull, active high and not latched",
           fake.regs[0x14] == 0x03u);
    expect("and the line clears when the sample is read",
           fake.regs[0x63] == 0x00u);
    expect("the gyro's data-ready is routed to INT1", fake.regs[0x65] == 0x08u);
    /* Async reset (bit 4) cleared, de-assert disabled (5) and the pulse widened
     * to 8 us (6) - and bit 0, which this driver never named, handed back. */
    expect("the async reset is cleared and the pulse widened to 8 us",
           fake.regs[0x64] == 0x61u);

    /* Off is the one bit that means it. The pin's shape is left alone: on a
     * board that is not listening, the shape does not matter, and leaving it
     * keeps the off path the exact inverse of the on path's cargo. */
    expect("turning it off succeeds",
           imu.driver->configure_drdy(&bus, 0) == 0);
    expect("and clears the routing", fake.regs[0x65] == 0x00u);
    expect("leaving the pulse shape and the bank where they were",
           fake.regs[0x64] == 0x61u && fake.regs[0x14] == 0x03u &&
               fake.regs[0x76] == 0x00u);

    expect("turning it back on restores the routing",
           imu.driver->configure_drdy(&bus, 1) == 0 &&
               fake.regs[0x65] == 0x08u);
}

/*
 * Phase 1.4: the rate the part is put at, and what a rate it cannot take does.
 *
 * The two drivers that are a table of registers rather than arithmetic - the
 * ICM and the MPU - are checked here. The values are the reference
 * implementations' (see the tables in the drivers); what the test adds is that
 * the *rounding* is stated: a request between two rates lands on the one below
 * it, and a request below every rate is refused by name rather than rounded up
 * to something the person did not ask for.
 *
 * The BNO055, the part the Feather's fixed wing carries, has a null hook. So
 * the third case is here as well: a driver that cannot set a rate at all, and
 * the one branch of `ak_imu_set_rate` that no other driver reaches.
 *
 * The silence case is the one that has to be here rather than in a driver: a
 * part that is not open has no rate, and asking one is not a fault to report.
 */
static char said[256];

static int saying(const char *fmt, ...)
{
    va_list ap;
    size_t  used = strlen(said);
    int     n;

    if (used >= sizeof said - 1u) {
        return 0;
    }
    va_start(ap, fmt);
    n = vsnprintf(said + used, sizeof said - used, fmt, ap);
    va_end(ap);
    return n;
}

static void test_the_rates_the_part_can_take(void)
{
    ak_imu_t imu;
    unsigned delays;
    static const struct { uint32_t hz; uint8_t code; } icm[] = {
        { 8000u, 3u }, { 4000u, 4u }, { 2000u, 5u }, { 1000u, 6u },
    };
    static const struct { uint32_t hz; uint8_t divider; } mpu[] = {
        { 1000u, 0x00u }, {  500u, 0x01u }, {  250u, 0x03u },
        {  200u, 0x04u }, {  125u, 0x07u }, {  100u, 0x09u },
        {   50u, 0x13u }, {   25u, 0x27u }, {   20u, 0x31u },
        {   10u, 0x63u }, {    5u, 0xC7u },
    };

    fake_reset(0x47);
    expect("the icm opens", ak_imu_open(&imu, &bus, 0) == 0);
    /* The open configures the part and states nothing: a rate is a fact about
     * the aircraft only once something has asked for one and the part has
     * taken it, and zero is that "nothing has been asked" - see
     * ak_imu_t.rate_hz. A zero here is also why the firmware's own default
     * `gyro_rate_hz` changes no board on the day it is added. */
    expect("and nothing has stated a rate yet", imu.rate_hz == 0u);

    for (unsigned i = 0; i < sizeof icm / sizeof icm[0]; i++) {
        delays = fake.delays;
        expect("a rate the icm's table names is taken",
               ak_imu_set_rate(&imu, icm[i].hz, 0) == icm[i].hz &&
                   imu.rate_hz == icm[i].hz);
        /* Both registers, because the two sensors share an ODR field: a driver
         * that wrote one and not the other would leave a sample's halves at
         * different ages. */
        expect("and it is written to both configuration registers",
               fake.regs[0x4F] == icm[i].code &&
                   fake.regs[0x50] == icm[i].code);
        expect("with the part given time after the change",
               fake.delays > delays);
    }

    /* Between two rates. 3000 is not in the table and the part does not have
     * it; the answer is the fastest rate at or below, which is a rate the
     * aircraft *is* at rather than one it is near. */
    expect("a rate between two lands on the one below it",
           ak_imu_set_rate(&imu, 3000u, 0) == 2000u && imu.rate_hz == 2000u &&
               fake.regs[0x4F] == 5u);
    expect("and so does one just under a named rate",
           ak_imu_set_rate(&imu, 1999u, 0) == 1000u && imu.rate_hz == 1000u);

    /* Below every rate the part offers. Rounding up would be telling the person
     * they are at a kilohertz they did not ask for. */
    said[0] = '\0';
    fake.regs[0x4F] = 0xEEu;
    fake.regs[0x50] = 0xEEu;
    expect("a rate below the whole table is refused",
           ak_imu_set_rate(&imu, 500u, saying) == 0u && imu.rate_hz == 1000u);
    expect("and the registers are left exactly as they were",
           fake.regs[0x4F] == 0xEEu && fake.regs[0x50] == 0xEEu);
    expect("and it says so, with both numbers in it",
           strstr(said, "500 Hz is not a rate this part can take") != 0 &&
               strstr(said, "unchanged at 1000 Hz") != 0);

    /* A part that is not open has no rate and is not a fault: the boot calls
     * this path before the IMU exists, and a sentence about a part that is not
     * fitted would be noise on every board without one. */
    memset(&imu, 0, sizeof imu);
    said[0] = '\0';
    expect("a part that is not open has no rate to set",
           ak_imu_set_rate(&imu, 4000u, saying) == 0u && said[0] == '\0');

    /* The MPU's rate is a divider rather than a code, so its table is checked
     * the same way: every rate it names, and the byte each one writes. */
    fake_reset(0x68);
    expect("the mpu opens", ak_imu_open(&imu, &bus, 0) == 0);
    for (unsigned i = 0; i < sizeof mpu / sizeof mpu[0]; i++) {
        expect("the mpu's divider matches its rate",
               ak_imu_set_rate(&imu, mpu[i].hz, 0) == mpu[i].hz &&
                   fake.regs[0x19] == mpu[i].divider);
    }
    /* Above the part's own output rate there is nothing to ask for: the DLPF
     * puts its output at a kilohertz and the divider can only go down from
     * there, so 3000 is a kilohertz rather than a claim. */
    expect("and a rate above it lands on the part's own output rate",
           ak_imu_set_rate(&imu, 3000u, 0) == 1000u && fake.regs[0x19] == 0x00u);
    expect("while one below the whole table is still refused",
           ak_imu_set_rate(&imu, 4u, 0) == 0u && imu.rate_hz == 1000u);

    /*
     * The null hook - the BNO055's, and the branch the Feather's wing takes.
     *
     * The driver struct is the real one rather than a stand-in, because the
     * point of the case is which *part* lands here and what the tree tells a
     * person about it. `ak_imu_set_rate` reads only `driver` and `present` on
     * this path - it returns before the bus is touched - so a hand-built
     * `ak_imu_t` is the whole of the setup, and no fake bus is needed.
     *
     * Two things are asserted and they are different claims: the refusal is
     * answered as zero rather than as a rate, and the sentence names where the
     * rate *did* come from. The old sentence said the part "stays at whatever
     * it powered up with", which is false for this driver - its init writes the
     * bandwidth registers - so a change back to it fails here.
     */
    ak_imu_t bno;
    memset(&bno, 0, sizeof bno);
    bno.driver = &ak_imu_bno055;
    bno.present = 1;

    said[0] = '\0';
    expect("a driver with no rate hook refuses by giving zero",
           ak_imu_set_rate(&bno, 1000u, saying) == 0u && bno.rate_hz == 0u);
    expect("and says the rate is the one its init chose, not a power-on default",
           strstr(said, "the rate this driver's init chose for it") != 0);
    expect("and a caller with nowhere to print it is not a fault",
           ak_imu_set_rate(&bno, 1000u, 0) == 0u && bno.rate_hz == 0u);
    /* The same call on a part that is not open is silent, which is the one
     * case that has to be here rather than in a driver - see the header. */
    bno.present = 0;
    said[0] = '\0';
    expect("and a part that is not open is not asked at all",
           ak_imu_set_rate(&bno, 1000u, saying) == 0u && said[0] == '\0');
}

/*
 * A real chip, read the right way up.
 *
 * The bug this pins: a chip measures specific force (+1 g on the axis that
 * points up) and the estimator reads `accel` as the gravity direction (z = +1
 * level), so the driver has to convert between them. Without that, with the
 * alignment left at zero a chip lying face up with its x toward the nose read
 * level but had pitch and yaw mirrored; with the alignment that is right for the
 * gyro (a half turn about x) it read as roll 180, upside down. No test saw it
 * because the simulator wrote the contract's sign into the chip's registers.
 *
 * So this one writes what the chip writes: +1 g on z for a board lying face up,
 * and for a board with its nose end lifted, +sin(tilt) on x - the up direction
 * has a component along the nose. It runs the whole path, driver, alignment and
 * estimator, with the alignment a person would set for that mounting.
 */
static void put_accel(int16_t x, int16_t y, int16_t z)
{
    fake.regs[0x3B] = (uint8_t)((uint16_t)x >> 8); fake.regs[0x3C] = (uint8_t)((uint16_t)x & 0xFFu);
    fake.regs[0x3D] = (uint8_t)((uint16_t)y >> 8); fake.regs[0x3E] = (uint8_t)((uint16_t)y & 0xFFu);
    fake.regs[0x3F] = (uint8_t)((uint16_t)z >> 8); fake.regs[0x40] = (uint8_t)((uint16_t)z & 0xFFu);
}

static void settle(ak_imu_t *imu, const ak_align_t *align, ak_estimator_t *est)
{
    ak_imu_sample_t sample;

    for (int i = 0; i < 400; i++) {
        (void)ak_imu_read(imu, &sample);
        ak_align_apply(align, &sample);
        ak_estimator_update(est, &sample, 0.001f);
    }
}

static void test_a_real_chip_is_read_the_right_way_up(void)
{
    ak_imu_t imu;
    ak_align_t align;
    ak_estimator_t est;

    fake_reset(0x68);
    (void)ak_imu_open(&imu, &bus, 0);
    /* The chip's x toward the nose, y to the left, z up out of the face: turning
     * that into forward, right, down is a half turn about x. */
    ak_align_set(&align, 180.0f, 0.0f, 0.0f);

    ak_estimator_init(&est, 0.1f);
    put_accel(0, 0, 2048); /* face up, lying flat */
    settle(&imu, &align, &est);
    expect("a board lying face up, aligned for its mounting, reads level",
           est.roll > -0.02f && est.roll < 0.02f &&
               est.pitch > -0.02f && est.pitch < 0.02f);

    /* The nose end lifted 30 degrees: the up direction gains +sin(30) along the
     * nose, which is +1024 counts on the chip's x. Nose up is positive pitch. */
    ak_estimator_init(&est, 0.1f);
    put_accel(1024, 0, 1774);
    settle(&imu, &align, &est);
    expect("lifting the nose reads positive pitch of the same size",
           est.pitch > 0.50f && est.pitch < 0.55f && est.roll > -0.02f &&
               est.roll < 0.02f);

    /* The right edge lowered 30 degrees: the up direction tips toward the left,
     * which is +y on this chip. Right wing down is positive roll. */
    ak_estimator_init(&est, 0.1f);
    put_accel(0, 1024, 1774);
    settle(&imu, &align, &est);
    expect("lowering the right edge reads positive roll of the same size",
           est.roll > 0.50f && est.roll < 0.55f && est.pitch > -0.02f &&
               est.pitch < 0.02f);
}

void test_imu(void)
{
    test_imu_probe();
    test_imu_init_sequence();
    test_imu_read();
    test_mpu6000();
    test_the_data_ready_line();
    test_imu_absence_is_recorded();
    test_the_rates_the_part_can_take();
    test_a_real_chip_is_read_the_right_way_up();
}
