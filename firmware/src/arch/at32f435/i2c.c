#include "arch.h"

#include "i2c_timing.h"

/*
 * The barometer's bus, as far as this port has it: the pins, the clock, and the
 * timing register that decides how fast it runs - and, now, the transfers.
 *
 * Two things are this part's rather than the F405's, and both are larger than a
 * renaming. The timing is its own arithmetic, in i2c_timing.h, because this
 * is the newer I2C peripheral: one register describes the whole bus rather than
 * the F405's clock control and rise-time pair. A wrong one does not fail - it
 * runs the bus at the wrong speed, and a bus too fast looks exactly like a
 * barometer that is not answering.
 *
 * And the transfers are a different shape altogether, which is the part a port
 * written by pattern-matching the F405 would get wrong in a way that compiles:
 *
 *   - **the address, the direction and the byte count are one register write.**
 *     `ctrl2` carries all three, and `genstart` in the same value starts the
 *     transfer and performs the address phase in hardware. The F405 is fed an
 *     address byte through the data register; this part is told who it is
 *     talking to and how many bytes are moving, and drives the rest itself;
 *   - **the acknowledge is not the driver's to move.** On the F405 the master
 *     has to drop ACK before the second-to-last byte, and the manual gives a
 *     different rule for one byte, two bytes and more. Here the count decides:
 *     the peripheral acknowledges every byte but the last by itself and, with
 *     auto-stop on, ends the transfer when the count runs out;
 *   - **the flags are this part's**: room to send is `tdis`, a byte has arrived
 *     is `rdbf`, the last byte has left the shift register is `tdc`, and the
 *     transfer is over is `stopf`. The register number needs `tdc` before the
 *     repeated start, which is the one ordering here that is not obvious.
 *
 * The sequences are Artery's own master routines read as the oracle
 * (upstream/inav-9.1.0/src/main/drivers/i2c_application.c, `i2c_memory_write`
 * and `i2c_memory_read`, which are the two this bus actually needs), and the
 * host model in tests/host_i2c_model_at32.c executes them against a device that
 * answers - which is where a wrong flag, a missing clear or a count one byte out
 * shows up instead of on the bench.
 */

#define AK_I2C_GUARD 200000u

/*
 * Every register access in this file goes through these two, so that a host
 * build can put a *modelled bus* behind them and run the sequences rather than
 * leaving them to a scope. The accesses are spelled out rather than hidden
 * behind the register macros because half of them are read-modify-writes, and a
 * model that only saw the read would never learn that a start condition went
 * out.
 */
#ifdef AK_HOST_I2C_AT32
#include "host_i2c_model_at32.h"
#define i2c_read(base, offset)         host_i2c_at32_read((base), (offset))
#define i2c_write(base, offset, value) host_i2c_at32_write((base), (offset), (value))
#else
static uint32_t i2c_read(uint32_t base, uint32_t offset)
{
    return AK_REG32(base + offset);
}

static void i2c_write(uint32_t base, uint32_t offset, uint32_t value)
{
    AK_REG32(base + offset) = value;
}
#endif

/* Is this one of the three controllers on the part? The same guard the F405
 * port grew after a wrong base address wrote a start bit into the ADC's status
 * register: every caller here passes a board constant, and it is cheap to make
 * that a rule rather than a habit. */
static int known_controller(uint32_t i2c)
{
    return i2c == I2C1_BASE || i2c == I2C2_BASE || i2c == I2C3_BASE;
}

static int clock_enable(uint32_t i2c)
{
    switch (i2c) {
    case I2C1_BASE:
        CRM_APB1EN |= 1u << 21; /* CRM_I2C1_PERIPH_CLOCK = MAKE_VALUE(0x40, 21) */
        return 1;
    case I2C2_BASE:
        CRM_APB1EN |= 1u << 22; /* MAKE_VALUE(0x40, 22) */
        return 1;
    default:
        return 0;
    }
}

/* --- freeing a bus a slave is holding -------------------------------------
 *
 * What this is for, in one paragraph, because the failure it addresses looks
 * exactly like a dead sensor and is not one.
 *
 * I2C has no reset line. A slave is left part-way through a byte - because the
 * master was reset mid-transfer, because power came up in the wrong order,
 * because a cable moved - and it sits there driving SDA low waiting for a
 * clock edge that will never come. Nothing the master does to its own
 * peripheral reaches it: this part's own escape, `transfer_abort()` above, ends
 * the *master's* transfer, and the master was never the problem. The bus reads
 * SCL high, SDA low, for ever, and the board reports `nothing answered on the
 * bus` about a sensor that is plugged in and working.
 *
 * The cure is the one in every I2C application note: clock the bus until the
 * slave gives up. Nine clocks is one more than a byte, so whatever state it
 * was in, it finishes it; the STOP after them is what tells it the frame is
 * over rather than continuing into the next one. Then the peripheral comes
 * back up and the transaction that found the bus stuck runs normally.
 *
 * The F405 port has had this since 2026-10-01, where a bench session on the
 * Feather's LSM6DSO measured the failure exactly (SDA held low, no address
 * answered, all read lengths -1) and turned the reading into a fix rather than
 * a bin. This port is the one that flies: the wing's GHF435 has a DPS310
 * fitted on this bus, and its only other sensor is on SPI. So the same fault
 * here is not a bench curiosity - it is the barometer the aircraft uses for
 * altitude.
 */

#define AK_I2C_RECOVER_CLOCKS 9u

/* Roughly five microseconds on the F405's 168 MHz core, which is a half period
 * a little under 100 kHz. This part runs at 288 MHz, so the same loop is a
 * little over half that - about three microseconds, nearer 170 kHz.
 *
 * Left as the same number rather than scaled to match, because the slave being
 * clocked does not care about the rate, it cares that there are edges - and a
 * figure copied across from a comment about a different clock is exactly the
 * kind of number this project has been caught by before. What is *not* copied
 * is the claim: this says what it is here, not what it is there. */
#define AK_I2C_RECOVER_HALF_PERIOD_LOOPS 200u

static void bus_half_period(void)
{
    for (volatile unsigned i = 0; i < AK_I2C_RECOVER_HALF_PERIOD_LOOPS; i++) {
    }
}

/*
 * Where each controller's two wires are.
 *
 * ak_i2c_init is the only thing that is ever told the pins, and recovery
 * happens later, on a bus that has since been held down - so the pins are
 * recorded there and looked up here. Recording rather than adding them to
 * ak_i2c_read_reg's arguments is what keeps the other call sites in the tree
 * from each having to carry a fact only the board knows.
 *
 * The F405 port's table, field for field, because the fact is the same one. */
typedef struct {
    uint32_t base;
    ak_pin_t scl;
    ak_pin_t sda;
    uint8_t  af;
    uint32_t speed_hz;
    int      known;
} ak_i2c_bus_t;

static ak_i2c_bus_t buses[3];

static ak_i2c_bus_t *bus_of(uint32_t i2c)
{
    for (unsigned i = 0; i < 3u; i++) {
        if (buses[i].known && buses[i].base == i2c) {
            return &buses[i];
        }
    }
    return 0;
}

static ak_i2c_bus_t *bus_record(uint32_t i2c)
{
    ak_i2c_bus_t *slot = bus_of(i2c);

    if (slot == 0) {
        for (unsigned i = 0; i < 3u; i++) {
            if (!buses[i].known) {
                slot = &buses[i];
                break;
            }
        }
    }
    if (slot != 0) {
        slot->base = i2c;
        slot->known = 1;
    }
    return slot;
}

/*
 * The wires themselves, and the one thing about them that is this part's:
 * `idt`, the input data register, rather than `odt`, the output one.
 *
 * `ak_pin_get()` reads the output register, which for an open-drain
 * alternate-function pin is what *we* are driving - and the entire question
 * here is what somebody *else* is doing to the wire. A bus held down by a
 * slave reads high through `ak_pin_get()` and low through `idt`, which is the
 * difference between reporting a fault and reporting a healthy bus.
 */
#ifdef AK_HOST_I2C_AT32
static int bus_line(ak_pin_t pin)
{
    return host_i2c_at32_gpio_line(pin.port, pin.pin);
}

static void bus_drive(ak_pin_t pin, int level)
{
    host_i2c_at32_gpio_drive(pin.port, pin.pin, level);
}
#else
static int bus_line(ak_pin_t pin)
{
    return (int)((AK_GPIO_IDT(pin.port) >> pin.pin) & 1u);
}

static void bus_drive(ak_pin_t pin, int level)
{
    ak_pin_set(pin, level);
}
#endif

int ak_i2c_bus_recover(uint32_t i2c, ak_pin_t scl, ak_pin_t sda, uint8_t af,
                       uint32_t speed_hz)
{
    /*
     * Only one condition is recoverable by clocking, and being exact about
     * which is what keeps this from being a thing that fires on a healthy bus:
     *
     *   SCL high, SDA low  - a slave mid-byte. Nine clocks free it. This.
     *   SCL low           - nobody can clock anything, because the line that
     *                       would carry the clocks is the one being held. A
     *                       short, or a slave holding both. Not this.
     *   SCL high, SDA high - idle. Not this.
     */
    if (bus_line(scl) == 0 || bus_line(sda) != 0) {
        return 0;
    }

    /* Both pins stop being the peripheral's and become plain open-drain
     * outputs. Open drain because the slave is driving SDA too, and a
     * push-pull output here would be two devices shorting one wire the moment
     * the slave pulled it down. */
    ak_pin_output(scl, 1, GPIO_SPEED_HIGH);
    ak_pin_output(sda, 1, GPIO_SPEED_HIGH);

    /* Let go of data: the slave is the one holding it, and it can only let go
     * when it sees clocks. */
    bus_drive(sda, 1);

    for (unsigned i = 0; i < AK_I2C_RECOVER_CLOCKS; i++) {
        bus_drive(scl, 0);
        bus_half_period();
        bus_drive(scl, 1);
        bus_half_period();

        /* Stop early if it has already let go: a slave that releases on the
         * first clock has said what it needed to, and the remaining clocks
         * would be eight edges of noise on a bus that is now fine. */
        if (bus_line(sda) != 0) {
            break;
        }
    }

    /*
     * STOP: SDA low, then released, while SCL is high. Without it the slave
     * has finished the byte it was on and is waiting for the next one - the
     * next START would be taken as a continuation of a frame it never saw the
     * end of. Same reason this port's own transfers end with one.
     */
    bus_drive(sda, 0);
    bus_half_period();
    bus_drive(scl, 1);
    bus_half_period();
    bus_drive(sda, 1);
    bus_half_period();

    int freed = bus_line(sda) != 0;

    /* Back to the bus. ak_i2c_init puts both pins back to alternate function
     * and re-arms the peripheral from scratch, which the direct driving above
     * left detached - and on this part that means writing ctrl1 again, because
     * the enable bit is the one the pins were taken out from under. */
    ak_i2c_init(i2c, scl, sda, af, speed_hz);

    return freed ? 1 : -1;
}

/*
 * Called before every transaction, so that a bus a slave has hold of is freed
 * by the first access that meets it rather than by a caller who has to know to
 * ask.
 *
 * It costs two register reads when the bus is healthy, which is every
 * transaction but the first one after a fault, and it does nothing at all
 * unless the bus is in the one condition recovery can fix.
 */
static void bus_unstick(uint32_t i2c)
{
    ak_i2c_bus_t *bus = bus_of(i2c);

    if (bus == 0 || bus_line(bus->scl) == 0 || bus_line(bus->sda) != 0) {
        return;
    }
    (void)ak_i2c_bus_recover(bus->base, bus->scl, bus->sda, bus->af,
                             bus->speed_hz);
}

void ak_i2c_init(uint32_t i2c, ak_pin_t scl, ak_pin_t sda, uint8_t af,
                 uint32_t speed_hz)
{
    if (!clock_enable(i2c)) {
        return;
    }

    /* Where the wires are, before anything below can fail: a transaction that
     * meets a bus a slave is holding has to be able to find the pins to free
     * it, and this is the only place they are ever named. Recorded here rather
     * than after the timing register below, because the bring-up that returns
     * early on a timing the clock cannot produce is exactly the bring-up after
     * which somebody would want to ask whether the bus is stuck. */
    ak_i2c_bus_t *slot = bus_record(i2c);

    /* I2C1 and I2C2 are the only bases `clock_enable` above lets through, so
     * there is always a slot; the check is so that a third controller one day
     * is a bus without recovery rather than a null dereference. */
    if (slot != 0) {
        slot->scl = scl;
        slot->sda = sda;
        slot->af = af;
        slot->speed_hz = speed_hz;
    }

    /*
     * Both lines are open drain, which on this part is the output-type bit per
     * pin - and it is not optional: I2C is a wired-and bus, every device pulls
     * it low and the pull-ups raise it, so a pin that drives it high fights
     * every other device on the wire. That is why the F405 port has a function
     * of its own for this and why this one uses the same idea with this part's
     * register.
     */
    ak_pin_af_open_drain(scl, af, AK_GPIO_PULL_UP);
    ak_pin_af_open_drain(sda, af, AK_GPIO_PULL_UP);

    /* Off while it is configured: the timing register may not be written with
     * the peripheral enabled. */
    i2c_write(i2c, AK_I2C_CTRL1_OFF, 0u);

    uint32_t clkctrl = ak_at32_i2c_clkctrl(ak_clk_apb1_hz(),
                                           speed_hz / 1000u);

    if (clkctrl == 0u) {
        return; /* the clock and the rate cannot be reconciled: leave it off */
    }
    i2c_write(i2c, AK_I2C_CLKCTRL_OFF, clkctrl);

    /* The digital noise filter, one peripheral clock of it: a bus with the
     * pull-ups this one has picks up short spikes, and the filter is the part's
     * own answer to them. */
    i2c_write(i2c, AK_I2C_CTRL1_OFF,
              (1u << AK_I2C_CTRL1_DFLT_SHIFT) | AK_I2C_CTRL1_I2CEN);
}

/* --- the transfers --------------------------------------------------------
 *
 * The shape is the F405 port's, because the *contract* is: a register number
 * and then the bytes, with a repeated start between the two halves of a read.
 * What the two ports do not share is how any of that reaches the part.
 */

/*
 * Wait for a flag, giving up after a bounded number of reads.
 *
 * The bound is the same kind of number the F405 port uses and for the same
 * reason: reaching it means the bus is stuck rather than slow, and a stuck bus
 * must cost a byte rather than the flight loop. This part's error flags are
 * checked here as well, which is what Artery's own `i2c_wait_flag()` does with
 * `I2C_EVENT_CHECK_ACKFAIL`: a device that stops answering sets ackfail, and
 * waiting for a flag that is never coming would waste the whole bound.
 */
static int wait_set(uint32_t i2c, uint32_t mask)
{
    uint32_t guard = AK_I2C_GUARD;

    while (guard-- > 0u) {
        uint32_t sts = i2c_read(i2c, AK_I2C_STS_OFF);

        if ((sts & mask) != 0u) {
            return 0;
        }
        if ((sts & AK_I2C_STS_ERR) != 0u) {
            return -1;
        }
    }
    return -1;
}

/* And the one flag that is waited on to go away: the bus being busy. */
static int wait_idle(uint32_t i2c)
{
    uint32_t guard = AK_I2C_GUARD;

    while (guard-- > 0u) {
        if ((i2c_read(i2c, AK_I2C_STS_OFF) & AK_I2C_STS_BUSYF) == 0u) {
            return 0;
        }
    }
    return -1;
}

/* Every flag this driver can leave set, cleared by name - this part has a
 * register for exactly that. */
static void clear_flags(uint32_t i2c)
{
    i2c_write(i2c, AK_I2C_CLR_OFF,
              AK_I2C_CLR_ADDRF | AK_I2C_CLR_ACKFAIL | AK_I2C_CLR_STOPF |
                  AK_I2C_CLR_BUSERR | AK_I2C_CLR_ARLOST);
}

/* Put ctrl2 back the way a transfer finds it: the address, the direction, the
 * count and the two condition bits are a transfer's, not the bus's. */
static void reset_ctrl2(uint32_t i2c)
{
    uint32_t value = i2c_read(i2c, AK_I2C_CTRL2_OFF);

    i2c_write(i2c, AK_I2C_CTRL2_OFF,
              value & ~(AK_I2C_CTRL2_KEEP | AK_I2C_CTRL2_NACKEN));
}

/*
 * A transfer that failed part way through leaves the bus in the middle of a
 * frame, where the next start would be read as a continuation of it. So: the
 * stop condition, the flags, and ctrl2 - and the bus is usable again. A slave
 * that is holding the clock low is not fixed by this (nothing in software can
 * be), which is why the wait above is bounded rather than patient.
 */
static void transfer_abort(uint32_t i2c)
{
    i2c_write(i2c, AK_I2C_CTRL2_OFF,
              i2c_read(i2c, AK_I2C_CTRL2_OFF) | AK_I2C_CTRL2_GENSTOP);
    (void)wait_set(i2c, AK_I2C_STS_STOPF);

    clear_flags(i2c);
    reset_ctrl2(i2c);
}

/*
 * Start a transfer: the address, the direction and the byte count in one write
 * to ctrl2, with genstart. `read` picks the direction bit; `bytes` is the count
 * the peripheral will move before it stops by itself.
 */
static void start_transfer(uint32_t i2c, uint8_t address, unsigned bytes,
                           int read, int auto_stop)
{
    uint32_t value = i2c_read(i2c, AK_I2C_CTRL2_OFF) & ~AK_I2C_CTRL2_KEEP;

    value |= ((uint32_t)address << 1) & AK_I2C_CTRL2_SADDR_MASK;
    value |= ((uint32_t)bytes & AK_I2C_CTRL2_CNT_MASK)
             << AK_I2C_CTRL2_CNT_SHIFT;
    value |= AK_I2C_CTRL2_GENSTART;
    if (read) {
        value |= AK_I2C_CTRL2_DIR;
    }
    if (auto_stop) {
        value |= AK_I2C_CTRL2_ASTOPEN;
    }

    i2c_write(i2c, AK_I2C_CTRL2_OFF, value);
}

static int finish_transfer(uint32_t i2c)
{
    if (wait_set(i2c, AK_I2C_STS_STOPF) != 0) {
        transfer_abort(i2c);
        return -1;
    }
    clear_flags(i2c);
    reset_ctrl2(i2c);
    return 0;
}

int ak_i2c_write_reg(uint32_t i2c, uint8_t address, uint8_t reg, uint8_t value)
{
    if (!known_controller(i2c)) {
        return -1;
    }

    bus_unstick(i2c);

    if (wait_idle(i2c) != 0) {
        transfer_abort(i2c);
        return -1;
    }

    /* The register number and the value are one transfer of two bytes: this
     * part is told the count up front, so there is no "and now send another
     * byte" state to get wrong. */
    start_transfer(i2c, address, 2u, 0, 1);

    if (wait_set(i2c, AK_I2C_STS_TDIS) != 0) {
        transfer_abort(i2c);
        return -1;
    }
    i2c_write(i2c, AK_I2C_TXDT_OFF, reg);

    if (wait_set(i2c, AK_I2C_STS_TDIS) != 0) {
        transfer_abort(i2c);
        return -1;
    }
    i2c_write(i2c, AK_I2C_TXDT_OFF, value);

    /* Auto-stop: when the second byte has gone the peripheral ends the
     * transfer itself, and stopf is how that is known. */
    return finish_transfer(i2c);
}

int ak_i2c_read_reg(uint32_t i2c, uint8_t address, uint8_t reg, uint8_t *buf,
                    unsigned len)
{
    if (!known_controller(i2c)) {
        return -1;
    }
    if (len == 0u) {
        return 0;
    }
    if (buf == 0) {
        return -1;
    }
    if (len > AK_I2C_CTRL2_CNT_MASK) {
        /* The count is eight bits. Artery's own driver chains transfers through
         * the reload bit for anything longer; nothing on this bus is longer
         * than a few bytes, and a half-written reload path would be a reading
         * that stops early and looks like a sensor. */
        return -1;
    }

    /* After the cheap checks above and before `wait_idle()` below, so that a
     * call that was never going to reach the bus does not pulse a wire - and
     * so that a bus a slave is holding is freed before the first wait that
     * would otherwise spend its whole bound on it. */
    bus_unstick(i2c);

    if (wait_idle(i2c) != 0) {
        transfer_abort(i2c);
        return -1;
    }

    /* The register number, as a one-byte write with no stop at the end of it:
     * that is what makes the start below a repeated start rather than a new
     * transaction, and without it a sensor waits for data that never comes. */
    start_transfer(i2c, address, 1u, 0, 0);

    if (wait_set(i2c, AK_I2C_STS_TDIS) != 0) {
        transfer_abort(i2c);
        return -1;
    }
    i2c_write(i2c, AK_I2C_TXDT_OFF, reg);

    /* tdc, not tdis: tdis says the buffer is free, and the repeated start that
     * followed it would arrive while the register number is still in the shift
     * register - which is a read of whatever register the part had before. */
    if (wait_set(i2c, AK_I2C_STS_TDC) != 0) {
        transfer_abort(i2c);
        return -1;
    }

    /* And the read: the same address with the direction bit, and the count.
     * The peripheral acknowledges every byte but the last by itself and stops
     * when the count runs out, which is the whole of the difference from the
     * F405's manual acknowledge dance. */
    start_transfer(i2c, address, len, 1, 1);

    for (unsigned i = 0; i < len; i++) {
        if (wait_set(i2c, AK_I2C_STS_RDBF) != 0) {
            transfer_abort(i2c);
            return -1;
        }
        buf[i] = (uint8_t)(i2c_read(i2c, AK_I2C_RXDT_OFF) & 0xFFu);
    }

    return finish_transfer(i2c);
}
