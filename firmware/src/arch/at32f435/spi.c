#include "arch.h"

/*
 * SPI master for the sensor bus: mode 3 (CPOL = CPHA = 1), eight bits, software
 * chip select owned by the caller. That is what the inertial parts on this
 * board want, and it is the same choice the F405 port made for the same parts -
 * a device with something else in mind gets another function rather than a flag
 * soup.
 *
 * The divisor is the one number that is not the same on the two ports. The
 * F405's SPI1 sits on an 84 MHz APB and this one on a 144 MHz APB, so the same
 * setting would be a bus 1.7 times faster here; the setting is chosen to land
 * near the same 10 MHz - which every part in this project's list tolerates, and
 * which a scope is the only thing that can confirm.
 *
 * This part splits its divider between two fields: `mdiv_l` in ctrl1 and
 * `mdiv_h` in ctrl2, with a separate `mdiv3en` for a divide-by-three. Only the
 * power-of-two range below 256 is used here, so the high bit and the third
 * divider are cleared explicitly rather than assumed to be - a register that
 * resets to zero is not a register that is still zero after somebody else has
 * configured the bus.
 */

static int clock_enable(uint32_t spi)
{
    switch (spi) {
    case SPI1_BASE:
        CRM_APB2EN |= 1u << 12; /* CRM_SPI1_PERIPH_CLOCK = MAKE_VALUE(0x44, 12) */
        /* SPI1 is the one bus here with a DMA stream (the table at the bottom
         * of this file), and that stream lives on DMA1. The outputs enable
         * DMA1's clock for the DShot burst (output.c, MAKE_VALUE(0x30, 22)),
         * so on the board as built this line only makes the order not matter -
         * a sensor read must not depend on the outputs having been brought up
         * first. The F405 port grew the same line for the same reason, and
         * there it was load-bearing rather than belt-and-braces: its stream is
         * on DMA2, which nothing else in that port enables at all. */
        CRM_AHBEN1 |= 1u << 22;
        return 1;
    case SPI2_BASE:
        CRM_APB1EN |= 1u << 14; /* MAKE_VALUE(0x40, 14) */
        return 1;
    case SPI3_BASE:
        CRM_APB1EN |= 1u << 15; /* MAKE_VALUE(0x40, 15) */
        return 1;
    default:
        return 0;
    }
}

void ak_spi_init(uint32_t spi, ak_pin_t sck, ak_pin_t miso, ak_pin_t mosi,
                 uint8_t af)
{
    if (!clock_enable(spi)) {
        return;
    }

    ak_pin_af(sck, af, AK_GPIO_PULL_NONE);
    ak_pin_af(mosi, af, AK_GPIO_PULL_NONE);
    /* MISO floats when no device is driving it, so it gets a pull-up - the
     * same choice the F405 port makes, for the same reason: a floating input
     * reads as noise, and it is the byte that arrives while nothing is
     * answering that looks like a part. */
    ak_pin_af(miso, af, AK_GPIO_PULL_UP);

    AK_SPI_CTRL1(spi) = 0u;
    AK_SPI_CTRL2(spi) = 0u;

    AK_SPI_CTRL1(spi) = AK_SPI_CTRL1_MSTEN | AK_SPI_CTRL1_CLKPOL |
                        AK_SPI_CTRL1_CLKPHA | AK_SPI_CTRL1_SWCSEN |
                        AK_SPI_CTRL1_ORA |
                        (AK_SPI_MDIV_DIV16 << AK_SPI_CTRL1_MDIV_SHIFT);
    AK_SPI_CTRL1(spi) |= AK_SPI_CTRL1_SPIEN;
}

static int wait_flag(uint32_t spi, uint32_t mask, uint32_t wanted)
{
    uint32_t guard = 100000u;

    while (guard-- > 0u) {
        if ((AK_SPI_STS(spi) & mask) == wanted) {
            return 0;
        }
    }
    return -1;
}

#ifdef AK_HOST_SPI_AT32
#include "host_spi_model.h"
/* Two entries, for the same reason the F405 port has two: the public one has a
 * modelled device on the bus, and the loop below it keeps its own name so the
 * test that pins it against the mapped block can still run it. See that file's
 * comment in src/arch/stm32f405/spi.c. */
int ak_spi_transfer(uint32_t spi, const uint8_t *tx, uint8_t *rx, unsigned len)
{
    return host_spi_transfer(spi, tx, rx, len);
}

int ak_spi_transfer_loop(uint32_t spi, const uint8_t *tx, uint8_t *rx,
                         unsigned len)
{
#else
int ak_spi_transfer(uint32_t spi, const uint8_t *tx, uint8_t *rx, unsigned len)
{
#endif
    for (unsigned i = 0; i < len; i++) {
        if (wait_flag(spi, AK_SPI_STS_TDBE, AK_SPI_STS_TDBE) != 0) {
            return -1;
        }
        AK_SPI_DT(spi) = tx != 0 ? tx[i] : 0xFFu;

        if (wait_flag(spi, AK_SPI_STS_RDBF, AK_SPI_STS_RDBF) != 0) {
            return -1;
        }
        uint8_t value = (uint8_t)(AK_SPI_DT(spi) & 0xFFu);

        if (rx != 0) {
            rx[i] = value;
        }
    }

    /* Leave the bus idle rather than returning while the last bit is still
     * shifting: the next transfer's chip select must not cut it short. */
    return wait_flag(spi, AK_SPI_STS_BF, 0u);
}

/* --- the DMA path (roadmap phase 1.2) -------------------------------------
 *
 * The same feature as the F405 port's, in this part's idiom: the engine moves
 * the bytes and the receive channel's transfer-complete interrupt is what says
 * the sample is in the caller's buffer, so the loop is not asking the status
 * register between bytes. See src/arch/stm32f405/spi.c for the long form of
 * why this exists and what it costs on the other port.
 *
 * WHAT IS DIFFERENT HERE, AND WHY
 *
 * A channel here is not bound to a request. The F4's stream table says which
 * channel each SPI lands on and there is exactly one answer; this part has a
 * multiplexer, so a channel takes whatever request id it is pointed at
 * (`AK_DMAMUX_CH`). So the two channels below are this port's choice rather
 * than the part's, and the choice is "the first two that are not the motor
 * frames" - DMA1 channels 1 and 2 are the DShot burst (output.c), so the
 * sensor bus takes 3 and 4. What is *not* a choice is the request id: SPI1's
 * receive and transmit ids come from the vendor's enum, and the numbers are in
 * regs.h beside the timer ids they share a scale with.
 *
 * There is no SPI2 or SPI3 row and there is no collision to report: with a
 * multiplexer, a bus that wanted a stream would take free channels rather than
 * the motors'. The reason those rows are absent is only that no board in this
 * tree drives a sensor on either bus, and the row to add is the shape of the
 * one below.
 *
 * SPI1 is the bus the wing's own board fits its gyro on
 * (src/boards/AERIALKIT_GHF435/board.h), which is the only board this port
 * builds for. */

typedef struct {
    uint32_t spi;
    uint32_t dma;
    unsigned rx_channel;
    unsigned tx_channel;
    uint32_t rx_reqsel;
    uint32_t tx_reqsel;
    uint32_t irq; /* the receive channel's interrupt number */
} spi_dma_t;

static const spi_dma_t spi_dma_buses[] = {
    { SPI1_BASE,  DMA1_BASE, 3u,          4u,
      AK_DMAMUX_REQ_SPI1_RX, AK_DMAMUX_REQ_SPI1_TX, AK_DMA1_CH3_IRQ },
};

/* One transfer at a time, for the same reason the F405 port gives: the sensor
 * bus has one reader. */
static volatile int dma_busy;
static volatile int dma_complete;

static const spi_dma_t *dma_bus_for_spi(uint32_t spi)
{
    for (unsigned i = 0u; i < sizeof spi_dma_buses / sizeof spi_dma_buses[0];
         i++) {
        if (spi_dma_buses[i].spi == spi) {
            return &spi_dma_buses[i];
        }
    }
    return 0;
}

/*
 * What the receive channel's interrupt does. The timeout path comes through
 * here too, so a transfer that never completes cannot leave a channel armed to
 * write into a buffer that has gone out of scope.
 */
static void dma_complete_transfer(uint32_t dma, unsigned channel)
{
    const spi_dma_t *bus = 0;

    for (unsigned i = 0u; i < sizeof spi_dma_buses / sizeof spi_dma_buses[0];
         i++) {
        if (spi_dma_buses[i].dma == dma &&
            spi_dma_buses[i].rx_channel == channel) {
            bus = &spi_dma_buses[i];
        }
    }
    if (bus == 0) {
        return;
    }

    AK_DMA_CLR(bus->dma) = AK_DMA_CH_FDT(bus->rx_channel);
    AK_DMA_CH_CTRL(bus->dma, bus->rx_channel) &= ~(uint32_t)AK_DMA_CTRL_CHEN;
    AK_DMA_CH_CTRL(bus->dma, bus->tx_channel) &= ~(uint32_t)AK_DMA_CTRL_CHEN;
    AK_SPI_CTRL2(bus->spi) &=
        ~(uint32_t)(AK_SPI_CTRL2_DMAREN | AK_SPI_CTRL2_DMATEN);

    dma_busy = 0;
    dma_complete = 1;
}

/* The receive channel's vector. The name fixes which channel that is; which
 * bus it belongs to is the table's answer. */
void DMA1_Channel3_IRQHandler(void);
void DMA1_Channel3_IRQHandler(void)
{
    dma_complete_transfer(DMA1_BASE, 3u);
}

/*
 * Start a transfer and return. Zero means the channels are running and the
 * interrupt is armed; the bytes are in `rx` when it fires. A null `tx` shifts
 * 0xFF for every byte, from a single byte with the memory increment off.
 *
 * Both directions are one byte per request, which is the width fields left at
 * zero - the same choice the F405 port makes and the reason it makes it: the
 * DShot path beside this one needs halfwords because a timer compare register
 * is 16 bits, and an SPI data register at 8 bits per frame does not.
 */
int ak_spi_transfer_dma_start(uint32_t spi, const uint8_t *tx, uint8_t *rx,
                              unsigned len)
{
    static uint8_t filler = 0xFFu;
    const spi_dma_t *bus = dma_bus_for_spi(spi);

    if (bus == 0 || rx == 0 || len == 0u || len > 0xFFFFu || dma_busy) {
        return -1;
    }

    dma_busy = 1;
    dma_complete = 0;

    /* A running channel keeps going through a register write, so both are
     * stopped before either is reprogrammed. */
    AK_DMA_CH_CTRL(bus->dma, bus->rx_channel) &= ~(uint32_t)AK_DMA_CTRL_CHEN;
    AK_DMA_CH_CTRL(bus->dma, bus->tx_channel) &= ~(uint32_t)AK_DMA_CTRL_CHEN;

    /* Clear the finish flag the last transfer left, or the first wait returns
     * on the previous sample's interrupt. */
    AK_DMA_CLR(bus->dma) = AK_DMA_CH_FDT(bus->rx_channel);

    AK_DMA_CH_CTRL(bus->dma, bus->tx_channel) = 0u;
    AK_DMA_CH_PADDR(bus->dma, bus->tx_channel) =
        (uint32_t)(uintptr_t)&AK_SPI_DT(spi);
    AK_DMA_CH_MADDR(bus->dma, bus->tx_channel) =
        (uint32_t)(uintptr_t)(tx != 0 ? tx : &filler);
    AK_DMA_CH_DTCNT(bus->dma, bus->tx_channel) = len;
    AK_DMA_CH_CTRL(bus->dma, bus->tx_channel) =
        AK_DMA_CTRL_DTD | (tx != 0 ? AK_DMA_CTRL_MINC : 0u) |
        (AK_DMA_PRIORITY_HIGH << AK_DMA_CTRL_CHPL_SHIFT);

    AK_DMA_CH_CTRL(bus->dma, bus->rx_channel) = 0u;
    AK_DMA_CH_PADDR(bus->dma, bus->rx_channel) =
        (uint32_t)(uintptr_t)&AK_SPI_DT(spi);
    AK_DMA_CH_MADDR(bus->dma, bus->rx_channel) = (uint32_t)(uintptr_t)rx;
    AK_DMA_CH_DTCNT(bus->dma, bus->rx_channel) = len;
    AK_DMA_CH_CTRL(bus->dma, bus->rx_channel) =
        AK_DMA_CTRL_MINC | (AK_DMA_PRIORITY_HIGH << AK_DMA_CTRL_CHPL_SHIFT) |
        AK_DMA_CTRL_FDTIEN;

    /* Which events these two channels are wired to, and the switch that makes
     * the multiplexer's table the one they read - the same pair the DShot path
     * sets up, for the same reason. */
    AK_DMA_MUXSEL(bus->dma) |= 1u;
    AK_DMAMUX_CH(bus->dma, bus->tx_channel) =
        (AK_DMAMUX_CH(bus->dma, bus->tx_channel) & ~(uint32_t)AK_DMAMUX_REQSEL_MASK) |
        bus->tx_reqsel;
    AK_DMAMUX_CH(bus->dma, bus->rx_channel) =
        (AK_DMAMUX_CH(bus->dma, bus->rx_channel) & ~(uint32_t)AK_DMAMUX_REQSEL_MASK) |
        bus->rx_reqsel;

    AK_NVIC_ISER(bus->irq / 32u) = 1u << (bus->irq % 32u);

    /* The receive channel first, so the engine that drains the data register is
     * running before the transmit one starts filling it. */
    AK_DMA_CH_CTRL(bus->dma, bus->rx_channel) |= AK_DMA_CTRL_CHEN;
    AK_DMA_CH_CTRL(bus->dma, bus->tx_channel) |= AK_DMA_CTRL_CHEN;
    AK_SPI_CTRL2(spi) |= AK_SPI_CTRL2_DMAREN | AK_SPI_CTRL2_DMATEN;

#ifdef AK_HOST_SPI_AT32
    /*
     * A mapped page has these registers and no engine, so the model supplies
     * the bytes now and the interrupt is run by whoever would have had it. The
     * register writes above are the same on both builds.
     */
    if (host_spi_transfer(spi, tx, rx, len) != 0) {
        dma_complete_transfer(bus->dma, bus->rx_channel);
        return -1;
    }
#endif

    return 0;
}

/* The blocking form: start, then wait for the interrupt rather than the status
 * register. Bounded, for the reason the F405 port gives - a channel that never
 * finishes is a bus fault or a wrong request id, and a control loop that spins
 * on it forever is worse than one that reports a failed read. */
int ak_spi_transfer_dma(uint32_t spi, const uint8_t *tx, uint8_t *rx,
                        unsigned len)
{
    const spi_dma_t *bus = dma_bus_for_spi(spi);

    if (ak_spi_transfer_dma_start(spi, tx, rx, len) != 0) {
        return -1;
    }

#ifdef AK_HOST_SPI_AT32
    DMA1_Channel3_IRQHandler();
    (void)bus;
    return 0;
#else
    uint32_t guard = 1000000u;

    while (!dma_complete && guard-- > 0u) {
    }

    if (!dma_complete) {
        dma_complete_transfer(bus->dma, bus->rx_channel);
        dma_complete = 0;
        return -1;
    }

    return wait_flag(spi, AK_SPI_STS_BF, 0u);
#endif
}
