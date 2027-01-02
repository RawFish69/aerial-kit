// Host C++17 tests for Esp32S3Sx1280Hal against a mock ESP32-S3 platform.
// Verifies Rev A3 pin-contract binding, SPI2 bus setup & transfer, BUSY/DIO1
// ISR routing, RFX2401C Table 6 break-before-make enforcement, +5 dBm PA drive
// clamping (driver + HAL defense-in-depth), GPIO4 role-switch fault latch, and
// a full two-node bridge smoke run with optional JSON telemetry emission
// (--dump-telemetry) for offline bench analysis.

#include "ak_lora_bridge.h"
#include "ak_lora_esp32s3_hal.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace
{

int failures;

void check(bool condition, const char *what)
{
    if (!condition)
    {
        std::printf("FAIL %s\n", what);
        ++failures;
    }
}

struct SimClock
{
    uint32_t us = 0u;
    void advance_us(uint32_t delta_us) { us += delta_us; }
    void advance_ms(uint32_t delta_ms) { us += delta_ms * 1000u; }
    uint32_t now_us() const { return us; }
    uint32_t now_ms() const { return us / 1000u; }
};

struct AirPacket
{
    bool valid = false;
    uint32_t freq_hz = 0u;
    ak_lora::Sx1280PacketType pkt_type = ak_lora::Sx1280PacketType::LoRa;
    int8_t tx_power_dbm = ak_lora::kDefaultDriveDbm;
    uint8_t bytes[ak_lora::kMaxFifoBytes] = {};
    uint8_t len = 0u;
};

struct AirChannel
{
    AirPacket last_from_tx = {};
    AirPacket last_from_rx = {};
    int8_t path_loss_db = 48;
    int8_t base_snr_db = 8;
    bool drop_next_uplink_akp_data = false;
    bool crc_next_tx_to_rx = false;
    bool saw_overdrive = false;
    uint32_t crc_corrupted = 0u;
    uint32_t dropped = 0u;

    static bool is_akp_data(const AirPacket &pkt)
    {
        ak_lora::FrameView view = {};
        return ak_lora::decode_frame(pkt.bytes, pkt.len, view) &&
               view.type == ak_lora::PacketType::AkpTunnel &&
               (view.flags & ak_lora::kFlagTunnelAck) == 0u;
    }
};

struct GpioConfigRecord
{
    bool configured = false;
    ak_lora::Esp32S3GpioMode mode = ak_lora::Esp32S3GpioMode::Input;
    ak_lora::Esp32S3PullMode pull = ak_lora::Esp32S3PullMode::None;
};

struct IsrRecord
{
    bool attached = false;
    ak_lora::Esp32S3IntrEdge edge = ak_lora::Esp32S3IntrEdge::Disabled;
    ak_lora::Esp32S3IsrHandler handler = nullptr;
    void *ctx = nullptr;
};

struct FemEdge
{
    bool txen = false;
    bool rxen = false;
};

class MockEsp32S3Platform final : public ak_lora::Esp32S3PlatformOps
{
public:
    MockEsp32S3Platform(SimClock &clock, AirChannel *air, bool is_tx_node,
                        bool role_gpio4_high)
        : clock_(clock), air_(air), is_tx_node_(is_tx_node)
    {
        gpio_levels_[ak_lora::kPinRoleSelect] = role_gpio4_high;
    }

    bool spi_bus_init(uint8_t host, uint8_t sck, uint8_t mosi,
                      uint8_t miso, uint8_t nss, uint32_t clock_hz,
                      uint8_t mode) override
    {
        if (fail_spi_init)
        {
            return false;
        }
        spi_initialized = true;
        spi_host = host;
        spi_sck = sck;
        spi_mosi = mosi;
        spi_miso = miso;
        spi_nss = nss;
        spi_clock_hz = clock_hz;
        spi_mode = mode;
        return true;
    }

    bool spi_bus_transfer(uint8_t host, uint8_t nss, const uint8_t *tx,
                          uint8_t *rx, size_t len) override
    {
        if (fail_next_spi)
        {
            fail_next_spi = false;
            return false;
        }
        if (!spi_initialized || host != spi_host || nss != spi_nss ||
            tx == nullptr || rx == nullptr || len == 0u)
        {
            return false;
        }
        std::memset(rx, 0, len);
        rx[0] = static_cast<uint8_t>(mode_) << 5;
        const uint8_t op = tx[0];
        last_opcode = op;
        ++spi_transfers;

        switch (op)
        {
        case ak_lora::kOpSetStandby:
            if (len != 2u) return false;
            mode_ = Mode::Standby;
            return true;
        case ak_lora::kOpSetRegulatorMode:
            return len == 2u;
        case ak_lora::kOpSetPacketType:
            if (len != 2u) return false;
            packet_type_ = static_cast<ak_lora::Sx1280PacketType>(tx[1]);
            return true;
        case ak_lora::kOpSetRfFrequency:
            if (len != 4u) return false;
            freq_hz_ = ak_lora::rf_pll_to_freq_hz(
                (static_cast<uint32_t>(tx[1]) << 16) |
                (static_cast<uint32_t>(tx[2]) << 8) |
                static_cast<uint32_t>(tx[3]));
            return true;
        case ak_lora::kOpSetTxParams:
            if (len != 3u) return false;
            power_reg = tx[1];
            if (power_reg > 23u)
            {
                saw_power_reg_overdrive = true;
            }
            return true;
        case ak_lora::kOpSetBufferBaseAddress:
            if (len != 3u) return false;
            tx_base_ = tx[1];
            rx_base_ = tx[2];
            return true;
        case ak_lora::kOpSetDioIrqParams:
            if (len != 9u) return false;
            dio1_mask_ = static_cast<uint16_t>((tx[3] << 8) | tx[4]);
            return true;
        case ak_lora::kOpWriteBuffer:
            if (len < 2u || static_cast<size_t>(tx[1]) + (len - 2u) > sizeof(fifo_))
            {
                return false;
            }
            if (len > 2u)
            {
                std::memcpy(fifo_ + tx[1], tx + 2u, len - 2u);
            }
            last_tx_len_ = static_cast<uint8_t>(len - 2u);
            return true;
        case ak_lora::kOpReadBuffer:
            if (len < 3u || static_cast<size_t>(tx[1]) + (len - 3u) > sizeof(fifo_))
            {
                return false;
            }
            if (len > 3u)
            {
                std::memcpy(rx + 3u, fifo_ + tx[1], len - 3u);
            }
            return true;
        case ak_lora::kOpGetRxBufferStatus:
            if (len != 4u) return false;
            rx[2] = rx_payload_len_;
            rx[3] = rx_start_ptr_;
            return true;
        case ak_lora::kOpGetIrqStatus:
            if (len != 4u) return false;
            rx[2] = static_cast<uint8_t>((irq_flags_ >> 8) & 0xFFu);
            rx[3] = static_cast<uint8_t>(irq_flags_ & 0xFFu);
            return true;
        case ak_lora::kOpClearIrqStatus:
            if (len != 3u) return false;
            irq_flags_ &= static_cast<uint16_t>(
                ~static_cast<uint16_t>((tx[1] << 8) | tx[2]));
            if ((irq_flags_ & dio1_mask_) == 0u)
            {
                set_gpio_input_level(ak_lora::kPinRadioDio1, false);
            }
            return true;
        case ak_lora::kOpGetPacketStatus:
            if (len != 7u) return false;
            if (packet_type_ == ak_lora::Sx1280PacketType::LoRa)
            {
                rx[2] = last_rssi_raw_;
                rx[3] = static_cast<uint8_t>(last_snr_db_ * 4);
            }
            else
            {
                rx[3] = last_rssi_raw_;
                rx[4] = 0u;
            }
            return true;
        case ak_lora::kOpSetTx:
            if (len != 4u) return false;
            mode_ = Mode::Tx;
            tx_done_at_us_ = clock_.now_us() + 1000u;
            emit_packet();
            return true;
        case ak_lora::kOpSetRx:
            if (len != 4u) return false;
            mode_ = Mode::Rx;
            return true;
        default:
            return false;
        }
    }

    bool gpio_config(uint8_t pin, ak_lora::Esp32S3GpioMode mode,
                     ak_lora::Esp32S3PullMode pull) override
    {
        if (pin >= 49u) return false;
        gpio_cfg_[pin] = {true, mode, pull};
        return true;
    }

    bool gpio_attach_isr(uint8_t pin, ak_lora::Esp32S3IntrEdge edge,
                         ak_lora::Esp32S3IsrHandler handler,
                         void *ctx) override
    {
        if (pin >= 49u || handler == nullptr) return false;
        isr_[pin] = {true, edge, handler, ctx};
        return true;
    }

    bool gpio_read(uint8_t pin) const override
    {
        return pin < 49u ? gpio_levels_[pin] : false;
    }

    void gpio_write(uint8_t pin, bool level) override
    {
        if (pin >= 49u) return;
        const bool prev = gpio_levels_[pin];
        gpio_levels_[pin] = level;

        if (pin == ak_lora::kPinFemTxEnable || pin == ak_lora::kPinFemRxEnable)
        {
            const bool txen = gpio_levels_[ak_lora::kPinFemTxEnable];
            const bool rxen = gpio_levels_[ak_lora::kPinFemRxEnable];
            if (txen && rxen)
            {
                saw_illegal_fem_both_high = true;
            }
            if (fem_history_count < 128u &&
                (fem_history_count == 0u ||
                 fem_history[fem_history_count - 1u].txen != txen ||
                 fem_history[fem_history_count - 1u].rxen != rxen))
            {
                fem_history[fem_history_count++] = {txen, rxen};
            }
        }
        if (pin == ak_lora::kPinRadioReset && prev && !level)
        {
            // Falling edge reset asserts BUSY and clears mode/IRQ state.
            set_gpio_input_level(ak_lora::kPinRadioBusy, true);
            busy_clear_at_us_ = clock_.now_us() + 20u;
            mode_ = Mode::Standby;
            irq_flags_ = 0u;
            set_gpio_input_level(ak_lora::kPinRadioDio1, false);
        }
        else if (pin == ak_lora::kPinRadioReset && !prev && level)
        {
            // Release reset: SX1280 completes boot and drops BUSY low.
            set_gpio_input_level(ak_lora::kPinRadioBusy, false);
        }
    }

    uint32_t timer_now_us() const override { return clock_.now_us(); }
    uint32_t timer_now_ms() const override { return clock_.now_ms(); }

    void set_gpio_input_level(uint8_t pin, bool level)
    {
        if (pin >= 49u) return;
        const bool prev = gpio_levels_[pin];
        gpio_levels_[pin] = level;
        const IsrRecord &rec = isr_[pin];
        if (!rec.attached || rec.handler == nullptr)
        {
            return;
        }
        if (rec.edge == ak_lora::Esp32S3IntrEdge::Rising && !prev && level)
        {
            rec.handler(rec.ctx);
        }
        else if (rec.edge == ak_lora::Esp32S3IntrEdge::Falling && prev && !level)
        {
            rec.handler(rec.ctx);
        }
    }

    void pulse_dio1_irq(uint16_t flags)
    {
        irq_flags_ |= flags;
        set_gpio_input_level(ak_lora::kPinRadioDio1, true);
        // Simulate a brief rising-edge pulse that returns low before poll_dio1.
        set_gpio_input_level(ak_lora::kPinRadioDio1, false);
    }

    void advance_hardware()
    {
        if (gpio_levels_[ak_lora::kPinRadioBusy] &&
            clock_.now_us() >= busy_clear_at_us_)
        {
            set_gpio_input_level(ak_lora::kPinRadioBusy, false);
        }
        if (mode_ == Mode::Tx && clock_.now_us() >= tx_done_at_us_)
        {
            mode_ = Mode::Standby;
            raise_irq(ak_lora::kIrqTxDone);
        }
    }

    void deliver_from_air(const AirPacket &pkt, int8_t path_loss_db,
                          int8_t snr_db, bool corrupt_crc)
    {
        if (!pkt.valid || mode_ != Mode::Rx ||
            pkt.freq_hz != freq_hz_ || pkt.pkt_type != packet_type_)
        {
            return;
        }
        int16_t rssi = static_cast<int16_t>(pkt.tx_power_dbm) - path_loss_db;
        if (rssi < -127) rssi = -127;
        if (rssi > 0) rssi = 0;
        last_rssi_raw_ = static_cast<uint8_t>(-rssi * 2);
        last_snr_db_ = snr_db;

        if (corrupt_crc)
        {
            mode_ = Mode::Standby;
            raise_irq(ak_lora::kIrqRxDone | ak_lora::kIrqCrcError);
            return;
        }
        std::memcpy(fifo_ + rx_base_, pkt.bytes, pkt.len);
        rx_payload_len_ = pkt.len;
        rx_start_ptr_ = rx_base_;
        mode_ = Mode::Standby;
        raise_irq(ak_lora::kIrqRxDone);
    }

    const GpioConfigRecord &gpio_record(uint8_t pin) const { return gpio_cfg_[pin]; }
    const IsrRecord &isr_record(uint8_t pin) const { return isr_[pin]; }
    void set_role_gpio4(bool high) { set_gpio_input_level(ak_lora::kPinRoleSelect, high); }

    bool spi_initialized = false;
    uint8_t spi_host = 0xFFu;
    uint8_t spi_sck = 0xFFu;
    uint8_t spi_mosi = 0xFFu;
    uint8_t spi_miso = 0xFFu;
    uint8_t spi_nss = 0xFFu;
    uint32_t spi_clock_hz = 0u;
    uint8_t spi_mode = 0xFFu;
    uint32_t spi_transfers = 0u;
    uint8_t last_opcode = 0u;
    uint8_t power_reg = 0u;
    bool fail_spi_init = false;
    bool fail_next_spi = false;
    bool saw_power_reg_overdrive = false;
    bool saw_illegal_fem_both_high = false;
    FemEdge fem_history[128] = {};
    size_t fem_history_count = 0u;

private:
    enum class Mode : uint8_t
    {
        Standby = 0,
        Tx = 1,
        Rx = 2,
    };

    void raise_irq(uint16_t flag)
    {
        irq_flags_ |= flag;
        if ((irq_flags_ & dio1_mask_) != 0u)
        {
            set_gpio_input_level(ak_lora::kPinRadioDio1, true);
        }
    }

    void emit_packet()
    {
        if (air_ == nullptr)
        {
            return;
        }
        AirPacket pkt = {};
        pkt.valid = true;
        pkt.freq_hz = freq_hz_;
        pkt.pkt_type = packet_type_;
        pkt.tx_power_dbm = static_cast<int8_t>(static_cast<int16_t>(power_reg) - 18);
        if (pkt.tx_power_dbm > ak_lora::kSx1280MaxDriveDbm)
        {
            air_->saw_overdrive = true;
        }
        pkt.len = last_tx_len_;
        std::memcpy(pkt.bytes, fifo_ + tx_base_, last_tx_len_);
        if (is_tx_node_)
        {
            air_->last_from_tx = pkt;
        }
        else
        {
            air_->last_from_rx = pkt;
        }
    }

    SimClock &clock_;
    AirChannel *air_;
    bool is_tx_node_;
    GpioConfigRecord gpio_cfg_[49] = {};
    IsrRecord isr_[49] = {};
    bool gpio_levels_[49] = {};
    Mode mode_ = Mode::Standby;
    ak_lora::Sx1280PacketType packet_type_ = ak_lora::Sx1280PacketType::LoRa;
    uint32_t freq_hz_ = 0u;
    uint8_t tx_base_ = 0u;
    uint8_t rx_base_ = 0u;
    uint16_t dio1_mask_ = 0u;
    uint16_t irq_flags_ = 0u;
    uint8_t fifo_[ak_lora::kSx1280FifoSize] = {};
    uint8_t last_tx_len_ = 0u;
    uint8_t rx_payload_len_ = 0u;
    uint8_t rx_start_ptr_ = 0u;
    uint8_t last_rssi_raw_ = 120u;
    int8_t last_snr_db_ = 8;
    uint32_t busy_clear_at_us_ = 0u;
    uint32_t tx_done_at_us_ = 0u;
};

void test_init_pin_contract_and_isr_routing()
{
    SimClock clock;
    MockEsp32S3Platform platform(clock, nullptr, true, /*role_gpio4_high=*/true);

    ak_lora::Esp32S3BusConfig bad_cfg;
    bad_cfg.busy_pin = ak_lora::kPinRadioDio1;
    ak_lora::Esp32S3Sx1280Hal bad_hal(platform, bad_cfg);
    check(!bad_hal.init(), "init rejects mismatched pin contract");
    check(!platform.spi_initialized, "SPI bus not initialized on bad pin config");

    ak_lora::Esp32S3BusConfig cfg;
    cfg.compiled_as_rx = false;
    cfg.spi_clock_hz = 40000000u; // Exceeds 18 MHz SX1280 limit -> must clamp.
    ak_lora::Esp32S3Sx1280Hal hal(platform, cfg);
    check(hal.init(), "ESP32-S3 HAL init succeeds with matching Rev A3 config");
    check(platform.spi_initialized, "SPI2 bus initialized");
    check(platform.spi_host == ak_lora::kEsp32S3Spi2HostId, "SPI host is SPI2_HOST");
    check(platform.spi_sck == ak_lora::kPinRadioSck, "SPI SCK == GPIO12");
    check(platform.spi_mosi == ak_lora::kPinRadioMosi, "SPI MOSI == GPIO11");
    check(platform.spi_miso == ak_lora::kPinRadioMiso, "SPI MISO == GPIO13");
    check(platform.spi_nss == ak_lora::kPinRadioNss, "SPI NSS == GPIO10");
    check(platform.spi_mode == ak_lora::kEsp32S3SpiMode0, "SPI mode 0");
    check(platform.spi_clock_hz == ak_lora::kSx1280MaxSpiClockHz,
          "SPI clock clamped to 18 MHz max");

    check(platform.gpio_record(ak_lora::kPinFemTxEnable).mode ==
              ak_lora::Esp32S3GpioMode::Output &&
              platform.gpio_record(ak_lora::kPinFemTxEnable).pull ==
                  ak_lora::Esp32S3PullMode::Down,
          "PA_TXEN configured output pull-down");
    check(platform.gpio_record(ak_lora::kPinFemRxEnable).mode ==
              ak_lora::Esp32S3GpioMode::Output &&
              platform.gpio_record(ak_lora::kPinFemRxEnable).pull ==
                  ak_lora::Esp32S3PullMode::Down,
          "PA_RXEN configured output pull-down");
    check(platform.gpio_record(ak_lora::kPinRoleSelect).mode ==
              ak_lora::Esp32S3GpioMode::Input &&
              platform.gpio_record(ak_lora::kPinRoleSelect).pull ==
                  ak_lora::Esp32S3PullMode::Up,
          "ROLE_SEL configured input pull-up matching R26");
    check(platform.isr_record(ak_lora::kPinRadioBusy).attached &&
              platform.isr_record(ak_lora::kPinRadioBusy).edge ==
                  ak_lora::Esp32S3IntrEdge::Falling,
          "BUSY falling-edge ISR attached on GPIO9");
    check(platform.isr_record(ak_lora::kPinRadioDio1).attached &&
              platform.isr_record(ak_lora::kPinRadioDio1).edge ==
                  ak_lora::Esp32S3IntrEdge::Rising,
          "DIO1 rising-edge ISR attached on GPIO8");
    check(!hal.fem_txen_state() && !hal.fem_rxen_state(),
          "FEM initializes in Shutdown (0/0)");

    // BUSY falling edge ISR increments counter and exposes one-shot flag.
    platform.set_gpio_input_level(ak_lora::kPinRadioBusy, true);
    platform.set_gpio_input_level(ak_lora::kPinRadioBusy, false);
    check(hal.busy_fall_isr_count() == 1u, "BUSY falling edge ISR routed");
    check(hal.consume_busy_fall_pending(), "BUSY pending flag consumed");
    check(!hal.consume_busy_fall_pending(), "BUSY pending flag clears once");

    // DIO1 short rising-edge pulse stays latched until ClearIrqStatus clears it.
    ak_lora::LinkSupervisor sup(0x11223344u, false);
    ak_lora::Sx1280Config rcfg;
    rcfg.tx_drive_dbm = 5;
    ak_lora::Sx1280Driver drv(hal, sup, rcfg);
    check(drv.init(2402000000u) == ak_lora::DrvStatus::Ok, "driver init via ESP32-S3 HAL");
    platform.pulse_dio1_irq(ak_lora::kIrqTxDone);
    check(hal.dio1_isr_count() == 1u, "DIO1 rising edge ISR routed");
    check(hal.dio1_pending() && hal.read_dio1(),
          "DIO1 latched after brief pulse returns low");
    ak_lora::RxResult res = {};
    check(drv.poll_dio1(res) == ak_lora::DrvStatus::Ok &&
              res.event == ak_lora::RadioEvent::TxDone,
          "poll_dio1 handles latched DIO1 pulse");
    check(!hal.dio1_pending() && !hal.read_dio1(),
          "DIO1 latch clears automatically after ClearIrqStatus");
}

void test_fem_table_pa_clamp_and_role_latch()
{
    SimClock clock;
    MockEsp32S3Platform platform(clock, nullptr, true, /*role_gpio4_high=*/true);
    ak_lora::Esp32S3BusConfig cfg;
    cfg.compiled_as_rx = false;
    ak_lora::Esp32S3Sx1280Hal hal(platform, cfg);
    check(hal.init(), "HAL init ok");

    // Illegal (1,1) rejected and forced to (0,0).
    hal.write_fem_pins(true, false);
    check(hal.fem_txen_state() && !hal.fem_rxen_state(), "FEM Transmit (1/0)");
    hal.write_fem_pins(false, true);
    check(!hal.fem_txen_state() && hal.fem_rxen_state(), "FEM Receive (0/1)");
    // Verify break-before-make Shutdown (0/0) occurred between (1/0) and (0/1).
    bool saw_bbm = false;
    for (size_t i = 2u; i < platform.fem_history_count; ++i)
    {
        const FemEdge a = platform.fem_history[i - 2u];
        const FemEdge b = platform.fem_history[i - 1u];
        const FemEdge c = platform.fem_history[i];
        if (a.txen && !a.rxen && !b.txen && !b.rxen && !c.txen && c.rxen)
        {
            saw_bbm = true;
            break;
        }
    }
    check(saw_bbm, "break-before-make 1/0 -> 0/0 -> 0/1 observed");
    hal.write_fem_pins(true, true);
    check(!hal.fem_txen_state() && !hal.fem_rxen_state(),
          "illegal 1/1 forced to 0/0");
    check(hal.fem_violation_count() == 1u, "FEM violation counted");
    check(!platform.saw_illegal_fem_both_high, "RFX2401C pins never both high");

    // Raw SetTx blocked while FEM is not in Transmit (1/0).
    uint8_t set_tx_cmd[4] = {};
    uint8_t rx_buf[9] = {};
    ak_lora::build_set_tx(ak_lora::PeriodBase::Ms1, 0u, set_tx_cmd, sizeof(set_tx_cmd));
    check(!hal.spi_transfer(set_tx_cmd, rx_buf, sizeof(set_tx_cmd)),
          "raw SetTx refused while FEM Shutdown");
    check(hal.fem_violation_count() == 2u, "unsafe SetTx counted");

    // Driver-level +5 dBm clamp AND HAL defense-in-depth rejection of reg > 23.
    ak_lora::LinkSupervisor sup(0x22334455u, false);
    ak_lora::Sx1280Config rcfg;
    rcfg.tx_drive_dbm = 20; // Overdrive request must clamp to +5 dBm (reg 23).
    ak_lora::Sx1280Driver drv(hal, sup, rcfg);
    check(drv.init(2402000000u) == ak_lora::DrvStatus::Ok, "init ok with clamped drive");
    check(drv.applied_tx_drive_dbm() == 5, "driver clamped +20 dBm to +5 dBm");
    check(platform.power_reg == 23u, "SX1280 power register == 23 (+5 dBm)");

    uint8_t bad_pwr[3] = {ak_lora::kOpSetTxParams, 24u,
                          static_cast<uint8_t>(ak_lora::RampTime::Us20)};
    check(!hal.spi_transfer(bad_pwr, rx_buf, sizeof(bad_pwr)),
          "HAL rejects raw SetTxParams reg 24 (+6 dBm)");
    check(hal.pa_clamp_reject_count() == 1u, "PA clamp rejection counted");
    check(!platform.saw_power_reg_overdrive, "SX1280 never saw reg > 23");

    // Runtime GPIO4 mismatch permanently latches RoleFault and forces 0/0.
    hal.write_fem_pins(true, false);
    platform.set_role_gpio4(false); // Low mismatches TX role.
    check(!hal.read_role_gpio4(), "GPIO4 read reflects low level");
    check(hal.role_fault_latched(), "RoleFault latched on HAL");
    check(!hal.fem_txen_state() && !hal.fem_rxen_state(), "FEM forced to 0/0");
    platform.set_role_gpio4(true); // Returning high must NOT clear latch.
    check(hal.role_fault_latched(), "RoleFault stays latched after GPIO4 restored");
    hal.write_fem_pins(true, false);
    check(!hal.fem_txen_state() && !hal.fem_rxen_state(),
          "FEM write refused after RoleFault latch");
    check(!hal.spi_transfer(bad_pwr, rx_buf, 2u),
          "SPI transfer refused after RoleFault latch");

    // Boot-time mismatch on RX role (GPIO4=1) fails init() and latches fault.
    MockEsp32S3Platform rx_plat(clock, nullptr, false, /*role_gpio4_high=*/true);
    ak_lora::Esp32S3BusConfig rx_cfg;
    rx_cfg.compiled_as_rx = true;
    ak_lora::Esp32S3Sx1280Hal rx_hal(rx_plat, rx_cfg);
    check(!rx_hal.init(), "RX HAL init fails on GPIO4 high mismatch");
    check(rx_hal.role_fault_latched(), "RX RoleFault latched at boot");
    check(!rx_hal.fem_txen_state() && !rx_hal.fem_rxen_state(),
          "RX FEM remains 0/0 at boot mismatch");
}

void step_1ms(SimClock &clock, AirChannel &air,
              MockEsp32S3Platform &tx_plat, ak_lora::TxBridge &tx,
              MockEsp32S3Platform &rx_plat, ak_lora::RxBridge &rx,
              ak_lora::TxHostOutput &tx_out, ak_lora::RxFcOutput &rx_out)
{
    clock.advance_ms(1u);
    tx_plat.advance_hardware();
    rx_plat.advance_hardware();

    if (air.last_from_tx.valid)
    {
        AirPacket pkt = air.last_from_tx;
        air.last_from_tx.valid = false;
        if (air.drop_next_uplink_akp_data && AirChannel::is_akp_data(pkt))
        {
            air.drop_next_uplink_akp_data = false;
            ++air.dropped;
        }
        else
        {
            bool corrupt = false;
            if (air.crc_next_tx_to_rx)
            {
                air.crc_next_tx_to_rx = false;
                corrupt = true;
                ++air.crc_corrupted;
            }
            rx_plat.deliver_from_air(pkt, air.path_loss_db, air.base_snr_db, corrupt);
        }
    }
    if (air.last_from_rx.valid)
    {
        AirPacket pkt = air.last_from_rx;
        air.last_from_rx.valid = false;
        tx_plat.deliver_from_air(pkt, air.path_loss_db, air.base_snr_db, false);
    }

    (void)tx.tick(clock.now_ms(), tx_out);
    (void)rx.tick(clock.now_ms(), rx_out);
}

void test_esp32s3_two_node_bridge_and_telemetry(bool dump_telemetry)
{
    SimClock clock;
    AirChannel air;
    MockEsp32S3Platform tx_plat(clock, &air, true, /*role_gpio4_high=*/true);
    MockEsp32S3Platform rx_plat(clock, &air, false, /*role_gpio4_high=*/false);

    ak_lora::Esp32S3BusConfig tx_bus;
    tx_bus.compiled_as_rx = false;
    ak_lora::Esp32S3BusConfig rx_bus;
    rx_bus.compiled_as_rx = true;

    ak_lora::Esp32S3Sx1280Hal tx_hal(tx_plat, tx_bus);
    ak_lora::Esp32S3Sx1280Hal rx_hal(rx_plat, rx_bus);
    check(tx_hal.init(), "E2E TX ESP32-S3 HAL init");
    check(rx_hal.init(), "E2E RX ESP32-S3 HAL init");

    ak_lora::BridgeConfig bcfg;
    bcfg.link_id = 0x51A02027u;
    bcfg.tx_drive_dbm = 12; // Must clamp to +5 dBm.
    bcfg.telemetry_interval_slots = 3u;
    bcfg.akp_chunk_bytes = 32u;
    bcfg.akp_retry_ms = 25u;

    ak_lora::TxBridge tx(tx_hal, bcfg);
    ak_lora::RxBridge rx(rx_hal, bcfg);
    check(tx.init(clock.now_ms()) == ak_lora::DrvStatus::Ok, "E2E TX bridge init");
    check(rx.init(clock.now_ms()) == ak_lora::DrvStatus::Ok, "E2E RX bridge init");
    check(tx.applied_tx_drive_dbm() == 5, "E2E TX clamped to +5 dBm");
    check(rx.applied_tx_drive_dbm() == 5, "E2E RX clamped to +5 dBm");

    uint16_t rc[ak_lora::kRcChannelCount] = {};
    ak_lora::fill_failsafe_channels(rc);
    rc[2] = 1100u;
    rc[5] = 1750u;
    uint8_t crsf_rc[ak_lora::kCrsfRcFrameBytes] = {};
    ak_lora::encode_crsf_rc_frame(rc, crsf_rc, sizeof(crsf_rc));
    tx.feed_host_bytes(crsf_rc, sizeof(crsf_rc), clock.now_ms());

    if (dump_telemetry)
    {
        std::printf("{\n  \"source\": \"test_ak_lora_esp32s3_hal\",\n");
        std::printf("  \"hardware_status\": \"host_simulation_only\",\n");
        std::printf("  \"events\": [\n");
    }
    bool first_event = true;
    auto emit_sep = [&]() {
        if (!first_event)
        {
            std::printf(",\n");
        }
        first_event = false;
    };

    // Multi-chunk AKP request/reply with one injected uplink data drop and one CRC error.
    uint8_t akp_payload[80] = {};
    for (size_t i = 0u; i < sizeof(akp_payload); ++i)
    {
        akp_payload[i] = static_cast<uint8_t>((i * 5u + 3u) & 0xFFu);
    }
    uint8_t akp_req[ak_lora::kAkpMaxFrameBytes] = {};
    const size_t akp_req_len = ak_lora::encode_akp_frame(0x21u, akp_payload, sizeof(akp_payload),
                                                         akp_req, sizeof(akp_req));
    uint8_t akp_rsp[ak_lora::kAkpMaxFrameBytes] = {};
    const size_t akp_rsp_len = ak_lora::encode_akp_frame(0xA1u, akp_payload, 48u,
                                                         akp_rsp, sizeof(akp_rsp));

    bool req_sent = false;
    uint32_t req_sent_ms = 0u;
    bool req_acked_by_fc = false;
    bool rsp_received = false;
    uint32_t link_stats_count = 0u;
    uint32_t rc_rx_count = 0u;
    uint32_t crc_events_emitted = 0u;

    for (int ms = 0; ms < 420; ++ms)
    {
        if (ms > 0 && ms % 20 == 0)
        {
            tx.feed_host_bytes(crsf_rc, sizeof(crsf_rc), clock.now_ms());
        }
        if (ms == 40 && !req_sent)
        {
            air.drop_next_uplink_akp_data = true;
            air.crc_next_tx_to_rx = true;
            tx.feed_host_bytes(akp_req, akp_req_len, clock.now_ms());
            req_sent = true;
            req_sent_ms = clock.now_ms();
            if (dump_telemetry)
            {
                emit_sep();
                std::printf(
                    "    {\"type\": \"akp_tx\", \"t_ms\": %u, \"msg_id\": 1, \"bytes\": %zu}",
                    req_sent_ms, akp_req_len);
            }
        }

        ak_lora::TxHostOutput tx_out;
        ak_lora::RxFcOutput rx_out;
        step_1ms(clock, air, tx_plat, tx, rx_plat, rx, tx_out, rx_out);

        if (rx_out.has_rc)
        {
            ++rc_rx_count;
            if (dump_telemetry)
            {
                emit_sep();
                std::printf(
                    "    {\"type\": \"rc_rx\", \"t_ms\": %u, \"failsafe\": %s}",
                    clock.now_ms(), rx_out.failsafe ? "true" : "false");
            }
        }
        if (rx_out.has_akp && !req_acked_by_fc)
        {
            req_acked_by_fc =
                rx_out.akp_len == akp_req_len &&
                std::memcmp(rx_out.akp_frame, akp_req, akp_req_len) == 0;
            rx.feed_fc_bytes(akp_rsp, akp_rsp_len, clock.now_ms());
        }
        if (tx_out.has_akp && !rsp_received)
        {
            rsp_received =
                tx_out.akp_len == akp_rsp_len &&
                std::memcmp(tx_out.akp_frame, akp_rsp, akp_rsp_len) == 0;
            if (dump_telemetry && rsp_received)
            {
                emit_sep();
                std::printf(
                    "    {\"type\": \"akp_done\", \"t_ms\": %u, \"msg_id\": 1, "
                    "\"rtt_ms\": %u, \"retries\": %u, \"bytes\": %zu}",
                    clock.now_ms(), clock.now_ms() - req_sent_ms,
                    tx.akp_sender().retries(), tx_out.akp_len);
            }
        }
        if (tx_out.has_link_stats)
        {
            ++link_stats_count;
            if (dump_telemetry)
            {
                emit_sep();
                std::printf(
                    "    {\"type\": \"link_stats\", \"t_ms\": %u, "
                    "\"rssi_dbm\": %d, \"snr_db\": %d, \"uplink_lq\": %u, "
                    "\"downlink_lq\": %u, \"tx_drive_dbm\": %d}",
                    clock.now_ms(),
                    static_cast<int>(tx_out.link_stats.rssi_dbm),
                    static_cast<int>(tx_out.link_stats.snr_db),
                    static_cast<unsigned>(tx_out.link_stats.uplink_lq),
                    static_cast<unsigned>(tx_out.link_stats.downlink_lq),
                    static_cast<int>(tx_out.link_stats.tx_drive_dbm));
            }
        }
        if (air.crc_corrupted > crc_events_emitted)
        {
            crc_events_emitted = air.crc_corrupted;
            if (dump_telemetry)
            {
                emit_sep();
                std::printf("    {\"type\": \"crc_error\", \"t_ms\": %u}", clock.now_ms());
            }
        }
    }

    if (dump_telemetry)
    {
        emit_sep();
        std::printf(
            "    {\"type\": \"safety_summary\", \"fem_violations\": %u, "
            "\"pa_clamp_rejects\": %u, \"role_faults\": %u}\n",
            tx_hal.fem_violation_count() + rx_hal.fem_violation_count(),
            tx_hal.pa_clamp_reject_count() + rx_hal.pa_clamp_reject_count(),
            (tx_hal.role_fault_latched() || rx_hal.role_fault_latched()) ? 1u : 0u);
        std::printf("  ]\n}\n");
    }

    check(rc_rx_count >= 10u, "E2E RC frames delivered via ESP32-S3 HAL");
    check(link_stats_count >= 2u, "E2E link stats delivered via ESP32-S3 HAL");
    check(req_acked_by_fc, "E2E multi-chunk AKP request survived drop+CRC error");
    check(rsp_received, "E2E multi-chunk AKP reply received at host");
    check(tx.akp_sender().retries() >= 1u, "E2E AKP sender performed ARQ retry");
    check(!air.saw_overdrive && !tx_plat.saw_power_reg_overdrive &&
              !rx_plat.saw_power_reg_overdrive,
          "E2E no +5 dBm PA overdrive observed");
    check(!tx_plat.saw_illegal_fem_both_high && !rx_plat.saw_illegal_fem_both_high,
          "E2E RFX2401C pins never both high");
    check(tx_hal.fem_violation_count() == 0u && rx_hal.fem_violation_count() == 0u,
          "E2E zero FEM violations");
    check(tx_hal.dio1_isr_count() > 10u && rx_hal.dio1_isr_count() > 10u,
          "E2E DIO1 ISRs fired on both nodes");
}

} // namespace

int main(int argc, char **argv)
{
    bool dump_telemetry = false;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--dump-telemetry") == 0)
        {
            dump_telemetry = true;
        }
        else
        {
            std::fprintf(stderr, "unknown argument: %s\n", argv[i]);
            return EXIT_FAILURE;
        }
    }

    if (!dump_telemetry)
    {
        test_init_pin_contract_and_isr_routing();
        test_fem_table_pa_clamp_and_role_latch();
    }
    test_esp32s3_two_node_bridge_and_telemetry(dump_telemetry);

    if (!dump_telemetry && failures == 0)
    {
        std::printf("OK\n");
    }
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
