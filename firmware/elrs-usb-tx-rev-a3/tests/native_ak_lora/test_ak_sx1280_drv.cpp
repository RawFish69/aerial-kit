// Host mock SX1280 + RF air channel test harness for AK-Link 2.4.
// Verifies SPI command framing, RFX2401C Table 6 FEM switching, BUSY timeout
// shutdown, DIO1 IRQ dispatch, bind handshake, multi-chunk AKP tunnel
// reassembly, frequency hopping, LQ/failsafe recovery, and role-switch faults.

#include "ak_sx1280_drv.h"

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

struct MockAirChannel
{
    AirPacket last = {};
    int8_t path_loss_db = 40;
    int8_t base_snr_db = 9;
    bool drop_next = false;
    bool corrupt_crc_next = false;
    bool header_err_next = false;
    bool saw_overdrive = false;
    uint32_t tx_count = 0u;
    uint32_t delivered_count = 0u;
    uint32_t dropped_count = 0u;

    void reset_events()
    {
        drop_next = false;
        corrupt_crc_next = false;
        header_err_next = false;
        last = {};
    }
};

struct FemEdge
{
    bool txen;
    bool rxen;
};

class MockSx1280Node final : public ak_lora::Sx1280Hal
{
public:
    MockSx1280Node(SimClock &clock, MockAirChannel &air, bool gpio4_high)
        : clock_(clock), air_(air), role_gpio4_(gpio4_high)
    {
    }

    // Sx1280Hal implementation.
    bool spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len) override
    {
        if (fail_next_spi_)
        {
            fail_next_spi_ = false;
            return false;
        }
        if (tx == nullptr || rx == nullptr || len == 0u)
        {
            return false;
        }
        std::memset(rx, 0, len);
        rx[0] = chip_status();
        const uint8_t op = tx[0];
        last_opcode = op;
        ++spi_ops;

        switch (op)
        {
        case ak_lora::kOpSetStandby:
            if (len != 2u)
            {
                return false;
            }
            standby_mode = tx[1];
            mode = Mode::Standby;
            ++standby_count;
            break;

        case ak_lora::kOpSetRegulatorMode:
            if (len != 2u)
            {
                return false;
            }
            regulator_mode = tx[1];
            break;

        case ak_lora::kOpSetPacketType:
            if (len != 2u)
            {
                return false;
            }
            packet_type = static_cast<ak_lora::Sx1280PacketType>(tx[1]);
            break;

        case ak_lora::kOpSetRfFrequency:
            if (len != 4u)
            {
                return false;
            }
            rf_pll = (static_cast<uint32_t>(tx[1]) << 16) |
                     (static_cast<uint32_t>(tx[2]) << 8) |
                     static_cast<uint32_t>(tx[3]);
            freq_hz = ak_lora::rf_pll_to_freq_hz(rf_pll);
            break;

        case ak_lora::kOpSetTxParams:
            if (len != 3u)
            {
                return false;
            }
            power_reg = tx[1];
            ramp_time = tx[2];
            if (power_reg > 23u)
            {
                saw_power_reg_violation = true;
            }
            break;

        case ak_lora::kOpSetBufferBaseAddress:
            if (len != 3u)
            {
                return false;
            }
            tx_base_addr = tx[1];
            rx_base_addr = tx[2];
            break;

        case ak_lora::kOpSetDioIrqParams:
            if (len != 9u)
            {
                return false;
            }
            irq_enable_mask = static_cast<uint16_t>((tx[1] << 8) | tx[2]);
            dio1_mask = static_cast<uint16_t>((tx[3] << 8) | tx[4]);
            break;

        case ak_lora::kOpWriteBuffer:
            if (len < 2u || static_cast<size_t>(tx[1]) + (len - 2u) > sizeof(fifo))
            {
                return false;
            }
            if (len > 2u)
            {
                std::memcpy(fifo + tx[1], tx + 2u, len - 2u);
            }
            last_tx_len = static_cast<uint8_t>(len - 2u);
            break;

        case ak_lora::kOpReadBuffer:
            if (len < 3u || static_cast<size_t>(tx[1]) + (len - 3u) > sizeof(fifo))
            {
                return false;
            }
            rx[1] = chip_status();
            rx[2] = chip_status();
            if (len > 3u)
            {
                std::memcpy(rx + 3u, fifo + tx[1], len - 3u);
            }
            break;

        case ak_lora::kOpGetRxBufferStatus:
            if (len != 4u)
            {
                return false;
            }
            rx[1] = chip_status();
            rx[2] = rx_payload_len;
            rx[3] = rx_start_ptr;
            break;

        case ak_lora::kOpGetIrqStatus:
            if (len != 4u)
            {
                return false;
            }
            rx[1] = chip_status();
            rx[2] = static_cast<uint8_t>((irq_flags >> 8) & 0xFFu);
            rx[3] = static_cast<uint8_t>(irq_flags & 0xFFu);
            break;

        case ak_lora::kOpClearIrqStatus:
            if (len != 3u)
            {
                return false;
            }
            irq_flags = static_cast<uint16_t>(
                irq_flags & ~static_cast<uint16_t>((tx[1] << 8) | tx[2]));
            break;

        case ak_lora::kOpGetPacketStatus:
            if (len != 7u)
            {
                return false;
            }
            rx[1] = chip_status();
            std::memcpy(rx + 2u, pkt_status_raw, sizeof(pkt_status_raw));
            break;

        case ak_lora::kOpSetTx:
            if (len != 4u)
            {
                return false;
            }
            mode = Mode::Tx;
            tx_period_base = tx[1];
            tx_timeout_count = static_cast<uint16_t>((tx[2] << 8) | tx[3]);
            emit_packet_to_air();
            irq_flags |= ak_lora::kIrqTxDone;
            break;

        case ak_lora::kOpSetRx:
            if (len != 4u)
            {
                return false;
            }
            mode = Mode::Rx;
            rx_period_base = tx[1];
            rx_timeout_count = static_cast<uint16_t>((tx[2] << 8) | tx[3]);
            break;

        default:
            return false;
        }
        return true;
    }

    bool read_busy() const override
    {
        ++busy_polls;
        if (force_busy_stuck)
        {
            if (busy_tick_us > 0u)
            {
                clock_.advance_us(busy_tick_us);
            }
            return true;
        }
        if (busy_remaining_us > 0u)
        {
            const uint32_t step = busy_tick_us > 0u ? busy_tick_us : 100u;
            clock_.advance_us(step);
            if (step >= busy_remaining_us)
            {
                busy_remaining_us = 0u;
                return false;
            }
            busy_remaining_us -= step;
            return true;
        }
        return false;
    }

    bool read_dio1() const override
    {
        return (irq_flags & dio1_mask) != 0u;
    }

    bool read_role_gpio4() const override { return role_gpio4_; }

    void write_fem_pins(bool txen, bool rxen) override
    {
        if (txen && rxen)
        {
            saw_fem_both_high = true;
        }
        if ((fem_txen && rxen) || (fem_rxen && txen))
        {
            saw_fem_direct_swap = true;
        }
        fem_txen = txen;
        fem_rxen = rxen;
        if (fem_trace_len < kMaxFemTrace)
        {
            fem_trace[fem_trace_len++] = {txen, rxen};
        }
    }

    void write_reset(bool high) override
    {
        if (!high)
        {
            reset_low_seen = true;
        }
        else if (reset_low_seen)
        {
            ++reset_count;
            reset_low_seen = false;
            irq_flags = 0u;
            mode = Mode::Standby;
        }
    }

    uint32_t now_us() const override { return clock_.now_us(); }
    uint32_t now_ms() const override { return clock_.now_ms(); }

    // Test-harness helpers.
    void set_role_gpio4(bool high) { role_gpio4_ = high; }
    void fail_next_spi() { fail_next_spi_ = true; }
    void set_busy_delay_us(uint32_t delay_us, uint32_t tick_us = 100u)
    {
        busy_remaining_us = delay_us;
        busy_tick_us = tick_us;
    }
    void clear_fem_trace()
    {
        fem_trace_len = 0u;
        saw_fem_both_high = false;
        saw_fem_direct_swap = false;
    }

    void deliver_from_air(MockAirChannel &air)
    {
        const AirPacket &pkt = air.last;
        if (!pkt.valid)
        {
            return;
        }
        if (air.drop_next)
        {
            air.drop_next = false;
            ++air.dropped_count;
            return;
        }
        if (mode != Mode::Rx || !fem_rxen || fem_txen)
        {
            return;
        }
        if (pkt.pkt_type != packet_type)
        {
            return;
        }
        // Treat PLL steps within 1 kHz as tuned to the same RF channel.
        const int64_t diff = static_cast<int64_t>(freq_hz) - static_cast<int64_t>(pkt.freq_hz);
        if (diff > 1000 || diff < -1000)
        {
            return;
        }

        // Compute realistic SX1280 RSSI/SNR status bytes.
        int32_t rssi = static_cast<int32_t>(pkt.tx_power_dbm) - air.path_loss_db;
        if (rssi < -127)
        {
            rssi = -127;
        }
        if (rssi > 0)
        {
            rssi = 0;
        }
        std::memset(pkt_status_raw, 0, sizeof(pkt_status_raw));
        if (packet_type == ak_lora::Sx1280PacketType::LoRa)
        {
            pkt_status_raw[0] = static_cast<uint8_t>((-rssi) * 2);
            pkt_status_raw[1] = static_cast<uint8_t>(air.base_snr_db * 4);
        }
        else
        {
            pkt_status_raw[1] = static_cast<uint8_t>((-rssi) * 2);
            pkt_status_raw[2] = air.corrupt_crc_next ? 0x04u : 0x00u;
        }

        if (air.header_err_next)
        {
            air.header_err_next = false;
            irq_flags |= ak_lora::kIrqHeaderError;
            return;
        }
        if (air.corrupt_crc_next)
        {
            air.corrupt_crc_next = false;
            // On real SX1280 silicon, CRC failure raises both RxDone and CrcError.
            irq_flags |= ak_lora::kIrqRxDone | ak_lora::kIrqCrcError;
            return;
        }

        rx_start_ptr = rx_base_addr;
        rx_payload_len = pkt.len;
        if (static_cast<size_t>(rx_start_ptr) + pkt.len <= sizeof(fifo))
        {
            std::memcpy(fifo + rx_start_ptr, pkt.bytes, pkt.len);
        }
        irq_flags |= ak_lora::kIrqRxDone;
        ++air.delivered_count;
    }

    enum class Mode : uint8_t
    {
        Standby = 0,
        Tx = 1,
        Rx = 2,
    };

    static constexpr size_t kMaxFemTrace = 64u;

    Mode mode = Mode::Standby;
    uint8_t standby_mode = 0u;
    uint8_t regulator_mode = 0u;
    ak_lora::Sx1280PacketType packet_type = ak_lora::Sx1280PacketType::LoRa;
    uint32_t rf_pll = 0u;
    uint32_t freq_hz = 0u;
    uint8_t power_reg = 0u;
    uint8_t ramp_time = 0u;
    uint8_t tx_base_addr = 0u;
    uint8_t rx_base_addr = 0u;
    uint16_t irq_enable_mask = 0u;
    uint16_t dio1_mask = 0u;
    uint16_t irq_flags = 0u;
    uint8_t tx_period_base = 0u;
    uint16_t tx_timeout_count = 0u;
    uint8_t rx_period_base = 0u;
    uint16_t rx_timeout_count = 0u;
    uint8_t last_tx_len = 0u;
    uint8_t rx_payload_len = 0u;
    uint8_t rx_start_ptr = 0u;
    uint8_t pkt_status_raw[5] = {};
    uint8_t fifo[ak_lora::kSx1280FifoSize] = {};

    bool fem_txen = false;
    bool fem_rxen = false;
    bool saw_fem_both_high = false;
    bool saw_fem_direct_swap = false;
    bool saw_power_reg_violation = false;
    FemEdge fem_trace[kMaxFemTrace] = {};
    size_t fem_trace_len = 0u;

    bool force_busy_stuck = false;
    mutable uint32_t busy_remaining_us = 0u;
    uint32_t busy_tick_us = 100u;
    mutable uint32_t busy_polls = 0u;
    uint32_t spi_ops = 0u;
    uint32_t standby_count = 0u;
    uint32_t reset_count = 0u;
    uint8_t last_opcode = 0u;

private:
    uint8_t chip_status() const
    {
        return static_cast<uint8_t>(mode) << 5;
    }

    void emit_packet_to_air()
    {
        if (!fem_txen || fem_rxen)
        {
            return;
        }
        const int8_t power_dbm = static_cast<int8_t>(static_cast<int16_t>(power_reg) - 18);
        if (power_dbm < ak_lora::kSx1280MinDriveDbm ||
            power_dbm > ak_lora::kSx1280MaxDriveDbm)
        {
            air_.saw_overdrive = true;
        }
        air_.last.valid = true;
        air_.last.freq_hz = freq_hz;
        air_.last.pkt_type = packet_type;
        air_.last.tx_power_dbm = power_dbm;
        air_.last.len = last_tx_len;
        if (last_tx_len > 0u &&
            static_cast<size_t>(tx_base_addr) + last_tx_len <= sizeof(fifo))
        {
            std::memcpy(air_.last.bytes, fifo + tx_base_addr, last_tx_len);
        }
        ++air_.tx_count;
    }

    SimClock &clock_;
    MockAirChannel &air_;
    bool role_gpio4_;
    bool fail_next_spi_ = false;
    bool reset_low_seen = false;
};

void transfer_air_packet(ak_lora::Sx1280Driver &tx_drv,
                         MockSx1280Node &tx_node,
                         ak_lora::Sx1280Driver &rx_drv,
                         MockSx1280Node &rx_node,
                         MockAirChannel &air,
                         ak_lora::PacketType type,
                         uint16_t seq,
                         uint8_t flags,
                         const uint8_t *payload,
                         size_t payload_len,
                         ak_lora::RxResult &rx_res)
{
    check(rx_drv.start_receive() == ak_lora::DrvStatus::Ok, "rx start_receive ok");
    check(tx_drv.transmit_frame(type, seq, flags, payload, payload_len) == ak_lora::DrvStatus::Ok,
          "tx transmit_frame ok");
    rx_node.deliver_from_air(air);
    ak_lora::RxResult tx_res = {};
    check(tx_drv.poll_dio1(tx_res) == ak_lora::DrvStatus::Ok, "tx poll_dio1 ok");
    check(tx_res.event == ak_lora::RadioEvent::TxDone, "tx TxDone event");
    check(tx_drv.fem_mode() == ak_lora::FemMode::Shutdown, "tx FEM shutdown after TxDone");
    check(rx_drv.poll_dio1(rx_res) == ak_lora::DrvStatus::Ok, "rx poll_dio1 ok");
    check(!tx_node.saw_fem_both_high && !rx_node.saw_fem_both_high, "never TXEN+RXEN high");
    check(!tx_node.saw_fem_direct_swap && !rx_node.saw_fem_direct_swap, "break-before-make FEM");
    check(!tx_node.saw_power_reg_violation && !air.saw_overdrive, "PA drive clamped <= +5 dBm");
}

void test_command_builders_and_clamps()
{
    uint8_t buf[32] = {};
    check(ak_lora::build_set_standby(ak_lora::StandbyMode::Xosc, buf, sizeof(buf)) == 2u &&
              buf[0] == 0x80u && buf[1] == 0x01u,
          "SetStandby XOSC framing");
    check(ak_lora::build_set_packet_type(ak_lora::Sx1280PacketType::LoRa, buf, sizeof(buf)) == 2u &&
              buf[0] == 0x8Au && buf[1] == 0x01u,
          "SetPacketType LoRa framing");
    check(ak_lora::build_set_packet_type(ak_lora::Sx1280PacketType::Flrc, buf, sizeof(buf)) == 2u &&
              buf[0] == 0x8Au && buf[1] == 0x03u,
          "SetPacketType FLRC framing");
    check(ak_lora::build_set_packet_type(static_cast<ak_lora::Sx1280PacketType>(0x00),
                                         buf, sizeof(buf)) == 0u,
          "SetPacketType GFSK rejected");

    const uint32_t pll = ak_lora::freq_hz_to_rf_pll(2440000000u);
    const uint32_t rt_hz = ak_lora::rf_pll_to_freq_hz(pll);
    const uint32_t err_hz = rt_hz > 2440000000u ? rt_hz - 2440000000u : 2440000000u - rt_hz;
    check(err_hz < 200u, "52MHz RF PLL round-trip < 200 Hz");
    check(ak_lora::build_set_rf_frequency(2440000000u, buf, sizeof(buf)) == 4u &&
              buf[0] == 0x86u && buf[1] == static_cast<uint8_t>((pll >> 16) & 0xFFu),
          "SetRfFrequency framing");
    check(ak_lora::build_set_rf_frequency(2399000000u, buf, sizeof(buf)) == 0u,
          "below-ISM frequency rejected");
    check(ak_lora::build_set_rf_frequency(2484000000u, buf, sizeof(buf)) == 0u,
          "above-ISM frequency rejected");

    check(ak_lora::build_set_tx_params(-30, ak_lora::RampTime::Us10, buf, sizeof(buf)) == 3u &&
              buf[0] == 0x8Eu && buf[1] == 0u && buf[2] == 0x80u,
          "SetTxParams low clamp -> reg 0");
    check(ak_lora::build_set_tx_params(0, ak_lora::RampTime::Us20, buf, sizeof(buf)) == 3u &&
              buf[1] == 18u && buf[2] == 0xE0u,
          "SetTxParams 0 dBm -> reg 18");
    check(ak_lora::build_set_tx_params(13, ak_lora::RampTime::Us20, buf, sizeof(buf)) == 3u &&
              buf[1] == 23u,
          "SetTxParams +13 dBm clamped -> reg 23 (+5 dBm)");
    check(ak_lora::build_set_tx_params(127, ak_lora::RampTime::Us20, buf, sizeof(buf)) == 3u &&
              buf[1] == 23u,
          "SetTxParams +127 dBm clamped -> reg 23 (+5 dBm)");

    check(ak_lora::build_set_buffer_base_address(0x00u, 0x80u, buf, sizeof(buf)) == 3u &&
              buf[0] == 0x8Fu && buf[1] == 0x00u && buf[2] == 0x80u,
          "SetBufferBaseAddress framing");
    const uint8_t sample[] = {0xDEu, 0xADu};
    check(ak_lora::build_write_buffer(255u, sample, sizeof(sample), buf, sizeof(buf)) == 0u,
          "WriteBuffer overflow rejected");
    check(ak_lora::build_read_buffer_cmd(255u, 2u, buf, sizeof(buf)) == 0u,
          "ReadBuffer overflow rejected");
    check(ak_lora::build_read_buffer_cmd(4u, 2u, buf, sizeof(buf)) == 5u &&
              buf[0] == 0x1Bu && buf[1] == 4u && buf[2] == 0x00u,
          "ReadBuffer includes status NOP byte");
    check(ak_lora::build_set_tx(ak_lora::PeriodBase::Ms1, 0x0123u, buf, sizeof(buf)) == 4u &&
              buf[0] == 0x83u && buf[1] == 0x02u && buf[2] == 0x01u && buf[3] == 0x23u,
          "SetTx framing");
    check(ak_lora::build_set_rx(ak_lora::PeriodBase::Ms1, 0xFFFFu, buf, sizeof(buf)) == 4u &&
              buf[0] == 0x82u && buf[2] == 0xFFu && buf[3] == 0xFFu,
          "SetRx continuous framing");
    check(ak_lora::build_get_irq_status_cmd(buf, sizeof(buf)) == 4u && buf[0] == 0x15u,
          "GetIrqStatus framing");
    check(ak_lora::build_clear_irq_status(0x4042u, buf, sizeof(buf)) == 3u &&
              buf[0] == 0x97u && buf[1] == 0x40u && buf[2] == 0x42u,
          "ClearIrqStatus framing");

    const uint8_t lora_raw[5] = {120u, 36u, 0u, 0u, 0u};
    const auto lora_st = ak_lora::decode_packet_status(ak_lora::Sx1280PacketType::LoRa, lora_raw);
    check(lora_st.valid && lora_st.rssi_dbm == -60 && lora_st.snr_db == 9,
          "LoRa GetPacketStatus decode");

    const uint8_t flrc_raw[5] = {0u, 110u, 0x02u, 0u, 0u};
    const auto flrc_st = ak_lora::decode_packet_status(ak_lora::Sx1280PacketType::Flrc, flrc_raw);
    check(flrc_st.valid && flrc_st.rssi_dbm == -55 && flrc_st.snr_db == 0 && flrc_st.errors == 2u,
          "FLRC GetPacketStatus decode");

    const uint8_t neg_snr_raw[5] = {190u, static_cast<uint8_t>(-28), 0u, 0u, 0u};
    const auto neg_st = ak_lora::decode_packet_status(ak_lora::Sx1280PacketType::LoRa, neg_snr_raw);
    check(neg_st.valid && neg_st.rssi_dbm == -95 && neg_st.snr_db == -7,
          "LoRa negative SNR decode");
}

void test_hop_table_determinism()
{
    ak_lora::ChannelHopTable a, b, c, wide;
    check(!a.init_from_link_id(0u), "link_id 0 rejected by hop table");
    check(!a.init_from_link_id(1u, 0u), "0 hop channels rejected");
    check(!a.init_from_link_id(1u, 81u), ">80 hop channels rejected");
    check(a.init_from_link_id(0x1073A11Fu, 40u), "hop table A init");
    check(b.init_from_link_id(0x1073A11Fu, 40u), "hop table B init");
    check(c.init_from_link_id(0xCAFEBABEu, 40u), "hop table C init");
    check(wide.init_from_link_id(0x12345678u, 80u), "80-channel narrow hop table init");

    bool any_diff_from_c = false;
    for (size_t i = 0; i < 40u; ++i)
    {
        const uint32_t fa = a.freq_for_hop(static_cast<uint32_t>(i));
        const uint32_t fb = b.freq_for_hop(static_cast<uint32_t>(i));
        const uint32_t fc = c.freq_for_hop(static_cast<uint32_t>(i));
        check(fa == fb, "same link_id produces identical hop sequence");
        check(ak_lora::is_valid_ism_freq_hz(fa), "hop frequency inside 2.4GHz ISM");
        if (fa != fc)
        {
            any_diff_from_c = true;
        }
        for (size_t j = i + 1u; j < 40u; ++j)
        {
            check(fa != a.freq_for_hop(static_cast<uint32_t>(j)), "no duplicate hop freqs");
        }
    }
    check(any_diff_from_c, "different link_id changes hop sequence");
    check(a.freq_for_hop(40u) == a.freq_for_hop(0u), "hop index wraps modulo count");
    for (size_t i = 0; i < 80u; ++i)
    {
        check(ak_lora::is_valid_ism_freq_hz(wide.freq_for_hop(static_cast<uint32_t>(i))),
              "80-channel hop inside ISM");
    }
}

void test_ota_tx_rx_lora_and_flrc_with_fem_trace()
{
    for (int mode_idx = 0; mode_idx < 2; ++mode_idx)
    {
        const auto pkt_mode = mode_idx == 0 ? ak_lora::Sx1280PacketType::LoRa
                                            : ak_lora::Sx1280PacketType::Flrc;
        SimClock clock;
        MockAirChannel air;
        air.path_loss_db = 45;
        air.base_snr_db = 8;

        MockSx1280Node tx_node(clock, air, true);
        MockSx1280Node rx_node(clock, air, false);
        ak_lora::LinkSupervisor tx_sup(0x1073A11Fu, false, 500u);
        ak_lora::LinkSupervisor rx_sup(0x1073A11Fu, true, 500u);

        ak_lora::Sx1280Config tx_cfg;
        tx_cfg.packet_type = pkt_mode;
        tx_cfg.tx_drive_dbm = 13; // Request overdrive; driver must clamp to +5 dBm.
        ak_lora::Sx1280Config rx_cfg;
        rx_cfg.packet_type = pkt_mode;
        rx_cfg.tx_drive_dbm = -10;

        ak_lora::Sx1280Driver tx_drv(tx_node, tx_sup, tx_cfg);
        ak_lora::Sx1280Driver rx_drv(rx_node, rx_sup, rx_cfg);

        check(tx_drv.init(ak_lora::ChannelHopTable::bind_freq_hz()) == ak_lora::DrvStatus::Ok,
              "tx init ok");
        check(rx_drv.init(ak_lora::ChannelHopTable::bind_freq_hz()) == ak_lora::DrvStatus::Ok,
              "rx init ok");
        check(tx_drv.applied_tx_drive_dbm() == 5, "driver clamped tx_drive_dbm to +5");
        check(tx_node.power_reg == 23u, "SX1280 power reg set to 23 (+5 dBm)");

        tx_node.clear_fem_trace();
        rx_node.clear_fem_trace();

        const uint16_t rc_in[ak_lora::kRcChannelCount] = {
            992, 1000, 172, 1811, 2047, 0, 512, 1024,
            1536, 111, 222, 333, 444, 555, 666, 777};
        uint8_t rc_wire[ak_lora::kRcPayloadBytes] = {};
        check(ak_lora::pack_rc_channels(rc_in, rc_wire), "pack rc channels");

        ak_lora::RxResult rx_res = {};
        transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                            ak_lora::PacketType::RcChannels, 1u, ak_lora::kFlagArmed,
                            rc_wire, sizeof(rc_wire), rx_res);
        check(rx_res.event == ak_lora::RadioEvent::RxPacket && rx_res.frame_valid && rx_res.accepted,
              "RC packet received and accepted");
        check(rx_sup.state() == ak_lora::LinkState::Connected, "RX connected");
        check(rx_res.packet_status.valid && rx_res.packet_status.rssi_dbm == -40,
              "RSSI reflects +5 dBm - 45 dB path loss");
        if (pkt_mode == ak_lora::Sx1280PacketType::LoRa)
        {
            check(rx_res.packet_status.snr_db == 8, "LoRa SNR readback exact");
        }
        uint16_t rc_out[ak_lora::kRcChannelCount] = {};
        ak_lora::unpack_rc_channels(rx_res.frame.payload, rc_out);
        check(std::memcmp(rc_in, rc_out, sizeof(rc_in)) == 0, "OTA RC round-trip exact");

        // Send LinkStats back RX -> TX to verify bidirectional switching & break-before-make.
        const ak_lora::LinkStatsPayload stats_in = {
            rx_res.packet_status.rssi_dbm, rx_res.packet_status.snr_db,
            rx_sup.link_quality(), 100u, 13};
        uint8_t stats_wire[ak_lora::kLinkStatsPayloadBytes] = {};
        ak_lora::encode_link_stats(stats_in, stats_wire);
        ak_lora::RxResult tx_stats_res = {};
        transfer_air_packet(rx_drv, rx_node, tx_drv, tx_node, air,
                            ak_lora::PacketType::LinkStats, 1u, 0u,
                            stats_wire, sizeof(stats_wire), tx_stats_res);
        check(tx_stats_res.event == ak_lora::RadioEvent::RxPacket && tx_stats_res.accepted,
              "LinkStats received by TX");
        ak_lora::LinkStatsPayload stats_out = {};
        check(ak_lora::decode_link_stats(tx_stats_res.frame.payload,
                                         tx_stats_res.frame.payload_len, stats_out),
              "decode LinkStats from air");
        check(stats_out.tx_drive_dbm == 5 && stats_out.rssi_dbm == -40, "LinkStats exact");

        // Confirm TX FEM transitioned Shutdown -> TX -> Shutdown -> RX -> Shutdown.
        check(tx_node.fem_trace_len >= 4u, "TX FEM transitions recorded");
        check(tx_node.fem_trace[0].txen && !tx_node.fem_trace[0].rxen, "TX enters TXEN=1/RXEN=0");
        check(!tx_node.fem_trace[1].txen && !tx_node.fem_trace[1].rxen, "TX drops to 0/0 after TxDone");
        check(!tx_node.fem_trace[2].txen && tx_node.fem_trace[2].rxen, "TX enters TXEN=0/RXEN=1");
        check(!tx_node.fem_trace[3].txen && !tx_node.fem_trace[3].rxen, "TX drops to 0/0 after RxDone");
    }
}

void test_bind_handshake_over_air()
{
    constexpr uint32_t kCandidateLinkId = 0x5A17C0DEu;
    SimClock clock;
    MockAirChannel air;
    MockSx1280Node tx_node(clock, air, true);
    MockSx1280Node rx_node(clock, air, false);

    ak_lora::LinkSupervisor tx_sup(kCandidateLinkId, false, 500u);
    ak_lora::LinkSupervisor rx_sup(0u, true, 500u); // Unbound at boot.
    ak_lora::Sx1280Driver tx_drv(tx_node, tx_sup);
    ak_lora::Sx1280Driver rx_drv(rx_node, rx_sup);

    check(!rx_sup.can_transmit(), "unbound RX cannot transmit before bind");
    check(tx_drv.init(ak_lora::ChannelHopTable::bind_freq_hz()) == ak_lora::DrvStatus::Ok, "tx init");
    check(rx_drv.init(ak_lora::ChannelHopTable::bind_freq_hz()) == ak_lora::DrvStatus::Ok, "rx init");
    check(rx_drv.transmit_frame(ak_lora::PacketType::Bind, 0u, 0u, nullptr, 0u) ==
              ak_lora::DrvStatus::TxBlocked,
          "unbound RX transmit blocked by driver");

    // Step 1: TX sends Bind request carrying candidate link_id.
    const ak_lora::BindPayload req = {kCandidateLinkId, ak_lora::kBindFlagRequest, 40u};
    uint8_t req_wire[ak_lora::kBindPayloadBytes] = {};
    check(ak_lora::encode_bind_payload(req, req_wire), "encode bind request");

    ak_lora::RxResult rx_bind = {};
    transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                        ak_lora::PacketType::Bind, 1u, 0u,
                        req_wire, sizeof(req_wire), rx_bind);
    check(rx_bind.event == ak_lora::RadioEvent::RxPacket && rx_bind.frame_valid,
          "RX decoded bind request");
    check(!rx_bind.accepted, "unbound supervisor rejects frame until explicit bind()");

    ak_lora::BindPayload decoded_req = {};
    check(ak_lora::decode_bind_payload(rx_bind.frame.payload, rx_bind.frame.payload_len, decoded_req),
          "decode bind request payload");
    check(decoded_req.link_id == kCandidateLinkId && decoded_req.is_ack == ak_lora::kBindFlagRequest,
          "bind request matches");

    // Step 2: RX binds, seeds hop table, and transmits Bind ACK.
    check(rx_sup.bind(decoded_req.link_id), "RX binds to candidate link_id");
    ak_lora::ChannelHopTable tx_hops, rx_hops;
    check(tx_hops.init_from_link_id(kCandidateLinkId, decoded_req.hop_channels), "tx hops init");
    check(rx_hops.init_from_link_id(decoded_req.link_id, decoded_req.hop_channels), "rx hops init");

    const ak_lora::BindPayload ack = {decoded_req.link_id, ak_lora::kBindFlagAck, decoded_req.hop_channels};
    uint8_t ack_wire[ak_lora::kBindPayloadBytes] = {};
    check(ak_lora::encode_bind_payload(ack, ack_wire), "encode bind ack");

    ak_lora::RxResult tx_bind = {};
    transfer_air_packet(rx_drv, rx_node, tx_drv, tx_node, air,
                        ak_lora::PacketType::Bind, 1u, 0u,
                        ack_wire, sizeof(ack_wire), tx_bind);
    check(tx_bind.event == ak_lora::RadioEvent::RxPacket && tx_bind.accepted,
          "TX accepted bind ACK");
    check(tx_sup.state() == ak_lora::LinkState::Connected, "TX connected after bind ACK");

    // Step 3: Both hop to channel 0 of their shared table and exchange RC data.
    check(tx_drv.hop_to(tx_hops, 0u) == ak_lora::DrvStatus::Ok, "TX hop 0");
    check(rx_drv.hop_to(rx_hops, 0u) == ak_lora::DrvStatus::Ok, "RX hop 0");
    const uint8_t hb[] = {0x42u};
    ak_lora::RxResult rx_hb = {};
    transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                        ak_lora::PacketType::Heartbeat, 2u, 0u, hb, sizeof(hb), rx_hb);
    check(rx_hb.event == ak_lora::RadioEvent::RxPacket && rx_hb.accepted,
          "post-bind hopped heartbeat accepted");
    check(rx_sup.state() == ak_lora::LinkState::Connected, "RX connected post-bind");
}

void test_akp_tunnel_multi_chunk_and_loss()
{
    constexpr uint32_t kLinkId = 0x2468ACE1u;
    SimClock clock;
    MockAirChannel air;
    MockSx1280Node tx_node(clock, air, true);
    MockSx1280Node rx_node(clock, air, false);
    ak_lora::LinkSupervisor tx_sup(kLinkId, false);
    ak_lora::LinkSupervisor rx_sup(kLinkId, true);
    ak_lora::Sx1280Driver tx_drv(tx_node, tx_sup);
    ak_lora::Sx1280Driver rx_drv(rx_node, rx_sup);
    ak_lora::ChannelHopTable hops;
    check(hops.init_from_link_id(kLinkId, 40u), "tunnel hops init");
    check(tx_drv.init(hops.freq_for_hop(0u)) == ak_lora::DrvStatus::Ok, "tx init");
    check(rx_drv.init(hops.freq_for_hop(0u)) == ak_lora::DrvStatus::Ok, "rx init");

    // 400-byte raw AKP frame spanning 3 over-the-air chunks across 3 hops.
    uint8_t akp_tx[400] = {};
    akp_tx[0] = 0xAAu;
    akp_tx[1] = 0x55u;
    akp_tx[2] = 0x01u;
    akp_tx[3] = 0x07u;
    for (size_t i = 4u; i < sizeof(akp_tx); ++i)
    {
        akp_tx[i] = static_cast<uint8_t>((i * 37u + 11u) & 0xFFu);
    }

    const size_t chunk_sizes[3] = {150u, 150u, 100u};
    const uint8_t chunk_flags[3] = {
        ak_lora::kFlagTunnelFirst,
        0u,
        ak_lora::kFlagTunnelLast,
    };

    ak_lora::AkpTunnelReassembler reassembler;
    uint8_t akp_rx[512] = {};
    size_t offset = 0u;
    size_t completed = 0u;
    for (uint32_t i = 0u; i < 3u; ++i)
    {
        check(tx_drv.hop_to(hops, i) == ak_lora::DrvStatus::Ok, "tx hop tunnel");
        check(rx_drv.hop_to(hops, i) == ak_lora::DrvStatus::Ok, "rx hop tunnel");
        ak_lora::RxResult res = {};
        transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                            ak_lora::PacketType::AkpTunnel, static_cast<uint16_t>(10u + i),
                            chunk_flags[i], akp_tx + offset, chunk_sizes[i], res);
        check(res.event == ak_lora::RadioEvent::RxPacket && res.accepted, "tunnel chunk accepted");
        completed = reassembler.push(res.frame, akp_rx, sizeof(akp_rx));
        if (i < 2u)
        {
            check(completed == 0u, "intermediate tunnel chunk buffered");
        }
        offset += chunk_sizes[i];
    }
    check(completed == sizeof(akp_tx), "reassembled AKP length matches");
    check(std::memcmp(akp_tx, akp_rx, sizeof(akp_tx)) == 0, "reassembled AKP bytes exact");

    // Verify dropped middle chunk aborts reassembly cleanly.
    ak_lora::RxResult res0 = {};
    transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                        ak_lora::PacketType::AkpTunnel, 20u,
                        ak_lora::kFlagTunnelFirst, akp_tx, 150u, res0);
    check(reassembler.push(res0.frame, akp_rx, sizeof(akp_rx)) == 0u, "new tunnel starts");
    air.drop_next = true;
    ak_lora::RxResult res1 = {};
    transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                        ak_lora::PacketType::AkpTunnel, 21u, 0u, akp_tx + 150u, 150u, res1);
    check(res1.event == ak_lora::RadioEvent::None, "dropped middle chunk never reaches RX");
    ak_lora::RxResult res2 = {};
    transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                        ak_lora::PacketType::AkpTunnel, 22u,
                        ak_lora::kFlagTunnelLast, akp_tx + 300u, 100u, res2);
    check(reassembler.push(res2.frame, akp_rx, sizeof(akp_rx)) == 0u,
          "last chunk after gap rejected");
}

void test_frequency_hopping_isolation()
{
    constexpr uint32_t kLinkId = 0x89ABCDEFu;
    SimClock clock;
    MockAirChannel air;
    MockSx1280Node tx_node(clock, air, true);
    MockSx1280Node rx_node(clock, air, false);
    ak_lora::LinkSupervisor tx_sup(kLinkId, false);
    ak_lora::LinkSupervisor rx_sup(kLinkId, true);
    ak_lora::Sx1280Driver tx_drv(tx_node, tx_sup);
    ak_lora::Sx1280Driver rx_drv(rx_node, rx_sup);
    ak_lora::ChannelHopTable hops;
    check(hops.init_from_link_id(kLinkId, 40u), "hops init");
    check(tx_drv.init(hops.freq_for_hop(0u)) == ak_lora::DrvStatus::Ok, "tx init");
    check(rx_drv.init(hops.freq_for_hop(0u)) == ak_lora::DrvStatus::Ok, "rx init");

    // 40 synchronized hops all succeed.
    for (uint32_t hop = 0u; hop < 40u; ++hop)
    {
        check(tx_drv.hop_to(hops, hop) == ak_lora::DrvStatus::Ok, "tx hop sync");
        check(rx_drv.hop_to(hops, hop) == ak_lora::DrvStatus::Ok, "rx hop sync");
        ak_lora::RxResult res = {};
        transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                            ak_lora::PacketType::Heartbeat, static_cast<uint16_t>(hop + 1u),
                            0u, nullptr, 0u, res);
        check(res.event == ak_lora::RadioEvent::RxPacket && res.accepted, "synced hop delivered");
    }

    // Detune RX by 1 hop index -> air channel must not deliver.
    check(tx_drv.hop_to(hops, 5u) == ak_lora::DrvStatus::Ok, "tx hop 5");
    check(rx_drv.hop_to(hops, 6u) == ak_lora::DrvStatus::Ok, "rx hop 6 mismatch");
    ak_lora::RxResult miss = {};
    transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                        ak_lora::PacketType::Heartbeat, 50u, 0u, nullptr, 0u, miss);
    check(miss.event == ak_lora::RadioEvent::None, "mismatched hop not received");

    // Re-sync on hop 6 -> delivery resumes.
    check(tx_drv.hop_to(hops, 6u) == ak_lora::DrvStatus::Ok, "tx resync hop 6");
    ak_lora::RxResult hit = {};
    transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                        ak_lora::PacketType::Heartbeat, 51u, 0u, nullptr, 0u, hit);
    check(hit.event == ak_lora::RadioEvent::RxPacket && hit.accepted, "resynced hop received");
}

void test_packet_loss_lq_crc_and_failsafe_recovery()
{
    constexpr uint32_t kLinkId = 0xFEEDFACEu;
    SimClock clock;
    MockAirChannel air;
    MockSx1280Node tx_node(clock, air, true);
    MockSx1280Node rx_node(clock, air, false);
    ak_lora::LinkSupervisor tx_sup(kLinkId, false, 500u);
    ak_lora::LinkSupervisor rx_sup(kLinkId, true, 500u);
    ak_lora::Sx1280Driver tx_drv(tx_node, tx_sup);
    ak_lora::Sx1280Driver rx_drv(rx_node, rx_sup);
    check(tx_drv.init(ak_lora::ChannelHopTable::bind_freq_hz()) == ak_lora::DrvStatus::Ok, "tx init");
    check(rx_drv.init(ak_lora::ChannelHopTable::bind_freq_hz()) == ak_lora::DrvStatus::Ok, "rx init");

    // Send seq 1..10, dropping 3, 6, 9 on air (7 of 10 received => 70% LQ).
    for (uint16_t seq = 1u; seq <= 10u; ++seq)
    {
        clock.advance_ms(10u);
        const bool drop = (seq == 3u || seq == 6u || seq == 9u);
        air.drop_next = drop;
        ak_lora::RxResult res = {};
        transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                            ak_lora::PacketType::Heartbeat, seq, 0u, nullptr, 0u, res);
        if (drop)
        {
            check(res.event == ak_lora::RadioEvent::None, "dropped packet silent");
        }
        else
        {
            check(res.event == ak_lora::RadioEvent::RxPacket && res.accepted, "kept packet accepted");
        }
    }
    check(rx_sup.link_quality() == 70u, "LQ accurately tracks 7/10 packets");

    // Combined RxDone + CrcError IRQ must report RxCrcError and not advance seq.
    clock.advance_ms(10u);
    air.corrupt_crc_next = true;
    ak_lora::RxResult crc_res = {};
    transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                        ak_lora::PacketType::Heartbeat, 11u, 0u, nullptr, 0u, crc_res);
    check(crc_res.event == ak_lora::RadioEvent::RxCrcError && !crc_res.accepted,
          "RxDone+CrcError classified as RxCrcError");
    check(rx_drv.fem_mode() == ak_lora::FemMode::Shutdown, "RX FEM shutdown after CRC error");

    // HeaderError IRQ must report RxHeaderError and shut down RX FEM.
    clock.advance_ms(10u);
    air.header_err_next = true;
    ak_lora::RxResult hdr_res = {};
    transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                        ak_lora::PacketType::Heartbeat, 11u, 0u, nullptr, 0u, hdr_res);
    check(hdr_res.event == ak_lora::RadioEvent::RxHeaderError && !hdr_res.accepted,
          "HeaderError classified as RxHeaderError");
    check(rx_drv.fem_mode() == ak_lora::FemMode::Shutdown, "RX FEM shutdown after header error");

    // Duplicate seq 10 must not reset failsafe timer.
    clock.advance_ms(400u);
    ak_lora::RxResult dup_res = {};
    transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                        ak_lora::PacketType::Heartbeat, 10u, 0u, nullptr, 0u, dup_res);
    check(dup_res.event == ak_lora::RadioEvent::RxPacket && !dup_res.accepted,
          "duplicate frame rejected");
    clock.advance_ms(100u);
    ak_lora::RxResult idle_res = {};
    check(rx_drv.poll_dio1(idle_res) == ak_lora::DrvStatus::Ok, "idle poll ok");
    check(rx_sup.state() == ak_lora::LinkState::Failsafe, "failsafe triggers after 500 ms");
    check(rx_sup.link_quality() == 0u, "LQ clears in failsafe");

    // Recovery on new valid frame seq 12.
    clock.advance_ms(50u);
    ak_lora::RxResult rec_res = {};
    transfer_air_packet(tx_drv, tx_node, rx_drv, rx_node, air,
                        ak_lora::PacketType::Heartbeat, 12u, 0u, nullptr, 0u, rec_res);
    check(rec_res.event == ak_lora::RadioEvent::RxPacket && rec_res.accepted,
          "frame after failsafe accepted");
    check(rx_sup.state() == ak_lora::LinkState::Connected, "recovered to Connected");
}

void test_busy_timeout_and_recovery()
{
    SimClock clock;
    MockAirChannel air;
    MockSx1280Node node(clock, air, true);
    ak_lora::LinkSupervisor sup(0x11223344u, false);
    ak_lora::Sx1280Config cfg;
    cfg.busy_timeout_us = 1000u;
    cfg.busy_max_polls = 64u;
    ak_lora::Sx1280Driver drv(node, sup, cfg);

    // Transient BUSY below timeout succeeds.
    node.set_busy_delay_us(400u, 100u);
    check(drv.init(ak_lora::ChannelHopTable::bind_freq_hz()) == ak_lora::DrvStatus::Ok,
          "init tolerates BUSY < timeout");

    // Enter RX so FEM is active, then stick BUSY and verify immediate shutdown.
    check(drv.start_receive() == ak_lora::DrvStatus::Ok, "start_receive ok");
    check(node.fem_rxen && !node.fem_txen, "FEM active in RX");
    node.force_busy_stuck = true;
    node.busy_tick_us = 200u;
    check(drv.transmit_frame(ak_lora::PacketType::Heartbeat, 1u, 0u, nullptr, 0u) ==
              ak_lora::DrvStatus::BusyTimeout,
          "stuck BUSY returns BusyTimeout");
    check(drv.fault() == ak_lora::DrvFault::BusyTimeout, "BusyTimeout latched");
    check(drv.state() == ak_lora::RadioState::Fault, "radio state Fault");
    check(!node.fem_txen && !node.fem_rxen, "FEM shut down on BusyTimeout");
    check(drv.start_receive() == ak_lora::DrvStatus::FaultLatched,
          "subsequent RX refused while fault latched");

    // Frozen clock still terminates deterministically via busy_max_polls.
    node.busy_tick_us = 0u;
    node.busy_polls = 0u;
    check(drv.init(ak_lora::ChannelHopTable::bind_freq_hz()) == ak_lora::DrvStatus::BusyTimeout,
          "frozen clock BUSY terminates via poll cap");
    check(node.busy_polls == cfg.busy_max_polls, "exact busy_max_polls enforced");

    // Clearing BUSY allows explicit re-init recovery.
    node.force_busy_stuck = false;
    check(drv.init(ak_lora::ChannelHopTable::bind_freq_hz()) == ak_lora::DrvStatus::Ok,
          "re-init recovers after BUSY clears");
    check(drv.fault() == ak_lora::DrvFault::None && drv.state() == ak_lora::RadioState::Standby,
          "driver back in Standby");

    // SPI failure during SetTx must latch SpiError and shut down FEM.
    check(drv.set_standby(ak_lora::StandbyMode::Xosc) == ak_lora::DrvStatus::Ok, "standby ok");
    node.fail_next_spi();
    check(drv.set_tx() == ak_lora::DrvStatus::SpiError, "SPI failure returns SpiError");
    check(drv.fault() == ak_lora::DrvFault::SpiError && drv.state() == ak_lora::RadioState::Fault,
          "SpiError latched");
    check(!node.fem_txen && !node.fem_rxen, "FEM shut down on SpiError");
}

void test_role_switch_fault_shutdown()
{
    SimClock clock;
    MockAirChannel air;
    MockSx1280Node tx_node(clock, air, true); // GPIO4 high = TX
    ak_lora::LinkSupervisor tx_sup(0xA1B2C3D4u, false);
    ak_lora::Sx1280Driver tx_drv(tx_node, tx_sup);
    check(tx_drv.init(ak_lora::ChannelHopTable::bind_freq_hz()) == ak_lora::DrvStatus::Ok, "init ok");
    check(tx_drv.start_receive() == ak_lora::DrvStatus::Ok, "enter RX before role flip");
    check(tx_node.fem_rxen && !tx_node.fem_txen, "FEM RX active");

    // Flip SW2 while powered: GPIO4 low mismatches compiled TX role.
    tx_node.set_role_gpio4(false);
    ak_lora::RxResult res = {};
    check(tx_drv.poll_dio1(res) == ak_lora::DrvStatus::RoleFault, "poll detects RoleFault");
    check(res.event == ak_lora::RadioEvent::Fault, "Fault event emitted");
    check(tx_sup.state() == ak_lora::LinkState::RoleFault, "supervisor latched RoleFault");
    check(tx_drv.fault() == ak_lora::DrvFault::RoleFault, "driver latched RoleFault");
    check(!tx_node.fem_txen && !tx_node.fem_rxen, "FEM forced 0/0 on RoleFault");

    // Even flipping GPIO4 back must NOT clear RoleFault latch or allow TX/RX/bind/init.
    tx_node.set_role_gpio4(true);
    check(tx_drv.transmit_frame(ak_lora::PacketType::Heartbeat, 1u, 0u, nullptr, 0u) ==
              ak_lora::DrvStatus::RoleFault,
          "TX blocked permanently after RoleFault");
    check(tx_drv.start_receive() == ak_lora::DrvStatus::RoleFault,
          "RX blocked permanently after RoleFault");
    check(tx_drv.init(ak_lora::ChannelHopTable::bind_freq_hz()) == ak_lora::DrvStatus::RoleFault,
          "init cannot clear RoleFault");
    check(!tx_sup.bind(0x99999999u), "bind refused in RoleFault");
    check(!tx_node.fem_txen && !tx_node.fem_rxen, "FEM stays 0/0");
}

} // namespace

int main()
{
    test_command_builders_and_clamps();
    test_hop_table_determinism();
    test_ota_tx_rx_lora_and_flrc_with_fem_trace();
    test_bind_handshake_over_air();
    test_akp_tunnel_multi_chunk_and_loss();
    test_frequency_hopping_isolation();
    test_packet_loss_lq_crc_and_failsafe_recovery();
    test_busy_timeout_and_recovery();
    test_role_switch_fault_shutdown();
    if (failures == 0)
    {
        std::printf("OK\n");
    }
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
