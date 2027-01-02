// Full two-node end-to-end host C++17 simulation for AK-Link 2.4:
//   Host PC <-> TxBridge <-> Mock SX1280 <-> Lossy RF Air Channel
//           <-> Mock SX1280 <-> RxBridge <-> Mock FC
//
// Verifies:
//   - Interleaved host/FC stream demux (CRSF RC + AA 55 AKP + boot banners/noise)
//   - Bind handshake (including dropped Bind ACK retry and fallback)
//   - Continuous RC control & CRSF LINK_STATISTICS across synchronized ISM hops
//   - Multi-chunk round-trip AKP request/reply over packet loss, CRC errors, & retries
//   - Link-loss failsafe entry (neutral/disarmed channels) & clean recovery
//   - TX host RC input timeout failsafe signaling
//   - Hardware GPIO4 role-switch fault shutdown on both TX and RX nodes
//   - RFX2401C break-before-make Table 6 invariants and +5 dBm PA drive clamp

#include "ak_lora_bridge.h"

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

struct LossyAirChannel
{
    AirPacket last_from_tx = {};
    AirPacket last_from_rx = {};
    int8_t path_loss_db = 48;
    int8_t base_snr_db = 7;

    bool blackout = false;
    bool drop_next_tx_to_rx = false;
    bool drop_next_rx_to_tx = false;
    bool crc_next_tx_to_rx = false;
    bool crc_next_rx_to_tx = false;

    // Optional targeted drops by packet type/flags for deterministic ARQ tests.
    bool drop_next_uplink_akp_data = false;
    bool drop_next_uplink_akp_ack = false;
    bool drop_next_downlink_akp_data = false;
    bool drop_next_downlink_akp_ack = false;
    bool drop_next_bind_ack = false;

    bool saw_overdrive = false;
    uint32_t tx_emitted = 0u;
    uint32_t rx_emitted = 0u;
    uint32_t dropped = 0u;
    uint32_t crc_corrupted = 0u;

    static bool is_packet_type(const AirPacket &pkt, ak_lora::PacketType type,
                               uint8_t req_flags = 0u, uint8_t forbid_flags = 0u)
    {
        ak_lora::FrameView view = {};
        if (!ak_lora::decode_frame(pkt.bytes, pkt.len, view))
        {
            return false;
        }
        if (view.type != type)
        {
            return false;
        }
        if ((view.flags & req_flags) != req_flags)
        {
            return false;
        }
        if ((view.flags & forbid_flags) != 0u)
        {
            return false;
        }
        return true;
    }

    bool filter_tx_to_rx(const AirPacket &pkt, bool &corrupt_crc)
    {
        corrupt_crc = false;
        if (blackout || drop_next_tx_to_rx)
        {
            drop_next_tx_to_rx = false;
            ++dropped;
            return false;
        }
        if (drop_next_uplink_akp_data &&
            is_packet_type(pkt, ak_lora::PacketType::AkpTunnel, 0u, ak_lora::kFlagTunnelAck))
        {
            drop_next_uplink_akp_data = false;
            ++dropped;
            return false;
        }
        if (drop_next_uplink_akp_ack &&
            is_packet_type(pkt, ak_lora::PacketType::AkpTunnel, ak_lora::kFlagTunnelAck))
        {
            drop_next_uplink_akp_ack = false;
            ++dropped;
            return false;
        }
        if (crc_next_tx_to_rx)
        {
            crc_next_tx_to_rx = false;
            corrupt_crc = true;
            ++crc_corrupted;
        }
        return true;
    }

    bool filter_rx_to_tx(const AirPacket &pkt, bool &corrupt_crc)
    {
        corrupt_crc = false;
        if (blackout || drop_next_rx_to_tx)
        {
            drop_next_rx_to_tx = false;
            ++dropped;
            return false;
        }
        if (drop_next_bind_ack && is_packet_type(pkt, ak_lora::PacketType::Bind))
        {
            drop_next_bind_ack = false;
            ++dropped;
            return false;
        }
        if (drop_next_downlink_akp_data &&
            is_packet_type(pkt, ak_lora::PacketType::AkpTunnel, 0u, ak_lora::kFlagTunnelAck))
        {
            drop_next_downlink_akp_data = false;
            ++dropped;
            return false;
        }
        if (drop_next_downlink_akp_ack &&
            is_packet_type(pkt, ak_lora::PacketType::AkpTunnel, ak_lora::kFlagTunnelAck))
        {
            drop_next_downlink_akp_ack = false;
            ++dropped;
            return false;
        }
        if (crc_next_rx_to_tx)
        {
            crc_next_rx_to_tx = false;
            corrupt_crc = true;
            ++crc_corrupted;
        }
        return true;
    }
};

class MockSx1280 final : public ak_lora::Sx1280Hal
{
public:
    MockSx1280(SimClock &clock, LossyAirChannel &air, bool is_tx_node, bool gpio4_high)
        : clock_(clock), air_(air), is_tx_node_(is_tx_node), role_gpio4_(gpio4_high)
    {
    }

    bool spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len) override
    {
        if (tx == nullptr || rx == nullptr || len == 0u)
        {
            return false;
        }
        std::memset(rx, 0, len);
        rx[0] = static_cast<uint8_t>(mode_) << 5;
        const uint8_t op = tx[0];
        switch (op)
        {
        case ak_lora::kOpSetStandby:
            if (len != 2u) return false;
            mode_ = Mode::Standby;
            return true;
        case ak_lora::kOpSetRegulatorMode:
        case ak_lora::kOpSetPacketType:
            if (len != 2u) return false;
            if (op == ak_lora::kOpSetPacketType)
            {
                packet_type_ = static_cast<ak_lora::Sx1280PacketType>(tx[1]);
            }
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
            power_reg_ = tx[1];
            if (power_reg_ > 23u)
            {
                saw_power_reg_violation = true;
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
            if (len < 2u || static_cast<size_t>(tx[1]) + (len - 2u) > sizeof(fifo_)) return false;
            if (len > 2u)
            {
                std::memcpy(fifo_ + tx[1], tx + 2u, len - 2u);
            }
            last_tx_len_ = static_cast<uint8_t>(len - 2u);
            return true;
        case ak_lora::kOpReadBuffer:
            if (len < 3u || static_cast<size_t>(tx[1]) + (len - 3u) > sizeof(fifo_)) return false;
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
            irq_flags_ = static_cast<uint16_t>(
                irq_flags_ & ~static_cast<uint16_t>((tx[1] << 8) | tx[2]));
            return true;
        case ak_lora::kOpGetPacketStatus:
            if (len != 7u) return false;
            std::memcpy(rx + 2u, pkt_status_raw_, sizeof(pkt_status_raw_));
            return true;
        case ak_lora::kOpSetTx:
            if (len != 4u) return false;
            mode_ = Mode::Tx;
            emit_packet();
            irq_flags_ |= ak_lora::kIrqTxDone;
            return true;
        case ak_lora::kOpSetRx:
            if (len != 4u) return false;
            mode_ = Mode::Rx;
            return true;
        default:
            return false;
        }
    }

    bool read_busy() const override { return false; }
    bool read_dio1() const override { return (irq_flags_ & dio1_mask_) != 0u; }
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
    }

    void write_reset(bool high) override
    {
        if (!high)
        {
            reset_low_seen_ = true;
        }
        else if (reset_low_seen_)
        {
            reset_low_seen_ = false;
            irq_flags_ = 0u;
            mode_ = Mode::Standby;
        }
    }

    uint32_t now_us() const override { return clock_.now_us(); }
    uint32_t now_ms() const override { return clock_.now_ms(); }

    void set_role_gpio4(bool high) { role_gpio4_ = high; }

    void deliver(AirPacket &pkt, bool corrupt_crc)
    {
        if (!pkt.valid)
        {
            return;
        }
        pkt.valid = false;
        if (mode_ != Mode::Rx || !fem_rxen || fem_txen)
        {
            return;
        }
        if (pkt.pkt_type != packet_type_)
        {
            return;
        }
        const int64_t diff = static_cast<int64_t>(freq_hz_) - static_cast<int64_t>(pkt.freq_hz);
        if (diff > 1000 || diff < -1000)
        {
            return;
        }
        int32_t rssi = static_cast<int32_t>(pkt.tx_power_dbm) - air_.path_loss_db;
        if (rssi < -127) rssi = -127;
        if (rssi > 0) rssi = 0;
        std::memset(pkt_status_raw_, 0, sizeof(pkt_status_raw_));
        if (packet_type_ == ak_lora::Sx1280PacketType::LoRa)
        {
            pkt_status_raw_[0] = static_cast<uint8_t>((-rssi) * 2);
            pkt_status_raw_[1] = static_cast<uint8_t>(air_.base_snr_db * 4);
        }
        else
        {
            pkt_status_raw_[1] = static_cast<uint8_t>((-rssi) * 2);
            pkt_status_raw_[2] = corrupt_crc ? 0x04u : 0x00u;
        }
        if (corrupt_crc)
        {
            irq_flags_ |= ak_lora::kIrqRxDone | ak_lora::kIrqCrcError;
            return;
        }
        rx_start_ptr_ = rx_base_;
        rx_payload_len_ = pkt.len;
        std::memcpy(fifo_ + rx_start_ptr_, pkt.bytes, pkt.len);
        irq_flags_ |= ak_lora::kIrqRxDone;
    }

    bool fem_txen = false;
    bool fem_rxen = false;
    bool saw_fem_both_high = false;
    bool saw_fem_direct_swap = false;
    bool saw_power_reg_violation = false;
    uint8_t power_reg() const { return power_reg_; }

private:
    enum class Mode : uint8_t
    {
        Standby = 0,
        Tx = 1,
        Rx = 2,
    };

    void emit_packet()
    {
        if (!fem_txen || fem_rxen)
        {
            return;
        }
        const int8_t power_dbm = static_cast<int8_t>(static_cast<int16_t>(power_reg_) - 18);
        if (power_dbm < ak_lora::kSx1280MinDriveDbm ||
            power_dbm > ak_lora::kSx1280MaxDriveDbm)
        {
            air_.saw_overdrive = true;
        }
        AirPacket &dst = is_tx_node_ ? air_.last_from_tx : air_.last_from_rx;
        dst.valid = true;
        dst.freq_hz = freq_hz_;
        dst.pkt_type = packet_type_;
        dst.tx_power_dbm = power_dbm;
        dst.len = last_tx_len_;
        if (last_tx_len_ > 0u)
        {
            std::memcpy(dst.bytes, fifo_ + tx_base_, last_tx_len_);
        }
        if (is_tx_node_)
        {
            ++air_.tx_emitted;
        }
        else
        {
            ++air_.rx_emitted;
        }
    }

    SimClock &clock_;
    LossyAirChannel &air_;
    bool is_tx_node_;
    bool role_gpio4_;
    Mode mode_ = Mode::Standby;
    ak_lora::Sx1280PacketType packet_type_ = ak_lora::Sx1280PacketType::LoRa;
    uint32_t freq_hz_ = 0u;
    uint8_t power_reg_ = 0u;
    uint8_t tx_base_ = 0u;
    uint8_t rx_base_ = 0u;
    uint16_t dio1_mask_ = 0u;
    uint16_t irq_flags_ = 0u;
    uint8_t last_tx_len_ = 0u;
    uint8_t rx_payload_len_ = 0u;
    uint8_t rx_start_ptr_ = 0u;
    uint8_t pkt_status_raw_[5] = {};
    uint8_t fifo_[ak_lora::kSx1280FifoSize] = {};
    bool reset_low_seen_ = false;
};

struct E2eCallbacks
{
    uint32_t host_link_stats_count = 0u;
    ak_lora::LinkStatsPayload last_host_stats = {};
    uint32_t host_akp_count = 0u;
    uint8_t last_host_akp[ak_lora::kAkpMaxFrameBytes] = {};
    size_t last_host_akp_len = 0u;
    uint32_t tx_bind_complete_count = 0u;

    uint32_t fc_rc_count = 0u;
    uint32_t fc_valid_rc_count = 0u;
    uint32_t fc_failsafe_rc_count = 0u;
    uint16_t last_fc_rc[ak_lora::kRcChannelCount] = {};
    bool last_fc_failsafe = true;
    uint32_t fc_akp_count = 0u;
    uint8_t last_fc_akp[ak_lora::kAkpMaxFrameBytes] = {};
    size_t last_fc_akp_len = 0u;
    uint32_t rx_bind_complete_count = 0u;

    bool auto_reply_akp = false;
    uint8_t reply_payload[200] = {};
    size_t reply_payload_len = 0u;
};

void capture_tx_out(const ak_lora::TxHostOutput &out, E2eCallbacks &cb)
{
    if (out.bind_complete)
    {
        ++cb.tx_bind_complete_count;
    }
    if (out.has_link_stats)
    {
        ak_lora::LinkStatsPayload decoded = {};
        check(ak_lora::decode_crsf_link_stats_frame(
                  out.crsf_link_stats, sizeof(out.crsf_link_stats), decoded),
              "host CRSF LINK_STATISTICS frame decodes cleanly");
        check(decoded.tx_drive_dbm <= ak_lora::kSx1280MaxDriveDbm,
              "host LinkStats TX drive <= +5 dBm");
        cb.last_host_stats = out.link_stats;
        ++cb.host_link_stats_count;
    }
    if (out.has_akp)
    {
        check(ak_lora::validate_akp_frame(out.akp_frame, out.akp_len),
              "host received valid AKP frame");
        std::memcpy(cb.last_host_akp, out.akp_frame, out.akp_len);
        cb.last_host_akp_len = out.akp_len;
        ++cb.host_akp_count;
    }
}

void capture_rx_out(const ak_lora::RxFcOutput &out, ak_lora::RxBridge &rx,
                    uint32_t now_ms, E2eCallbacks &cb)
{
    if (out.bind_complete)
    {
        ++cb.rx_bind_complete_count;
    }
    if (out.has_rc)
    {
        // Verify the emitted 26-byte CRSF frame unpacks to identical channels.
        check(out.crsf_rc[0] == ak_lora::kCrsfSyncFc &&
                  out.crsf_rc[1] == ak_lora::kRcPayloadBytes + 2u &&
                  out.crsf_rc[2] == ak_lora::kCrsfTypeRcChannels,
              "RX CRSF RC header valid");
        check(ak_lora::crsf_crc8_dvb_s2(out.crsf_rc + 2u, 1u + ak_lora::kRcPayloadBytes) ==
                  out.crsf_rc[ak_lora::kCrsfRcFrameBytes - 1u],
              "RX CRSF RC CRC-8 valid");
        uint16_t unpacked[ak_lora::kRcChannelCount] = {};
        ak_lora::unpack_rc_channels(out.crsf_rc + 3u, unpacked);
        check(std::memcmp(unpacked, out.rc_channels, sizeof(unpacked)) == 0,
              "RX CRSF RC payload matches struct channels");
        std::memcpy(cb.last_fc_rc, out.rc_channels, sizeof(cb.last_fc_rc));
        cb.last_fc_failsafe = out.failsafe;
        ++cb.fc_rc_count;
        if (out.failsafe)
        {
            ++cb.fc_failsafe_rc_count;
        }
        else
        {
            ++cb.fc_valid_rc_count;
        }
    }
    if (out.has_akp)
    {
        check(ak_lora::validate_akp_frame(out.akp_frame, out.akp_len),
              "FC received valid AKP frame");
        std::memcpy(cb.last_fc_akp, out.akp_frame, out.akp_len);
        cb.last_fc_akp_len = out.akp_len;
        ++cb.fc_akp_count;
        if (cb.auto_reply_akp)
        {
            uint8_t reply[ak_lora::kAkpMaxFrameBytes] = {};
            const size_t reply_len = ak_lora::encode_akp_frame(
                static_cast<uint8_t>(out.akp_frame[3] | 0x80u),
                cb.reply_payload, cb.reply_payload_len,
                reply, sizeof(reply));
            check(reply_len > 0u, "mock FC encoded AKP reply");
            // Feed noise prefix before the FC AKP reply to verify UART resync.
            const uint8_t noise[] = "fc-log\r\n";
            rx.feed_fc_bytes(noise, sizeof(noise) - 1u, now_ms);
            rx.feed_fc_bytes(reply, reply_len, now_ms);
        }
    }
}

void step_1ms(SimClock &clock, LossyAirChannel &air,
              MockSx1280 &tx_hal, ak_lora::TxBridge &tx,
              MockSx1280 &rx_hal, ak_lora::RxBridge &rx,
              E2eCallbacks &cb)
{
    const uint32_t t = clock.now_ms();
    ak_lora::TxHostOutput tx_out;
    ak_lora::RxFcOutput rx_out;

    // 1. Advance RX listening channel / idle failsafe timer.
    rx.tick(t, rx_out);
    capture_rx_out(rx_out, rx, t, cb);

    // 2. TX starts slot transmission (or polls pending idle work).
    tx.tick(t, tx_out);
    capture_tx_out(tx_out, cb);

    // 3. Deliver TX -> RX through lossy air channel.
    if (air.last_from_tx.valid)
    {
        bool corrupt = false;
        const bool pass = air.filter_tx_to_rx(air.last_from_tx, corrupt);
        if (pass)
        {
            rx_hal.deliver(air.last_from_tx, corrupt);
        }
        else
        {
            air.last_from_tx.valid = false;
        }
    }

    // 4. TX processes TxDone and enters ListenDownlink.
    tx.tick(t, tx_out);
    capture_tx_out(tx_out, cb);

    // 5. RX processes uplink frame, emits RC/AKP to FC, starts downlink reply.
    rx.tick(t, rx_out);
    capture_rx_out(rx_out, rx, t, cb);

    // 6. Deliver RX -> TX through lossy air channel.
    if (air.last_from_rx.valid)
    {
        bool corrupt = false;
        const bool pass = air.filter_rx_to_tx(air.last_from_rx, corrupt);
        if (pass)
        {
            tx_hal.deliver(air.last_from_rx, corrupt);
        }
        else
        {
            air.last_from_rx.valid = false;
        }
    }

    // 7. RX processes downlink TxDone and returns to Listening.
    rx.tick(t, rx_out);
    capture_rx_out(rx_out, rx, t, cb);

    // 8. TX processes downlink frame (Bind ACK / LinkStats / AKP chunk or ACK).
    tx.tick(t, tx_out);
    capture_tx_out(tx_out, cb);

    check(!tx_hal.saw_fem_both_high && !rx_hal.saw_fem_both_high,
          "never assert TXEN+RXEN simultaneously");
    check(!tx_hal.saw_fem_direct_swap && !rx_hal.saw_fem_direct_swap,
          "always break-before-make through FEM Shutdown");
    check(!tx_hal.saw_power_reg_violation && !rx_hal.saw_power_reg_violation &&
              !air.saw_overdrive,
          "PA drive never exceeds +5 dBm");

    clock.advance_ms(1u);
}

void assert_failsafe_channels(const uint16_t ch[ak_lora::kRcChannelCount],
                              const char *label)
{
    check(ch[0] == ak_lora::kRcMid, label);
    check(ch[1] == ak_lora::kRcMid, label);
    check(ch[2] == ak_lora::kRcMin, label);
    check(ch[3] == ak_lora::kRcMid, label);
    for (size_t i = 4u; i < ak_lora::kRcChannelCount; ++i)
    {
        check(ch[i] == ak_lora::kRcMin, label);
    }
}

void test_host_stream_demux_resilience()
{
    ak_lora::HostStreamDemux demux;
    ak_lora::HostStreamDemux::ParsedFrame parsed;

    // Feed ASCII boot banner + bad-CRC CRSF + valid CRSF RC + bad-CRC AKP + valid AKP.
    const uint8_t banner[] = "ROM: boot\r\nAK-BOOT role=tx\r\n";
    for (size_t i = 0u; i < sizeof(banner) - 1u; ++i)
    {
        check(demux.push_byte(banner[i], 1u, parsed) ==
                  ak_lora::HostStreamDemux::Event::None,
              "banner bytes ignored");
    }

    const uint16_t rc_in[ak_lora::kRcChannelCount] = {
        1100, 900, 1300, 992, 1800, 1800, 500, 600,
        700, 800, 900, 1000, 1100, 1200, 1300, 1400};
    uint8_t rc_bad[ak_lora::kCrsfRcFrameBytes] = {};
    check(ak_lora::encode_crsf_rc_frame(rc_in, rc_bad, sizeof(rc_bad)) ==
              ak_lora::kCrsfRcFrameBytes,
          "encode rc frame");
    rc_bad[sizeof(rc_bad) - 1u] ^= 0x55u;
    for (uint8_t b : rc_bad)
    {
        check(demux.push_byte(b, 2u, parsed) == ak_lora::HostStreamDemux::Event::None,
              "bad CRSF CRC rejected");
    }
    check(demux.crsf_crc_errors() == 1u, "CRSF CRC error counted");

    uint8_t rc_ok[ak_lora::kCrsfRcFrameBytes] = {};
    ak_lora::encode_crsf_rc_frame(rc_in, rc_ok, sizeof(rc_ok));
    bool got_rc = false;
    for (uint8_t b : rc_ok)
    {
        if (demux.push_byte(b, 3u, parsed) ==
            ak_lora::HostStreamDemux::Event::RcChannels)
        {
            got_rc = true;
            check(std::memcmp(parsed.rc_channels, rc_in, sizeof(rc_in)) == 0,
                  "demuxed CRSF RC matches");
        }
    }
    check(got_rc, "valid CRSF RC delivered after noise");

    // Truncated AKP frame abandoned after gap timeout, followed by valid AKP frame.
    const uint8_t partial_akp[] = {0xAAu, 0x55u, 0x01u, 0x05u};
    for (uint8_t b : partial_akp)
    {
        demux.push_byte(b, 10u, parsed);
    }
    const uint8_t payload[] = {'O', 'K', '!'};
    uint8_t akp_ok[ak_lora::kAkpMaxFrameBytes] = {};
    const size_t akp_len = ak_lora::encode_akp_frame(0x05u, payload, sizeof(payload),
                                                     akp_ok, sizeof(akp_ok));
    bool got_akp = false;
    for (size_t i = 0u; i < akp_len; ++i)
    {
        if (demux.push_byte(akp_ok[i], 100u, parsed) ==
            ak_lora::HostStreamDemux::Event::AkpFrame)
        {
            got_akp = true;
            check(parsed.akp_len == akp_len &&
                      std::memcmp(parsed.akp_frame, akp_ok, akp_len) == 0,
                  "demuxed AKP exact after gap recovery");
        }
    }
    check(got_akp, "valid AKP recovered after truncated frame gap");
}

void test_full_two_node_e2e_lifecycle()
{
    constexpr uint32_t kLinkId = 0x414B3234u;
    SimClock clock;
    LossyAirChannel air;
    MockSx1280 tx_hal(clock, air, /*is_tx_node=*/true, /*gpio4_high=*/true);
    MockSx1280 rx_hal(clock, air, /*is_tx_node=*/false, /*gpio4_high=*/false);

    ak_lora::BridgeConfig cfg;
    cfg.link_id = 0u; // Start unbound and perform full OTA bind handshake.
    cfg.hop_channels = 40u;
    cfg.slot_period_ms = 10u;
    cfg.rx_listen_window_ms = 4u;
    cfg.telemetry_interval_slots = 4u;
    cfg.failsafe_timeout_ms = 500u;
    cfg.rc_input_timeout_ms = 500u;
    cfg.akp_retry_ms = 25u;
    cfg.akp_max_retries = 8u;
    cfg.akp_chunk_bytes = 64u; // Forces 200-byte AKP frames across 4 OTA chunks.
    cfg.bind_retry_ms = 40u;
    cfg.tx_drive_dbm = 13; // Request overdrive; bridges & driver clamp to +5 dBm.
    cfg.packet_type = ak_lora::Sx1280PacketType::LoRa;

    ak_lora::TxBridge tx(tx_hal, cfg);
    ak_lora::RxBridge rx(rx_hal, cfg);
    E2eCallbacks cb;

    check(tx.init(clock.now_ms()) == ak_lora::DrvStatus::Ok, "TX bridge init ok");
    check(rx.init(clock.now_ms()) == ak_lora::DrvStatus::Ok, "RX bridge init ok");
    check(tx.applied_tx_drive_dbm() == 5 && rx.applied_tx_drive_dbm() == 5,
          "TX/RX drive clamped to +5 dBm");
    check(tx_hal.power_reg() == 23u && rx_hal.power_reg() == 23u,
          "SX1280 power reg clamped to 23 (+5 dBm)");
    check(rx.is_failsafe(), "RX starts in neutral/disarmed failsafe");
    assert_failsafe_channels(rx.current_rc_channels(), "initial failsafe channels");

    // 1. Bind handshake with first Bind ACK intentionally dropped on air.
    air.drop_next_bind_ack = true;
    check(tx.start_bind(kLinkId, clock.now_ms()) == ak_lora::DrvStatus::Ok,
          "TX start_bind ok");
    check(rx.start_bind_listen() == ak_lora::DrvStatus::Ok,
          "RX start_bind_listen ok");

    for (int ms = 0; ms < 120 && (cb.tx_bind_complete_count == 0u ||
                                  cb.rx_bind_complete_count == 0u);
         ++ms)
    {
        step_1ms(clock, air, tx_hal, tx, rx_hal, rx, cb);
    }
    check(cb.tx_bind_complete_count == 1u, "TX completed bind after ACK loss retry");
    check(cb.rx_bind_complete_count >= 1u, "RX completed bind handshake");
    check(tx.bound_link_id() == kLinkId && rx.bound_link_id() == kLinkId,
          "both nodes bound to identical link_id");
    check(tx.hop_table().freq_for_hop(7u) == rx.hop_table().freq_for_hop(7u),
          "both nodes share identical hop table");

    // 2. Continuous RC control across synchronized hops + LinkStats telemetry.
    uint16_t rc_cmd[ak_lora::kRcChannelCount] = {
        1200, 820, 1450, 992, 1811, 1811, 1024, 512,
        172, 992, 1811, 600, 700, 800, 900, 1000};
    for (int ms = 0; ms < 120; ++ms)
    {
        if (ms % 20 == 0)
        {
            rc_cmd[0] = static_cast<uint16_t>(1100 + ms);
            uint8_t crsf_rc[ak_lora::kCrsfRcFrameBytes] = {};
            ak_lora::encode_crsf_rc_frame(rc_cmd, crsf_rc, sizeof(crsf_rc));
            tx.feed_host_bytes(crsf_rc, sizeof(crsf_rc), clock.now_ms());
        }
        step_1ms(clock, air, tx_hal, tx, rx_hal, rx, cb);
    }
    check(rx.link_state() == ak_lora::LinkState::Connected, "RX connected during RC");
    check(tx.link_state() == ak_lora::LinkState::Connected, "TX connected via LinkStats");
    check(cb.fc_valid_rc_count >= 8u, "FC received continuous valid RC frames");
    check(!cb.last_fc_failsafe, "FC RC not in failsafe");
    check(std::memcmp(cb.last_fc_rc, rc_cmd, sizeof(rc_cmd)) == 0,
          "FC last RC channels match host command exactly");
    check(cb.host_link_stats_count >= 2u, "host received CRSF LINK_STATISTICS frames");
    check(cb.last_host_stats.rssi_dbm == (5 - air.path_loss_db),
          "LinkStats RSSI matches +5 dBm - path loss");

    // 3. Multi-chunk round-trip AKP request/reply with interleaved RC + packet loss.
    uint8_t req_payload[185] = {};
    for (size_t i = 0u; i < sizeof(req_payload); ++i)
    {
        req_payload[i] = static_cast<uint8_t>((i * 29u + 7u) & 0xFFu);
    }
    uint8_t req_frame[ak_lora::kAkpMaxFrameBytes] = {};
    const size_t req_len = ak_lora::encode_akp_frame(0x0Eu, req_payload, sizeof(req_payload),
                                                     req_frame, sizeof(req_frame));
    check(req_len == 192u, "encoded 192-byte multi-chunk AKP request (3 chunks @ 64 B)");

    cb.auto_reply_akp = true;
    cb.reply_payload_len = 195u; // 202-byte reply (4 chunks @ 64 B)
    for (size_t i = 0u; i < cb.reply_payload_len; ++i)
    {
        cb.reply_payload[i] = static_cast<uint8_t>((i * 43u + 19u) & 0xFFu);
    }
    uint8_t expected_reply[ak_lora::kAkpMaxFrameBytes] = {};
    const size_t expected_reply_len = ak_lora::encode_akp_frame(
        0x8Eu, cb.reply_payload, cb.reply_payload_len,
        expected_reply, sizeof(expected_reply));

    // Inject noise prefix + AKP request into TX host stream, and fault every path.
    const uint8_t host_prefix[] = "AK-BOOT role=tx\n";
    tx.feed_host_bytes(host_prefix, sizeof(host_prefix) - 1u, clock.now_ms());
    tx.feed_host_bytes(req_frame, req_len, clock.now_ms());

    air.drop_next_uplink_akp_data = true;
    air.drop_next_downlink_akp_ack = true;
    air.drop_next_downlink_akp_data = true;
    air.drop_next_uplink_akp_ack = true;
    air.crc_next_tx_to_rx = true;

    const uint32_t rc_before_akp = cb.fc_valid_rc_count;
    for (int ms = 0; ms < 600 && cb.host_akp_count == 0u; ++ms)
    {
        if (ms % 20 == 0)
        {
            uint8_t crsf_rc[ak_lora::kCrsfRcFrameBytes] = {};
            ak_lora::encode_crsf_rc_frame(rc_cmd, crsf_rc, sizeof(crsf_rc));
            tx.feed_host_bytes(crsf_rc, sizeof(crsf_rc), clock.now_ms());
        }
        step_1ms(clock, air, tx_hal, tx, rx_hal, rx, cb);
    }
    check(cb.fc_akp_count == 1u, "FC received AKP request exactly once (deduplicated)");
    check(cb.last_fc_akp_len == req_len &&
              std::memcmp(cb.last_fc_akp, req_frame, req_len) == 0,
          "FC received exact multi-chunk AKP request");
    check(cb.host_akp_count == 1u, "host received AKP reply exactly once (deduplicated)");
    check(cb.last_host_akp_len == expected_reply_len &&
              std::memcmp(cb.last_host_akp, expected_reply, expected_reply_len) == 0,
          "host received exact multi-chunk AKP reply");
    check(tx.akp_sender().retries() >= 1u, "TX retried lost uplink AKP chunk/ACK");
    check(rx.akp_sender().retries() >= 1u, "RX retried lost downlink AKP chunk/ACK");
    check(cb.fc_valid_rc_count > rc_before_akp + 5u,
          "RC control kept flowing during multi-chunk AKP transfer");

    // Pump a few extra slots so TX's final ACK finishes cleanly.
    for (int ms = 0; ms < 60; ++ms)
    {
        if (ms % 20 == 0)
        {
            uint8_t crsf_rc[ak_lora::kCrsfRcFrameBytes] = {};
            ak_lora::encode_crsf_rc_frame(rc_cmd, crsf_rc, sizeof(crsf_rc));
            tx.feed_host_bytes(crsf_rc, sizeof(crsf_rc), clock.now_ms());
        }
        step_1ms(clock, air, tx_hal, tx, rx_hal, rx, cb);
    }
    check(cb.fc_akp_count == 1u && cb.host_akp_count == 1u,
          "no duplicate AKP deliveries after final ACK");

    // 4. Link-loss failsafe entry (> 500 ms RF blackout) & clean recovery.
    const uint32_t fs_before = cb.fc_failsafe_rc_count;
    air.blackout = true;
    for (int ms = 0; ms < 560; ++ms)
    {
        if (ms % 20 == 0)
        {
            uint8_t crsf_rc[ak_lora::kCrsfRcFrameBytes] = {};
            ak_lora::encode_crsf_rc_frame(rc_cmd, crsf_rc, sizeof(crsf_rc));
            tx.feed_host_bytes(crsf_rc, sizeof(crsf_rc), clock.now_ms());
        }
        step_1ms(clock, air, tx_hal, tx, rx_hal, rx, cb);
    }
    check(rx.link_state() == ak_lora::LinkState::Failsafe, "RX entered Failsafe on blackout");
    check(rx.is_failsafe(), "RX failsafe flag latched during blackout");
    check(cb.fc_failsafe_rc_count > fs_before, "FC received failsafe CRSF RC frame");
    assert_failsafe_channels(cb.last_fc_rc, "failsafe outputs neutral/disarmed channels");

    // End blackout and verify automatic recovery on synchronized hop channel.
    air.blackout = false;
    rc_cmd[0] = 1500u;
    rc_cmd[2] = 1100u;
    const uint32_t valid_before_rec = cb.fc_valid_rc_count;
    for (int ms = 0; ms < 80; ++ms)
    {
        if (ms % 20 == 0)
        {
            uint8_t crsf_rc[ak_lora::kCrsfRcFrameBytes] = {};
            ak_lora::encode_crsf_rc_frame(rc_cmd, crsf_rc, sizeof(crsf_rc));
            tx.feed_host_bytes(crsf_rc, sizeof(crsf_rc), clock.now_ms());
        }
        step_1ms(clock, air, tx_hal, tx, rx_hal, rx, cb);
    }
    check(rx.link_state() == ak_lora::LinkState::Connected, "RX recovered to Connected");
    check(!rx.is_failsafe() && cb.fc_valid_rc_count > valid_before_rec,
          "FC resumed receiving valid RC after blackout");
    check(std::memcmp(cb.last_fc_rc, rc_cmd, sizeof(rc_cmd)) == 0,
          "recovered RC matches live host channels");

    // 5. TX host RC input timeout triggers upstream failsafe flag & neutral sticks.
    const uint32_t fs_before_host_timeout = cb.fc_failsafe_rc_count;
    for (int ms = 0; ms < 560; ++ms)
    {
        step_1ms(clock, air, tx_hal, tx, rx_hal, rx, cb);
    }
    check(cb.fc_failsafe_rc_count > fs_before_host_timeout,
          "TX host RC timeout forces failsafe RC at FC");
    assert_failsafe_channels(cb.last_fc_rc, "TX host timeout channels neutral/disarmed");

    // 6. Hardware GPIO4 role-switch fault latches RoleFault & shuts down FEM on TX.
    tx_hal.set_role_gpio4(false); // Low mismatches compiled TX role.
    ak_lora::TxHostOutput fault_tx_out;
    check(tx.tick(clock.now_ms(), fault_tx_out) == ak_lora::DrvStatus::RoleFault,
          "TX detects GPIO4 role mismatch");
    check(tx.link_state() == ak_lora::LinkState::RoleFault, "TX latched RoleFault");
    check(tx.fem_mode() == ak_lora::FemMode::Shutdown, "TX FEM mode Shutdown");
    check(!tx_hal.fem_txen && !tx_hal.fem_rxen, "TX FEM pins strictly 0/0");
    tx_hal.set_role_gpio4(true); // Flipping back must not clear latch.
    check(tx.tick(clock.now_ms() + 10u, fault_tx_out) == ak_lora::DrvStatus::RoleFault,
          "TX RoleFault remains latched");
    check(tx.start_bind(0x99999999u, clock.now_ms() + 10u) == ak_lora::DrvStatus::RoleFault,
          "TX bind refused in RoleFault");
    check(!tx_hal.fem_txen && !tx_hal.fem_rxen, "TX FEM pins stay 0/0");

    // 7. Hardware GPIO4 role-switch fault latches RoleFault & forces failsafe on RX.
    rx_hal.set_role_gpio4(true); // High mismatches compiled RX role.
    ak_lora::RxFcOutput fault_rx_out;
    check(rx.tick(clock.now_ms(), fault_rx_out) == ak_lora::DrvStatus::RoleFault,
          "RX detects GPIO4 role mismatch");
    check(rx.link_state() == ak_lora::LinkState::RoleFault, "RX latched RoleFault");
    check(rx.fem_mode() == ak_lora::FemMode::Shutdown, "RX FEM mode Shutdown");
    check(!rx_hal.fem_txen && !rx_hal.fem_rxen, "RX FEM pins strictly 0/0");
    check(fault_rx_out.has_rc && fault_rx_out.failsafe,
          "RX emits failsafe RC frame on RoleFault");
    assert_failsafe_channels(fault_rx_out.rc_channels, "RX RoleFault channels neutral/disarmed");
    rx_hal.set_role_gpio4(false);
    check(rx.start_bind_listen() == ak_lora::DrvStatus::RoleFault,
          "RX bind listen refused in RoleFault");
    check(!rx_hal.fem_txen && !rx_hal.fem_rxen, "RX FEM pins stay 0/0");
}

void test_prebound_flrc_smoke()
{
    SimClock clock;
    LossyAirChannel air;
    MockSx1280 tx_hal(clock, air, true, true);
    MockSx1280 rx_hal(clock, air, false, false);

    ak_lora::BridgeConfig cfg;
    cfg.link_id = 0x13579BDFu;
    cfg.packet_type = ak_lora::Sx1280PacketType::Flrc;
    cfg.tx_drive_dbm = 5;
    cfg.telemetry_interval_slots = 3u;

    ak_lora::TxBridge tx(tx_hal, cfg);
    ak_lora::RxBridge rx(rx_hal, cfg);
    E2eCallbacks cb;

    check(tx.init(clock.now_ms()) == ak_lora::DrvStatus::Ok, "FLRC TX init ok");
    check(rx.init(clock.now_ms()) == ak_lora::DrvStatus::Ok, "FLRC RX init ok");

    uint16_t rc_cmd[ak_lora::kRcChannelCount] = {};
    ak_lora::fill_failsafe_channels(rc_cmd);
    rc_cmd[2] = 1250u;
    uint8_t crsf_rc[ak_lora::kCrsfRcFrameBytes] = {};
    ak_lora::encode_crsf_rc_frame(rc_cmd, crsf_rc, sizeof(crsf_rc));
    tx.feed_host_bytes(crsf_rc, sizeof(crsf_rc), clock.now_ms());

    for (int ms = 0; ms < 80; ++ms)
    {
        step_1ms(clock, air, tx_hal, tx, rx_hal, rx, cb);
    }
    check(rx.link_state() == ak_lora::LinkState::Connected, "FLRC RX connected");
    check(cb.fc_valid_rc_count >= 3u && cb.last_fc_rc[2] == 1250u,
          "FLRC RC delivered accurately");
    check(cb.host_link_stats_count >= 1u, "FLRC LinkStats returned to host");
}

} // namespace

int main()
{
    test_host_stream_demux_resilience();
    test_full_two_node_e2e_lifecycle();
    test_prebound_flrc_smoke();
    if (failures == 0)
    {
        std::printf("OK\n");
    }
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
