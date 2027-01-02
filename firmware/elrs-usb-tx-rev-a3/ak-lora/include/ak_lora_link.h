#pragma once

#include "ak_lora_rev_a3.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Portable, zero-allocation AK-Link 2.4 over-the-air framing, AKP tunnel
// reassembly, and link/failsafe supervision for the Rev A3 transceiver.

namespace ak_lora
{

constexpr uint8_t kMagic0 = 0x41u; // 'A'
constexpr uint8_t kMagic1 = 0x4Bu; // 'K'
constexpr uint8_t kProtocolVersion = 1u;
constexpr size_t kHeaderSize = 12u;
constexpr size_t kCrcSize = 2u;
constexpr size_t kMaxFifoBytes = 255u;
constexpr size_t kMaxPayloadBytes = kMaxFifoBytes - kHeaderSize - kCrcSize; // 241
constexpr size_t kRcPayloadBytes = 22u;
constexpr size_t kRcChannelCount = 16u;
constexpr uint16_t kRcChannelMax = 0x7FFu;

constexpr uint8_t kFlagArmed = 1u << 0;
constexpr uint8_t kFlagFailsafe = 1u << 1;
constexpr uint8_t kFlagTunnelFirst = 1u << 2;
constexpr uint8_t kFlagTunnelLast = 1u << 3;

enum class PacketType : uint8_t
{
    RcChannels = 0x01,
    AkpTunnel = 0x02,
    LinkStats = 0x03,
    Heartbeat = 0x04,
    Bind = 0x05,
};

struct FrameView
{
    PacketType type;
    uint32_t link_id;
    uint16_t seq;
    uint8_t flags;
    const uint8_t *payload;
    uint8_t payload_len;
};

struct LinkStatsPayload
{
    int8_t rssi_dbm;
    int8_t snr_db;
    uint8_t uplink_lq;
    uint8_t downlink_lq;
    int8_t tx_drive_dbm;
};

constexpr size_t kLinkStatsPayloadBytes = 5u;

constexpr size_t kBindPayloadBytes = 6u;
constexpr uint8_t kBindFlagRequest = 0u;
constexpr uint8_t kBindFlagAck = 1u;

struct BindPayload
{
    uint32_t link_id;
    uint8_t is_ack;
    uint8_t hop_channels;
};

enum class LinkState : uint8_t
{
    Searching = 0,
    Connected = 1,
    Failsafe = 2,
    RoleFault = 3,
};

inline uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i)
    {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (uint8_t bit = 0; bit < 8u; ++bit)
        {
            if ((crc & 0x8000u) != 0u)
            {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
            }
            else
            {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

inline size_t encode_frame(
    PacketType type,
    uint32_t link_id,
    uint16_t seq,
    uint8_t flags,
    const uint8_t *payload,
    size_t payload_len,
    uint8_t *out,
    size_t out_capacity)
{
    if (out == nullptr || payload_len > kMaxPayloadBytes)
    {
        return 0u;
    }
    if (payload_len > 0u && payload == nullptr)
    {
        return 0u;
    }
    const size_t total = kHeaderSize + payload_len + kCrcSize;
    if (out_capacity < total)
    {
        return 0u;
    }
    out[0] = kMagic0;
    out[1] = kMagic1;
    out[2] = kProtocolVersion;
    out[3] = static_cast<uint8_t>(type);
    out[4] = static_cast<uint8_t>(link_id & 0xFFu);
    out[5] = static_cast<uint8_t>((link_id >> 8) & 0xFFu);
    out[6] = static_cast<uint8_t>((link_id >> 16) & 0xFFu);
    out[7] = static_cast<uint8_t>((link_id >> 24) & 0xFFu);
    out[8] = static_cast<uint8_t>(seq & 0xFFu);
    out[9] = static_cast<uint8_t>((seq >> 8) & 0xFFu);
    out[10] = flags;
    out[11] = static_cast<uint8_t>(payload_len);
    if (payload_len > 0u)
    {
        memcpy(out + kHeaderSize, payload, payload_len);
    }
    const uint16_t crc = crc16_ccitt(out, kHeaderSize + payload_len);
    out[kHeaderSize + payload_len] = static_cast<uint8_t>(crc & 0xFFu);
    out[kHeaderSize + payload_len + 1u] = static_cast<uint8_t>((crc >> 8) & 0xFFu);
    return total;
}

inline bool decode_frame(const uint8_t *data, size_t len, FrameView &view)
{
    if (data == nullptr || len < kHeaderSize + kCrcSize || len > kMaxFifoBytes)
    {
        return false;
    }
    if (data[0] != kMagic0 || data[1] != kMagic1 || data[2] != kProtocolVersion)
    {
        return false;
    }
    const uint8_t payload_len = data[11];
    if (payload_len > kMaxPayloadBytes ||
        len != kHeaderSize + static_cast<size_t>(payload_len) + kCrcSize)
    {
        return false;
    }
    const uint8_t raw_type = data[3];
    if (raw_type < static_cast<uint8_t>(PacketType::RcChannels) ||
        raw_type > static_cast<uint8_t>(PacketType::Bind))
    {
        return false;
    }
    const uint16_t expected_crc = crc16_ccitt(data, kHeaderSize + payload_len);
    const uint16_t actual_crc = static_cast<uint16_t>(
        data[kHeaderSize + payload_len] |
        (static_cast<uint16_t>(data[kHeaderSize + payload_len + 1u]) << 8));
    if (expected_crc != actual_crc)
    {
        return false;
    }
    view.type = static_cast<PacketType>(raw_type);
    view.link_id = static_cast<uint32_t>(data[4]) |
                   (static_cast<uint32_t>(data[5]) << 8) |
                   (static_cast<uint32_t>(data[6]) << 16) |
                   (static_cast<uint32_t>(data[7]) << 24);
    view.seq = static_cast<uint16_t>(data[8]) |
               (static_cast<uint16_t>(data[9]) << 8);
    view.flags = data[10];
    view.payload = data + kHeaderSize;
    view.payload_len = payload_len;
    return true;
}

inline bool pack_rc_channels(const uint16_t channels[kRcChannelCount],
                             uint8_t out[kRcPayloadBytes])
{
    if (channels == nullptr || out == nullptr)
    {
        return false;
    }
    memset(out, 0, kRcPayloadBytes);
    for (size_t i = 0; i < kRcChannelCount; ++i)
    {
        if (channels[i] > kRcChannelMax)
        {
            return false;
        }
        const size_t bit_offset = i * 11u;
        const size_t byte_idx = bit_offset / 8u;
        const uint8_t shift = static_cast<uint8_t>(bit_offset % 8u);
        const uint32_t shifted = static_cast<uint32_t>(channels[i]) << shift;
        out[byte_idx] |= static_cast<uint8_t>(shifted & 0xFFu);
        if (byte_idx + 1u < kRcPayloadBytes)
        {
            out[byte_idx + 1u] |= static_cast<uint8_t>((shifted >> 8) & 0xFFu);
        }
        if (byte_idx + 2u < kRcPayloadBytes)
        {
            out[byte_idx + 2u] |= static_cast<uint8_t>((shifted >> 16) & 0xFFu);
        }
    }
    return true;
}

inline void unpack_rc_channels(const uint8_t in[kRcPayloadBytes],
                               uint16_t channels[kRcChannelCount])
{
    for (size_t i = 0; i < kRcChannelCount; ++i)
    {
        const size_t bit_offset = i * 11u;
        const size_t byte_idx = bit_offset / 8u;
        const uint8_t shift = static_cast<uint8_t>(bit_offset % 8u);
        uint32_t raw = static_cast<uint32_t>(in[byte_idx]);
        if (byte_idx + 1u < kRcPayloadBytes)
        {
            raw |= static_cast<uint32_t>(in[byte_idx + 1u]) << 8;
        }
        if (byte_idx + 2u < kRcPayloadBytes)
        {
            raw |= static_cast<uint32_t>(in[byte_idx + 2u]) << 16;
        }
        channels[i] = static_cast<uint16_t>((raw >> shift) & kRcChannelMax);
    }
}

inline void encode_link_stats(const LinkStatsPayload &stats,
                              uint8_t out[kLinkStatsPayloadBytes])
{
    out[0] = static_cast<uint8_t>(stats.rssi_dbm);
    out[1] = static_cast<uint8_t>(stats.snr_db);
    out[2] = stats.uplink_lq > 100u ? 100u : stats.uplink_lq;
    out[3] = stats.downlink_lq > 100u ? 100u : stats.downlink_lq;
    out[4] = static_cast<uint8_t>(clamp_sx1280_drive_dbm(stats.tx_drive_dbm));
}

inline bool decode_link_stats(const uint8_t *in, size_t len,
                              LinkStatsPayload &stats)
{
    if (in == nullptr || len != kLinkStatsPayloadBytes)
    {
        return false;
    }
    stats.rssi_dbm = static_cast<int8_t>(in[0]);
    stats.snr_db = static_cast<int8_t>(in[1]);
    stats.uplink_lq = in[2] > 100u ? 100u : in[2];
    stats.downlink_lq = in[3] > 100u ? 100u : in[3];
    stats.tx_drive_dbm = clamp_sx1280_drive_dbm(static_cast<int8_t>(in[4]));
    return true;
}

inline bool encode_bind_payload(const BindPayload &bind,
                                uint8_t out[kBindPayloadBytes])
{
    if (out == nullptr || bind.link_id == 0u || bind.is_ack > 1u ||
        bind.hop_channels == 0u)
    {
        return false;
    }
    out[0] = static_cast<uint8_t>(bind.link_id & 0xFFu);
    out[1] = static_cast<uint8_t>((bind.link_id >> 8) & 0xFFu);
    out[2] = static_cast<uint8_t>((bind.link_id >> 16) & 0xFFu);
    out[3] = static_cast<uint8_t>((bind.link_id >> 24) & 0xFFu);
    out[4] = bind.is_ack;
    out[5] = bind.hop_channels;
    return true;
}

inline bool decode_bind_payload(const uint8_t *in, size_t len,
                                BindPayload &bind)
{
    if (in == nullptr || len != kBindPayloadBytes)
    {
        return false;
    }
    const uint32_t id = static_cast<uint32_t>(in[0]) |
                        (static_cast<uint32_t>(in[1]) << 8) |
                        (static_cast<uint32_t>(in[2]) << 16) |
                        (static_cast<uint32_t>(in[3]) << 24);
    if (id == 0u || in[4] > 1u || in[5] == 0u)
    {
        return false;
    }
    bind.link_id = id;
    bind.is_ack = in[4];
    bind.hop_channels = in[5];
    return true;
}

// Reassembles segmented AKP frames (starting with AA 55) from AkpTunnel packets.
class AkpTunnelReassembler
{
public:
    static constexpr size_t kMaxAkpBytes = 512u;

    void reset()
    {
        active_ = false;
        length_ = 0u;
        expected_seq_ = 0u;
    }

    // Returns complete AKP frame length when the final segment lands, or 0.
    size_t push(const FrameView &frame, uint8_t *out, size_t out_capacity)
    {
        if (frame.type != PacketType::AkpTunnel || frame.payload_len == 0u)
        {
            return 0u;
        }
        const bool is_first = (frame.flags & kFlagTunnelFirst) != 0u;
        const bool is_last = (frame.flags & kFlagTunnelLast) != 0u;

        if (is_first)
        {
            reset();
            if (frame.payload_len < 2u || frame.payload[0] != 0xAAu ||
                frame.payload[1] != 0x55u)
            {
                return 0u;
            }
            active_ = true;
            expected_seq_ = frame.seq;
        }
        else if (!active_ || frame.seq != expected_seq_)
        {
            reset();
            return 0u;
        }

        if (length_ + frame.payload_len > kMaxAkpBytes)
        {
            reset();
            return 0u;
        }
        memcpy(buffer_ + length_, frame.payload, frame.payload_len);
        length_ += frame.payload_len;
        expected_seq_ = static_cast<uint16_t>(frame.seq + 1u);

        if (!is_last)
        {
            return 0u;
        }

        const size_t complete_len = length_;
        reset();
        if (out == nullptr || out_capacity < complete_len)
        {
            return 0u;
        }
        memcpy(out, buffer_, complete_len);
        return complete_len;
    }

private:
    uint8_t buffer_[kMaxAkpBytes] = {};
    size_t length_ = 0u;
    uint16_t expected_seq_ = 0u;
    bool active_ = false;
};

class LinkSupervisor
{
public:
    static constexpr uint32_t kDefaultFailsafeMs = 500u;

    LinkSupervisor(uint32_t bound_link_id, bool compiled_as_rx,
                   uint32_t failsafe_timeout_ms = kDefaultFailsafeMs)
        : bound_link_id_(bound_link_id),
          compiled_as_rx_(compiled_as_rx),
          failsafe_timeout_ms_(failsafe_timeout_ms)
    {
    }

    void check_role_switch(bool gpio4_high)
    {
        if (!role_switch_matches(gpio4_high, compiled_as_rx_))
        {
            state_ = LinkState::RoleFault;
        }
    }

    uint32_t bound_link_id() const { return bound_link_id_; }

    bool bind(uint32_t link_id)
    {
        if (state_ == LinkState::RoleFault || link_id == 0u)
        {
            return false;
        }
        bound_link_id_ = link_id;
        state_ = LinkState::Searching;
        ever_connected_ = false;
        have_seq_ = false;
        last_seq_ = 0u;
        last_rx_ms_ = 0u;
        window_mask_ = 0u;
        window_count_ = 0u;
        return true;
    }

    bool can_transmit() const
    {
        return state_ != LinkState::RoleFault && bound_link_id_ != 0u;
    }

    FemMode requested_fem_mode(bool want_tx) const
    {
        if (state_ == LinkState::RoleFault)
        {
            return FemMode::Shutdown;
        }
        if (want_tx)
        {
            return can_transmit() ? FemMode::Transmit : FemMode::Shutdown;
        }
        return FemMode::Receive;
    }

    bool accept_frame(const FrameView &frame, uint32_t now_ms)
    {
        if (state_ == LinkState::RoleFault)
        {
            return false;
        }
        if (bound_link_id_ == 0u || frame.link_id != bound_link_id_)
        {
            return false;
        }
        if (!have_seq_)
        {
            have_seq_ = true;
            last_seq_ = frame.seq;
            record_slot(true);
        }
        else
        {
            const uint16_t delta = static_cast<uint16_t>(frame.seq - last_seq_);
            if (delta == 0u || delta > 32768u)
            {
                return false; // duplicate or stale out-of-order frame
            }
            const uint16_t missed = delta > 32u ? 32u : static_cast<uint16_t>(delta - 1u);
            for (uint16_t i = 0; i < missed; ++i)
            {
                record_slot(false);
            }
            record_slot(true);
            last_seq_ = frame.seq;
        }
        last_rx_ms_ = now_ms;
        ever_connected_ = true;
        state_ = LinkState::Connected;
        return true;
    }

    void tick(uint32_t now_ms)
    {
        if (state_ == LinkState::RoleFault)
        {
            return;
        }
        if (state_ == LinkState::Connected &&
            (now_ms - last_rx_ms_) >= failsafe_timeout_ms_)
        {
            state_ = LinkState::Failsafe;
            window_mask_ = 0u;
            window_count_ = 0u;
        }
    }

    LinkState state() const { return state_; }

    uint8_t link_quality() const
    {
        if (window_count_ == 0u)
        {
            return 0u;
        }
        uint32_t bits = window_mask_;
        uint8_t hits = 0u;
        while (bits != 0u)
        {
            hits = static_cast<uint8_t>(hits + (bits & 1u));
            bits >>= 1;
        }
        return static_cast<uint8_t>((static_cast<uint16_t>(hits) * 100u) / window_count_);
    }

private:
    void record_slot(bool received)
    {
        window_mask_ = (window_mask_ << 1) | (received ? 1u : 0u);
        if (window_count_ < 32u)
        {
            ++window_count_;
        }
    }

    uint32_t bound_link_id_;
    bool compiled_as_rx_;
    uint32_t failsafe_timeout_ms_;
    LinkState state_ = LinkState::Searching;
    bool ever_connected_ = false;
    bool have_seq_ = false;
    uint16_t last_seq_ = 0u;
    uint32_t last_rx_ms_ = 0u;
    uint32_t window_mask_ = 0u;
    uint8_t window_count_ = 0u;
};

} // namespace ak_lora
