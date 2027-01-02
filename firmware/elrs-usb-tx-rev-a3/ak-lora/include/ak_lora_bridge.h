#pragma once

#include "ak_lora_hop.h"
#include "ak_sx1280_drv.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Portable, zero-allocation host/FC bridge and two-node TDMA transceiver
// runtime for AK-Link 2.4 on the AerialKit 2.4GHz LoRa Transceiver (Rev A3).
//
// TX side:
//   - Demultiplexes host USB-CDC/serial CRSF RC_CHANNELS_PACKED (0x16) and raw
//     AA 55 AKP frames while discarding boot banners/noise and recovering from
//     truncated frames after a byte-gap timeout.
//   - Segments outbound AKP frames over PacketType::AkpTunnel with stop-and-wait
//     per-chunk ARQ (retries, deduplication, and ACK/timeout handling) while
//     interleaving RC frames so control stays responsive during transfers.
//   - Drives Sx1280Driver TX -> ListenDownlink time-slots across synchronized
//     2.4 GHz ISM hop channels and emits CRSF LINK_STATISTICS (0x14) plus
//     reassembled downlink AKP frames back to the host.
//
// RX side:
//   - Receives OTA RC, Bind, Heartbeat, and AKP tunnel frames via Sx1280Driver.
//   - Emits valid RC channels (and 26-byte CRSF 0x16 frames) or forces clean
//     neutral/disarmed failsafe channels on link timeout, upstream failsafe
//     flag, or RoleFault.
//   - Reassembles and validates uplink AKP frames for the FC UART, and relays
//     FC AKP replies + LinkStats telemetry back to TX in the reply window.
//
// Safety invariants:
//   - Hardware GPIO4 role-switch mismatch latches RoleFault permanently and
//     forces Skyworks RFX2401C FemMode::Shutdown (TXEN=0, RXEN=0).
//   - SX1280 TX drive is strictly clamped to [-18, +5] dBm before reaching the
//     radio driver.

namespace ak_lora
{

// CRSF wire constants (matching firmware/src/core/flight/ak_crsf.h).
constexpr uint8_t kCrsfSyncFc = 0xC8u;
constexpr uint8_t kCrsfSyncHandset = 0xEAu;
constexpr uint8_t kCrsfSyncRx = 0xECu;
constexpr uint8_t kCrsfSyncTx = 0xEEu;
constexpr uint8_t kCrsfTypeLinkStats = 0x14u;
constexpr uint8_t kCrsfTypeRcChannels = 0x16u;
constexpr size_t kCrsfLinkStatsBytes = 10u;
constexpr size_t kCrsfMaxFrameBytes = 64u;
constexpr size_t kCrsfRcFrameBytes = 26u;
constexpr size_t kCrsfLinkStatsFrameBytes = 14u;
constexpr uint32_t kCrsfGapMs = 5u;

// Standard CRSF 11-bit channel endpoints (172..1811, 992 center).
constexpr uint16_t kRcMin = 172u;
constexpr uint16_t kRcMid = 992u;
constexpr uint16_t kRcMax = 1811u;
constexpr uint16_t kRcArmThreshold = 1500u;

// Raw AKP frame constants (matching firmware/src/core/ak_proto.h).
constexpr uint8_t kAkpSync0 = 0xAAu;
constexpr uint8_t kAkpSync1 = 0x55u;
constexpr uint8_t kAkpVersion = 1u;
constexpr size_t kAkpHeaderBytes = 5u;
constexpr size_t kAkpCrcBytes = 2u;
constexpr size_t kAkpMaxPayloadBytes = 255u;
constexpr size_t kAkpMaxFrameBytes = kAkpHeaderBytes + kAkpMaxPayloadBytes + kAkpCrcBytes; // 262
constexpr uint32_t kAkpGapMs = 50u;

// Reliable bridge-level tunnel extension on PacketType::AkpTunnel.
// Uses unused header flag bit 4 for compact ACK packets while preserving
// kFlagTunnelFirst (bit 2) and kFlagTunnelLast (bit 3) on data chunks.
//
// Data chunk payload (4 + chunk_len bytes):
//   [msg_id (1..255)][chunk_idx][chunk_count][chunk_len][data...]
// ACK payload (3 bytes, flags |= kFlagTunnelAck):
//   [msg_id (1..255)][acked_chunk_idx][status (0=ok)]
constexpr uint8_t kFlagTunnelAck = 1u << 4;
constexpr size_t kTunnelArqHeaderBytes = 4u;
constexpr size_t kTunnelAckPayloadBytes = 3u;
constexpr size_t kTunnelMaxChunkBytes = kMaxPayloadBytes - kTunnelArqHeaderBytes; // 237
constexpr size_t kAkpTxQueueDepth = 2u;

// Neutral/disarmed failsafe channels: roll/pitch/yaw centered, throttle and
// all aux channels (including arm/mode switches) low.
inline void fill_failsafe_channels(uint16_t out[kRcChannelCount])
{
    if (out == nullptr)
    {
        return;
    }
    for (size_t i = 0u; i < kRcChannelCount; ++i)
    {
        out[i] = kRcMin;
    }
    out[0] = kRcMid; // Roll (A)
    out[1] = kRcMid; // Pitch (E)
    out[2] = kRcMin; // Throttle (T)
    out[3] = kRcMid; // Yaw (R)
}

constexpr bool is_crsf_sync(uint8_t byte)
{
    return byte == kCrsfSyncFc || byte == kCrsfSyncHandset ||
           byte == kCrsfSyncRx || byte == kCrsfSyncTx;
}

// CRC-8/DVB-S2 (poly 0xD5, init 0x00, no reflection).
inline uint8_t crsf_crc8_dvb_s2(const uint8_t *data, size_t len)
{
    uint8_t crc = 0u;
    for (size_t i = 0u; i < len; ++i)
    {
        crc ^= data[i];
        for (uint8_t bit = 0u; bit < 8u; ++bit)
        {
            if ((crc & 0x80u) != 0u)
            {
                crc = static_cast<uint8_t>((crc << 1) ^ 0xD5u);
            }
            else
            {
                crc = static_cast<uint8_t>(crc << 1);
            }
        }
    }
    return crc;
}

inline size_t encode_crsf_rc_frame(const uint16_t channels[kRcChannelCount],
                                   uint8_t *out, size_t cap,
                                   uint8_t sync = kCrsfSyncFc)
{
    if (channels == nullptr || out == nullptr || cap < kCrsfRcFrameBytes ||
        !is_crsf_sync(sync))
    {
        return 0u;
    }
    uint8_t packed[kRcPayloadBytes] = {};
    if (!pack_rc_channels(channels, packed))
    {
        return 0u;
    }
    out[0] = sync;
    out[1] = static_cast<uint8_t>(kRcPayloadBytes + 2u); // type + 22B + crc
    out[2] = kCrsfTypeRcChannels;
    memcpy(out + 3u, packed, kRcPayloadBytes);
    out[3u + kRcPayloadBytes] = crsf_crc8_dvb_s2(out + 2u, 1u + kRcPayloadBytes);
    return kCrsfRcFrameBytes;
}

// Encodes CRSF LINK_STATISTICS (0x14). Both RSSI bytes carry negated dBm as
// required by CRSF. Byte 6 (uplink_tx_power) carries the clamped SX1280 power
// register (0..23, representing -18..+5 dBm) so host tooling can recover exact
// Rev A3 drive level without loss.
inline size_t encode_crsf_link_stats_frame(const LinkStatsPayload &stats,
                                           uint8_t *out, size_t cap,
                                           uint8_t sync = kCrsfSyncFc)
{
    if (out == nullptr || cap < kCrsfLinkStatsFrameBytes || !is_crsf_sync(sync))
    {
        return 0u;
    }
    int16_t neg_rssi = static_cast<int16_t>(-static_cast<int16_t>(stats.rssi_dbm));
    if (neg_rssi < 0)
    {
        neg_rssi = 0;
    }
    else if (neg_rssi > 127)
    {
        neg_rssi = 127;
    }
    const uint8_t rssi_byte = static_cast<uint8_t>(neg_rssi);
    const uint8_t ul_lq = stats.uplink_lq > 100u ? 100u : stats.uplink_lq;
    const uint8_t dl_lq = stats.downlink_lq > 100u ? 100u : stats.downlink_lq;
    const uint8_t pwr_reg = dbm_to_sx1280_power_reg(stats.tx_drive_dbm);

    out[0] = sync;
    out[1] = static_cast<uint8_t>(kCrsfLinkStatsBytes + 2u); // type + 10B + crc
    out[2] = kCrsfTypeLinkStats;
    out[3] = rssi_byte;
    out[4] = rssi_byte;
    out[5] = ul_lq;
    out[6] = static_cast<uint8_t>(stats.snr_db);
    out[7] = 0u; // active_antenna
    out[8] = 0u; // rf_mode
    out[9] = pwr_reg;
    out[10] = rssi_byte;
    out[11] = dl_lq;
    out[12] = static_cast<uint8_t>(stats.snr_db);
    out[13] = crsf_crc8_dvb_s2(out + 2u, 1u + kCrsfLinkStatsBytes);
    return kCrsfLinkStatsFrameBytes;
}

inline bool decode_crsf_link_stats_frame(const uint8_t *data, size_t len,
                                         LinkStatsPayload &out)
{
    if (data == nullptr || len != kCrsfLinkStatsFrameBytes ||
        !is_crsf_sync(data[0]) || data[1] != kCrsfLinkStatsBytes + 2u ||
        data[2] != kCrsfTypeLinkStats)
    {
        return false;
    }
    if (crsf_crc8_dvb_s2(data + 2u, 1u + kCrsfLinkStatsBytes) != data[13])
    {
        return false;
    }
    const int16_t neg_rssi = data[3] > 127u ? 127 : static_cast<int16_t>(data[3]);
    out.rssi_dbm = static_cast<int8_t>(-neg_rssi);
    out.snr_db = static_cast<int8_t>(data[6]);
    out.uplink_lq = data[5] > 100u ? 100u : data[5];
    out.downlink_lq = data[11] > 100u ? 100u : data[11];
    out.tx_drive_dbm = clamp_sx1280_drive_dbm(
        static_cast<int8_t>(static_cast<int16_t>(data[9]) - 18));
    return true;
}

inline size_t encode_akp_frame(uint8_t cmd, const uint8_t *payload, size_t len,
                               uint8_t *out, size_t cap)
{
    if (out == nullptr || len > kAkpMaxPayloadBytes ||
        (len > 0u && payload == nullptr))
    {
        return 0u;
    }
    const size_t total = kAkpHeaderBytes + len + kAkpCrcBytes;
    if (cap < total)
    {
        return 0u;
    }
    out[0] = kAkpSync0;
    out[1] = kAkpSync1;
    out[2] = kAkpVersion;
    out[3] = cmd;
    out[4] = static_cast<uint8_t>(len);
    if (len > 0u)
    {
        memcpy(out + kAkpHeaderBytes, payload, len);
    }
    const uint16_t crc = crc16_ccitt(out + 2u, 3u + len);
    out[kAkpHeaderBytes + len] = static_cast<uint8_t>(crc & 0xFFu);
    out[kAkpHeaderBytes + len + 1u] = static_cast<uint8_t>((crc >> 8) & 0xFFu);
    return total;
}

inline bool validate_akp_frame(const uint8_t *data, size_t len)
{
    if (data == nullptr || len < kAkpHeaderBytes + kAkpCrcBytes ||
        len > kAkpMaxFrameBytes)
    {
        return false;
    }
    if (data[0] != kAkpSync0 || data[1] != kAkpSync1 || data[2] != kAkpVersion)
    {
        return false;
    }
    const size_t payload_len = data[4];
    if (len != kAkpHeaderBytes + payload_len + kAkpCrcBytes)
    {
        return false;
    }
    const uint16_t expected = crc16_ccitt(data + 2u, 3u + payload_len);
    const uint16_t actual = static_cast<uint16_t>(
        data[kAkpHeaderBytes + payload_len] |
        (static_cast<uint16_t>(data[kAkpHeaderBytes + payload_len + 1u]) << 8));
    return expected == actual;
}

// Byte-stream demultiplexer accepting interleaved CRSF frames and raw AA 55
// AKP frames while discarding ASCII boot banners/noise and resynchronizing on
// bad CRCs or truncated frame gaps.
class HostStreamDemux
{
public:
    enum class Event : uint8_t
    {
        None = 0,
        RcChannels = 1,
        AkpFrame = 2,
    };

    struct ParsedFrame
    {
        Event event = Event::None;
        uint16_t rc_channels[kRcChannelCount] = {};
        uint8_t akp_frame[kAkpMaxFrameBytes] = {};
        size_t akp_len = 0u;
    };

    void reset()
    {
        len_ = 0u;
        last_byte_ms_ = 0u;
        have_byte_ = false;
    }

    Event push_byte(uint8_t byte, uint32_t now_ms, ParsedFrame &out)
    {
        out.event = Event::None;
        out.akp_len = 0u;

        if (have_byte_ && len_ > 0u)
        {
            const uint32_t gap =
                buf_[0] == kAkpSync0 ? kAkpGapMs : kCrsfGapMs;
            if ((now_ms - last_byte_ms_) > gap)
            {
                discarded_bytes_ += len_;
                len_ = 0u;
            }
        }
        last_byte_ms_ = now_ms;
        have_byte_ = true;

        if (len_ >= sizeof(buf_))
        {
            consume(1u);
            ++discarded_bytes_;
        }
        buf_[len_++] = byte;

        while (len_ > 0u)
        {
            if (buf_[0] == kAkpSync0)
            {
                if (len_ < 2u)
                {
                    return Event::None;
                }
                if (buf_[1] != kAkpSync1)
                {
                    consume(1u);
                    ++discarded_bytes_;
                    continue;
                }
                if (len_ < kAkpHeaderBytes)
                {
                    return Event::None;
                }
                if (buf_[2] != kAkpVersion)
                {
                    consume(1u);
                    ++discarded_bytes_;
                    continue;
                }
                const size_t total =
                    kAkpHeaderBytes + static_cast<size_t>(buf_[4]) + kAkpCrcBytes;
                if (len_ < total)
                {
                    return Event::None;
                }
                if (!validate_akp_frame(buf_, total))
                {
                    ++akp_crc_errors_;
                    consume(1u);
                    continue;
                }
                memcpy(out.akp_frame, buf_, total);
                out.akp_len = total;
                out.event = Event::AkpFrame;
                ++akp_frames_;
                consume(total);
                return Event::AkpFrame;
            }

            if (is_crsf_sync(buf_[0]))
            {
                if (len_ < 2u)
                {
                    return Event::None;
                }
                const size_t field_len = buf_[1];
                if (field_len < 2u || field_len > kCrsfMaxFrameBytes - 2u)
                {
                    consume(1u);
                    ++discarded_bytes_;
                    continue;
                }
                const size_t total = field_len + 2u;
                if (len_ < total)
                {
                    return Event::None;
                }
                const uint8_t crc = crsf_crc8_dvb_s2(buf_ + 2u, field_len - 1u);
                if (crc != buf_[total - 1u])
                {
                    ++crsf_crc_errors_;
                    consume(1u);
                    continue;
                }
                const uint8_t type = buf_[2];
                const size_t payload_len = field_len - 2u;
                if (type == kCrsfTypeRcChannels && payload_len == kRcPayloadBytes)
                {
                    unpack_rc_channels(buf_ + 3u, out.rc_channels);
                    out.event = Event::RcChannels;
                    ++crsf_rc_frames_;
                    consume(total);
                    return Event::RcChannels;
                }
                ++crsf_other_frames_;
                consume(total);
                continue;
            }

            consume(1u);
            ++discarded_bytes_;
        }
        return Event::None;
    }

    uint32_t crsf_rc_frames() const { return crsf_rc_frames_; }
    uint32_t crsf_other_frames() const { return crsf_other_frames_; }
    uint32_t crsf_crc_errors() const { return crsf_crc_errors_; }
    uint32_t akp_frames() const { return akp_frames_; }
    uint32_t akp_crc_errors() const { return akp_crc_errors_; }
    uint32_t discarded_bytes() const { return discarded_bytes_; }

private:
    void consume(size_t count)
    {
        if (count >= len_)
        {
            len_ = 0u;
            return;
        }
        memmove(buf_, buf_ + count, len_ - count);
        len_ -= count;
    }

    uint8_t buf_[kAkpMaxFrameBytes + 16u] = {};
    size_t len_ = 0u;
    uint32_t last_byte_ms_ = 0u;
    bool have_byte_ = false;
    uint32_t crsf_rc_frames_ = 0u;
    uint32_t crsf_other_frames_ = 0u;
    uint32_t crsf_crc_errors_ = 0u;
    uint32_t akp_frames_ = 0u;
    uint32_t akp_crc_errors_ = 0u;
    uint32_t discarded_bytes_ = 0u;
};

// Stop-and-wait multi-chunk AKP sender queue (zero-allocation).
class AkpTunnelSender
{
public:
    void reset()
    {
        head_ = 0u;
        count_ = 0u;
        msg_id_ = 1u;
        chunk_idx_ = 0u;
        chunk_count_ = 0u;
        awaiting_ack_ = false;
        last_send_ms_ = 0u;
        attempts_ = 0u;
    }

    bool enqueue(const uint8_t *frame, size_t len)
    {
        if (frame == nullptr || !validate_akp_frame(frame, len) ||
            count_ >= kAkpTxQueueDepth)
        {
            if (count_ >= kAkpTxQueueDepth)
            {
                ++dropped_;
            }
            return false;
        }
        const size_t slot = (head_ + count_) % kAkpTxQueueDepth;
        memcpy(queue_[slot].data, frame, len);
        queue_[slot].len = len;
        ++count_;
        return true;
    }

    bool has_pending() const { return count_ > 0u; }

    // Builds the next chunk (or retransmission) when ready. Returns payload
    // length (> 0) and populates flags, or 0 if waiting for an ACK timeout or
    // empty. Aborts the active message if max_retries is reached.
    size_t prepare_chunk(uint32_t now_ms, uint32_t retry_ms,
                         uint8_t max_retries, uint8_t max_chunk_bytes,
                         uint8_t &flags_out, uint8_t *payload_out,
                         size_t payload_cap)
    {
        if (count_ == 0u || payload_out == nullptr ||
            payload_cap < kTunnelArqHeaderBytes + 1u)
        {
            return 0u;
        }
        if (max_chunk_bytes == 0u || max_chunk_bytes > kTunnelMaxChunkBytes)
        {
            max_chunk_bytes = static_cast<uint8_t>(kTunnelMaxChunkBytes);
        }
        const size_t msg_len = queue_[head_].len;
        if (chunk_count_ == 0u)
        {
            chunk_count_ = static_cast<uint8_t>(
                (msg_len + max_chunk_bytes - 1u) / max_chunk_bytes);
            chunk_idx_ = 0u;
            awaiting_ack_ = false;
            attempts_ = 0u;
        }
        if (awaiting_ack_)
        {
            if ((now_ms - last_send_ms_) < retry_ms)
            {
                return 0u;
            }
            if (attempts_ >= max_retries)
            {
                ++aborted_;
                pop_head();
                return 0u;
            }
            ++retries_;
        }

        const size_t offset = static_cast<size_t>(chunk_idx_) * max_chunk_bytes;
        size_t chunk_len = msg_len - offset;
        if (chunk_len > max_chunk_bytes)
        {
            chunk_len = max_chunk_bytes;
        }
        if (payload_cap < kTunnelArqHeaderBytes + chunk_len)
        {
            return 0u;
        }
        payload_out[0] = msg_id_;
        payload_out[1] = chunk_idx_;
        payload_out[2] = chunk_count_;
        payload_out[3] = static_cast<uint8_t>(chunk_len);
        memcpy(payload_out + kTunnelArqHeaderBytes, queue_[head_].data + offset, chunk_len);
        flags_out = 0u;
        if (chunk_idx_ == 0u)
        {
            flags_out |= kFlagTunnelFirst;
        }
        if (chunk_idx_ + 1u == chunk_count_)
        {
            flags_out |= kFlagTunnelLast;
        }
        return kTunnelArqHeaderBytes + chunk_len;
    }

    void mark_chunk_sent(uint32_t now_ms)
    {
        if (count_ == 0u)
        {
            return;
        }
        awaiting_ack_ = true;
        last_send_ms_ = now_ms;
        ++attempts_;
        ++chunks_sent_;
    }

    bool on_ack(const uint8_t *payload, size_t len)
    {
        if (count_ == 0u || !awaiting_ack_ || payload == nullptr ||
            len != kTunnelAckPayloadBytes)
        {
            return false;
        }
        if (payload[0] != msg_id_ || payload[1] != chunk_idx_)
        {
            return false;
        }
        if (payload[2] != 0u)
        {
            ++aborted_;
            pop_head();
            return true;
        }
        awaiting_ack_ = false;
        attempts_ = 0u;
        ++chunk_idx_;
        if (chunk_idx_ >= chunk_count_)
        {
            ++messages_sent_;
            pop_head();
        }
        return true;
    }

    uint32_t messages_sent() const { return messages_sent_; }
    uint32_t chunks_sent() const { return chunks_sent_; }
    uint32_t retries() const { return retries_; }
    uint32_t aborted() const { return aborted_; }
    uint32_t dropped() const { return dropped_; }

private:
    struct Entry
    {
        uint8_t data[kAkpMaxFrameBytes] = {};
        size_t len = 0u;
    };

    void pop_head()
    {
        head_ = (head_ + 1u) % kAkpTxQueueDepth;
        if (count_ > 0u)
        {
            --count_;
        }
        chunk_idx_ = 0u;
        chunk_count_ = 0u;
        awaiting_ack_ = false;
        attempts_ = 0u;
        msg_id_ = msg_id_ == 255u ? 1u : static_cast<uint8_t>(msg_id_ + 1u);
    }

    Entry queue_[kAkpTxQueueDepth] = {};
    size_t head_ = 0u;
    size_t count_ = 0u;
    uint8_t msg_id_ = 1u;
    uint8_t chunk_idx_ = 0u;
    uint8_t chunk_count_ = 0u;
    bool awaiting_ack_ = false;
    uint32_t last_send_ms_ = 0u;
    uint8_t attempts_ = 0u;
    uint32_t messages_sent_ = 0u;
    uint32_t chunks_sent_ = 0u;
    uint32_t retries_ = 0u;
    uint32_t aborted_ = 0u;
    uint32_t dropped_ = 0u;
};

// Deduplicating receiver side for AkpTunnelSender chunks with pending ACK state.
class AkpTunnelReceiver
{
public:
    void reset()
    {
        active_ = false;
        active_msg_id_ = 0u;
        expected_chunk_ = 0u;
        expected_count_ = 0u;
        length_ = 0u;
        have_completed_ = false;
        completed_msg_id_ = 0u;
        completed_last_chunk_ = 0u;
        ack_pending_ = false;
    }

    bool has_pending_ack() const { return ack_pending_; }

    size_t peek_ack(uint8_t out[kTunnelAckPayloadBytes]) const
    {
        if (!ack_pending_ || out == nullptr)
        {
            return 0u;
        }
        out[0] = ack_msg_id_;
        out[1] = ack_chunk_idx_;
        out[2] = ack_status_;
        return kTunnelAckPayloadBytes;
    }

    void clear_pending_ack() { ack_pending_ = false; }

    // Pushes one data chunk frame. Returns complete validated AKP frame length
    // (> 0) when the final chunk completes, or 0 otherwise. Always queues an
    // ACK (status 0 = ok, 1 = reject) for valid-envelope chunks.
    size_t push_chunk(const FrameView &frame, uint8_t *out, size_t out_cap)
    {
        if (frame.type != PacketType::AkpTunnel ||
            (frame.flags & kFlagTunnelAck) != 0u ||
            frame.payload == nullptr ||
            frame.payload_len < kTunnelArqHeaderBytes + 1u)
        {
            ++errors_;
            return 0u;
        }
        const uint8_t msg_id = frame.payload[0];
        const uint8_t chunk_idx = frame.payload[1];
        const uint8_t chunk_count = frame.payload[2];
        const uint8_t chunk_len = frame.payload[3];
        if (msg_id == 0u || chunk_count == 0u || chunk_idx >= chunk_count ||
            chunk_len == 0u ||
            frame.payload_len != kTunnelArqHeaderBytes + chunk_len)
        {
            ++errors_;
            queue_ack(msg_id, chunk_idx, 1u);
            return 0u;
        }

        // Duplicate delivery of the final chunk of an already completed message.
        if (have_completed_ && msg_id == completed_msg_id_ &&
            chunk_idx == completed_last_chunk_)
        {
            ++duplicates_;
            queue_ack(msg_id, chunk_idx, 0u);
            return 0u;
        }

        // Duplicate delivery of the most recently buffered chunk.
        if (active_ && msg_id == active_msg_id_ &&
            expected_chunk_ > 0u && chunk_idx == expected_chunk_ - 1u)
        {
            ++duplicates_;
            queue_ack(msg_id, chunk_idx, 0u);
            return 0u;
        }

        if (chunk_idx == 0u)
        {
            active_ = true;
            active_msg_id_ = msg_id;
            expected_chunk_ = 0u;
            expected_count_ = chunk_count;
            length_ = 0u;
        }
        else if (!active_ || msg_id != active_msg_id_ ||
                 chunk_count != expected_count_ || chunk_idx != expected_chunk_)
        {
            ++errors_;
            queue_ack(msg_id, chunk_idx, 1u);
            return 0u;
        }

        if (length_ + chunk_len > kAkpMaxFrameBytes)
        {
            active_ = false;
            ++errors_;
            queue_ack(msg_id, chunk_idx, 1u);
            return 0u;
        }

        memcpy(buffer_ + length_, frame.payload + kTunnelArqHeaderBytes, chunk_len);
        length_ += chunk_len;
        ++expected_chunk_;

        if (chunk_idx + 1u < chunk_count)
        {
            queue_ack(msg_id, chunk_idx, 0u);
            return 0u;
        }

        const size_t total = length_;
        active_ = false;
        length_ = 0u;
        if (!validate_akp_frame(buffer_, total) || out == nullptr || out_cap < total)
        {
            ++errors_;
            queue_ack(msg_id, chunk_idx, 1u);
            return 0u;
        }
        memcpy(out, buffer_, total);
        have_completed_ = true;
        completed_msg_id_ = msg_id;
        completed_last_chunk_ = chunk_idx;
        ++messages_received_;
        queue_ack(msg_id, chunk_idx, 0u);
        return total;
    }

    uint32_t messages_received() const { return messages_received_; }
    uint32_t duplicates() const { return duplicates_; }
    uint32_t errors() const { return errors_; }

private:
    void queue_ack(uint8_t msg_id, uint8_t chunk_idx, uint8_t status)
    {
        ack_msg_id_ = msg_id;
        ack_chunk_idx_ = chunk_idx;
        ack_status_ = status;
        ack_pending_ = true;
    }

    uint8_t buffer_[kAkpMaxFrameBytes] = {};
    size_t length_ = 0u;
    bool active_ = false;
    uint8_t active_msg_id_ = 0u;
    uint8_t expected_chunk_ = 0u;
    uint8_t expected_count_ = 0u;
    bool have_completed_ = false;
    uint8_t completed_msg_id_ = 0u;
    uint8_t completed_last_chunk_ = 0u;
    bool ack_pending_ = false;
    uint8_t ack_msg_id_ = 0u;
    uint8_t ack_chunk_idx_ = 0u;
    uint8_t ack_status_ = 0u;
    uint32_t messages_received_ = 0u;
    uint32_t duplicates_ = 0u;
    uint32_t errors_ = 0u;
};

struct BridgeConfig
{
    uint32_t link_id = 0u;
    uint8_t hop_channels = ChannelHopTable::kDefaultChannelCount;
    uint32_t slot_period_ms = 10u;
    uint32_t rx_listen_window_ms = 4u;
    uint32_t telemetry_interval_slots = 5u;
    uint32_t failsafe_timeout_ms = LinkSupervisor::kDefaultFailsafeMs;
    uint32_t rc_input_timeout_ms = 500u;
    uint32_t hop_resync_coast_ms = 800u;
    uint32_t hop_rx_guard_ms = 0u;
    uint8_t hop_dwell_extra_slots = 2u;
    uint8_t hop_initial_scan_slot = 0u;
    bool hop_cold_acquire = false;
    uint32_t akp_retry_ms = 25u;
    uint8_t akp_max_retries = 8u;
    uint8_t akp_chunk_bytes = 64u;
    uint32_t bind_retry_ms = 40u;
    uint8_t arm_channel_index = 5u; // CH6 default (AerialKit profile)
    int8_t tx_drive_dbm = kDefaultDriveDbm;
    Sx1280PacketType packet_type = Sx1280PacketType::LoRa;
    StandbyMode standby_mode = StandbyMode::Xosc;
    RegulatorMode regulator = RegulatorMode::Dcdc;
    RampTime ramp_time = RampTime::Us20;
    uint32_t busy_timeout_us = kDefaultBusyTimeoutUs;
    uint32_t busy_max_polls = kDefaultBusyMaxPolls;
};

inline Sx1280Config make_sx1280_config(const BridgeConfig &cfg)
{
    Sx1280Config out;
    out.packet_type = cfg.packet_type;
    out.standby_mode = cfg.standby_mode;
    out.regulator = cfg.regulator;
    out.ramp_time = cfg.ramp_time;
    out.tx_drive_dbm = clamp_sx1280_drive_dbm(cfg.tx_drive_dbm);
    out.busy_timeout_us = cfg.busy_timeout_us;
    out.busy_max_polls = cfg.busy_max_polls;
    return out;
}

struct TxHostOutput
{
    bool has_link_stats = false;
    LinkStatsPayload link_stats = {};
    uint8_t crsf_link_stats[kCrsfLinkStatsFrameBytes] = {};
    bool has_akp = false;
    uint8_t akp_frame[kAkpMaxFrameBytes] = {};
    size_t akp_len = 0u;
    bool bind_complete = false;
};

struct RxFcOutput
{
    bool has_rc = false;
    bool failsafe = false;
    uint16_t rc_channels[kRcChannelCount] = {};
    uint8_t crsf_rc[kCrsfRcFrameBytes] = {};
    bool has_akp = false;
    uint8_t akp_frame[kAkpMaxFrameBytes] = {};
    size_t akp_len = 0u;
    bool bind_complete = false;
};

// Host PC <-> TX bridge runtime driving Sx1280Driver in TX/ListenDownlink slots.
class TxBridge
{
public:
    TxBridge(Sx1280Hal &hal, const BridgeConfig &cfg = {})
        : cfg_(cfg),
          supervisor_(cfg.link_id, /*compiled_as_rx=*/false, cfg.failsafe_timeout_ms),
          driver_(hal, supervisor_, make_sx1280_config(cfg))
    {
        cfg_.tx_drive_dbm = clamp_sx1280_drive_dbm(cfg_.tx_drive_dbm);
        fill_failsafe_channels(host_rc_);
    }

    DrvStatus init(uint32_t now_ms)
    {
        DrvStatus st = driver_.init(ChannelHopTable::bind_freq_hz());
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        phase_ = Phase::Idle;
        slot_origin_ms_ = now_ms;
        next_slot_ms_ = now_ms;
        if (cfg_.link_id != 0u)
        {
            if (!hops_.init_from_link_id(cfg_.link_id, cfg_.hop_channels))
            {
                return DrvStatus::InvalidArg;
            }
            have_hop_origin_ = true;
            binding_ = false;
            st = driver_.set_rf_frequency(hops_.freq_for_hop(0u));
        }
        return st;
    }

    DrvStatus start_bind(uint32_t candidate_link_id, uint32_t now_ms)
    {
        if (driver_.check_role_switch() != DrvStatus::Ok)
        {
            return DrvStatus::RoleFault;
        }
        if (candidate_link_id == 0u || cfg_.hop_channels == 0u ||
            cfg_.hop_channels > ChannelHopTable::kMaxChannels)
        {
            return DrvStatus::InvalidArg;
        }
        if (!supervisor_.bind(candidate_link_id))
        {
            return DrvStatus::RoleFault;
        }
        bind_link_id_ = candidate_link_id;
        binding_ = true;
        have_hop_origin_ = false;
        next_bind_ms_ = now_ms;
        next_slot_ms_ = now_ms;
        phase_ = Phase::Idle;
        akp_tx_.reset();
        akp_rx_.reset();
        return driver_.set_rf_frequency(ChannelHopTable::bind_freq_hz());
    }

    // Feeds raw bytes from host USB-CDC/serial (CRSF RC + AA 55 AKP frames).
    void feed_host_bytes(const uint8_t *data, size_t len, uint32_t now_ms)
    {
        if (data == nullptr || len == 0u)
        {
            return;
        }
        HostStreamDemux::ParsedFrame parsed;
        for (size_t i = 0u; i < len; ++i)
        {
            const auto ev = demux_.push_byte(data[i], now_ms, parsed);
            if (ev == HostStreamDemux::Event::RcChannels)
            {
                memcpy(host_rc_, parsed.rc_channels, sizeof(host_rc_));
                have_host_rc_ = true;
                last_host_rc_ms_ = now_ms;
            }
            else if (ev == HostStreamDemux::Event::AkpFrame)
            {
                akp_tx_.enqueue(parsed.akp_frame, parsed.akp_len);
            }
        }
    }

    DrvStatus tick(uint32_t now_ms, TxHostOutput &out)
    {
        out = {};
        if (driver_.check_role_switch() != DrvStatus::Ok)
        {
            phase_ = Phase::Fault;
            return DrvStatus::RoleFault;
        }

        RxResult rx_res = {};
        DrvStatus st = driver_.poll_dio1(rx_res);
        if (st != DrvStatus::Ok || rx_res.event == RadioEvent::Fault)
        {
            if (st == DrvStatus::RoleFault)
            {
                phase_ = Phase::Fault;
            }
            return st != DrvStatus::Ok ? st : rx_res.status;
        }

        if (phase_ == Phase::WaitTxDone && rx_res.event == RadioEvent::TxDone)
        {
            if (sent_akp_data_pending_)
            {
                akp_tx_.mark_chunk_sent(now_ms);
                sent_akp_data_pending_ = false;
            }
            if (sent_akp_ack_pending_)
            {
                akp_rx_.clear_pending_ack();
                sent_akp_ack_pending_ = false;
            }
            st = driver_.start_receive();
            if (st != DrvStatus::Ok)
            {
                return st;
            }
            phase_ = Phase::ListenDownlink;
            listen_deadline_ms_ = now_ms + cfg_.rx_listen_window_ms;
            return DrvStatus::Ok;
        }

        if (phase_ == Phase::ListenDownlink)
        {
            if (rx_res.event == RadioEvent::RxPacket)
            {
                handle_downlink_packet(rx_res, now_ms, out);
                phase_ = Phase::Idle;
            }
            else if (rx_res.event == RadioEvent::RxCrcError ||
                     rx_res.event == RadioEvent::RxHeaderError ||
                     rx_res.event == RadioEvent::Timeout)
            {
                phase_ = Phase::Idle;
            }
            else if (static_cast<int32_t>(now_ms - listen_deadline_ms_) >= 0)
            {
                st = driver_.set_standby(cfg_.standby_mode);
                if (st != DrvStatus::Ok)
                {
                    return st;
                }
                phase_ = Phase::Idle;
            }
        }

        if (phase_ != Phase::Idle || !supervisor_.can_transmit())
        {
            return DrvStatus::Ok;
        }
        if (static_cast<int32_t>(now_ms - next_slot_ms_) < 0)
        {
            return DrvStatus::Ok;
        }

        return run_tx_slot(now_ms);
    }

    LinkState link_state() const { return supervisor_.state(); }
    FemMode fem_mode() const { return driver_.fem_mode(); }
    DrvFault fault() const { return driver_.fault(); }
    int8_t applied_tx_drive_dbm() const { return driver_.applied_tx_drive_dbm(); }
    uint32_t bound_link_id() const { return supervisor_.bound_link_id(); }
    uint32_t current_freq_hz() const { return driver_.current_freq_hz(); }
    bool is_binding() const { return binding_; }
    uint32_t tx_rc_frames() const { return tx_rc_frames_; }
    uint32_t tx_heartbeats() const { return tx_heartbeats_; }
    const AkpTunnelSender &akp_sender() const { return akp_tx_; }
    const AkpTunnelReceiver &akp_receiver() const { return akp_rx_; }
    const HostStreamDemux &demux() const { return demux_; }
    const ChannelHopTable &hop_table() const { return hops_; }
    Sx1280Driver &driver() { return driver_; }

private:
    enum class Phase : uint8_t
    {
        Idle = 0,
        WaitTxDone = 1,
        ListenDownlink = 2,
        Fault = 3,
    };

    DrvStatus run_tx_slot(uint32_t now_ms)
    {
        const uint32_t slot_period = cfg_.slot_period_ms > 0u ? cfg_.slot_period_ms : 1u;
        next_slot_ms_ = now_ms + slot_period;

        if (binding_)
        {
            if (static_cast<int32_t>(now_ms - next_bind_ms_) < 0)
            {
                return DrvStatus::Ok;
            }
            DrvStatus st = driver_.set_rf_frequency(ChannelHopTable::bind_freq_hz());
            if (st != DrvStatus::Ok)
            {
                return st;
            }
            const BindPayload req = {
                bind_link_id_, kBindFlagRequest, cfg_.hop_channels};
            uint8_t wire[kBindPayloadBytes] = {};
            if (!encode_bind_payload(req, wire))
            {
                return DrvStatus::InvalidArg;
            }
            next_bind_ms_ = now_ms + cfg_.bind_retry_ms;
            st = driver_.transmit_frame(
                PacketType::Bind, next_tx_seq_++, 0u, wire, sizeof(wire));
            if (st == DrvStatus::Ok)
            {
                phase_ = Phase::WaitTxDone;
            }
            return st;
        }

        if (!have_hop_origin_)
        {
            return DrvStatus::Ok;
        }
        const uint32_t slot_idx = (now_ms - slot_origin_ms_) / slot_period;
        DrvStatus st = driver_.hop_to(hops_, slot_idx);
        if (st != DrvStatus::Ok)
        {
            return st;
        }

        // Priority 1: acknowledge any received downlink AKP chunk promptly.
        if (akp_rx_.has_pending_ack())
        {
            uint8_t ack_buf[kTunnelAckPayloadBytes] = {};
            const size_t ack_len = akp_rx_.peek_ack(ack_buf);
            st = driver_.transmit_frame(
                PacketType::AkpTunnel, next_tx_seq_++, kFlagTunnelAck,
                ack_buf, ack_len);
            if (st == DrvStatus::Ok)
            {
                sent_akp_ack_pending_ = true;
                phase_ = Phase::WaitTxDone;
                last_tx_was_akp_ = true;
            }
            return st;
        }

        // Priority 2: send queued AKP chunk, alternating with RC when both are
        // active so flight control stays responsive during multi-chunk transfers.
        uint8_t chunk_buf[kMaxPayloadBytes] = {};
        uint8_t chunk_flags = 0u;
        const bool allow_akp = !last_tx_was_akp_ || !have_host_rc_;
        if (allow_akp)
        {
            const size_t chunk_len = akp_tx_.prepare_chunk(
                now_ms, cfg_.akp_retry_ms, cfg_.akp_max_retries,
                cfg_.akp_chunk_bytes, chunk_flags, chunk_buf, sizeof(chunk_buf));
            if (chunk_len > 0u)
            {
                st = driver_.transmit_frame(
                    PacketType::AkpTunnel, next_tx_seq_++, chunk_flags,
                    chunk_buf, chunk_len);
                if (st == DrvStatus::Ok)
                {
                    sent_akp_data_pending_ = true;
                    phase_ = Phase::WaitTxDone;
                    last_tx_was_akp_ = true;
                }
                return st;
            }
        }

        // Priority 3: send RC channels (or neutral/disarmed failsafe if host timed out).
        if (have_host_rc_)
        {
            const bool host_stale =
                (now_ms - last_host_rc_ms_) >= cfg_.rc_input_timeout_ms;
            uint16_t to_send[kRcChannelCount] = {};
            uint8_t flags = 0u;
            if (host_stale)
            {
                fill_failsafe_channels(to_send);
                flags |= kFlagFailsafe;
            }
            else
            {
                memcpy(to_send, host_rc_, sizeof(to_send));
                if (cfg_.arm_channel_index < kRcChannelCount &&
                    to_send[cfg_.arm_channel_index] > kRcArmThreshold)
                {
                    flags |= kFlagArmed;
                }
            }
            uint8_t rc_wire[kRcPayloadBytes] = {};
            if (!pack_rc_channels(to_send, rc_wire))
            {
                return DrvStatus::InvalidArg;
            }
            st = driver_.transmit_frame(
                PacketType::RcChannels, next_tx_seq_++, flags,
                rc_wire, sizeof(rc_wire));
            if (st == DrvStatus::Ok)
            {
                ++tx_rc_frames_;
                phase_ = Phase::WaitTxDone;
                last_tx_was_akp_ = false;
            }
            return st;
        }

        // Priority 4: idle heartbeat keeps link alive and opens RX reply slot.
        st = driver_.transmit_frame(
            PacketType::Heartbeat, next_tx_seq_++, 0u, nullptr, 0u);
        if (st == DrvStatus::Ok)
        {
            ++tx_heartbeats_;
            phase_ = Phase::WaitTxDone;
            last_tx_was_akp_ = false;
        }
        return st;
    }

    void handle_downlink_packet(const RxResult &rx_res, uint32_t now_ms,
                                TxHostOutput &out)
    {
        if (!rx_res.frame_valid)
        {
            return;
        }
        if (binding_ && rx_res.frame.type == PacketType::Bind && rx_res.accepted)
        {
            BindPayload ack = {};
            if (decode_bind_payload(rx_res.frame.payload,
                                    rx_res.frame.payload_len, ack) &&
                ack.is_ack == kBindFlagAck && ack.link_id == bind_link_id_)
            {
                if (hops_.init_from_link_id(ack.link_id, ack.hop_channels))
                {
                    binding_ = false;
                    have_hop_origin_ = true;
                    slot_origin_ms_ = now_ms;
                    next_slot_ms_ = now_ms + cfg_.slot_period_ms;
                    out.bind_complete = true;
                }
            }
            return;
        }
        if (!rx_res.accepted)
        {
            return;
        }
        if (rx_res.frame.type == PacketType::LinkStats)
        {
            LinkStatsPayload stats = {};
            if (decode_link_stats(rx_res.frame.payload,
                                  rx_res.frame.payload_len, stats))
            {
                stats.downlink_lq = supervisor_.link_quality();
                stats.tx_drive_dbm = driver_.applied_tx_drive_dbm();
                out.has_link_stats = true;
                out.link_stats = stats;
                encode_crsf_link_stats_frame(
                    stats, out.crsf_link_stats, sizeof(out.crsf_link_stats));
            }
        }
        else if (rx_res.frame.type == PacketType::AkpTunnel)
        {
            if ((rx_res.frame.flags & kFlagTunnelAck) != 0u)
            {
                akp_tx_.on_ack(rx_res.frame.payload, rx_res.frame.payload_len);
            }
            else
            {
                const size_t got = akp_rx_.push_chunk(
                    rx_res.frame, out.akp_frame, sizeof(out.akp_frame));
                if (got > 0u)
                {
                    out.has_akp = true;
                    out.akp_len = got;
                }
            }
        }
    }

    BridgeConfig cfg_;
    LinkSupervisor supervisor_;
    Sx1280Driver driver_;
    ChannelHopTable hops_;
    HostStreamDemux demux_;
    AkpTunnelSender akp_tx_;
    AkpTunnelReceiver akp_rx_;
    Phase phase_ = Phase::Idle;
    bool binding_ = false;
    uint32_t bind_link_id_ = 0u;
    bool have_hop_origin_ = false;
    uint32_t slot_origin_ms_ = 0u;
    uint32_t next_slot_ms_ = 0u;
    uint32_t next_bind_ms_ = 0u;
    uint32_t listen_deadline_ms_ = 0u;
    uint16_t next_tx_seq_ = 1u;
    uint16_t host_rc_[kRcChannelCount] = {};
    bool have_host_rc_ = false;
    uint32_t last_host_rc_ms_ = 0u;
    bool sent_akp_data_pending_ = false;
    bool sent_akp_ack_pending_ = false;
    bool last_tx_was_akp_ = false;
    uint32_t tx_rc_frames_ = 0u;
    uint32_t tx_heartbeats_ = 0u;
};

// Mock FC / FC UART <-> RX bridge runtime driving Sx1280Driver in RX/Reply slots.
class RxBridge
{
public:
    RxBridge(Sx1280Hal &hal, const BridgeConfig &cfg = {})
        : cfg_(cfg),
          supervisor_(cfg.link_id, /*compiled_as_rx=*/true, cfg.failsafe_timeout_ms),
          driver_(hal, supervisor_, make_sx1280_config(cfg)),
          hop_sync_(make_hop_sync_config(cfg))
    {
        cfg_.tx_drive_dbm = clamp_sx1280_drive_dbm(cfg_.tx_drive_dbm);
        fill_failsafe_channels(rc_channels_);
    }

    DrvStatus init(uint32_t now_ms)
    {
        fill_failsafe_channels(rc_channels_);
        failsafe_active_ = true;
        DrvStatus st = driver_.init(ChannelHopTable::bind_freq_hz());
        if (st != DrvStatus::Ok)
        {
            if (st == DrvStatus::RoleFault)
            {
                hop_sync_.latch_fault();
            }
            return st;
        }
        if (cfg_.link_id != 0u)
        {
            if (!hops_.init_from_link_id(cfg_.link_id, cfg_.hop_channels))
            {
                return DrvStatus::InvalidArg;
            }
            awaiting_bind_ = false;
            bind_fallback_armed_ = false;
            have_hop_origin_ = true;
            slot_origin_ms_ = now_ms;
            if (cfg_.hop_cold_acquire)
            {
                if (!hop_sync_.start_acquire(now_ms, cfg_.hop_channels,
                                             cfg_.hop_initial_scan_slot))
                {
                    return DrvStatus::RoleFault;
                }
            }
            else if (!hop_sync_.start_locked(now_ms, 0u, cfg_.hop_channels))
            {
                return DrvStatus::RoleFault;
            }
            st = driver_.hop_to(hops_, hop_sync_.current_slot());
            if (st != DrvStatus::Ok)
            {
                return st;
            }
        }
        else
        {
            awaiting_bind_ = true;
            bind_fallback_armed_ = true;
            have_hop_origin_ = false;
            hop_sync_.reset_unbound();
        }
        st = driver_.start_receive();
        if (st == DrvStatus::Ok)
        {
            phase_ = Phase::Listening;
        }
        return st;
    }

    DrvStatus start_bind_listen()
    {
        if (driver_.check_role_switch() != DrvStatus::Ok)
        {
            hop_sync_.latch_fault();
            enter_failsafe_state();
            phase_ = Phase::Fault;
            return DrvStatus::RoleFault;
        }
        awaiting_bind_ = true;
        bind_fallback_armed_ = true;
        have_hop_origin_ = false;
        hop_sync_.reset_unbound();
        akp_tx_.reset();
        akp_rx_.reset();
        DrvStatus st = driver_.set_rf_frequency(ChannelHopTable::bind_freq_hz());
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = driver_.start_receive();
        if (st == DrvStatus::Ok)
        {
            phase_ = Phase::Listening;
        }
        return st;
    }

    DrvStatus force_hop_resync(uint32_t now_ms)
    {
        if (driver_.check_role_switch() != DrvStatus::Ok)
        {
            hop_sync_.latch_fault();
            enter_failsafe_state();
            phase_ = Phase::Fault;
            return DrvStatus::RoleFault;
        }
        if (awaiting_bind_ || !hop_sync_.force_resync(now_ms))
        {
            return hop_sync_.state() == HopSyncState::Fault
                       ? DrvStatus::RoleFault
                       : DrvStatus::InvalidArg;
        }
        DrvStatus st = driver_.hop_to(hops_, hop_sync_.current_slot());
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = driver_.start_receive();
        if (st == DrvStatus::Ok)
        {
            phase_ = Phase::Listening;
        }
        return st;
    }

    // Feeds raw bytes from the flight controller UART (AA 55 AKP replies).
    void feed_fc_bytes(const uint8_t *data, size_t len, uint32_t now_ms)
    {
        if (data == nullptr || len == 0u)
        {
            return;
        }
        HostStreamDemux::ParsedFrame parsed;
        for (size_t i = 0u; i < len; ++i)
        {
            const auto ev = demux_.push_byte(data[i], now_ms, parsed);
            if (ev == HostStreamDemux::Event::AkpFrame)
            {
                akp_tx_.enqueue(parsed.akp_frame, parsed.akp_len);
            }
        }
    }

    DrvStatus tick(uint32_t now_ms, RxFcOutput &out)
    {
        out = {};
        if (driver_.check_role_switch() != DrvStatus::Ok)
        {
            hop_sync_.latch_fault();
            phase_ = Phase::Fault;
            if (!failsafe_active_ || !role_fault_rc_emitted_)
            {
                enter_failsafe_state();
                emit_rc(out, true);
                role_fault_rc_emitted_ = true;
            }
            return DrvStatus::RoleFault;
        }

        RxResult rx_res = {};
        DrvStatus st = driver_.poll_dio1(rx_res);
        if (st != DrvStatus::Ok || rx_res.event == RadioEvent::Fault)
        {
            if (st == DrvStatus::RoleFault)
            {
                hop_sync_.latch_fault();
                phase_ = Phase::Fault;
                enter_failsafe_state();
                emit_rc(out, true);
                role_fault_rc_emitted_ = true;
            }
            return st != DrvStatus::Ok ? st : rx_res.status;
        }

        if (phase_ == Phase::WaitTxDone && rx_res.event == RadioEvent::TxDone)
        {
            if (sent_akp_data_pending_)
            {
                akp_tx_.mark_chunk_sent(now_ms);
                sent_akp_data_pending_ = false;
            }
            if (sent_akp_ack_pending_)
            {
                akp_rx_.clear_pending_ack();
                sent_akp_ack_pending_ = false;
            }
            if (sending_bind_ack_)
            {
                sending_bind_ack_ = false;
                if (hops_.init_from_link_id(pending_bind_id_, pending_bind_hops_))
                {
                    awaiting_bind_ = false;
                    have_hop_origin_ = true;
                    slot_origin_ms_ = now_ms;
                    hop_sync_.start_locked(now_ms, 0u, pending_bind_hops_);
                    out.bind_complete = true;
                    st = driver_.hop_to(hops_, hop_sync_.current_slot());
                    if (st != DrvStatus::Ok)
                    {
                        return st;
                    }
                }
            }
            st = driver_.start_receive();
            if (st != DrvStatus::Ok)
            {
                return st;
            }
            phase_ = Phase::Listening;
            return DrvStatus::Ok;
        }

        if (phase_ == Phase::Listening)
        {
            if (rx_res.event == RadioEvent::RxPacket)
            {
                st = handle_uplink_packet(rx_res, now_ms, out);
                if (st != DrvStatus::Ok)
                {
                    return st;
                }
            }
            else if (rx_res.event == RadioEvent::RxCrcError ||
                     rx_res.event == RadioEvent::RxHeaderError ||
                     rx_res.event == RadioEvent::Timeout)
            {
                st = driver_.start_receive();
                if (st != DrvStatus::Ok)
                {
                    return st;
                }
            }
        }

        if (supervisor_.state() == LinkState::Failsafe && !failsafe_active_)
        {
            enter_failsafe_state();
            emit_rc(out, true);
        }

        // If a dynamically bound RX hears no post-bind traffic within two slot
        // periods, return to the bind channel so a retried Bind request (after
        // a dropped Bind ACK) can complete the handshake.
        if (phase_ == Phase::Listening && !awaiting_bind_ &&
            bind_fallback_armed_ && have_hop_origin_)
        {
            const uint32_t period = cfg_.slot_period_ms > 0u ? cfg_.slot_period_ms : 1u;
            if ((now_ms - slot_origin_ms_) >= (2u * period))
            {
                awaiting_bind_ = true;
                have_hop_origin_ = false;
                hop_sync_.reset_unbound();
                st = driver_.set_rf_frequency(ChannelHopTable::bind_freq_hz());
                if (st != DrvStatus::Ok)
                {
                    return st;
                }
                st = driver_.start_receive();
                if (st != DrvStatus::Ok)
                {
                    return st;
                }
            }
        }

        // Advance drift-tracked hop clock or dwell-scan resync state machine.
        if (phase_ == Phase::Listening && !awaiting_bind_ && have_hop_origin_)
        {
            if (hop_sync_.tick(now_ms, !bind_fallback_armed_))
            {
                st = driver_.hop_to(hops_, hop_sync_.current_slot());
                if (st != DrvStatus::Ok)
                {
                    return st;
                }
                st = driver_.start_receive();
                if (st != DrvStatus::Ok)
                {
                    return st;
                }
            }
        }
        return DrvStatus::Ok;
    }

    LinkState link_state() const { return supervisor_.state(); }
    HopSyncState hop_sync_state() const { return hop_sync_.state(); }
    const HopSyncController &hop_sync() const { return hop_sync_; }
    FemMode fem_mode() const { return driver_.fem_mode(); }
    DrvFault fault() const { return driver_.fault(); }
    int8_t applied_tx_drive_dbm() const { return driver_.applied_tx_drive_dbm(); }
    uint32_t bound_link_id() const { return supervisor_.bound_link_id(); }
    uint32_t current_freq_hz() const { return driver_.current_freq_hz(); }
    bool is_failsafe() const { return failsafe_active_; }
    bool is_awaiting_bind() const { return awaiting_bind_; }
    const uint16_t *current_rc_channels() const { return rc_channels_; }
    uint32_t rx_rc_frames() const { return rx_rc_frames_; }
    uint32_t tx_stats_frames() const { return tx_stats_frames_; }
    const AkpTunnelSender &akp_sender() const { return akp_tx_; }
    const AkpTunnelReceiver &akp_receiver() const { return akp_rx_; }
    const HostStreamDemux &demux() const { return demux_; }
    const ChannelHopTable &hop_table() const { return hops_; }
    Sx1280Driver &driver() { return driver_; }

private:
    enum class Phase : uint8_t
    {
        Listening = 0,
        WaitTxDone = 1,
        Fault = 2,
    };

    static HopSyncConfig make_hop_sync_config(const BridgeConfig &cfg)
    {
        HopSyncConfig h;
        h.slot_period_ms = cfg.slot_period_ms;
        h.coast_ms = cfg.hop_resync_coast_ms;
        h.rx_guard_ms = cfg.hop_rx_guard_ms;
        h.dwell_extra_slots = cfg.hop_dwell_extra_slots;
        return h;
    }

    void enter_failsafe_state()
    {
        failsafe_active_ = true;
        fill_failsafe_channels(rc_channels_);
    }

    void emit_rc(RxFcOutput &out, bool failsafe)
    {
        out.has_rc = true;
        out.failsafe = failsafe;
        memcpy(out.rc_channels, rc_channels_, sizeof(out.rc_channels));
        encode_crsf_rc_frame(rc_channels_, out.crsf_rc, sizeof(out.crsf_rc));
    }

    DrvStatus handle_uplink_packet(const RxResult &rx_res, uint32_t now_ms,
                                   RxFcOutput &out)
    {
        if (!rx_res.frame_valid)
        {
            return driver_.start_receive();
        }

        // Bind request handling (supports initial bind and ACK-loss retry for same ID).
        if (rx_res.frame.type == PacketType::Bind)
        {
            BindPayload req = {};
            if (decode_bind_payload(rx_res.frame.payload,
                                    rx_res.frame.payload_len, req) &&
                req.is_ack == kBindFlagRequest &&
                (awaiting_bind_ || req.link_id == supervisor_.bound_link_id()))
            {
                if (awaiting_bind_ && !supervisor_.bind(req.link_id))
                {
                    return DrvStatus::RoleFault;
                }
                pending_bind_id_ = req.link_id;
                pending_bind_hops_ = req.hop_channels;
                const BindPayload ack = {
                    req.link_id, kBindFlagAck, req.hop_channels};
                uint8_t wire[kBindPayloadBytes] = {};
                if (!encode_bind_payload(ack, wire))
                {
                    return DrvStatus::InvalidArg;
                }
                DrvStatus st = driver_.transmit_frame(
                    PacketType::Bind, next_tx_seq_++, 0u, wire, sizeof(wire));
                if (st == DrvStatus::Ok)
                {
                    sending_bind_ack_ = true;
                    phase_ = Phase::WaitTxDone;
                }
                return st;
            }
            return driver_.start_receive();
        }

        if (!rx_res.accepted)
        {
            return driver_.start_receive();
        }

        bind_fallback_armed_ = false;
        hop_sync_.on_packet_received(now_ms, hop_sync_.current_slot());
        last_rssi_dbm_ = rx_res.packet_status.rssi_dbm;
        last_snr_db_ = rx_res.packet_status.snr_db;
        ++rx_since_stats_;

        if (rx_res.frame.type == PacketType::RcChannels &&
            rx_res.frame.payload_len == kRcPayloadBytes)
        {
            if ((rx_res.frame.flags & kFlagFailsafe) != 0u)
            {
                enter_failsafe_state();
                emit_rc(out, true);
            }
            else
            {
                unpack_rc_channels(rx_res.frame.payload, rc_channels_);
                failsafe_active_ = false;
                emit_rc(out, false);
            }
            ++rx_rc_frames_;
        }
        else if (rx_res.frame.type == PacketType::AkpTunnel)
        {
            if ((rx_res.frame.flags & kFlagTunnelAck) != 0u)
            {
                akp_tx_.on_ack(rx_res.frame.payload, rx_res.frame.payload_len);
            }
            else
            {
                const size_t got = akp_rx_.push_chunk(
                    rx_res.frame, out.akp_frame, sizeof(out.akp_frame));
                if (got > 0u)
                {
                    out.has_akp = true;
                    out.akp_len = got;
                }
            }
        }

        return send_downlink_reply(now_ms);
    }

    DrvStatus send_downlink_reply(uint32_t now_ms)
    {
        // Priority 1: ACK any uplink AKP chunk immediately.
        if (akp_rx_.has_pending_ack())
        {
            uint8_t ack_buf[kTunnelAckPayloadBytes] = {};
            const size_t ack_len = akp_rx_.peek_ack(ack_buf);
            DrvStatus st = driver_.transmit_frame(
                PacketType::AkpTunnel, next_tx_seq_++, kFlagTunnelAck,
                ack_buf, ack_len);
            if (st == DrvStatus::Ok)
            {
                sent_akp_ack_pending_ = true;
                phase_ = Phase::WaitTxDone;
            }
            return st;
        }

        // Priority 2: send queued FC AKP reply chunk (or retransmit after timeout).
        uint8_t chunk_buf[kMaxPayloadBytes] = {};
        uint8_t chunk_flags = 0u;
        const size_t chunk_len = akp_tx_.prepare_chunk(
            now_ms, cfg_.akp_retry_ms, cfg_.akp_max_retries,
            cfg_.akp_chunk_bytes, chunk_flags, chunk_buf, sizeof(chunk_buf));
        if (chunk_len > 0u)
        {
            DrvStatus st = driver_.transmit_frame(
                PacketType::AkpTunnel, next_tx_seq_++, chunk_flags,
                chunk_buf, chunk_len);
            if (st == DrvStatus::Ok)
            {
                sent_akp_data_pending_ = true;
                phase_ = Phase::WaitTxDone;
            }
            return st;
        }

        // Priority 3: periodic LinkStats telemetry back to TX.
        if (cfg_.telemetry_interval_slots > 0u &&
            rx_since_stats_ >= cfg_.telemetry_interval_slots)
        {
            const LinkStatsPayload stats = {
                last_rssi_dbm_,
                last_snr_db_,
                supervisor_.link_quality(),
                100u,
                driver_.applied_tx_drive_dbm(),
            };
            uint8_t wire[kLinkStatsPayloadBytes] = {};
            encode_link_stats(stats, wire);
            DrvStatus st = driver_.transmit_frame(
                PacketType::LinkStats, next_tx_seq_++, 0u, wire, sizeof(wire));
            if (st == DrvStatus::Ok)
            {
                rx_since_stats_ = 0u;
                ++tx_stats_frames_;
                phase_ = Phase::WaitTxDone;
            }
            return st;
        }

        return driver_.start_receive();
    }

    BridgeConfig cfg_;
    LinkSupervisor supervisor_;
    Sx1280Driver driver_;
    HopSyncController hop_sync_;
    ChannelHopTable hops_;
    HostStreamDemux demux_;
    AkpTunnelSender akp_tx_;
    AkpTunnelReceiver akp_rx_;
    Phase phase_ = Phase::Listening;
    bool awaiting_bind_ = true;
    bool bind_fallback_armed_ = true;
    bool sending_bind_ack_ = false;
    uint32_t pending_bind_id_ = 0u;
    uint8_t pending_bind_hops_ = ChannelHopTable::kDefaultChannelCount;
    bool have_hop_origin_ = false;
    uint32_t slot_origin_ms_ = 0u;
    uint16_t next_tx_seq_ = 1u;
    uint16_t rc_channels_[kRcChannelCount] = {};
    bool failsafe_active_ = true;
    bool role_fault_rc_emitted_ = false;
    int8_t last_rssi_dbm_ = -120;
    int8_t last_snr_db_ = 0;
    uint32_t rx_since_stats_ = 0u;
    uint32_t rx_rc_frames_ = 0u;
    uint32_t tx_stats_frames_ = 0u;
    bool sent_akp_data_pending_ = false;
    bool sent_akp_ack_pending_ = false;
};

} // namespace ak_lora
