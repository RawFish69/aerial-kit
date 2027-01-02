#pragma once

#include "ak_lora_link.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Portable, zero-allocation SX1280 SPI command framing, RFX2401C FEM switching,
// deterministic BUSY timeout handling, and DIO1 IRQ dispatch for AK-Link 2.4.
// Targets the AerialKit 2.4GHz LoRa Transceiver (Rev A3: ESP32-S3 + SX1280 +
// RFX2401C) while compiling cleanly on host C++17 toolchains.

namespace ak_lora
{

// Semtech SX1280 SPI opcodes (DS.SX1280-1.W.APP Table 11-1).
constexpr uint8_t kOpGetPacketType = 0x03u;
constexpr uint8_t kOpGetIrqStatus = 0x15u;
constexpr uint8_t kOpGetRxBufferStatus = 0x17u;
constexpr uint8_t kOpWriteRegister = 0x18u;
constexpr uint8_t kOpReadRegister = 0x19u;
constexpr uint8_t kOpWriteBuffer = 0x1Au;
constexpr uint8_t kOpReadBuffer = 0x1Bu;
constexpr uint8_t kOpGetPacketStatus = 0x1Du;
constexpr uint8_t kOpSetStandby = 0x80u;
constexpr uint8_t kOpSetRx = 0x82u;
constexpr uint8_t kOpSetTx = 0x83u;
constexpr uint8_t kOpSetRfFrequency = 0x86u;
constexpr uint8_t kOpSetPacketType = 0x8Au;
constexpr uint8_t kOpSetDioIrqParams = 0x8Du;
constexpr uint8_t kOpSetTxParams = 0x8Eu;
constexpr uint8_t kOpSetBufferBaseAddress = 0x8Fu;
constexpr uint8_t kOpSetRegulatorMode = 0x96u;
constexpr uint8_t kOpClearIrqStatus = 0x97u;
constexpr uint8_t kOpGetStatus = 0xC0u;

// SX1280 IRQ register bitmasks (Table 11-73).
constexpr uint16_t kIrqTxDone = 1u << 0;
constexpr uint16_t kIrqRxDone = 1u << 1;
constexpr uint16_t kIrqSyncWordValid = 1u << 2;
constexpr uint16_t kIrqSyncWordError = 1u << 3;
constexpr uint16_t kIrqHeaderValid = 1u << 4;
constexpr uint16_t kIrqHeaderError = 1u << 5;
constexpr uint16_t kIrqCrcError = 1u << 6;
constexpr uint16_t kIrqRxTxTimeout = 1u << 14;
constexpr uint16_t kIrqPreambleDetected = 1u << 15;
constexpr uint16_t kIrqDefaultMask =
    kIrqTxDone | kIrqRxDone | kIrqHeaderError | kIrqCrcError | kIrqRxTxTimeout;
constexpr uint16_t kIrqAll = 0xFFFFu;

// Rev A3 uses a 52 MHz crystal (BOM Y1: 52MHz 10pF).
constexpr uint32_t kSx1280XtalHz = 52000000u;
constexpr uint32_t kSx1280PllScale = 1u << 18; // 2^18 = 262144
constexpr uint32_t kIsmMinFreqHz = 2400000000u;
constexpr uint32_t kIsmMaxFreqHz = 2483500000u;

constexpr size_t kSx1280FifoSize = 256u;
constexpr size_t kMaxSpiFrameBytes = 3u + kSx1280FifoSize; // 0x1B + offset + NOP + data
constexpr uint32_t kDefaultBusyTimeoutUs = 1000u;
constexpr uint32_t kDefaultBusyMaxPolls = 16384u;

enum class StandbyMode : uint8_t
{
    Rc = 0x00,
    Xosc = 0x01,
};

enum class Sx1280PacketType : uint8_t
{
    LoRa = 0x01,
    Flrc = 0x03,
};

enum class RampTime : uint8_t
{
    Us2 = 0x00,
    Us4 = 0x20,
    Us6 = 0x40,
    Us8 = 0x60,
    Us10 = 0x80,
    Us12 = 0xA0,
    Us16 = 0xC0,
    Us20 = 0xE0,
};

enum class PeriodBase : uint8_t
{
    Us15_625 = 0x00,
    Us62_5 = 0x01,
    Ms1 = 0x02,
    Ms4 = 0x03,
};

enum class RegulatorMode : uint8_t
{
    Ldo = 0x00,
    Dcdc = 0x01,
};

enum class RadioState : uint8_t
{
    Uninitialized = 0,
    Standby = 1,
    TxActive = 2,
    RxActive = 3,
    Fault = 4,
};

enum class DrvFault : uint8_t
{
    None = 0,
    BusyTimeout = 1,
    SpiError = 2,
    RoleFault = 3,
};

enum class DrvStatus : uint8_t
{
    Ok = 0,
    BusyTimeout = 1,
    SpiError = 2,
    RoleFault = 3,
    TxBlocked = 4,
    InvalidArg = 5,
    OutOfRange = 6,
    FaultLatched = 7,
};

enum class RadioEvent : uint8_t
{
    None = 0,
    TxDone = 1,
    RxPacket = 2,
    RxCrcError = 3,
    RxHeaderError = 4,
    Timeout = 5,
    Fault = 6,
};

struct Sx1280PacketStatus
{
    int8_t rssi_dbm = 0;
    int8_t snr_db = 0;
    uint8_t errors = 0u;
    bool valid = false;
};

struct Sx1280Config
{
    Sx1280PacketType packet_type = Sx1280PacketType::LoRa;
    StandbyMode standby_mode = StandbyMode::Xosc;
    RegulatorMode regulator = RegulatorMode::Dcdc; // Rev A3 target radio_dcdc=true
    RampTime ramp_time = RampTime::Us20;
    int8_t tx_drive_dbm = kDefaultDriveDbm;
    uint8_t tx_base_addr = 0x00u;
    uint8_t rx_base_addr = 0x00u;
    uint16_t irq_mask = kIrqDefaultMask;
    uint32_t busy_timeout_us = kDefaultBusyTimeoutUs;
    uint32_t busy_max_polls = kDefaultBusyMaxPolls;
};

struct RxResult
{
    RadioEvent event = RadioEvent::None;
    DrvStatus status = DrvStatus::Ok;
    uint16_t irq_flags = 0u;
    Sx1280PacketStatus packet_status = {};
    FrameView frame = {};
    uint8_t raw_len = 0u;
    bool frame_valid = false;
    bool accepted = false;
};

// Pure conversion and command-framing helpers.

constexpr bool is_supported_packet_type(Sx1280PacketType type)
{
    return type == Sx1280PacketType::LoRa || type == Sx1280PacketType::Flrc;
}

constexpr bool is_valid_ism_freq_hz(uint32_t freq_hz)
{
    return freq_hz >= kIsmMinFreqHz && freq_hz <= kIsmMaxFreqHz;
}

constexpr uint32_t freq_hz_to_rf_pll(uint32_t freq_hz)
{
    return static_cast<uint32_t>(
        (static_cast<uint64_t>(freq_hz) * kSx1280PllScale +
         (kSx1280XtalHz / 2u)) /
        kSx1280XtalHz);
}

constexpr uint32_t rf_pll_to_freq_hz(uint32_t pll_word)
{
    return static_cast<uint32_t>(
        (static_cast<uint64_t>(pll_word) * kSx1280XtalHz +
         (kSx1280PllScale / 2u)) /
        kSx1280PllScale);
}

// SX1280 power register encodes Pout = -18 + reg. Rev A3 clamps to [-18, +5] dBm,
// so the returned wire byte is strictly in [0, 23].
constexpr uint8_t dbm_to_sx1280_power_reg(int8_t requested_dbm)
{
    return static_cast<uint8_t>(clamp_sx1280_drive_dbm(requested_dbm) + 18);
}

inline Sx1280PacketStatus decode_packet_status(Sx1280PacketType pkt_type,
                                              const uint8_t raw[5])
{
    Sx1280PacketStatus out = {};
    if (raw == nullptr || !is_supported_packet_type(pkt_type))
    {
        return out;
    }
    if (pkt_type == Sx1280PacketType::LoRa)
    {
        // Table 11-66: byte 0 = rssiSync (-raw/2 dBm), byte 1 = snr (int8/4 dB).
        out.rssi_dbm = static_cast<int8_t>(-static_cast<int16_t>(raw[0]) / 2);
        out.snr_db = static_cast<int8_t>(static_cast<int8_t>(raw[1]) / 4);
        out.errors = 0u;
    }
    else
    {
        // Table 11-68: byte 1 = rssiSync (-raw/2 dBm), byte 2 = errors.
        out.rssi_dbm = static_cast<int8_t>(-static_cast<int16_t>(raw[1]) / 2);
        out.snr_db = 0;
        out.errors = raw[2];
    }
    out.valid = true;
    return out;
}

inline size_t build_set_standby(StandbyMode mode, uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 2u)
    {
        return 0u;
    }
    out[0] = kOpSetStandby;
    out[1] = static_cast<uint8_t>(mode);
    return 2u;
}

inline size_t build_set_regulator_mode(RegulatorMode mode, uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 2u)
    {
        return 0u;
    }
    out[0] = kOpSetRegulatorMode;
    out[1] = static_cast<uint8_t>(mode);
    return 2u;
}

inline size_t build_set_packet_type(Sx1280PacketType type, uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 2u || !is_supported_packet_type(type))
    {
        return 0u;
    }
    out[0] = kOpSetPacketType;
    out[1] = static_cast<uint8_t>(type);
    return 2u;
}

inline size_t build_set_rf_frequency(uint32_t freq_hz, uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 4u || !is_valid_ism_freq_hz(freq_hz))
    {
        return 0u;
    }
    const uint32_t pll = freq_hz_to_rf_pll(freq_hz);
    out[0] = kOpSetRfFrequency;
    out[1] = static_cast<uint8_t>((pll >> 16) & 0xFFu);
    out[2] = static_cast<uint8_t>((pll >> 8) & 0xFFu);
    out[3] = static_cast<uint8_t>(pll & 0xFFu);
    return 4u;
}

inline size_t build_set_tx_params(int8_t requested_dbm, RampTime ramp,
                                  uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 3u)
    {
        return 0u;
    }
    out[0] = kOpSetTxParams;
    out[1] = dbm_to_sx1280_power_reg(requested_dbm);
    out[2] = static_cast<uint8_t>(ramp);
    return 3u;
}

inline size_t build_set_buffer_base_address(uint8_t tx_base, uint8_t rx_base,
                                            uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 3u)
    {
        return 0u;
    }
    out[0] = kOpSetBufferBaseAddress;
    out[1] = tx_base;
    out[2] = rx_base;
    return 3u;
}

inline size_t build_set_dio_irq_params(uint16_t irq_mask, uint16_t dio1_mask,
                                       uint16_t dio2_mask, uint16_t dio3_mask,
                                       uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 9u)
    {
        return 0u;
    }
    out[0] = kOpSetDioIrqParams;
    out[1] = static_cast<uint8_t>((irq_mask >> 8) & 0xFFu);
    out[2] = static_cast<uint8_t>(irq_mask & 0xFFu);
    out[3] = static_cast<uint8_t>((dio1_mask >> 8) & 0xFFu);
    out[4] = static_cast<uint8_t>(dio1_mask & 0xFFu);
    out[5] = static_cast<uint8_t>((dio2_mask >> 8) & 0xFFu);
    out[6] = static_cast<uint8_t>(dio2_mask & 0xFFu);
    out[7] = static_cast<uint8_t>((dio3_mask >> 8) & 0xFFu);
    out[8] = static_cast<uint8_t>(dio3_mask & 0xFFu);
    return 9u;
}

inline size_t build_set_tx(PeriodBase base, uint16_t count,
                           uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 4u)
    {
        return 0u;
    }
    out[0] = kOpSetTx;
    out[1] = static_cast<uint8_t>(base);
    out[2] = static_cast<uint8_t>((count >> 8) & 0xFFu);
    out[3] = static_cast<uint8_t>(count & 0xFFu);
    return 4u;
}

inline size_t build_set_rx(PeriodBase base, uint16_t count,
                           uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 4u)
    {
        return 0u;
    }
    out[0] = kOpSetRx;
    out[1] = static_cast<uint8_t>(base);
    out[2] = static_cast<uint8_t>((count >> 8) & 0xFFu);
    out[3] = static_cast<uint8_t>(count & 0xFFu);
    return 4u;
}

inline size_t build_write_buffer(uint8_t offset, const uint8_t *data, size_t len,
                                 uint8_t *out, size_t cap)
{
    if (out == nullptr || (len > 0u && data == nullptr))
    {
        return 0u;
    }
    if (static_cast<size_t>(offset) + len > kSx1280FifoSize)
    {
        return 0u;
    }
    const size_t total = 2u + len;
    if (cap < total)
    {
        return 0u;
    }
    out[0] = kOpWriteBuffer;
    out[1] = offset;
    if (len > 0u)
    {
        memcpy(out + 2u, data, len);
    }
    return total;
}

inline size_t build_read_buffer_cmd(uint8_t offset, size_t len,
                                    uint8_t *out, size_t cap)
{
    if (out == nullptr || static_cast<size_t>(offset) + len > kSx1280FifoSize)
    {
        return 0u;
    }
    const size_t total = 3u + len;
    if (cap < total)
    {
        return 0u;
    }
    out[0] = kOpReadBuffer;
    out[1] = offset;
    out[2] = 0x00u; // status NOP byte
    if (len > 0u)
    {
        memset(out + 3u, 0, len);
    }
    return total;
}

inline size_t build_get_irq_status_cmd(uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 4u)
    {
        return 0u;
    }
    out[0] = kOpGetIrqStatus;
    out[1] = 0x00u;
    out[2] = 0x00u;
    out[3] = 0x00u;
    return 4u;
}

inline size_t build_clear_irq_status(uint16_t irq_mask, uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 3u)
    {
        return 0u;
    }
    out[0] = kOpClearIrqStatus;
    out[1] = static_cast<uint8_t>((irq_mask >> 8) & 0xFFu);
    out[2] = static_cast<uint8_t>(irq_mask & 0xFFu);
    return 3u;
}

inline size_t build_get_rx_buffer_status_cmd(uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 4u)
    {
        return 0u;
    }
    out[0] = kOpGetRxBufferStatus;
    out[1] = 0x00u;
    out[2] = 0x00u;
    out[3] = 0x00u;
    return 4u;
}

inline size_t build_get_packet_status_cmd(uint8_t *out, size_t cap)
{
    if (out == nullptr || cap < 7u)
    {
        return 0u;
    }
    memset(out, 0, 7u);
    out[0] = kOpGetPacketStatus;
    return 7u;
}

// Deterministic, zero-allocation 2.4 GHz ISM frequency hop table.
class ChannelHopTable
{
public:
    static constexpr size_t kMaxChannels = 80u;
    static constexpr uint8_t kDefaultChannelCount = 40u;
    static constexpr uint32_t kDefaultBaseFreqHz = 2402000000u;
    static constexpr uint32_t kNarrowStepFreqHz = 1000000u;
    static constexpr uint32_t kWideStepFreqHz = 2000000u;

    bool init_from_link_id(uint32_t link_id, uint8_t count = kDefaultChannelCount)
    {
        if (link_id == 0u || count == 0u || count > kMaxChannels)
        {
            return false;
        }
        const uint32_t step =
            count > 41u ? kNarrowStepFreqHz : kWideStepFreqHz;
        for (size_t i = 0; i < count; ++i)
        {
            const uint32_t freq =
                kDefaultBaseFreqHz + static_cast<uint32_t>(i) * step;
            if (!is_valid_ism_freq_hz(freq))
            {
                return false;
            }
            channels_[i] = freq;
        }
        // Deterministic Fisher-Yates shuffle seeded with link_id (xorshift32).
        uint32_t state = link_id;
        for (size_t i = count - 1u; i > 0u; --i)
        {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            const size_t j = state % (i + 1u);
            const uint32_t tmp = channels_[i];
            channels_[i] = channels_[j];
            channels_[j] = tmp;
        }
        count_ = count;
        return true;
    }

    bool init_custom(const uint32_t *freqs_hz, size_t count)
    {
        if (freqs_hz == nullptr || count == 0u || count > kMaxChannels)
        {
            return false;
        }
        for (size_t i = 0; i < count; ++i)
        {
            if (!is_valid_ism_freq_hz(freqs_hz[i]))
            {
                return false;
            }
        }
        memcpy(channels_, freqs_hz, count * sizeof(uint32_t));
        count_ = count;
        return true;
    }

    uint32_t freq_for_hop(uint32_t hop_index) const
    {
        if (count_ == 0u)
        {
            return kDefaultBaseFreqHz;
        }
        return channels_[hop_index % count_];
    }

    size_t size() const { return count_; }
    static constexpr uint32_t bind_freq_hz() { return kDefaultBaseFreqHz; }

private:
    uint32_t channels_[kMaxChannels] = {};
    size_t count_ = 0u;
};

// Minimal hardware abstraction implemented by ESP32-S3 glue or host test mocks.
class Sx1280Hal
{
public:
    virtual ~Sx1280Hal() = default;
    virtual bool spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len) = 0;
    virtual bool read_busy() const = 0;
    virtual bool read_dio1() const = 0;
    virtual bool read_role_gpio4() const = 0;
    virtual void write_fem_pins(bool txen, bool rxen) = 0;
    virtual void write_reset(bool high) = 0;
    virtual uint32_t now_us() const = 0;
    virtual uint32_t now_ms() const = 0;
};

// Zero-allocation SX1280 driver & RFX2401C safety state machine.
class Sx1280Driver
{
public:
    Sx1280Driver(Sx1280Hal &hal, LinkSupervisor &supervisor,
                 const Sx1280Config &cfg = {})
        : hal_(hal), supervisor_(supervisor), cfg_(cfg)
    {
        cfg_.tx_drive_dbm = clamp_sx1280_drive_dbm(cfg_.tx_drive_dbm);
    }

    DrvStatus check_role_switch()
    {
        supervisor_.check_role_switch(hal_.read_role_gpio4());
        if (supervisor_.state() == LinkState::RoleFault)
        {
            latch_fault(DrvFault::RoleFault);
            return DrvStatus::RoleFault;
        }
        return DrvStatus::Ok;
    }

    DrvStatus init(uint32_t initial_freq_hz)
    {
        if (!is_supported_packet_type(cfg_.packet_type))
        {
            return DrvStatus::InvalidArg;
        }
        if (!is_valid_ism_freq_hz(initial_freq_hz))
        {
            return DrvStatus::OutOfRange;
        }
        if (check_role_switch() != DrvStatus::Ok)
        {
            return DrvStatus::RoleFault;
        }
        // Reset transient hardware faults on explicit re-init; RoleFault stays latched.
        fault_ = DrvFault::None;
        state_ = RadioState::Uninitialized;
        force_fem_shutdown();

        hal_.write_reset(false);
        hal_.write_reset(true);
        if (!wait_busy_clear())
        {
            return DrvStatus::BusyTimeout;
        }

        DrvStatus st = set_standby(cfg_.standby_mode);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = set_regulator_mode(cfg_.regulator);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = set_packet_type(cfg_.packet_type);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = set_buffer_base_address(cfg_.tx_base_addr, cfg_.rx_base_addr);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = set_rf_frequency(initial_freq_hz);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = set_tx_params(cfg_.tx_drive_dbm, cfg_.ramp_time);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = set_dio_irq_params(cfg_.irq_mask, cfg_.irq_mask, 0u, 0u);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = clear_irq_status(kIrqAll);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        state_ = RadioState::Standby;
        return DrvStatus::Ok;
    }

    DrvStatus set_standby(StandbyMode mode)
    {
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        apply_fem_mode(FemMode::Shutdown);
        const size_t n = build_set_standby(mode, spi_tx_, sizeof(spi_tx_));
        st = send_spi_cmd(n);
        if (st == DrvStatus::Ok)
        {
            state_ = RadioState::Standby;
        }
        return st;
    }

    DrvStatus set_regulator_mode(RegulatorMode mode)
    {
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        return send_spi_cmd(build_set_regulator_mode(mode, spi_tx_, sizeof(spi_tx_)));
    }

    DrvStatus set_packet_type(Sx1280PacketType type)
    {
        if (!is_supported_packet_type(type))
        {
            return DrvStatus::InvalidArg;
        }
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = send_spi_cmd(build_set_packet_type(type, spi_tx_, sizeof(spi_tx_)));
        if (st == DrvStatus::Ok)
        {
            cfg_.packet_type = type;
        }
        return st;
    }

    DrvStatus set_rf_frequency(uint32_t freq_hz)
    {
        if (!is_valid_ism_freq_hz(freq_hz))
        {
            return DrvStatus::OutOfRange;
        }
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = send_spi_cmd(build_set_rf_frequency(freq_hz, spi_tx_, sizeof(spi_tx_)));
        if (st == DrvStatus::Ok)
        {
            current_freq_hz_ = freq_hz;
        }
        return st;
    }

    DrvStatus hop_to(const ChannelHopTable &hops, uint32_t hop_index)
    {
        if (hops.size() == 0u)
        {
            return DrvStatus::InvalidArg;
        }
        return set_rf_frequency(hops.freq_for_hop(hop_index));
    }

    DrvStatus set_tx_params(int8_t requested_dbm, RampTime ramp)
    {
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        const int8_t clamped = clamp_sx1280_drive_dbm(requested_dbm);
        st = send_spi_cmd(build_set_tx_params(clamped, ramp, spi_tx_, sizeof(spi_tx_)));
        if (st == DrvStatus::Ok)
        {
            cfg_.tx_drive_dbm = clamped;
            cfg_.ramp_time = ramp;
        }
        return st;
    }

    DrvStatus set_buffer_base_address(uint8_t tx_base, uint8_t rx_base)
    {
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = send_spi_cmd(build_set_buffer_base_address(tx_base, rx_base, spi_tx_, sizeof(spi_tx_)));
        if (st == DrvStatus::Ok)
        {
            cfg_.tx_base_addr = tx_base;
            cfg_.rx_base_addr = rx_base;
        }
        return st;
    }

    DrvStatus set_dio_irq_params(uint16_t irq_mask, uint16_t dio1_mask,
                                 uint16_t dio2_mask, uint16_t dio3_mask)
    {
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        return send_spi_cmd(build_set_dio_irq_params(
            irq_mask, dio1_mask, dio2_mask, dio3_mask, spi_tx_, sizeof(spi_tx_)));
    }

    DrvStatus write_buffer(uint8_t offset, const uint8_t *data, size_t len)
    {
        if ((len > 0u && data == nullptr) ||
            static_cast<size_t>(offset) + len > kSx1280FifoSize)
        {
            return DrvStatus::InvalidArg;
        }
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        return send_spi_cmd(build_write_buffer(offset, data, len, spi_tx_, sizeof(spi_tx_)));
    }

    DrvStatus read_buffer(uint8_t offset, uint8_t *out, size_t len)
    {
        if (len == 0u)
        {
            return preflight_op();
        }
        if (out == nullptr || static_cast<size_t>(offset) + len > kSx1280FifoSize)
        {
            return DrvStatus::InvalidArg;
        }
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        const size_t n = build_read_buffer_cmd(offset, len, spi_tx_, sizeof(spi_tx_));
        st = send_spi_cmd(n);
        if (st == DrvStatus::Ok)
        {
            memcpy(out, spi_rx_ + 3u, len);
        }
        return st;
    }

    DrvStatus get_rx_buffer_status(uint8_t &payload_len, uint8_t &rx_start_ptr)
    {
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = send_spi_cmd(build_get_rx_buffer_status_cmd(spi_tx_, sizeof(spi_tx_)));
        if (st == DrvStatus::Ok)
        {
            payload_len = spi_rx_[2];
            rx_start_ptr = spi_rx_[3];
        }
        return st;
    }

    DrvStatus get_irq_status(uint16_t &irq_flags)
    {
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = send_spi_cmd(build_get_irq_status_cmd(spi_tx_, sizeof(spi_tx_)));
        if (st == DrvStatus::Ok)
        {
            irq_flags = static_cast<uint16_t>(
                (static_cast<uint16_t>(spi_rx_[2]) << 8) | spi_rx_[3]);
        }
        return st;
    }

    DrvStatus clear_irq_status(uint16_t irq_mask)
    {
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        return send_spi_cmd(build_clear_irq_status(irq_mask, spi_tx_, sizeof(spi_tx_)));
    }

    DrvStatus get_packet_status(Sx1280PacketStatus &status)
    {
        status = {};
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = send_spi_cmd(build_get_packet_status_cmd(spi_tx_, sizeof(spi_tx_)));
        if (st == DrvStatus::Ok)
        {
            status = decode_packet_status(cfg_.packet_type, spi_rx_ + 2u);
        }
        return st;
    }

    DrvStatus set_tx(PeriodBase base = PeriodBase::Ms1, uint16_t count = 0u)
    {
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        if (supervisor_.requested_fem_mode(true) != FemMode::Transmit)
        {
            apply_fem_mode(FemMode::Shutdown);
            return DrvStatus::TxBlocked;
        }
        apply_fem_mode(FemMode::Transmit);
        st = send_spi_cmd(build_set_tx(base, count, spi_tx_, sizeof(spi_tx_)));
        if (st != DrvStatus::Ok)
        {
            force_fem_shutdown();
            return st;
        }
        state_ = RadioState::TxActive;
        return DrvStatus::Ok;
    }

    DrvStatus set_rx(PeriodBase base = PeriodBase::Ms1, uint16_t count = 0xFFFFu)
    {
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        if (supervisor_.requested_fem_mode(false) != FemMode::Receive)
        {
            force_fem_shutdown();
            return DrvStatus::RoleFault;
        }
        apply_fem_mode(FemMode::Receive);
        st = send_spi_cmd(build_set_rx(base, count, spi_tx_, sizeof(spi_tx_)));
        if (st != DrvStatus::Ok)
        {
            force_fem_shutdown();
            return st;
        }
        state_ = RadioState::RxActive;
        return DrvStatus::Ok;
    }

    // Encodes an AK-Link frame using the supervisor's bound link_id, writes it
    // to the SX1280 TX buffer, switches RFX2401C safely to TX, and issues SetTx.
    DrvStatus transmit_frame(PacketType type, uint16_t seq, uint8_t flags,
                             const uint8_t *payload, size_t payload_len,
                             PeriodBase base = PeriodBase::Ms1,
                             uint16_t timeout_count = 0u)
    {
        DrvStatus st = preflight_op();
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        if (!supervisor_.can_transmit() ||
            supervisor_.requested_fem_mode(true) != FemMode::Transmit)
        {
            apply_fem_mode(FemMode::Shutdown);
            return DrvStatus::TxBlocked;
        }
        const size_t frame_len = encode_frame(
            type, supervisor_.bound_link_id(), seq, flags,
            payload, payload_len, tx_buf_, sizeof(tx_buf_));
        if (frame_len == 0u)
        {
            return DrvStatus::InvalidArg;
        }
        st = set_standby(cfg_.standby_mode);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = write_buffer(cfg_.tx_base_addr, tx_buf_, frame_len);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = clear_irq_status(kIrqAll);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        return set_tx(base, timeout_count);
    }

    DrvStatus start_receive(PeriodBase base = PeriodBase::Ms1,
                            uint16_t timeout_count = 0xFFFFu)
    {
        DrvStatus st = set_standby(cfg_.standby_mode);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        st = clear_irq_status(kIrqAll);
        if (st != DrvStatus::Ok)
        {
            return st;
        }
        return set_rx(base, timeout_count);
    }

    // Dispatches DIO1 IRQ events into LinkSupervisor and drives FEM shutdown
    // after TX completion, RX completion, timeout, or any fault condition.
    // Note: on RadioEvent::RxPacket, out.frame.payload points into rx_buf_ and
    // stays valid until the next RX packet is processed.
    DrvStatus poll_dio1(RxResult &out)
    {
        out = {};
        if (check_role_switch() != DrvStatus::Ok)
        {
            out.event = RadioEvent::Fault;
            out.status = DrvStatus::RoleFault;
            return DrvStatus::RoleFault;
        }
        if (fault_ != DrvFault::None)
        {
            force_fem_shutdown();
            out.event = RadioEvent::Fault;
            out.status = status_for_fault(fault_);
            return out.status;
        }
        if (!hal_.read_dio1())
        {
            supervisor_.tick(hal_.now_ms());
            return DrvStatus::Ok;
        }

        uint16_t irq = 0u;
        DrvStatus st = get_irq_status(irq);
        if (st != DrvStatus::Ok)
        {
            out.event = RadioEvent::Fault;
            out.status = st;
            return st;
        }
        st = clear_irq_status(irq);
        if (st != DrvStatus::Ok)
        {
            out.event = RadioEvent::Fault;
            out.status = st;
            return st;
        }
        out.irq_flags = irq;

        if ((irq & kIrqTxDone) != 0u)
        {
            apply_fem_mode(FemMode::Shutdown);
            state_ = RadioState::Standby;
            out.event = RadioEvent::TxDone;
            return DrvStatus::Ok;
        }

        if ((irq & kIrqRxTxTimeout) != 0u)
        {
            apply_fem_mode(FemMode::Shutdown);
            state_ = RadioState::Standby;
            supervisor_.tick(hal_.now_ms());
            out.event = RadioEvent::Timeout;
            return DrvStatus::Ok;
        }

        if ((irq & kIrqHeaderError) != 0u)
        {
            apply_fem_mode(FemMode::Shutdown);
            state_ = RadioState::Standby;
            supervisor_.tick(hal_.now_ms());
            out.event = RadioEvent::RxHeaderError;
            return DrvStatus::Ok;
        }

        if ((irq & kIrqCrcError) != 0u)
        {
            st = get_packet_status(out.packet_status);
            if (st != DrvStatus::Ok)
            {
                out.event = RadioEvent::Fault;
                out.status = st;
                return st;
            }
            apply_fem_mode(FemMode::Shutdown);
            state_ = RadioState::Standby;
            supervisor_.tick(hal_.now_ms());
            out.event = RadioEvent::RxCrcError;
            return DrvStatus::Ok;
        }

        if ((irq & kIrqRxDone) != 0u)
        {
            uint8_t rx_len = 0u;
            uint8_t rx_ptr = 0u;
            st = get_rx_buffer_status(rx_len, rx_ptr);
            if (st != DrvStatus::Ok)
            {
                out.event = RadioEvent::Fault;
                out.status = st;
                return st;
            }
            if (rx_len > kMaxFifoBytes ||
                static_cast<size_t>(rx_ptr) + rx_len > kSx1280FifoSize)
            {
                apply_fem_mode(FemMode::Shutdown);
                state_ = RadioState::Standby;
                supervisor_.tick(hal_.now_ms());
                out.event = RadioEvent::RxCrcError;
                return DrvStatus::Ok;
            }
            if (rx_len > 0u)
            {
                st = read_buffer(rx_ptr, rx_buf_, rx_len);
                if (st != DrvStatus::Ok)
                {
                    out.event = RadioEvent::Fault;
                    out.status = st;
                    return st;
                }
            }
            st = get_packet_status(out.packet_status);
            if (st != DrvStatus::Ok)
            {
                out.event = RadioEvent::Fault;
                out.status = st;
                return st;
            }
            apply_fem_mode(FemMode::Shutdown);
            state_ = RadioState::Standby;
            out.raw_len = rx_len;

            if (decode_frame(rx_buf_, rx_len, out.frame))
            {
                out.frame_valid = true;
                out.accepted = supervisor_.accept_frame(out.frame, hal_.now_ms());
                if (!out.accepted)
                {
                    supervisor_.tick(hal_.now_ms());
                }
                out.event = RadioEvent::RxPacket;
            }
            else
            {
                supervisor_.tick(hal_.now_ms());
                out.event = RadioEvent::RxCrcError;
            }
            return DrvStatus::Ok;
        }

        supervisor_.tick(hal_.now_ms());
        return DrvStatus::Ok;
    }

    RadioState state() const { return state_; }
    DrvFault fault() const { return fault_; }
    FemMode fem_mode() const { return fem_mode_; }
    int8_t applied_tx_drive_dbm() const { return cfg_.tx_drive_dbm; }
    uint32_t current_freq_hz() const { return current_freq_hz_; }
    Sx1280PacketType packet_type() const { return cfg_.packet_type; }

private:
    static constexpr DrvStatus status_for_fault(DrvFault fault)
    {
        switch (fault)
        {
        case DrvFault::BusyTimeout: return DrvStatus::BusyTimeout;
        case DrvFault::SpiError: return DrvStatus::SpiError;
        case DrvFault::RoleFault: return DrvStatus::RoleFault;
        case DrvFault::None:
        default: return DrvStatus::Ok;
        }
    }

    void force_fem_shutdown()
    {
        hal_.write_fem_pins(false, false);
        fem_mode_ = FemMode::Shutdown;
    }

    // Break-before-make Skyworks RFX2401C Table 6 switching: never assert
    // TXEN and RXEN together, and always pass through Shutdown (0/0) when
    // changing between Transmit and Receive.
    void apply_fem_mode(FemMode target)
    {
        if (fault_ != DrvFault::None || supervisor_.state() == LinkState::RoleFault)
        {
            target = FemMode::Shutdown;
        }
        if (target == fem_mode_)
        {
            return;
        }
        if (fem_mode_ != FemMode::Shutdown && target != FemMode::Shutdown)
        {
            hal_.write_fem_pins(false, false);
            fem_mode_ = FemMode::Shutdown;
        }
        const FemPins pins = fem_pins_for_mode(target);
        hal_.write_fem_pins(pins.txen, pins.rxen);
        fem_mode_ = target;
    }

    void latch_fault(DrvFault fault)
    {
        if (fault_ != DrvFault::RoleFault)
        {
            fault_ = fault;
        }
        state_ = RadioState::Fault;
        force_fem_shutdown();
    }

    DrvStatus preflight_op()
    {
        if (check_role_switch() != DrvStatus::Ok)
        {
            return DrvStatus::RoleFault;
        }
        if (fault_ != DrvFault::None)
        {
            force_fem_shutdown();
            return DrvStatus::FaultLatched;
        }
        return DrvStatus::Ok;
    }

    bool wait_busy_clear()
    {
        const uint32_t start_us = hal_.now_us();
        for (uint32_t poll = 0u; poll < cfg_.busy_max_polls; ++poll)
        {
            if (!hal_.read_busy())
            {
                return true;
            }
            if ((hal_.now_us() - start_us) >= cfg_.busy_timeout_us)
            {
                latch_fault(DrvFault::BusyTimeout);
                return false;
            }
        }
        latch_fault(DrvFault::BusyTimeout);
        return false;
    }

    DrvStatus send_spi_cmd(size_t len)
    {
        if (len == 0u || len > kMaxSpiFrameBytes)
        {
            return DrvStatus::InvalidArg;
        }
        if (!wait_busy_clear())
        {
            return DrvStatus::BusyTimeout;
        }
        if (!hal_.spi_transfer(spi_tx_, spi_rx_, len))
        {
            latch_fault(DrvFault::SpiError);
            return DrvStatus::SpiError;
        }
        return DrvStatus::Ok;
    }

    Sx1280Hal &hal_;
    LinkSupervisor &supervisor_;
    Sx1280Config cfg_;
    RadioState state_ = RadioState::Uninitialized;
    DrvFault fault_ = DrvFault::None;
    FemMode fem_mode_ = FemMode::Shutdown;
    uint32_t current_freq_hz_ = 0u;
    uint8_t spi_tx_[kMaxSpiFrameBytes] = {};
    uint8_t spi_rx_[kMaxSpiFrameBytes] = {};
    uint8_t tx_buf_[kMaxFifoBytes] = {};
    uint8_t rx_buf_[kMaxFifoBytes] = {};
};

} // namespace ak_lora
