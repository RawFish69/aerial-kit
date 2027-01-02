#pragma once

#include "ak_lora_bridge.h"
#include "ak_lora_esp32s3_hal.h"

#include <stddef.h>
#include <stdint.h>

// Portable, zero-allocation top-level TX/RX runtime loop for AK-Link 2.4 on
// the AerialKit 2.4GHz LoRa Transceiver (Rev A3).
//
// Wires together:
//   - Esp32S3Sx1280Hal (pin-contract assertions, SPI2, BUSY/DIO1 ISR routing,
//     defense-in-depth +5 dBm clamp, GPIO4 RoleFault latch)
//   - Sx1280Driver (RFX2401C Table 6 break-before-make switching & IRQ dispatch)
//   - HopSyncController (drift tracking, coasting, deterministic dwell resync)
//   - TxBridge / RxBridge (CRSF 0x16/0x14 + reliable AA 55 AKP tunnel ARQ)
//
// Status: host-tested against mock ESP32-S3 and serial backends only. Not yet
// compiled with ESP-IDF or flashed onto physical hardware.

namespace ak_lora
{

constexpr size_t kAppSerialChunkBytes = 64u;
constexpr size_t kAppSerialMaxChunksPerTick = 4u;

enum class AppState : uint8_t
{
    Uninitialized = 0,
    BootRoleCheck = 1,
    Binding = 2,
    Acquiring = 3,
    Connected = 4,
    Failsafe = 5,
    Fault = 6,
};

// Minimal byte-stream seam for TX USB-CDC or RX FC UART (zero allocation).
class AppSerialOps
{
public:
    virtual ~AppSerialOps() = default;
    virtual size_t read_bytes(uint8_t *out, size_t cap) = 0;
    virtual size_t write_bytes(const uint8_t *data, size_t len) = 0;
};

struct AppConfig
{
    bool compiled_as_rx = false;
    uint32_t link_id = 0u;      // 0 => dynamic bind mode at boot
    uint32_t bind_link_id = 0u; // optional TX candidate ID when link_id == 0
    uint32_t spi_clock_hz = kSx1280DefaultSpiClockHz;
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

struct AppStatus
{
    AppState state = AppState::Uninitialized;
    LinkState link_state = LinkState::Searching;
    HopSyncState hop_state = HopSyncState::Unbound;
    FemMode fem_mode = FemMode::Shutdown;
    DrvFault drv_fault = DrvFault::None;
    bool role_fault_latched = false;
    bool failsafe = true;
    int8_t applied_tx_drive_dbm = kDefaultDriveDbm;
    uint32_t bound_link_id = 0u;
    uint32_t serial_rx_bytes = 0u;
    uint32_t serial_tx_bytes = 0u;
    uint32_t rc_frames = 0u;
    uint32_t akp_frames_out = 0u;
    uint32_t link_stats_out = 0u;
    uint32_t fem_violations = 0u;
    uint32_t pa_clamp_rejects = 0u;
};

class AkLoraApp
{
public:
    AkLoraApp(Esp32S3PlatformOps &platform, AppSerialOps &serial,
              const AppConfig &cfg = {})
        : cfg_(sanitize_config(cfg)),
          serial_(serial),
          hal_(platform, make_bus_config(cfg_)),
          tx_(hal_, make_bridge_config(cfg_)),
          rx_(hal_, make_bridge_config(cfg_))
    {
    }

    DrvStatus init(uint32_t now_ms)
    {
        state_ = AppState::BootRoleCheck;
        role_fault_serial_emitted_ = false;

        // HAL init enforces Rev A3 pin contract, RFX2401C Shutdown (0/0),
        // SPI2/ISR setup, and immediate GPIO4 role-switch check.
        if (!hal_.init())
        {
            hal_.write_fem_pins(false, false);
            state_ = AppState::Fault;
            return hal_.role_fault_latched() ? DrvStatus::RoleFault
                                             : DrvStatus::SpiError;
        }

        DrvStatus st = cfg_.compiled_as_rx ? rx_.init(now_ms) : tx_.init(now_ms);
        if (st != DrvStatus::Ok)
        {
            hal_.write_fem_pins(false, false);
            state_ = AppState::Fault;
            return st;
        }

        if (!cfg_.compiled_as_rx && cfg_.link_id == 0u && cfg_.bind_link_id != 0u)
        {
            st = tx_.start_bind(cfg_.bind_link_id, now_ms);
            if (st != DrvStatus::Ok)
            {
                hal_.write_fem_pins(false, false);
                state_ = AppState::Fault;
                return st;
            }
        }

        update_state();
        return DrvStatus::Ok;
    }

    DrvStatus request_bind(uint32_t candidate_link_id, uint32_t now_ms)
    {
        if (state_ == AppState::Uninitialized)
        {
            return DrvStatus::InvalidArg;
        }
        if (state_ == AppState::Fault || hal_.role_fault_latched())
        {
            force_fault_state();
            return DrvStatus::RoleFault;
        }
        const DrvStatus st = cfg_.compiled_as_rx
                                 ? rx_.start_bind_listen()
                                 : tx_.start_bind(candidate_link_id, now_ms);
        if (st == DrvStatus::RoleFault)
        {
            force_fault_state();
        }
        else if (st == DrvStatus::Ok)
        {
            update_state();
        }
        return st;
    }

    DrvStatus request_hop_resync(uint32_t now_ms)
    {
        if (state_ == AppState::Uninitialized || !cfg_.compiled_as_rx)
        {
            return DrvStatus::InvalidArg;
        }
        if (state_ == AppState::Fault || hal_.role_fault_latched())
        {
            force_fault_state();
            return DrvStatus::RoleFault;
        }
        const DrvStatus st = rx_.force_hop_resync(now_ms);
        if (st == DrvStatus::RoleFault)
        {
            force_fault_state();
        }
        else if (st == DrvStatus::Ok)
        {
            update_state();
        }
        return st;
    }

    DrvStatus tick(uint32_t now_ms)
    {
        if (state_ == AppState::Uninitialized)
        {
            return DrvStatus::InvalidArg;
        }
        if (state_ == AppState::Fault || hal_.role_fault_latched())
        {
            force_fault_state();
            return DrvStatus::RoleFault;
        }

        // Pull bounded serial bytes per tick so noisy host/FC streams never
        // starve TDMA slot deadlines.
        uint8_t chunk[kAppSerialChunkBytes] = {};
        for (size_t i = 0u; i < kAppSerialMaxChunksPerTick; ++i)
        {
            const size_t n = serial_.read_bytes(chunk, sizeof(chunk));
            if (n == 0u)
            {
                break;
            }
            const size_t bounded = n > sizeof(chunk) ? sizeof(chunk) : n;
            serial_rx_bytes_ += static_cast<uint32_t>(bounded);
            if (cfg_.compiled_as_rx)
            {
                rx_.feed_fc_bytes(chunk, bounded, now_ms);
            }
            else
            {
                tx_.feed_host_bytes(chunk, bounded, now_ms);
            }
        }

        DrvStatus st = DrvStatus::Ok;
        if (cfg_.compiled_as_rx)
        {
            RxFcOutput out;
            st = rx_.tick(now_ms, out);
            if (out.has_rc)
            {
                write_serial(out.crsf_rc, sizeof(out.crsf_rc));
                ++rc_frames_;
                if (st == DrvStatus::RoleFault)
                {
                    role_fault_serial_emitted_ = true;
                }
            }
            if (out.has_akp && out.akp_len > 0u)
            {
                write_serial(out.akp_frame, out.akp_len);
                ++akp_frames_out_;
            }
        }
        else
        {
            TxHostOutput out;
            st = tx_.tick(now_ms, out);
            if (out.has_link_stats)
            {
                write_serial(out.crsf_link_stats, sizeof(out.crsf_link_stats));
                ++link_stats_out_;
            }
            if (out.has_akp && out.akp_len > 0u)
            {
                write_serial(out.akp_frame, out.akp_len);
                ++akp_frames_out_;
            }
        }

        if (st == DrvStatus::RoleFault || hal_.role_fault_latched())
        {
            force_fault_state();
            return DrvStatus::RoleFault;
        }
        update_state();
        return st;
    }

    AppStatus status() const
    {
        AppStatus out;
        out.state = state_;
        out.role_fault_latched = hal_.role_fault_latched();
        out.serial_rx_bytes = serial_rx_bytes_;
        out.serial_tx_bytes = serial_tx_bytes_;
        out.rc_frames = rc_frames_;
        out.akp_frames_out = akp_frames_out_;
        out.link_stats_out = link_stats_out_;
        out.fem_violations = hal_.fem_violation_count();
        out.pa_clamp_rejects = hal_.pa_clamp_reject_count();
        if (cfg_.compiled_as_rx)
        {
            out.link_state = rx_.link_state();
            out.hop_state = rx_.hop_sync_state();
            out.fem_mode = rx_.fem_mode();
            out.drv_fault = rx_.fault();
            out.failsafe = rx_.is_failsafe();
            out.applied_tx_drive_dbm = rx_.applied_tx_drive_dbm();
            out.bound_link_id = rx_.bound_link_id();
        }
        else
        {
            out.link_state = tx_.link_state();
            out.hop_state = HopSyncState::Unbound;
            out.fem_mode = tx_.fem_mode();
            out.drv_fault = tx_.fault();
            out.failsafe = out.link_state != LinkState::Connected;
            out.applied_tx_drive_dbm = tx_.applied_tx_drive_dbm();
            out.bound_link_id = tx_.bound_link_id();
        }
        return out;
    }

    AppState state() const { return state_; }
    const Esp32S3Sx1280Hal &hal() const { return hal_; }
    Esp32S3Sx1280Hal &hal() { return hal_; }
    const TxBridge &tx_bridge() const { return tx_; }
    const RxBridge &rx_bridge() const { return rx_; }

private:
    static AppConfig sanitize_config(AppConfig cfg)
    {
        cfg.tx_drive_dbm = clamp_sx1280_drive_dbm(cfg.tx_drive_dbm);
        cfg.spi_clock_hz = clamp_spi_clock_hz(cfg.spi_clock_hz);
        return cfg;
    }

    static Esp32S3BusConfig make_bus_config(const AppConfig &cfg)
    {
        Esp32S3BusConfig bus;
        bus.compiled_as_rx = cfg.compiled_as_rx;
        bus.spi_clock_hz = cfg.spi_clock_hz;
        return bus;
    }

    static BridgeConfig make_bridge_config(const AppConfig &cfg)
    {
        BridgeConfig b;
        b.link_id = cfg.link_id;
        b.hop_channels = cfg.hop_channels;
        b.slot_period_ms = cfg.slot_period_ms;
        b.rx_listen_window_ms = cfg.rx_listen_window_ms;
        b.telemetry_interval_slots = cfg.telemetry_interval_slots;
        b.failsafe_timeout_ms = cfg.failsafe_timeout_ms;
        b.rc_input_timeout_ms = cfg.rc_input_timeout_ms;
        b.hop_resync_coast_ms = cfg.hop_resync_coast_ms;
        b.hop_rx_guard_ms = cfg.hop_rx_guard_ms;
        b.hop_dwell_extra_slots = cfg.hop_dwell_extra_slots;
        b.hop_initial_scan_slot = cfg.hop_initial_scan_slot;
        b.hop_cold_acquire = cfg.hop_cold_acquire;
        b.akp_retry_ms = cfg.akp_retry_ms;
        b.akp_max_retries = cfg.akp_max_retries;
        b.akp_chunk_bytes = cfg.akp_chunk_bytes;
        b.bind_retry_ms = cfg.bind_retry_ms;
        b.arm_channel_index = cfg.arm_channel_index;
        b.tx_drive_dbm = clamp_sx1280_drive_dbm(cfg.tx_drive_dbm);
        b.packet_type = cfg.packet_type;
        b.standby_mode = cfg.standby_mode;
        b.regulator = cfg.regulator;
        b.ramp_time = cfg.ramp_time;
        b.busy_timeout_us = cfg.busy_timeout_us;
        b.busy_max_polls = cfg.busy_max_polls;
        return b;
    }

    void write_serial(const uint8_t *data, size_t len)
    {
        if (data == nullptr || len == 0u)
        {
            return;
        }
        serial_tx_bytes_ += static_cast<uint32_t>(serial_.write_bytes(data, len));
    }

    void force_fault_state()
    {
        state_ = AppState::Fault;
        hal_.write_fem_pins(false, false);
        if (cfg_.compiled_as_rx && !role_fault_serial_emitted_)
        {
            uint16_t safe[kRcChannelCount] = {};
            fill_failsafe_channels(safe);
            uint8_t crsf[kCrsfRcFrameBytes] = {};
            if (encode_crsf_rc_frame(safe, crsf, sizeof(crsf)) == sizeof(crsf))
            {
                write_serial(crsf, sizeof(crsf));
            }
            role_fault_serial_emitted_ = true;
        }
    }

    void update_state()
    {
        if (hal_.role_fault_latched())
        {
            force_fault_state();
            return;
        }
        if (cfg_.compiled_as_rx)
        {
            if (rx_.link_state() == LinkState::RoleFault ||
                rx_.hop_sync_state() == HopSyncState::Fault)
            {
                force_fault_state();
            }
            else if (rx_.is_awaiting_bind())
            {
                state_ = AppState::Binding;
            }
            else if (rx_.hop_sync_state() == HopSyncState::Acquiring ||
                     rx_.hop_sync_state() == HopSyncState::Resyncing)
            {
                state_ = AppState::Acquiring;
            }
            else if (rx_.link_state() == LinkState::Failsafe)
            {
                state_ = AppState::Failsafe;
            }
            else if (rx_.link_state() == LinkState::Connected)
            {
                state_ = AppState::Connected;
            }
            else
            {
                state_ = AppState::Acquiring;
            }
            return;
        }

        if (tx_.link_state() == LinkState::RoleFault)
        {
            force_fault_state();
        }
        else if (tx_.is_binding())
        {
            state_ = AppState::Binding;
        }
        else if (tx_.link_state() == LinkState::Failsafe)
        {
            state_ = AppState::Failsafe;
        }
        else if (tx_.link_state() == LinkState::Connected)
        {
            state_ = AppState::Connected;
        }
        else
        {
            state_ = AppState::Acquiring;
        }
    }

    AppConfig cfg_;
    AppSerialOps &serial_;
    Esp32S3Sx1280Hal hal_;
    TxBridge tx_;
    RxBridge rx_;
    AppState state_ = AppState::Uninitialized;
    bool role_fault_serial_emitted_ = false;
    uint32_t serial_rx_bytes_ = 0u;
    uint32_t serial_tx_bytes_ = 0u;
    uint32_t rc_frames_ = 0u;
    uint32_t akp_frames_out_ = 0u;
    uint32_t link_stats_out_ = 0u;
};

} // namespace ak_lora
