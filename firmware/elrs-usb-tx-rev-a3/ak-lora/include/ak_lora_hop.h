#pragma once

#include "ak_sx1280_drv.h"

#include <stdint.h>

// Deterministic, zero-allocation FHSS hop-sync acquisition and resync state
// machine for AK-Link 2.4 on the AerialKit 2.4GHz LoRa Transceiver (Rev A3).
//
// Design:
//   - Locked: advances along the ChannelHopTable modulo hop_count while
//     re-anchoring anchor_ms_ to (now_ms - rx_guard_ms) on every valid
//     accepted packet, eliminating cumulative clock drift automatically.
//   - Coasting: stays Locked during short fades up to coast_ms so brief
//     outages re-lock on the very next packet without scanning delay.
//   - Acquiring / Resyncing: parks on one channel in the duplicate-free
//     ChannelHopTable for (hop_count + 2) slot periods before stepping to the
//     next channel. Because TX visits every channel once per cycle, rendezvous
//     is bounded by hop_count slots with zero extra over-the-air bytes.
//   - Fault: permanent RoleFault latch; never cleared in software.

namespace ak_lora
{

enum class HopSyncState : uint8_t
{
    Unbound = 0,
    Acquiring = 1,
    Locked = 2,
    Resyncing = 3,
    Fault = 4,
};

struct HopSyncConfig
{
    uint32_t slot_period_ms = 10u;
    uint32_t coast_ms = 800u;
    uint32_t rx_guard_ms = 0u; // 0 => auto: clamp(slot_period_ms / 3, 1, period - 1)
    uint8_t dwell_extra_slots = 2u;
};

constexpr uint32_t resolve_rx_guard_ms(uint32_t slot_period_ms, uint32_t requested)
{
    if (slot_period_ms <= 1u)
    {
        return 0u;
    }
    const uint32_t max_guard = slot_period_ms - 1u;
    if (requested != 0u)
    {
        return requested > max_guard ? max_guard : requested;
    }
    const uint32_t auto_guard = slot_period_ms / 3u;
    return auto_guard == 0u ? 1u : auto_guard;
}

class HopSyncController
{
public:
    explicit HopSyncController(const HopSyncConfig &cfg = {})
    {
        configure(cfg);
    }

    void configure(const HopSyncConfig &cfg)
    {
        slot_period_ms_ = cfg.slot_period_ms > 0u ? cfg.slot_period_ms : 1u;
        coast_ms_ = cfg.coast_ms > slot_period_ms_ ? cfg.coast_ms : slot_period_ms_;
        rx_guard_ms_ = resolve_rx_guard_ms(slot_period_ms_, cfg.rx_guard_ms);
        dwell_extra_slots_ = cfg.dwell_extra_slots;
    }

    void reset_unbound()
    {
        if (state_ == HopSyncState::Fault)
        {
            return;
        }
        state_ = HopSyncState::Unbound;
        hop_count_ = 0u;
        anchor_slot_ = 0u;
        current_slot_ = 0u;
        anchor_ms_ = 0u;
        last_rx_ms_ = 0u;
        dwell_start_ms_ = 0u;
        last_phase_err_ms_ = 0;
    }

    bool start_locked(uint32_t now_ms, uint32_t initial_slot, uint8_t hop_count)
    {
        if (state_ == HopSyncState::Fault || hop_count == 0u ||
            hop_count > ChannelHopTable::kMaxChannels)
        {
            return false;
        }
        hop_count_ = hop_count;
        anchor_slot_ = initial_slot % hop_count_;
        current_slot_ = anchor_slot_;
        anchor_ms_ = now_ms;
        last_rx_ms_ = now_ms;
        dwell_start_ms_ = now_ms;
        last_phase_err_ms_ = 0;
        state_ = HopSyncState::Locked;
        return true;
    }

    bool start_acquire(uint32_t now_ms, uint8_t hop_count, uint32_t initial_scan_slot = 0u)
    {
        if (state_ == HopSyncState::Fault || hop_count == 0u ||
            hop_count > ChannelHopTable::kMaxChannels)
        {
            return false;
        }
        hop_count_ = hop_count;
        current_slot_ = initial_scan_slot % hop_count_;
        anchor_slot_ = current_slot_;
        anchor_ms_ = now_ms;
        last_rx_ms_ = now_ms;
        dwell_start_ms_ = now_ms;
        last_phase_err_ms_ = 0;
        state_ = HopSyncState::Acquiring;
        return true;
    }

    bool force_resync(uint32_t now_ms)
    {
        if (state_ == HopSyncState::Fault || state_ == HopSyncState::Unbound ||
            hop_count_ == 0u)
        {
            return false;
        }
        if (state_ != HopSyncState::Resyncing)
        {
            ++resync_entries_;
        }
        state_ = HopSyncState::Resyncing;
        dwell_start_ms_ = now_ms;
        return true;
    }

    void latch_fault()
    {
        state_ = HopSyncState::Fault;
    }

    // Call only after LinkSupervisor accepts a frame from the bound link_id.
    // Re-anchors the slot clock to cancel drift and immediately locks from
    // Acquiring or Resyncing using the unique tuned hop channel index.
    void on_packet_received(uint32_t now_ms, uint32_t rx_slot)
    {
        if (state_ == HopSyncState::Fault || state_ == HopSyncState::Unbound ||
            hop_count_ == 0u)
        {
            return;
        }
        const uint32_t normalized_slot = rx_slot % hop_count_;
        if (state_ == HopSyncState::Acquiring)
        {
            ++lock_count_;
            last_phase_err_ms_ = 0;
        }
        else if (state_ == HopSyncState::Resyncing)
        {
            ++resync_count_;
            last_phase_err_ms_ = 0;
        }
        else if (state_ == HopSyncState::Locked)
        {
            const int32_t elapsed = static_cast<int32_t>(now_ms - anchor_ms_);
            if (elapsed >= 0)
            {
                const uint32_t slot_delta =
                    static_cast<uint32_t>(elapsed) / slot_period_ms_;
                const uint32_t expected_ms =
                    anchor_ms_ + slot_delta * slot_period_ms_ + rx_guard_ms_;
                const int32_t err = static_cast<int32_t>(now_ms - expected_ms);
                const int32_t bound = static_cast<int32_t>(slot_period_ms_);
                if (err >= -bound && err <= bound)
                {
                    last_phase_err_ms_ = err;
                }
            }
        }
        anchor_slot_ = normalized_slot;
        current_slot_ = normalized_slot;
        anchor_ms_ = now_ms - rx_guard_ms_;
        last_rx_ms_ = now_ms;
        state_ = HopSyncState::Locked;
    }

    // Advances the hop state machine. Returns true when current_slot() changed
    // and the caller should retune the SX1280 and restart receive.
    bool tick(uint32_t now_ms, bool allow_resync = true)
    {
        if (state_ == HopSyncState::Fault || state_ == HopSyncState::Unbound ||
            hop_count_ == 0u)
        {
            return false;
        }

        if (state_ == HopSyncState::Locked)
        {
            const int32_t silence_ms = static_cast<int32_t>(now_ms - last_rx_ms_);
            if (allow_resync && silence_ms >= static_cast<int32_t>(coast_ms_))
            {
                state_ = HopSyncState::Resyncing;
                dwell_start_ms_ = now_ms;
                ++resync_entries_;
                return false;
            }
            const int32_t elapsed = static_cast<int32_t>(now_ms - anchor_ms_);
            if (elapsed < 0)
            {
                return false;
            }
            const uint32_t slot_delta =
                static_cast<uint32_t>(elapsed) / slot_period_ms_;
            const uint32_t desired = (anchor_slot_ + slot_delta) % hop_count_;
            if (desired != current_slot_)
            {
                current_slot_ = desired;
                return true;
            }
            return false;
        }

        // Acquiring or Resyncing: dwell across one full TX sweep (+ margin)
        // before stepping to the next channel to avoid jammed frequencies.
        const uint32_t dwell_slots =
            static_cast<uint32_t>(hop_count_) + dwell_extra_slots_;
        const uint32_t dwell_ms = dwell_slots * slot_period_ms_;
        if (static_cast<int32_t>(now_ms - dwell_start_ms_) >=
            static_cast<int32_t>(dwell_ms))
        {
            current_slot_ = (current_slot_ + 1u) % hop_count_;
            dwell_start_ms_ = now_ms;
            ++scan_steps_;
            return true;
        }
        return false;
    }

    HopSyncState state() const { return state_; }
    uint32_t current_slot() const { return current_slot_; }
    uint8_t hop_count() const { return hop_count_; }
    uint32_t lock_count() const { return lock_count_; }
    uint32_t resync_entries() const { return resync_entries_; }
    uint32_t resync_count() const { return resync_count_; }
    uint32_t scan_steps() const { return scan_steps_; }
    int32_t last_phase_err_ms() const { return last_phase_err_ms_; }
    uint32_t rx_guard_ms() const { return rx_guard_ms_; }
    uint32_t coast_ms() const { return coast_ms_; }

private:
    uint32_t slot_period_ms_ = 10u;
    uint32_t coast_ms_ = 800u;
    uint32_t rx_guard_ms_ = 3u;
    uint8_t dwell_extra_slots_ = 2u;
    HopSyncState state_ = HopSyncState::Unbound;
    uint8_t hop_count_ = 0u;
    uint32_t anchor_slot_ = 0u;
    uint32_t current_slot_ = 0u;
    uint32_t anchor_ms_ = 0u;
    uint32_t last_rx_ms_ = 0u;
    uint32_t dwell_start_ms_ = 0u;
    int32_t last_phase_err_ms_ = 0;
    uint32_t lock_count_ = 0u;
    uint32_t resync_entries_ = 0u;
    uint32_t resync_count_ = 0u;
    uint32_t scan_steps_ = 0u;
};

} // namespace ak_lora
