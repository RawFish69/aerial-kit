// Adversarial & stress host C++17 test suite for AK-Link 2.4:
//   1. HopSyncController state machine unit tests (wraparound, dwell stepping,
//      drift re-anchoring, permanent Fault latch).
//   2. Cold prebound acquisition across arbitrary TX/RX slot offset (zero bind).
//   3. Continuous TX/RX clock drift (+3% / -3%) without dropping lock.
//   4. 1,500-slot randomized stress run (deterministic xorshift32 seed) mixing
//      packet drops, CRC corruption, burst fades, sustained blackout + 13-slot
//      clock jump forcing Locked -> Resyncing -> Locked recovery, concurrent
//      multi-chunk AKP request/reply traffic, and mid-run GPIO4 role-switch
//      fault shutdown with strict +5 dBm PA and RFX2401C Table 6 invariants.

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

struct XorShift32
{
    uint32_t state;
    explicit XorShift32(uint32_t seed) : state(seed == 0u ? 1u : seed) {}
    uint32_t next()
    {
        uint32_t x = state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        state = x;
        return x;
    }
    uint32_t range(uint32_t mod) { return next() % mod; }
};

// Independent microsecond clocks allow injecting realistic drift and step jumps.
struct SimClock
{
    uint32_t us = 0u;
    void advance_us(uint32_t delta_us) { us += delta_us; }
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

struct StressAir
{
    AirPacket last_from_tx = {};
    AirPacket last_from_rx = {};
    int8_t path_loss_db = 52;
    int8_t base_snr_db = 6;
    bool blackout = false;
    bool saw_overdrive = false;
    uint32_t tx_emitted = 0u;
    uint32_t rx_emitted = 0u;
    uint32_t dropped = 0u;
    uint32_t crc_corrupted = 0u;
};

class StressPlatform final : public ak_lora::Esp32S3PlatformOps
{
public:
    StressPlatform(SimClock &clock, StressAir &air, bool is_tx_node, bool gpio4_high)
        : clock_(clock), air_(air), is_tx_node_(is_tx_node)
    {
        gpio_levels_[ak_lora::kPinRoleSelect] = gpio4_high;
    }

    bool spi_bus_init(uint8_t host, uint8_t sck, uint8_t mosi,
                      uint8_t miso, uint8_t nss, uint32_t clock_hz,
                      uint8_t mode) override
    {
        (void)sck;
        (void)mosi;
        (void)miso;
        (void)clock_hz;
        (void)mode;
        spi_host_ = host;
        spi_nss_ = nss;
        return true;
    }

    bool spi_bus_transfer(uint8_t host, uint8_t nss, const uint8_t *tx,
                          uint8_t *rx, size_t len) override
    {
        if (host != spi_host_ || nss != spi_nss_ ||
            tx == nullptr || rx == nullptr || len == 0u)
        {
            return false;
        }
        std::memset(rx, 0, len);
        rx[0] = static_cast<uint8_t>(mode_) << 5;
        const uint8_t op = tx[0];
        switch (op)
        {
        case ak_lora::kOpSetStandby:
            mode_ = Mode::Standby;
            return len == 2u;
        case ak_lora::kOpSetRegulatorMode:
            return len == 2u;
        case ak_lora::kOpSetPacketType:
            packet_type_ = static_cast<ak_lora::Sx1280PacketType>(tx[1]);
            return len == 2u;
        case ak_lora::kOpSetRfFrequency:
            freq_hz_ = ak_lora::rf_pll_to_freq_hz(
                (static_cast<uint32_t>(tx[1]) << 16) |
                (static_cast<uint32_t>(tx[2]) << 8) |
                static_cast<uint32_t>(tx[3]));
            return len == 4u;
        case ak_lora::kOpSetTxParams:
            power_reg_ = tx[1];
            if (power_reg_ > 23u)
            {
                saw_power_overdrive = true;
            }
            return len == 3u;
        case ak_lora::kOpSetBufferBaseAddress:
            tx_base_ = tx[1];
            rx_base_ = tx[2];
            return len == 3u;
        case ak_lora::kOpSetDioIrqParams:
            dio1_mask_ = static_cast<uint16_t>((tx[3] << 8) | tx[4]);
            return len == 9u;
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
            rx[2] = rx_payload_len_;
            rx[3] = rx_start_ptr_;
            return len == 4u;
        case ak_lora::kOpGetIrqStatus:
            rx[2] = static_cast<uint8_t>((irq_flags_ >> 8) & 0xFFu);
            rx[3] = static_cast<uint8_t>(irq_flags_ & 0xFFu);
            return len == 4u;
        case ak_lora::kOpClearIrqStatus:
            irq_flags_ &= static_cast<uint16_t>(
                ~static_cast<uint16_t>((tx[1] << 8) | tx[2]));
            if ((irq_flags_ & dio1_mask_) == 0u)
            {
                set_input(ak_lora::kPinRadioDio1, false);
            }
            return len == 3u;
        case ak_lora::kOpGetPacketStatus:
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
            return len == 7u;
        case ak_lora::kOpSetTx:
            mode_ = Mode::Tx;
            tx_done_at_us_ = clock_.now_us() + 1000u;
            emit_packet();
            return len == 4u;
        case ak_lora::kOpSetRx:
            mode_ = Mode::Rx;
            return len == 4u;
        default:
            return false;
        }
    }

    bool gpio_config(uint8_t pin, ak_lora::Esp32S3GpioMode mode,
                     ak_lora::Esp32S3PullMode pull) override
    {
        (void)mode;
        (void)pull;
        return pin < 49u;
    }

    bool gpio_attach_isr(uint8_t pin, ak_lora::Esp32S3IntrEdge edge,
                         ak_lora::Esp32S3IsrHandler handler, void *ctx) override
    {
        if (pin >= 49u || handler == nullptr)
        {
            return false;
        }
        isr_edge_[pin] = edge;
        isr_handler_[pin] = handler;
        isr_ctx_[pin] = ctx;
        return true;
    }

    bool gpio_read(uint8_t pin) const override
    {
        return pin < 49u ? gpio_levels_[pin] : false;
    }

    void gpio_write(uint8_t pin, bool level) override
    {
        if (pin >= 49u)
        {
            return;
        }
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
            if (prev_txen_ && !prev_rxen_ && !txen && rxen)
            {
                saw_illegal_fem_direct_swap = true;
            }
            if (!prev_txen_ && prev_rxen_ && txen && !rxen)
            {
                saw_illegal_fem_direct_swap = true;
            }
            prev_txen_ = txen;
            prev_rxen_ = rxen;
        }
        if (pin == ak_lora::kPinRadioReset && prev && !level)
        {
            set_input(ak_lora::kPinRadioBusy, true);
            mode_ = Mode::Standby;
            irq_flags_ = 0u;
            set_input(ak_lora::kPinRadioDio1, false);
        }
        else if (pin == ak_lora::kPinRadioReset && !prev && level)
        {
            set_input(ak_lora::kPinRadioBusy, false);
        }
    }

    uint32_t timer_now_us() const override { return clock_.now_us(); }
    uint32_t timer_now_ms() const override { return clock_.now_ms(); }

    void advance_hardware()
    {
        if (mode_ == Mode::Tx &&
            static_cast<int32_t>(clock_.now_us() - tx_done_at_us_) >= 0)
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

    void set_role_gpio4(bool high) { set_input(ak_lora::kPinRoleSelect, high); }

    bool saw_power_overdrive = false;
    bool saw_illegal_fem_both_high = false;
    bool saw_illegal_fem_direct_swap = false;

private:
    enum class Mode : uint8_t
    {
        Standby = 0,
        Tx = 1,
        Rx = 2,
    };

    void set_input(uint8_t pin, bool level)
    {
        if (pin >= 49u)
        {
            return;
        }
        const bool prev = gpio_levels_[pin];
        gpio_levels_[pin] = level;
        const auto handler = isr_handler_[pin];
        if (handler == nullptr)
        {
            return;
        }
        if ((isr_edge_[pin] == ak_lora::Esp32S3IntrEdge::Rising && !prev && level) ||
            (isr_edge_[pin] == ak_lora::Esp32S3IntrEdge::Falling && prev && !level))
        {
            handler(isr_ctx_[pin]);
        }
    }

    void raise_irq(uint16_t flag)
    {
        irq_flags_ |= flag;
        if ((irq_flags_ & dio1_mask_) != 0u)
        {
            set_input(ak_lora::kPinRadioDio1, true);
        }
    }

    void emit_packet()
    {
        AirPacket pkt = {};
        pkt.valid = true;
        pkt.freq_hz = freq_hz_;
        pkt.pkt_type = packet_type_;
        pkt.tx_power_dbm = static_cast<int8_t>(static_cast<int16_t>(power_reg_) - 18);
        if (pkt.tx_power_dbm > ak_lora::kSx1280MaxDriveDbm)
        {
            air_.saw_overdrive = true;
        }
        pkt.len = last_tx_len_;
        std::memcpy(pkt.bytes, fifo_ + tx_base_, last_tx_len_);
        if (is_tx_node_)
        {
            air_.last_from_tx = pkt;
            ++air_.tx_emitted;
        }
        else
        {
            air_.last_from_rx = pkt;
            ++air_.rx_emitted;
        }
    }

    SimClock &clock_;
    StressAir &air_;
    bool is_tx_node_;
    uint8_t spi_host_ = 0u;
    uint8_t spi_nss_ = 0u;
    bool gpio_levels_[49] = {};
    ak_lora::Esp32S3IntrEdge isr_edge_[49] = {};
    ak_lora::Esp32S3IsrHandler isr_handler_[49] = {};
    void *isr_ctx_[49] = {};
    bool prev_txen_ = false;
    bool prev_rxen_ = false;
    Mode mode_ = Mode::Standby;
    ak_lora::Sx1280PacketType packet_type_ = ak_lora::Sx1280PacketType::LoRa;
    uint32_t freq_hz_ = 0u;
    uint8_t tx_base_ = 0u;
    uint8_t rx_base_ = 0u;
    uint16_t dio1_mask_ = 0u;
    uint16_t irq_flags_ = 0u;
    uint8_t power_reg_ = 0u;
    uint8_t fifo_[ak_lora::kSx1280FifoSize] = {};
    uint8_t last_tx_len_ = 0u;
    uint8_t rx_payload_len_ = 0u;
    uint8_t rx_start_ptr_ = 0u;
    uint8_t last_rssi_raw_ = 120u;
    int8_t last_snr_db_ = 6;
    uint32_t tx_done_at_us_ = 0u;
};

void assert_failsafe_channels(const uint16_t ch[ak_lora::kRcChannelCount],
                              const char *label)
{
    bool ok = ch[0] == ak_lora::kRcMid && ch[1] == ak_lora::kRcMid &&
              ch[2] == ak_lora::kRcMin && ch[3] == ak_lora::kRcMid;
    for (size_t i = 4u; i < ak_lora::kRcChannelCount; ++i)
    {
        ok = ok && (ch[i] == ak_lora::kRcMin);
    }
    check(ok, label);
}

void step_pair(SimClock &tx_clock, SimClock &rx_clock, uint32_t tx_step_us,
               uint32_t rx_step_us, StressAir &air,
               StressPlatform &tx_plat, ak_lora::TxBridge &tx,
               StressPlatform &rx_plat, ak_lora::RxBridge &rx,
               ak_lora::TxHostOutput &tx_out, ak_lora::RxFcOutput &rx_out,
               XorShift32 *rng, uint32_t ul_drop_pct, uint32_t dl_drop_pct,
               uint32_t crc_pct)
{
    tx_clock.advance_us(tx_step_us);
    rx_clock.advance_us(rx_step_us);
    tx_plat.advance_hardware();
    rx_plat.advance_hardware();

    if (air.last_from_tx.valid)
    {
        AirPacket pkt = air.last_from_tx;
        air.last_from_tx.valid = false;
        if (air.blackout || (rng != nullptr && rng->range(100u) < ul_drop_pct))
        {
            ++air.dropped;
        }
        else
        {
            const bool corrupt = rng != nullptr && rng->range(100u) < crc_pct;
            if (corrupt)
            {
                ++air.crc_corrupted;
            }
            rx_plat.deliver_from_air(pkt, air.path_loss_db, air.base_snr_db, corrupt);
        }
    }
    if (air.last_from_rx.valid)
    {
        AirPacket pkt = air.last_from_rx;
        air.last_from_rx.valid = false;
        if (air.blackout || (rng != nullptr && rng->range(100u) < dl_drop_pct))
        {
            ++air.dropped;
        }
        else
        {
            const bool corrupt = rng != nullptr && rng->range(100u) < crc_pct;
            if (corrupt)
            {
                ++air.crc_corrupted;
            }
            tx_plat.deliver_from_air(pkt, air.path_loss_db, air.base_snr_db, corrupt);
        }
    }

    (void)tx.tick(tx_clock.now_ms(), tx_out);
    (void)rx.tick(rx_clock.now_ms(), rx_out);
}

void test_hop_sync_controller_unit()
{
    ak_lora::HopSyncConfig cfg;
    cfg.slot_period_ms = 10u;
    cfg.coast_ms = 200u;
    cfg.dwell_extra_slots = 2u;
    ak_lora::HopSyncController hop(cfg);

    check(hop.state() == ak_lora::HopSyncState::Unbound, "HopSync starts Unbound");
    check(hop.rx_guard_ms() == 3u, "auto rx_guard_ms = period/3");
    check(!hop.force_resync(0u), "force_resync refused while Unbound");

    // Wraparound near UINT32_MAX handles slot advancement cleanly.
    const uint32_t near_wrap = 0xFFFFFFFCu;
    check(hop.start_locked(near_wrap, 39u, 40u), "start_locked near UINT32_MAX");
    check(!hop.tick(near_wrap + 9u), "no hop before slot boundary across wrap");
    check(hop.tick(near_wrap + 10u) && hop.current_slot() == 0u,
          "slot wraps 39->0 across UINT32_MAX");

    // Drift re-anchoring records phase error and stays Locked.
    hop.on_packet_received(near_wrap + 14u, 0u);
    check(hop.state() == ak_lora::HopSyncState::Locked, "stays Locked on packet");
    check(hop.last_phase_err_ms() == 1, "phase error reflects +1 ms vs guard");

    // Silence beyond coast_ms triggers Resyncing and dwells (N + 2) slots.
    check(hop.tick(near_wrap + 14u + 199u), "coasting still advances hop slot at coast_ms-1");
    check(hop.state() == ak_lora::HopSyncState::Locked, "still Locked while coasting");
    (void)hop.tick(near_wrap + 14u + 200u);
    check(hop.state() == ak_lora::HopSyncState::Resyncing, "enters Resyncing at coast_ms");
    check(hop.resync_entries() == 1u, "resync_entries incremented");
    const uint32_t parked = hop.current_slot();
    check(!hop.tick(near_wrap + 14u + 200u + 419u), "dwells full 42 slots before step");
    check(hop.tick(near_wrap + 14u + 200u + 420u), "steps scan channel after dwell");
    check(hop.current_slot() == (parked + 1u) % 40u, "scan channel stepped +1");
    check(hop.scan_steps() == 1u, "scan_steps recorded");

    // Valid reception on parked channel immediately locks and increments resync_count.
    hop.on_packet_received(near_wrap + 14u + 650u, hop.current_slot());
    check(hop.state() == ak_lora::HopSyncState::Locked, "resync locks immediately on packet");
    check(hop.resync_count() == 1u, "resync_count incremented");

    // Permanent Fault latch cannot be cleared in software.
    hop.latch_fault();
    check(hop.state() == ak_lora::HopSyncState::Fault, "Fault state latched");
    check(!hop.force_resync(1000u), "force_resync refused in Fault");
    check(!hop.start_locked(1000u, 0u, 40u), "start_locked refused in Fault");
    check(!hop.start_acquire(1000u, 40u, 0u), "start_acquire refused in Fault");
    hop.on_packet_received(1000u, 5u);
    check(hop.state() == ak_lora::HopSyncState::Fault, "Fault survives packet receipt");
}

void test_cold_acquire_and_clock_drift()
{
    // 1. Cold acquisition with TX at slot 230ms (slot 23) and RX parked at slot 5.
    SimClock tx_clock;
    SimClock rx_clock;
    tx_clock.us = 230000u; // Offset 23 slots ahead of RX.
    StressAir air;
    StressPlatform tx_plat(tx_clock, air, true, true);
    StressPlatform rx_plat(rx_clock, air, false, false);
    ak_lora::Esp32S3BusConfig tx_bus;
    tx_bus.compiled_as_rx = false;
    ak_lora::Esp32S3BusConfig rx_bus;
    rx_bus.compiled_as_rx = true;
    ak_lora::Esp32S3Sx1280Hal tx_hal(tx_plat, tx_bus);
    ak_lora::Esp32S3Sx1280Hal rx_hal(rx_plat, rx_bus);
    check(tx_hal.init() && rx_hal.init(), "cold-acquire HAL init");

    ak_lora::BridgeConfig bcfg;
    bcfg.link_id = 0xC01DA001u;
    bcfg.tx_drive_dbm = 10; // Must clamp to +5 dBm.
    bcfg.hop_cold_acquire = true;
    bcfg.hop_initial_scan_slot = 5u;

    ak_lora::TxBridge tx(tx_hal, bcfg);
    ak_lora::RxBridge rx(rx_hal, bcfg);
    check(tx.init(tx_clock.now_ms()) == ak_lora::DrvStatus::Ok, "cold-acquire TX init");
    check(rx.init(rx_clock.now_ms()) == ak_lora::DrvStatus::Ok, "cold-acquire RX init");
    check(rx.hop_sync_state() == ak_lora::HopSyncState::Acquiring, "RX starts Acquiring");

    uint16_t rc[ak_lora::kRcChannelCount] = {};
    ak_lora::fill_failsafe_channels(rc);
    rc[2] = 1300u;
    uint8_t crsf[ak_lora::kCrsfRcFrameBytes] = {};
    ak_lora::encode_crsf_rc_frame(rc, crsf, sizeof(crsf));

    uint32_t valid_rc = 0u;
    for (int ms = 0; ms < 500; ++ms)
    {
        if (ms % 20 == 0)
        {
            tx.feed_host_bytes(crsf, sizeof(crsf), tx_clock.now_ms());
        }
        ak_lora::TxHostOutput tx_out;
        ak_lora::RxFcOutput rx_out;
        step_pair(tx_clock, rx_clock, 1000u, 1000u, air, tx_plat, tx, rx_plat, rx,
                  tx_out, rx_out, nullptr, 0u, 0u, 0u);
        if (rx_out.has_rc && !rx_out.failsafe)
        {
            ++valid_rc;
        }
    }
    check(rx.hop_sync_state() == ak_lora::HopSyncState::Locked,
          "cold-acquire reached Locked within 500 ms");
    check(rx.hop_sync().lock_count() == 1u, "cold-acquire lock_count == 1");
    check(valid_rc >= 8u, "cold-acquire sustained RC delivery after lock");

    // 2. Continuous +3% and -3% clock drift over 1,200 ms stays Locked with 0 resyncs.
    for (int dir = 0; dir < 2; ++dir)
    {
        SimClock tclk;
        SimClock rclk;
        StressAir dair;
        StressPlatform tp(tclk, dair, true, true);
        StressPlatform rp(rclk, dair, false, false);
        ak_lora::Esp32S3Sx1280Hal th(tp, tx_bus);
        ak_lora::Esp32S3Sx1280Hal rh(rp, rx_bus);
        check(th.init() && rh.init(), "drift HAL init");

        ak_lora::BridgeConfig dcfg;
        dcfg.link_id = 0xD1F70001u + static_cast<uint32_t>(dir);
        dcfg.tx_drive_dbm = 5;
        ak_lora::TxBridge dtx(th, dcfg);
        ak_lora::RxBridge drx(rh, dcfg);
        check(dtx.init(tclk.now_ms()) == ak_lora::DrvStatus::Ok, "drift TX init");
        check(drx.init(rclk.now_ms()) == ak_lora::DrvStatus::Ok, "drift RX init");

        const uint32_t rx_step_us = dir == 0 ? 1030u : 970u; // +3% / -3% drift
        uint32_t rx_rc = 0u;
        for (int ms = 0; ms < 1200; ++ms)
        {
            if (ms % 20 == 0)
            {
                dtx.feed_host_bytes(crsf, sizeof(crsf), tclk.now_ms());
            }
            ak_lora::TxHostOutput tx_out;
            ak_lora::RxFcOutput rx_out;
            step_pair(tclk, rclk, 1000u, rx_step_us, dair, tp, dtx, rp, drx,
                      tx_out, rx_out, nullptr, 0u, 0u, 0u);
            if (rx_out.has_rc && !rx_out.failsafe)
            {
                ++rx_rc;
            }
        }
        check(drx.hop_sync_state() == ak_lora::HopSyncState::Locked,
              dir == 0 ? "+3% clock drift stays Locked" : "-3% clock drift stays Locked");
        check(drx.hop_sync().resync_entries() == 0u,
              dir == 0 ? "+3% drift needed zero resyncs" : "-3% drift needed zero resyncs");
        check(rx_rc >= 90u,
              dir == 0 ? "+3% drift delivered >=90 RC frames" : "-3% drift delivered >=90 RC frames");
    }
}

void test_1500_slot_adversarial_stress()
{
    XorShift32 rng(0xA3C02027u);
    SimClock tx_clock;
    SimClock rx_clock;
    StressAir air;
    StressPlatform tx_plat(tx_clock, air, true, true);
    StressPlatform rx_plat(rx_clock, air, false, false);

    ak_lora::Esp32S3BusConfig tx_bus;
    tx_bus.compiled_as_rx = false;
    ak_lora::Esp32S3BusConfig rx_bus;
    rx_bus.compiled_as_rx = true;
    ak_lora::Esp32S3Sx1280Hal tx_hal(tx_plat, tx_bus);
    ak_lora::Esp32S3Sx1280Hal rx_hal(rx_plat, rx_bus);
    check(tx_hal.init() && rx_hal.init(), "stress HAL init");

    ak_lora::BridgeConfig cfg;
    cfg.link_id = 0x57AE5501u;
    cfg.tx_drive_dbm = 20; // Deliberate overdrive -> must clamp to +5 dBm.
    cfg.telemetry_interval_slots = 5u;
    cfg.failsafe_timeout_ms = 500u;
    cfg.hop_resync_coast_ms = 600u;
    cfg.akp_chunk_bytes = 40u;
    cfg.akp_retry_ms = 25u;
    cfg.akp_max_retries = 12u;

    ak_lora::TxBridge tx(tx_hal, cfg);
    ak_lora::RxBridge rx(rx_hal, cfg);
    check(tx.init(tx_clock.now_ms()) == ak_lora::DrvStatus::Ok, "stress TX init");
    check(rx.init(rx_clock.now_ms()) == ak_lora::DrvStatus::Ok, "stress RX init");
    check(tx.applied_tx_drive_dbm() == 5 && rx.applied_tx_drive_dbm() == 5,
          "stress nodes clamped to +5 dBm");

    uint16_t rc_cmd[ak_lora::kRcChannelCount] = {};
    ak_lora::fill_failsafe_channels(rc_cmd);
    rc_cmd[2] = 1180u;
    rc_cmd[5] = 1780u;
    uint8_t crsf[ak_lora::kCrsfRcFrameBytes] = {};
    ak_lora::encode_crsf_rc_frame(rc_cmd, crsf, sizeof(crsf));

    // Three varied multi-chunk AKP round-trip messages sent during lossy traffic.
    constexpr size_t kMsgCount = 3u;
    const size_t kReqLens[kMsgCount] = {17u, 93u, 180u};
    const size_t kRspLens[kMsgCount] = {12u, 64u, 150u};
    uint8_t req_frames[kMsgCount][ak_lora::kAkpMaxFrameBytes] = {};
    size_t req_frame_lens[kMsgCount] = {};
    uint8_t rsp_frames[kMsgCount][ak_lora::kAkpMaxFrameBytes] = {};
    size_t rsp_frame_lens[kMsgCount] = {};
    for (size_t m = 0u; m < kMsgCount; ++m)
    {
        uint8_t p[ak_lora::kAkpMaxPayloadBytes] = {};
        for (size_t i = 0u; i < kReqLens[m]; ++i)
        {
            p[i] = static_cast<uint8_t>((m * 53u + i * 11u + 7u) & 0xFFu);
        }
        req_frame_lens[m] = ak_lora::encode_akp_frame(
            static_cast<uint8_t>(0x30u + m), p, kReqLens[m],
            req_frames[m], sizeof(req_frames[m]));
        for (size_t i = 0u; i < kRspLens[m]; ++i)
        {
            p[i] = static_cast<uint8_t>((m * 31u + i * 17u + 3u) & 0xFFu);
        }
        rsp_frame_lens[m] = ak_lora::encode_akp_frame(
            static_cast<uint8_t>(0xB0u + m), p, kRspLens[m],
            rsp_frames[m], sizeof(rsp_frames[m]));
    }

    size_t next_msg_to_send = 0u;
    size_t fc_akp_received = 0u;
    size_t host_akp_received = 0u;
    bool awaiting_reply = false;
    uint32_t valid_rc_count = 0u;
    uint32_t failsafe_rc_count = 0u;
    uint32_t link_stats_count = 0u;
    bool saw_blackout_failsafe = false;
    bool saw_resync_state = false;
    bool recovered_after_jump = false;

    // Run 1,500 slots = 15,000 ms simulated time at 1 ms resolution.
    //   [0..5000 ms):    lossy 12% UL / 10% DL drops + 5% CRC + 3 AKP round-trips
    //   [5000..5900 ms): 900 ms blackout fade + +130 ms (+13 slot) TX clock jump
    //                    at 5500 ms -> forces Failsafe and Resyncing
    //   [5900..15000 ms): lossy 8% UL / 8% DL drops + 3% CRC -> verifies resync
    //                    recovery and sustained RC + telemetry stability
    constexpr int kTotalMs = 15000;
    for (int ms = 0; ms < kTotalMs; ++ms)
    {
        if (ms % 20 == 0)
        {
            rc_cmd[0] = static_cast<uint16_t>(900u + (ms / 20) % 200u);
            ak_lora::encode_crsf_rc_frame(rc_cmd, crsf, sizeof(crsf));
            tx.feed_host_bytes(crsf, sizeof(crsf), tx_clock.now_ms());
        }

        if (ms == 5000)
        {
            air.blackout = true;
        }
        else if (ms == 5500)
        {
            // Jump TX clock forward by 13 slots (+130 ms) during fade so old
            // hop lock can never match without Resyncing.
            tx_clock.advance_us(130000u);
        }
        else if (ms == 5900)
        {
            air.blackout = false;
        }

        if (!air.blackout && !awaiting_reply && next_msg_to_send < kMsgCount &&
            (ms == 120 || ms == 1400 || ms == 2900))
        {
            tx.feed_host_bytes(req_frames[next_msg_to_send],
                               req_frame_lens[next_msg_to_send],
                               tx_clock.now_ms());
            awaiting_reply = true;
        }

        const uint32_t ul_drop = ms < 5000 ? 12u : 8u;
        const uint32_t dl_drop = ms < 5000 ? 10u : 8u;
        const uint32_t crc_pct = ms < 5000 ? 5u : 3u;

        ak_lora::TxHostOutput tx_out;
        ak_lora::RxFcOutput rx_out;
        step_pair(tx_clock, rx_clock, 1000u, 1000u, air, tx_plat, tx, rx_plat, rx,
                  tx_out, rx_out, &rng, ul_drop, dl_drop, crc_pct);

        if (rx.link_state() == ak_lora::LinkState::Failsafe && ms >= 5500 && ms < 5900)
        {
            saw_blackout_failsafe = true;
        }
        if (rx.hop_sync_state() == ak_lora::HopSyncState::Resyncing)
        {
            saw_resync_state = true;
        }
        if (ms > 6400 && rx.hop_sync_state() == ak_lora::HopSyncState::Locked &&
            rx.link_state() == ak_lora::LinkState::Connected)
        {
            recovered_after_jump = true;
        }

        if (rx_out.has_rc)
        {
            if (rx_out.failsafe)
            {
                ++failsafe_rc_count;
                assert_failsafe_channels(rx_out.rc_channels, "stress failsafe neutral/disarmed");
            }
            else
            {
                ++valid_rc_count;
            }
        }
        if (rx_out.has_akp)
        {
            check(fc_akp_received < kMsgCount &&
                      rx_out.akp_len == req_frame_lens[fc_akp_received] &&
                      std::memcmp(rx_out.akp_frame, req_frames[fc_akp_received],
                                  req_frame_lens[fc_akp_received]) == 0,
                  "stress FC received exact ordered AKP request");
            rx.feed_fc_bytes(rsp_frames[fc_akp_received],
                             rsp_frame_lens[fc_akp_received],
                             rx_clock.now_ms());
            ++fc_akp_received;
        }
        if (tx_out.has_akp)
        {
            check(host_akp_received < kMsgCount &&
                      tx_out.akp_len == rsp_frame_lens[host_akp_received] &&
                      std::memcmp(tx_out.akp_frame, rsp_frames[host_akp_received],
                                  rsp_frame_lens[host_akp_received]) == 0,
                  "stress host received exact ordered AKP reply");
            ++host_akp_received;
            ++next_msg_to_send;
            awaiting_reply = false;
        }
        if (tx_out.has_link_stats)
        {
            ++link_stats_count;
            check(tx_out.link_stats.tx_drive_dbm <= ak_lora::kSx1280MaxDriveDbm,
                  "stress LinkStats power <= +5 dBm");
        }
    }

    check(air.tx_emitted >= 1200u, "stress executed 1,200+ TX hop slots");
    check(air.dropped > 50u && air.crc_corrupted > 20u,
          "stress injected substantial packet loss and CRC corruption");
    check(fc_akp_received == kMsgCount && host_akp_received == kMsgCount,
          "stress completed all 3 multi-chunk AKP round-trips cleanly");
    check(saw_blackout_failsafe, "stress entered Failsafe during 900 ms fade");
    check(saw_resync_state, "stress entered Resyncing during sustained fade");
    check(rx.hop_sync().resync_count() >= 1u,
          "stress re-acquired hop lock after +13 slot clock jump");
    check(recovered_after_jump,
          "stress recovered Connected + Locked after blackout + clock jump");
    check(valid_rc_count >= 600u && failsafe_rc_count >= 1u,
          "stress sustained valid RC and emitted failsafe frames");
    check(link_stats_count >= 50u, "stress delivered link statistics");
    check(!air.saw_overdrive && !tx_plat.saw_power_overdrive &&
              !rx_plat.saw_power_overdrive,
          "stress zero +5 dBm PA overdrive across 1,500 slots");
    check(!tx_plat.saw_illegal_fem_both_high && !rx_plat.saw_illegal_fem_both_high &&
              !tx_plat.saw_illegal_fem_direct_swap &&
              !rx_plat.saw_illegal_fem_direct_swap,
          "stress zero RFX2401C Table 6 violations across 1,500 slots");
    check(tx_hal.fem_violation_count() == 0u && rx_hal.fem_violation_count() == 0u,
          "stress HAL reported zero FEM violations");

    // Mid-run GPIO4 role-switch fault injection on both nodes at end of stress run.
    tx_plat.set_role_gpio4(false);
    ak_lora::TxHostOutput fault_tx_out;
    check(tx.tick(tx_clock.now_ms() + 10u, fault_tx_out) == ak_lora::DrvStatus::RoleFault,
          "stress TX latches RoleFault on GPIO4 low");
    check(tx_hal.role_fault_latched() && !tx_hal.fem_txen_state() &&
              !tx_hal.fem_rxen_state(),
          "stress TX FEM forced 0/0");
    tx_plat.set_role_gpio4(true);
    check(tx.start_bind(0x11112222u, tx_clock.now_ms() + 20u) == ak_lora::DrvStatus::RoleFault,
          "stress TX RoleFault remains permanently latched");

    rx_plat.set_role_gpio4(true);
    ak_lora::RxFcOutput fault_rx_out;
    check(rx.tick(rx_clock.now_ms() + 10u, fault_rx_out) == ak_lora::DrvStatus::RoleFault,
          "stress RX latches RoleFault on GPIO4 high");
    check(rx.hop_sync_state() == ak_lora::HopSyncState::Fault,
          "stress RX HopSyncController latched Fault");
    check(rx_hal.role_fault_latched() && !rx_hal.fem_txen_state() &&
              !rx_hal.fem_rxen_state(),
          "stress RX FEM forced 0/0");
    check(fault_rx_out.has_rc && fault_rx_out.failsafe,
          "stress RX emits failsafe frame on RoleFault");
    assert_failsafe_channels(fault_rx_out.rc_channels,
                             "stress RX RoleFault channels neutral/disarmed");
    rx_plat.set_role_gpio4(false);
    check(rx.force_hop_resync(rx_clock.now_ms() + 20u) == ak_lora::DrvStatus::RoleFault,
          "stress RX refuses hop resync after RoleFault");
}

} // namespace

int main()
{
    test_hop_sync_controller_unit();
    test_cold_acquire_and_clock_drift();
    test_1500_slot_adversarial_stress();
    if (failures == 0)
    {
        std::printf("OK\n");
    }
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
