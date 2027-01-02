// Cross-layer host C++17 test for AkLoraApp (ak_lora_app.h) exercising the
// full boot-to-flight lifecycle against real AA 55 AKP and CRSF golden vectors
// loaded from protocols/vectors/*.json via --vectors <file>:
//   1. Boot role-pin mismatch refusal (TX GPIO4=0, RX GPIO4=1) with FEM 0/0.
//   2. Dynamic bind -> FHSS slot schedule -> golden CRSF RC frames (centre &
//      extremes) -> CRSF LINK_STATISTICS (0x14) back to host.
//   3. All golden AA 55 AKP vectors decoded byte-exact by HostStreamDemux and
//      round-tripped (multi-chunk request/reply) over lossy air channel.
//   4. Blackout failsafe -> clean recovery -> GPIO4 RoleFault shutdown with
//      permanent latch and neutral/disarmed CRSF RC frame emitted to FC UART.

#include "ak_lora_app.h"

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

constexpr size_t kMaxVectors = 64u;
constexpr size_t kMaxVecBytes = 262u;

struct GoldenVector
{
    bool is_crsf = false;
    bool is_reply = false;
    char name[64] = {};
    uint8_t bytes[kMaxVecBytes] = {};
    size_t len = 0u;
};

struct VectorSet
{
    GoldenVector items[kMaxVectors] = {};
    size_t count = 0u;
};

int hex_nibble(char ch)
{
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'a' && ch <= 'f') return 10 + (ch - 'a');
    if (ch >= 'A' && ch <= 'F') return 10 + (ch - 'A');
    return -1;
}

bool decode_hex(const char *hex, uint8_t *out, size_t cap, size_t &out_len)
{
    const size_t slen = std::strlen(hex);
    if ((slen & 1u) != 0u || (slen / 2u) > cap)
    {
        return false;
    }
    out_len = slen / 2u;
    for (size_t i = 0u; i < out_len; ++i)
    {
        const int hi = hex_nibble(hex[i * 2u]);
        const int lo = hex_nibble(hex[i * 2u + 1u]);
        if (hi < 0 || lo < 0)
        {
            return false;
        }
        out[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    return true;
}

// Line format written by test_ak_lora.py from protocols/vectors/*.json:
//   <AKP_REQ|AKP_RSP|CRSF_RC> <name> <raw_hex>
bool load_vectors(const char *path, VectorSet &set)
{
    std::FILE *fp = std::fopen(path, "r");
    if (fp == nullptr)
    {
        return false;
    }
    char line[1024] = {};
    while (std::fgets(line, sizeof(line), fp) != nullptr)
    {
        char kind[32] = {};
        char name[64] = {};
        char hex[600] = {};
        if (std::sscanf(line, "%31s %63s %599s", kind, name, hex) != 3)
        {
            continue;
        }
        if (set.count >= kMaxVectors)
        {
            std::fclose(fp);
            return false;
        }
        GoldenVector &v = set.items[set.count];
        std::strncpy(v.name, name, sizeof(v.name) - 1u);
        if (!decode_hex(hex, v.bytes, sizeof(v.bytes), v.len))
        {
            std::fclose(fp);
            return false;
        }
        if (std::strcmp(kind, "CRSF_RC") == 0)
        {
            v.is_crsf = true;
        }
        else if (std::strcmp(kind, "AKP_RSP") == 0)
        {
            v.is_reply = true;
        }
        ++set.count;
    }
    std::fclose(fp);
    return set.count > 0u;
}

const GoldenVector *find_vector(const VectorSet &set, const char *name)
{
    for (size_t i = 0u; i < set.count; ++i)
    {
        if (std::strcmp(set.items[i].name, name) == 0)
        {
            return &set.items[i];
        }
    }
    return nullptr;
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

struct AppAir
{
    AirPacket last_from_tx = {};
    AirPacket last_from_rx = {};
    int8_t path_loss_db = 48;
    int8_t base_snr_db = 8;
    bool blackout = false;
    bool saw_overdrive = false;
    bool drop_next_akp_data = false;
};

class RingSerial final : public ak_lora::AppSerialOps
{
public:
    static constexpr size_t kCap = 2048u;

    void push_rx(const uint8_t *data, size_t len)
    {
        for (size_t i = 0u; i < len; ++i)
        {
            if (rx_count_ < kCap)
            {
                rx_buf_[(rx_head_ + rx_count_) % kCap] = data[i];
                ++rx_count_;
            }
        }
    }

    size_t read_bytes(uint8_t *out, size_t cap) override
    {
        size_t n = 0u;
        while (n < cap && rx_count_ > 0u)
        {
            out[n++] = rx_buf_[rx_head_];
            rx_head_ = (rx_head_ + 1u) % kCap;
            --rx_count_;
        }
        return n;
    }

    size_t write_bytes(const uint8_t *data, size_t len) override
    {
        for (size_t i = 0u; i < len; ++i)
        {
            if (tx_len_ < kCap)
            {
                tx_buf_[tx_len_++] = data[i];
            }
        }
        return len;
    }

    void clear_tx() { tx_len_ = 0u; }
    const uint8_t *tx_data() const { return tx_buf_; }
    size_t tx_len() const { return tx_len_; }

private:
    uint8_t rx_buf_[kCap] = {};
    size_t rx_head_ = 0u;
    size_t rx_count_ = 0u;
    uint8_t tx_buf_[kCap] = {};
    size_t tx_len_ = 0u;
};

class MockPlatform final : public ak_lora::Esp32S3PlatformOps
{
public:
    MockPlatform(SimClock &clock, AppAir *air, bool is_tx_node, bool gpio4_high)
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
        case ak_lora::kOpSetStandby: mode_ = Mode::Standby; return len == 2u;
        case ak_lora::kOpSetRegulatorMode: return len == 2u;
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
            if (power_reg_ > 23u) saw_overdrive = true;
            return len == 3u;
        case ak_lora::kOpSetBufferBaseAddress:
            tx_base_ = tx[1];
            rx_base_ = tx[2];
            return len == 3u;
        case ak_lora::kOpSetDioIrqParams:
            dio1_mask_ = static_cast<uint16_t>((tx[3] << 8) | tx[4]);
            return len == 9u;
        case ak_lora::kOpWriteBuffer:
            if (len < 2u || static_cast<size_t>(tx[1]) + (len - 2u) > sizeof(fifo_)) return false;
            if (len > 2u) std::memcpy(fifo_ + tx[1], tx + 2u, len - 2u);
            last_tx_len_ = static_cast<uint8_t>(len - 2u);
            return true;
        case ak_lora::kOpReadBuffer:
            if (len < 3u || static_cast<size_t>(tx[1]) + (len - 3u) > sizeof(fifo_)) return false;
            if (len > 3u) std::memcpy(rx + 3u, fifo_ + tx[1], len - 3u);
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
            if ((irq_flags_ & dio1_mask_) == 0u) set_input(ak_lora::kPinRadioDio1, false);
            return len == 3u;
        case ak_lora::kOpGetPacketStatus:
            rx[2] = last_rssi_raw_;
            rx[3] = static_cast<uint8_t>(last_snr_db_ * 4);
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

    bool gpio_config(uint8_t pin, ak_lora::Esp32S3GpioMode,
                     ak_lora::Esp32S3PullMode) override
    {
        return pin < 49u;
    }

    bool gpio_attach_isr(uint8_t pin, ak_lora::Esp32S3IntrEdge edge,
                         ak_lora::Esp32S3IsrHandler handler, void *ctx) override
    {
        if (pin >= 49u || handler == nullptr) return false;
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
        if (pin >= 49u) return;
        const bool prev = gpio_levels_[pin];
        gpio_levels_[pin] = level;
        if (pin == ak_lora::kPinFemTxEnable || pin == ak_lora::kPinFemRxEnable)
        {
            const bool txen = gpio_levels_[ak_lora::kPinFemTxEnable];
            const bool rxen = gpio_levels_[ak_lora::kPinFemRxEnable];
            if (txen && rxen) saw_illegal_fem_both_high = true;
            if ((prev_txen_ && !prev_rxen_ && !txen && rxen) ||
                (!prev_txen_ && prev_rxen_ && txen && !rxen))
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
            irq_flags_ |= ak_lora::kIrqTxDone;
            if ((irq_flags_ & dio1_mask_) != 0u) set_input(ak_lora::kPinRadioDio1, true);
        }
    }

    void deliver_from_air(const AirPacket &pkt, int8_t path_loss_db, int8_t snr_db)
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
        std::memcpy(fifo_ + rx_base_, pkt.bytes, pkt.len);
        rx_payload_len_ = pkt.len;
        rx_start_ptr_ = rx_base_;
        mode_ = Mode::Standby;
        irq_flags_ |= ak_lora::kIrqRxDone;
        if ((irq_flags_ & dio1_mask_) != 0u) set_input(ak_lora::kPinRadioDio1, true);
    }

    void set_role_gpio4(bool high) { set_input(ak_lora::kPinRoleSelect, high); }

    bool saw_overdrive = false;
    bool saw_illegal_fem_both_high = false;
    bool saw_illegal_fem_direct_swap = false;

private:
    enum class Mode : uint8_t { Standby = 0, Tx = 1, Rx = 2 };

    void set_input(uint8_t pin, bool level)
    {
        if (pin >= 49u) return;
        const bool prev = gpio_levels_[pin];
        gpio_levels_[pin] = level;
        const auto handler = isr_handler_[pin];
        if (handler == nullptr) return;
        if ((isr_edge_[pin] == ak_lora::Esp32S3IntrEdge::Rising && !prev && level) ||
            (isr_edge_[pin] == ak_lora::Esp32S3IntrEdge::Falling && prev && !level))
        {
            handler(isr_ctx_[pin]);
        }
    }

    void emit_packet()
    {
        if (air_ == nullptr) return;
        AirPacket pkt = {};
        pkt.valid = true;
        pkt.freq_hz = freq_hz_;
        pkt.pkt_type = packet_type_;
        pkt.tx_power_dbm = static_cast<int8_t>(static_cast<int16_t>(power_reg_) - 18);
        if (pkt.tx_power_dbm > ak_lora::kSx1280MaxDriveDbm) air_->saw_overdrive = true;
        pkt.len = last_tx_len_;
        std::memcpy(pkt.bytes, fifo_ + tx_base_, last_tx_len_);
        if (is_tx_node_) air_->last_from_tx = pkt;
        else air_->last_from_rx = pkt;
    }

    SimClock &clock_;
    AppAir *air_;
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
    int8_t last_snr_db_ = 8;
    uint32_t tx_done_at_us_ = 0u;
};

void step_1ms(SimClock &clock, AppAir &air,
              MockPlatform &tx_plat, ak_lora::AkLoraApp &tx_app,
              MockPlatform &rx_plat, ak_lora::AkLoraApp &rx_app)
{
    clock.advance_ms(1u);
    tx_plat.advance_hardware();
    rx_plat.advance_hardware();

    if (air.last_from_tx.valid)
    {
        AirPacket pkt = air.last_from_tx;
        air.last_from_tx.valid = false;
        ak_lora::FrameView view = {};
        const bool is_akp_data =
            ak_lora::decode_frame(pkt.bytes, pkt.len, view) &&
            view.type == ak_lora::PacketType::AkpTunnel &&
            (view.flags & ak_lora::kFlagTunnelAck) == 0u;
        if (air.blackout)
        {
            // dropped
        }
        else if (air.drop_next_akp_data && is_akp_data)
        {
            air.drop_next_akp_data = false;
        }
        else
        {
            rx_plat.deliver_from_air(pkt, air.path_loss_db, air.base_snr_db);
        }
    }
    if (air.last_from_rx.valid)
    {
        AirPacket pkt = air.last_from_rx;
        air.last_from_rx.valid = false;
        if (!air.blackout)
        {
            tx_plat.deliver_from_air(pkt, air.path_loss_db, air.base_snr_db);
        }
    }

    (void)tx_app.tick(clock.now_ms());
    (void)rx_app.tick(clock.now_ms());
}

bool bytes_contain(const uint8_t *haystack, size_t hlen,
                   const uint8_t *needle, size_t nlen)
{
    if (nlen == 0u || hlen < nlen) return false;
    for (size_t i = 0u; i + nlen <= hlen; ++i)
    {
        if (std::memcmp(haystack + i, needle, nlen) == 0) return true;
    }
    return false;
}

bool find_last_crsf_rc(const uint8_t *buf, size_t len,
                       uint16_t out[ak_lora::kRcChannelCount])
{
    bool found = false;
    for (size_t i = 0u; i + ak_lora::kCrsfRcFrameBytes <= len; ++i)
    {
        const uint8_t *p = buf + i;
        if (p[0] == ak_lora::kCrsfSyncFc &&
            p[1] == ak_lora::kRcPayloadBytes + 2u &&
            p[2] == ak_lora::kCrsfTypeRcChannels &&
            ak_lora::crsf_crc8_dvb_s2(p + 2u, 1u + ak_lora::kRcPayloadBytes) ==
                p[ak_lora::kCrsfRcFrameBytes - 1u])
        {
            ak_lora::unpack_rc_channels(p + 3u, out);
            found = true;
        }
    }
    return found;
}

bool find_crsf_link_stats(const uint8_t *buf, size_t len,
                          ak_lora::LinkStatsPayload &out)
{
    for (size_t i = 0u; i + ak_lora::kCrsfLinkStatsFrameBytes <= len; ++i)
    {
        if (ak_lora::decode_crsf_link_stats_frame(
                buf + i, ak_lora::kCrsfLinkStatsFrameBytes, out))
        {
            return true;
        }
    }
    return false;
}

void test_boot_role_mismatch()
{
    SimClock clock;
    RingSerial serial;
    MockPlatform bad_tx_plat(clock, nullptr, true, /*gpio4_high=*/false);
    ak_lora::AppConfig tx_cfg;
    tx_cfg.compiled_as_rx = false;
    ak_lora::AkLoraApp bad_tx(bad_tx_plat, serial, tx_cfg);
    check(bad_tx.init(clock.now_ms()) == ak_lora::DrvStatus::RoleFault,
          "TX app init faults when GPIO4 low");
    check(bad_tx.state() == ak_lora::AppState::Fault, "TX app state Fault");
    check(!bad_tx.hal().fem_txen_state() && !bad_tx.hal().fem_rxen_state(),
          "TX FEM held 0/0 on boot mismatch");
    check(bad_tx.request_bind(0x12345678u, 10u) == ak_lora::DrvStatus::RoleFault,
          "TX app refuses bind after boot RoleFault");

    MockPlatform bad_rx_plat(clock, nullptr, false, /*gpio4_high=*/true);
    ak_lora::AppConfig rx_cfg;
    rx_cfg.compiled_as_rx = true;
    ak_lora::AkLoraApp bad_rx(bad_rx_plat, serial, rx_cfg);
    check(bad_rx.init(clock.now_ms()) == ak_lora::DrvStatus::RoleFault,
          "RX app init faults when GPIO4 high");
    check(bad_rx.state() == ak_lora::AppState::Fault, "RX app state Fault");
    check(!bad_rx.hal().fem_txen_state() && !bad_rx.hal().fem_rxen_state(),
          "RX FEM held 0/0 on boot mismatch");
    check(bad_rx.tick(10u) == ak_lora::DrvStatus::RoleFault,
          "RX app stays latched Fault on tick");
    uint16_t safe[ak_lora::kRcChannelCount] = {};
    check(find_last_crsf_rc(serial.tx_data(), serial.tx_len(), safe) &&
              safe[0] == ak_lora::kRcMid && safe[2] == ak_lora::kRcMin &&
              safe[5] == ak_lora::kRcMin,
          "RX app emits neutral/disarmed CRSF RC frame on boot RoleFault");
}

void test_all_golden_vectors_demux_parity(const VectorSet &set)
{
    ak_lora::HostStreamDemux demux;
    ak_lora::HostStreamDemux::ParsedFrame parsed;
    uint32_t t = 0u;
    size_t akp_seen = 0u;
    size_t rc_seen = 0u;

    for (size_t i = 0u; i < set.count; ++i)
    {
        const GoldenVector &v = set.items[i];
        bool matched = false;
        for (size_t b = 0u; b < v.len; ++b)
        {
            const auto ev = demux.push_byte(v.bytes[b], t++, parsed);
            if (v.is_crsf && ev == ak_lora::HostStreamDemux::Event::RcChannels)
            {
                uint16_t expected[ak_lora::kRcChannelCount] = {};
                ak_lora::unpack_rc_channels(v.bytes + 3u, expected);
                matched = std::memcmp(parsed.rc_channels, expected, sizeof(expected)) == 0;
                ++rc_seen;
            }
            else if (!v.is_crsf && ev == ak_lora::HostStreamDemux::Event::AkpFrame)
            {
                matched = parsed.akp_len == v.len &&
                          std::memcmp(parsed.akp_frame, v.bytes, v.len) == 0;
                ++akp_seen;
            }
        }
        check(matched, v.is_crsf ? "golden CRSF RC vector parsed byte-exact"
                                 : "golden AKP vector parsed byte-exact");
    }
    check(rc_seen >= 2u, "at least 2 golden CRSF RC vectors validated");
    check(akp_seen >= 20u, "all golden AKP vectors validated");
    check(demux.akp_crc_errors() == 0u && demux.crsf_crc_errors() == 0u,
          "zero CRC errors across golden vectors");
}

void test_full_app_lifecycle_with_golden_vectors(const VectorSet &set)
{
    const GoldenVector *rc_centre = find_vector(set, "rc_channels_centre");
    const GoldenVector *rc_extremes = find_vector(set, "rc_channels_extremes");
    const GoldenVector *log_req = find_vector(set, "captured_log_get");
    const GoldenVector *log_rsp = find_vector(set, "captured_log_get_reply");
    const GoldenVector *hello_req = find_vector(set, "captured_hello");
    const GoldenVector *hello_rsp = find_vector(set, "captured_hello_reply");
    check(rc_centre && rc_extremes && log_req && log_rsp && hello_req && hello_rsp,
          "required golden vectors present");
    if (!(rc_centre && rc_extremes && log_req && log_rsp && hello_req && hello_rsp))
    {
        return;
    }

    SimClock clock;
    AppAir air;
    RingSerial host_serial;
    RingSerial fc_serial;
    MockPlatform tx_plat(clock, &air, true, /*gpio4_high=*/true);
    MockPlatform rx_plat(clock, &air, false, /*gpio4_high=*/false);

    ak_lora::AppConfig tx_cfg;
    tx_cfg.compiled_as_rx = false;
    tx_cfg.link_id = 0u;
    tx_cfg.bind_link_id = 0xA3002027u;
    tx_cfg.tx_drive_dbm = 15; // Must clamp to +5 dBm.
    tx_cfg.telemetry_interval_slots = 3u;
    tx_cfg.akp_chunk_bytes = 36u; // Forces multi-chunk on 99-byte log_get_reply.

    ak_lora::AppConfig rx_cfg;
    rx_cfg.compiled_as_rx = true;
    rx_cfg.link_id = 0u;
    rx_cfg.tx_drive_dbm = 15;
    rx_cfg.telemetry_interval_slots = 3u;
    rx_cfg.akp_chunk_bytes = 36u;

    ak_lora::AkLoraApp tx_app(tx_plat, host_serial, tx_cfg);
    ak_lora::AkLoraApp rx_app(rx_plat, fc_serial, rx_cfg);

    check(tx_app.init(clock.now_ms()) == ak_lora::DrvStatus::Ok, "TX app init ok");
    check(rx_app.init(clock.now_ms()) == ak_lora::DrvStatus::Ok, "RX app init ok");
    check(tx_app.state() == ak_lora::AppState::Binding, "TX starts Binding");
    check(rx_app.state() == ak_lora::AppState::Binding, "RX starts Binding");
    check(tx_app.status().applied_tx_drive_dbm == 5 &&
              rx_app.status().applied_tx_drive_dbm == 5,
          "app clamps TX/RX drive to +5 dBm");

    // 1. Dynamic bind handshake.
    for (int ms = 0; ms < 120 && tx_app.state() == ak_lora::AppState::Binding; ++ms)
    {
        step_1ms(clock, air, tx_plat, tx_app, rx_plat, rx_app);
    }
    check(tx_app.state() != ak_lora::AppState::Binding &&
              rx_app.state() != ak_lora::AppState::Binding,
          "dynamic bind completed via AkLoraApp");

    // 2. Feed golden CRSF RC vectors & confirm exact delivery + LinkStats.
    host_serial.push_rx(rc_centre->bytes, rc_centre->len);
    for (int ms = 0; ms < 80; ++ms)
    {
        if (ms == 40) host_serial.push_rx(rc_extremes->bytes, rc_extremes->len);
        step_1ms(clock, air, tx_plat, tx_app, rx_plat, rx_app);
    }
    check(tx_app.state() == ak_lora::AppState::Connected &&
              rx_app.state() == ak_lora::AppState::Connected,
          "TX and RX apps reached Connected");
    uint16_t rx_ch[ak_lora::kRcChannelCount] = {};
    uint16_t exp_ch[ak_lora::kRcChannelCount] = {};
    ak_lora::unpack_rc_channels(rc_extremes->bytes + 3u, exp_ch);
    check(find_last_crsf_rc(fc_serial.tx_data(), fc_serial.tx_len(), rx_ch) &&
              std::memcmp(rx_ch, exp_ch, sizeof(exp_ch)) == 0,
          "golden rc_channels_extremes forwarded intact to FC UART");
    ak_lora::LinkStatsPayload stats = {};
    check(find_crsf_link_stats(host_serial.tx_data(), host_serial.tx_len(), stats) &&
              stats.tx_drive_dbm == 5,
          "CRSF LINK_STATISTICS returned to host with +5 dBm drive");

    // 3. Round-trip golden captured_hello + captured_log_get (99-byte reply,
    //    multi-chunk ARQ with 1 injected uplink drop).
    host_serial.clear_tx();
    fc_serial.clear_tx();
    air.drop_next_akp_data = true;
    const uint8_t banner[] = "AK-BOOT role=tx\n";
    host_serial.push_rx(banner, sizeof(banner) - 1u);
    host_serial.push_rx(hello_req->bytes, hello_req->len);

    bool replied_hello = false;
    bool sent_log_req = false;
    bool replied_log = false;
    for (int ms = 0; ms < 500 && !(replied_hello && replied_log); ++ms)
    {
        if (ms % 20 == 0) host_serial.push_rx(rc_centre->bytes, rc_centre->len);
        step_1ms(clock, air, tx_plat, tx_app, rx_plat, rx_app);
        if (!replied_hello && bytes_contain(fc_serial.tx_data(), fc_serial.tx_len(),
                                            hello_req->bytes, hello_req->len))
        {
            fc_serial.push_rx(hello_rsp->bytes, hello_rsp->len);
            replied_hello = true;
        }
        if (replied_hello && !sent_log_req &&
            bytes_contain(host_serial.tx_data(), host_serial.tx_len(),
                          hello_rsp->bytes, hello_rsp->len))
        {
            host_serial.push_rx(log_req->bytes, log_req->len);
            sent_log_req = true;
        }
        if (sent_log_req && !replied_log &&
            bytes_contain(fc_serial.tx_data(), fc_serial.tx_len(),
                          log_req->bytes, log_req->len))
        {
            fc_serial.push_rx(log_rsp->bytes, log_rsp->len);
            replied_log = true;
        }
    }
    check(replied_hello && sent_log_req && replied_log,
          "golden hello & log_get requests reached FC UART");
    for (int ms = 0; ms < 250 && !bytes_contain(host_serial.tx_data(), host_serial.tx_len(),
                                                log_rsp->bytes, log_rsp->len); ++ms)
    {
        if (ms % 20 == 0) host_serial.push_rx(rc_centre->bytes, rc_centre->len);
        step_1ms(clock, air, tx_plat, tx_app, rx_plat, rx_app);
    }
    check(bytes_contain(host_serial.tx_data(), host_serial.tx_len(),
                        log_rsp->bytes, log_rsp->len),
          "99-byte golden captured_log_get_reply delivered byte-exact to host");

    // 4. Blackout failsafe -> clean recovery.
    air.blackout = true;
    for (int ms = 0; ms < 550; ++ms)
    {
        if (ms % 20 == 0) host_serial.push_rx(rc_centre->bytes, rc_centre->len);
        step_1ms(clock, air, tx_plat, tx_app, rx_plat, rx_app);
    }
    check(rx_app.state() == ak_lora::AppState::Failsafe && rx_app.status().failsafe,
          "RX app entered Failsafe during blackout");
    air.blackout = false;
    for (int ms = 0; ms < 80; ++ms)
    {
        if (ms % 20 == 0) host_serial.push_rx(rc_centre->bytes, rc_centre->len);
        step_1ms(clock, air, tx_plat, tx_app, rx_plat, rx_app);
    }
    check(rx_app.state() == ak_lora::AppState::Connected && !rx_app.status().failsafe,
          "RX app recovered cleanly to Connected");

    // 5. Runtime GPIO4 role-switch fault shuts down both nodes permanently.
    fc_serial.clear_tx();
    tx_plat.set_role_gpio4(false);
    check(tx_app.tick(clock.now_ms() + 1u) == ak_lora::DrvStatus::RoleFault,
          "TX app detects runtime GPIO4 mismatch");
    check(tx_app.state() == ak_lora::AppState::Fault &&
              !tx_app.hal().fem_txen_state() && !tx_app.hal().fem_rxen_state(),
          "TX app latches Fault with FEM 0/0");
    tx_plat.set_role_gpio4(true);
    check(tx_app.tick(clock.now_ms() + 2u) == ak_lora::DrvStatus::RoleFault,
          "TX app Fault stays latched after GPIO4 restored");

    rx_plat.set_role_gpio4(true);
    check(rx_app.tick(clock.now_ms() + 1u) == ak_lora::DrvStatus::RoleFault,
          "RX app detects runtime GPIO4 mismatch");
    check(rx_app.state() == ak_lora::AppState::Fault &&
              !rx_app.hal().fem_txen_state() && !rx_app.hal().fem_rxen_state(),
          "RX app latches Fault with FEM 0/0");
    check(find_last_crsf_rc(fc_serial.tx_data(), fc_serial.tx_len(), rx_ch) &&
              rx_ch[0] == ak_lora::kRcMid && rx_ch[2] == ak_lora::kRcMin &&
              rx_ch[5] == ak_lora::kRcMin,
          "RX app emits neutral/disarmed CRSF RC frame on runtime RoleFault");
    rx_plat.set_role_gpio4(false);
    check(rx_app.request_hop_resync(clock.now_ms() + 2u) == ak_lora::DrvStatus::RoleFault,
          "RX app refuses hop resync after RoleFault");

    check(!air.saw_overdrive && !tx_plat.saw_overdrive && !rx_plat.saw_overdrive,
          "zero +5 dBm PA overdrive across app lifecycle");
    check(!tx_plat.saw_illegal_fem_both_high && !rx_plat.saw_illegal_fem_both_high &&
              !tx_plat.saw_illegal_fem_direct_swap && !rx_plat.saw_illegal_fem_direct_swap,
          "zero RFX2401C Table 6 violations across app lifecycle");
    check(tx_app.status().fem_violations == 0u && rx_app.status().fem_violations == 0u,
          "app status reports zero FEM violations");
}

} // namespace

int main(int argc, char **argv)
{
    const char *vec_path = nullptr;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--vectors") == 0 && i + 1 < argc)
        {
            vec_path = argv[++i];
        }
        else
        {
            std::fprintf(stderr, "usage: %s --vectors <path>\n", argv[0]);
            return EXIT_FAILURE;
        }
    }
    if (vec_path == nullptr)
    {
        std::fprintf(stderr, "missing --vectors <path>\n");
        return EXIT_FAILURE;
    }

    VectorSet set;
    if (!load_vectors(vec_path, set))
    {
        std::fprintf(stderr, "failed to load vectors from %s\n", vec_path);
        return EXIT_FAILURE;
    }

    test_boot_role_mismatch();
    test_all_golden_vectors_demux_parity(set);
    test_full_app_lifecycle_with_golden_vectors(set);

    if (failures == 0)
    {
        std::printf("OK\n");
    }
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
