#pragma once

#include "ak_sx1280_drv.h"

#include <atomic>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(ESP_PLATFORM) && !defined(AK_LORA_NO_ESP_IDF)
#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_attr.h>
#include <esp_timer.h>
#endif

// Zero-allocation ESP32-S3 HAL binding layer for AK-Link 2.4 on the AerialKit
// 2.4GHz LoRa Transceiver (Rev A3: ESP32-S3-MINI-1U-N8 + SX1280 + RFX2401C).
//
// Status: host-tested against a mock ESP32-S3 platform. Production RF runs the
// ExpressLRS 4.1.0 dual-role release (9b48f01f); this binding has not yet been
// compiled with ESP-IDF or flashed onto physical hardware.

namespace ak_lora
{

// Semtech SX1280 datasheet maximum SPI clock frequency (DS.SX1280-1.W.APP).
constexpr uint32_t kSx1280MinSpiClockHz = 100000u;
constexpr uint32_t kSx1280DefaultSpiClockHz = 8000000u;
constexpr uint32_t kSx1280MaxSpiClockHz = 18000000u;
constexpr uint8_t kEsp32S3Spi2HostId = 1u; // SPI2_HOST / FSPI on ESP32-S3
constexpr uint8_t kEsp32S3SpiMode0 = 0u;

struct Esp32S3PinContract
{
    uint8_t boot_button;
    uint8_t role_select;
    uint8_t fem_tx_enable;
    uint8_t fem_rx_enable;
    uint8_t radio_dio1;
    uint8_t radio_busy;
    uint8_t radio_nss;
    uint8_t radio_mosi;
    uint8_t radio_sck;
    uint8_t radio_miso;
    uint8_t radio_reset;
    uint8_t usb_dn;
    uint8_t usb_dp;
    uint8_t led_data;
    uint8_t i2c_sda;
    uint8_t uart_tx;
    uint8_t uart_rx;
    uint8_t i2c_scl;
};

constexpr Esp32S3PinContract kRevA3Esp32S3Pins = {
    kPinBootButton,
    kPinRoleSelect,
    kPinFemTxEnable,
    kPinFemRxEnable,
    kPinRadioDio1,
    kPinRadioBusy,
    kPinRadioNss,
    kPinRadioMosi,
    kPinRadioSck,
    kPinRadioMiso,
    kPinRadioReset,
    kPinUsbDn,
    kPinUsbDp,
    kPinLedData,
    kPinI2cSda,
    kPinUartTx,
    kPinUartRx,
    kPinI2cScl,
};

constexpr bool is_valid_esp32s3_mini_gpio(uint8_t pin)
{
    // ESP32-S3-MINI-1U-N8 exposes GPIO0..21 and GPIO33..48 (22..32 reserved/flash).
    return pin <= 48u && !(pin >= 22u && pin <= 32u);
}

constexpr bool rev_a3_pins_are_unique(const Esp32S3PinContract &p)
{
    const uint8_t list[18] = {
        p.boot_button, p.role_select, p.fem_tx_enable, p.fem_rx_enable,
        p.radio_dio1,  p.radio_busy,  p.radio_nss,     p.radio_mosi,
        p.radio_sck,   p.radio_miso,  p.radio_reset,   p.usb_dn,
        p.usb_dp,      p.led_data,    p.i2c_sda,       p.uart_tx,
        p.uart_rx,     p.i2c_scl,
    };
    for (size_t i = 0u; i < 18u; ++i)
    {
        if (!is_valid_esp32s3_mini_gpio(list[i]))
        {
            return false;
        }
        for (size_t j = i + 1u; j < 18u; ++j)
        {
            if (list[i] == list[j])
            {
                return false;
            }
        }
    }
    return true;
}

// Compile-time pin-contract checks matching ak_lora_rev_a3.h and
// hardware/overlays/elrs-usb-tx/rev-a3/data/esp32-pin-map.csv.
static_assert(kPinBootButton == 0u, "Rev A3 BOOT/BIND must be GPIO0");
static_assert(kPinRoleSelect == 4u, "Rev A3 ROLE_SEL must be GPIO4");
static_assert(kPinFemTxEnable == 6u, "Rev A3 PA_TXEN must be GPIO6");
static_assert(kPinFemRxEnable == 7u, "Rev A3 PA_RXEN must be GPIO7");
static_assert(kPinRadioDio1 == 8u, "Rev A3 RADIO_DIO1 must be GPIO8");
static_assert(kPinRadioBusy == 9u, "Rev A3 RADIO_BUSY must be GPIO9");
static_assert(kPinRadioNss == 10u, "Rev A3 RADIO_NSS must be GPIO10");
static_assert(kPinRadioMosi == 11u, "Rev A3 RADIO_MOSI must be GPIO11");
static_assert(kPinRadioSck == 12u, "Rev A3 RADIO_SCK must be GPIO12");
static_assert(kPinRadioMiso == 13u, "Rev A3 RADIO_MISO must be GPIO13");
static_assert(kPinRadioReset == 14u, "Rev A3 RADIO_NRESET must be GPIO14");
static_assert(kPinUsbDn == 19u, "Rev A3 USB_MCU_DN must be GPIO19");
static_assert(kPinUsbDp == 20u, "Rev A3 USB_MCU_DP must be GPIO20");
static_assert(kPinLedData == 21u, "Rev A3 LED_DATA must be GPIO21");
static_assert(kPinI2cSda == 34u, "Rev A3 I2C_SDA must be GPIO34");
static_assert(kPinUartTx == 43u, "Rev A3 U0TXD must be GPIO43");
static_assert(kPinUartRx == 44u, "Rev A3 U0RXD must be GPIO44");
static_assert(kPinI2cScl == 48u, "Rev A3 I2C_SCL must be GPIO48");
static_assert(rev_a3_pins_are_unique(kRevA3Esp32S3Pins),
              "Rev A3 GPIO assignments must be unique valid ESP32-S3-MINI-1U pins");

// Compile-time safety checks for RFX2401C Table 6, +5 dBm PA drive limit,
// GPIO4 role-switch polarity, SPI clock ceiling, and WS2812 brightness cap.
static_assert(kSx1280MinDriveDbm == -18, "SX1280 minimum drive must be -18 dBm");
static_assert(kSx1280MaxDriveDbm == 5, "RFX2401C max SX1280 drive must be +5 dBm");
static_assert(kDefaultDriveDbm == kSx1280MinDriveDbm, "Default drive must start at minimum");
static_assert(clamp_sx1280_drive_dbm(-40) == -18, "Low drive clamp failed");
static_assert(clamp_sx1280_drive_dbm(5) == 5, "+5 dBm drive limit must be allowed");
static_assert(clamp_sx1280_drive_dbm(6) == 5, "+6 dBm must clamp to +5 dBm");
static_assert(clamp_sx1280_drive_dbm(20) == 5, "+20 dBm must clamp to +5 dBm");
static_assert(dbm_to_sx1280_power_reg(127) == 23u, "Power register must cap at 23");
static_assert(fem_pins_for_mode(FemMode::Shutdown).txen == false &&
                  fem_pins_for_mode(FemMode::Shutdown).rxen == false,
              "RFX2401C Shutdown must be TXEN=0 RXEN=0");
static_assert(fem_pins_for_mode(FemMode::Transmit).txen == true &&
                  fem_pins_for_mode(FemMode::Transmit).rxen == false,
              "RFX2401C Transmit must be TXEN=1 RXEN=0");
static_assert(fem_pins_for_mode(FemMode::Receive).txen == false &&
                  fem_pins_for_mode(FemMode::Receive).rxen == true,
              "RFX2401C Receive must be TXEN=0 RXEN=1");
static_assert(role_switch_matches(true, false), "GPIO4 high must match TX role");
static_assert(role_switch_matches(false, true), "GPIO4 low must match RX role");
static_assert(!role_switch_matches(false, false), "GPIO4 low must fault TX role");
static_assert(!role_switch_matches(true, true), "GPIO4 high must fault RX role");
static_assert(kSx1280DefaultSpiClockHz >= kSx1280MinSpiClockHz &&
                  kSx1280DefaultSpiClockHz <= kSx1280MaxSpiClockHz,
              "Default SPI clock out of SX1280 range");
static_assert(kLedBrightnessCap == 26u, "Rev A3 WS2812 brightness cap must remain 26/255");

enum class Esp32S3GpioMode : uint8_t
{
    Input = 0,
    Output = 1,
};

enum class Esp32S3PullMode : uint8_t
{
    None = 0,
    Up = 1,
    Down = 2,
};

enum class Esp32S3IntrEdge : uint8_t
{
    Disabled = 0,
    Rising = 1,
    Falling = 2,
};

using Esp32S3IsrHandler = void (*)(void *);

struct Esp32S3BusConfig
{
    bool compiled_as_rx = false;
    uint8_t spi_host = kEsp32S3Spi2HostId;
    uint32_t spi_clock_hz = kSx1280DefaultSpiClockHz;
    uint8_t spi_mode = kEsp32S3SpiMode0;
    uint8_t sck_pin = kPinRadioSck;
    uint8_t mosi_pin = kPinRadioMosi;
    uint8_t miso_pin = kPinRadioMiso;
    uint8_t nss_pin = kPinRadioNss;
    uint8_t reset_pin = kPinRadioReset;
    uint8_t busy_pin = kPinRadioBusy;
    uint8_t dio1_pin = kPinRadioDio1;
    uint8_t fem_txen_pin = kPinFemTxEnable;
    uint8_t fem_rxen_pin = kPinFemRxEnable;
    uint8_t role_pin = kPinRoleSelect;
};

constexpr bool matches_rev_a3_bus_pins(const Esp32S3BusConfig &cfg)
{
    return cfg.sck_pin == kPinRadioSck &&
           cfg.mosi_pin == kPinRadioMosi &&
           cfg.miso_pin == kPinRadioMiso &&
           cfg.nss_pin == kPinRadioNss &&
           cfg.reset_pin == kPinRadioReset &&
           cfg.busy_pin == kPinRadioBusy &&
           cfg.dio1_pin == kPinRadioDio1 &&
           cfg.fem_txen_pin == kPinFemTxEnable &&
           cfg.fem_rxen_pin == kPinFemRxEnable &&
           cfg.role_pin == kPinRoleSelect;
}

constexpr uint32_t clamp_spi_clock_hz(uint32_t requested_hz)
{
    return requested_hz < kSx1280MinSpiClockHz   ? kSx1280MinSpiClockHz
           : requested_hz > kSx1280MaxSpiClockHz ? kSx1280MaxSpiClockHz
                                                 : requested_hz;
}

// Low-level ESP32-S3 peripheral seam. Implemented by EspIdfPlatformOps under
// ESP-IDF and by a deterministic mock platform in host C++17 tests.
class Esp32S3PlatformOps
{
public:
    virtual ~Esp32S3PlatformOps() = default;
    virtual bool spi_bus_init(uint8_t host, uint8_t sck, uint8_t mosi,
                              uint8_t miso, uint8_t nss, uint32_t clock_hz,
                              uint8_t mode) = 0;
    virtual bool spi_bus_transfer(uint8_t host, uint8_t nss, const uint8_t *tx,
                                  uint8_t *rx, size_t len) = 0;
    virtual bool gpio_config(uint8_t pin, Esp32S3GpioMode mode,
                             Esp32S3PullMode pull) = 0;
    virtual bool gpio_attach_isr(uint8_t pin, Esp32S3IntrEdge edge,
                                 Esp32S3IsrHandler handler, void *ctx) = 0;
    virtual bool gpio_read(uint8_t pin) const = 0;
    virtual void gpio_write(uint8_t pin, bool level) = 0;
    virtual uint32_t timer_now_us() const = 0;
    virtual uint32_t timer_now_ms() const = 0;
};

// Zero-allocation ESP32-S3 adapter implementing ak_lora::Sx1280Hal with:
//   - strict Rev A3 pin-contract verification during init(),
//   - glitch-free RFX2401C Shutdown (0/0) defaults and break-before-make edges,
//   - defense-in-depth +5 dBm SX1280 SetTxParams register clamp enforcement,
//   - latched GPIO4 role-switch mismatch shutdown (never cleared in software),
//   - lock-free BUSY falling-edge and DIO1 rising-edge ISR routing.
class Esp32S3Sx1280Hal final : public Sx1280Hal
{
public:
    Esp32S3Sx1280Hal(Esp32S3PlatformOps &platform,
                     const Esp32S3BusConfig &cfg = {})
        : platform_(platform), cfg_(cfg)
    {
        cfg_.spi_clock_hz = clamp_spi_clock_hz(cfg_.spi_clock_hz);
    }

    bool init()
    {
        initialized_ = false;
        if (!matches_rev_a3_bus_pins(cfg_) ||
            cfg_.spi_mode != kEsp32S3SpiMode0)
        {
            force_shutdown_pins();
            return false;
        }

        // Preload shutdown (0/0) and reset-inactive (high) before enabling outputs.
        platform_.gpio_write(cfg_.fem_txen_pin, false);
        platform_.gpio_write(cfg_.fem_rxen_pin, false);
        fem_txen_ = false;
        fem_rxen_ = false;
        platform_.gpio_write(cfg_.reset_pin, true);

        const bool gpio_ok =
            platform_.gpio_config(cfg_.fem_txen_pin, Esp32S3GpioMode::Output,
                                  Esp32S3PullMode::Down) &&
            platform_.gpio_config(cfg_.fem_rxen_pin, Esp32S3GpioMode::Output,
                                  Esp32S3PullMode::Down) &&
            platform_.gpio_config(cfg_.reset_pin, Esp32S3GpioMode::Output,
                                  Esp32S3PullMode::None) &&
            platform_.gpio_config(cfg_.busy_pin, Esp32S3GpioMode::Input,
                                  Esp32S3PullMode::None) &&
            platform_.gpio_config(cfg_.dio1_pin, Esp32S3GpioMode::Input,
                                  Esp32S3PullMode::None) &&
            // Rev A3 R26 (10 kOhm) pulls GPIO4 high; SW2 grounds it for RX.
            platform_.gpio_config(cfg_.role_pin, Esp32S3GpioMode::Input,
                                  Esp32S3PullMode::Up);
        if (!gpio_ok)
        {
            force_shutdown_pins();
            return false;
        }

        // Re-assert shutdown after pin direction changes.
        force_shutdown_pins();

        const bool isr_ok =
            platform_.gpio_attach_isr(cfg_.busy_pin, Esp32S3IntrEdge::Falling,
                                      &Esp32S3Sx1280Hal::busy_isr_trampoline,
                                      this) &&
            platform_.gpio_attach_isr(cfg_.dio1_pin, Esp32S3IntrEdge::Rising,
                                      &Esp32S3Sx1280Hal::dio1_isr_trampoline,
                                      this);
        if (!isr_ok)
        {
            force_shutdown_pins();
            return false;
        }

        if (!platform_.spi_bus_init(cfg_.spi_host, cfg_.sck_pin, cfg_.mosi_pin,
                                    cfg_.miso_pin, cfg_.nss_pin,
                                    cfg_.spi_clock_hz, cfg_.spi_mode))
        {
            force_shutdown_pins();
            return false;
        }

        initialized_ = true;
        // Sample GPIO4 immediately; a mismatch latches RoleFault permanently.
        if (!check_role_pin_and_latch())
        {
            return false;
        }
        return true;
    }

    bool spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len) override
    {
        if (!initialized_ || tx == nullptr || rx == nullptr ||
            len == 0u || len > kMaxSpiFrameBytes)
        {
            ++spi_error_count_;
            return false;
        }
        if (!check_role_pin_and_latch())
        {
            ++spi_error_count_;
            return false;
        }

        const uint8_t op = tx[0];
        // Defense-in-depth RFX2401C PA drive clamp: register <= 23 (+5 dBm).
        if (op == kOpSetTxParams)
        {
            constexpr uint8_t kMaxPowerReg =
                dbm_to_sx1280_power_reg(kSx1280MaxDriveDbm);
            if (len < 3u || tx[1] > kMaxPowerReg)
            {
                ++pa_clamp_reject_count_;
                force_shutdown_pins();
                return false;
            }
        }
        // Refuse SetTx unless FEM pins are safely configured for Transmit (1/0).
        if (op == kOpSetTx && !(fem_txen_ && !fem_rxen_))
        {
            ++fem_violation_count_;
            force_shutdown_pins();
            return false;
        }
        // Refuse SetRx unless FEM pins are safely configured for Receive (0/1).
        if (op == kOpSetRx && !(!fem_txen_ && fem_rxen_))
        {
            ++fem_violation_count_;
            force_shutdown_pins();
            return false;
        }

        const uint32_t dio1_seq_before =
            dio1_isr_count_.load(std::memory_order_acquire);
        const bool ok = platform_.spi_bus_transfer(
            cfg_.spi_host, cfg_.nss_pin, tx, rx, len);
        ++spi_xfer_count_;
        if (!ok)
        {
            ++spi_error_count_;
            force_shutdown_pins();
            return false;
        }

        if (op == kOpClearIrqStatus && len >= 3u &&
            (tx[1] != 0u || tx[2] != 0u))
        {
            if (dio1_isr_count_.load(std::memory_order_acquire) == dio1_seq_before &&
                !platform_.gpio_read(cfg_.dio1_pin))
            {
                dio1_pending_.store(false, std::memory_order_release);
            }
        }
        return true;
    }

    bool read_busy() const override
    {
        return platform_.gpio_read(cfg_.busy_pin);
    }

    bool read_dio1() const override
    {
        return dio1_pending_.load(std::memory_order_acquire) ||
               platform_.gpio_read(cfg_.dio1_pin);
    }

    bool read_role_gpio4() const override
    {
        const bool high = platform_.gpio_read(cfg_.role_pin);
        if (!role_switch_matches(high, cfg_.compiled_as_rx))
        {
            role_fault_latched_.store(true, std::memory_order_release);
            platform_.gpio_write(cfg_.fem_txen_pin, false);
            platform_.gpio_write(cfg_.fem_rxen_pin, false);
            fem_txen_ = false;
            fem_rxen_ = false;
        }
        return high;
    }

    void write_fem_pins(bool txen, bool rxen) override
    {
        if (!check_role_pin_and_latch())
        {
            return;
        }
        // Skyworks RFX2401C forbids asserting TXEN and RXEN simultaneously.
        if (txen && rxen)
        {
            ++fem_violation_count_;
            force_shutdown_pins();
            return;
        }
        if (txen == fem_txen_ && rxen == fem_rxen_)
        {
            return;
        }
        // Break-before-make: pass through Shutdown (0/0) between TX and RX.
        if ((fem_txen_ || fem_rxen_) && (txen || rxen))
        {
            force_shutdown_pins();
        }
        if (txen)
        {
            platform_.gpio_write(cfg_.fem_rxen_pin, false);
            platform_.gpio_write(cfg_.fem_txen_pin, true);
        }
        else if (rxen)
        {
            platform_.gpio_write(cfg_.fem_txen_pin, false);
            platform_.gpio_write(cfg_.fem_rxen_pin, true);
        }
        else
        {
            platform_.gpio_write(cfg_.fem_txen_pin, false);
            platform_.gpio_write(cfg_.fem_rxen_pin, false);
        }
        fem_txen_ = txen;
        fem_rxen_ = rxen;
        ++fem_write_count_;
    }

    void write_reset(bool high) override
    {
        if (!high)
        {
            force_shutdown_pins();
        }
        platform_.gpio_write(cfg_.reset_pin, high);
    }

    uint32_t now_us() const override { return platform_.timer_now_us(); }
    uint32_t now_ms() const override { return platform_.timer_now_ms(); }

    void clear_dio1_pending()
    {
        dio1_pending_.store(false, std::memory_order_release);
    }

    bool consume_busy_fall_pending()
    {
        return busy_fall_pending_.exchange(false, std::memory_order_acq_rel);
    }

    bool is_initialized() const { return initialized_; }
    bool role_fault_latched() const
    {
        return role_fault_latched_.load(std::memory_order_acquire);
    }
    bool dio1_pending() const
    {
        return dio1_pending_.load(std::memory_order_acquire);
    }
    uint32_t dio1_isr_count() const
    {
        return dio1_isr_count_.load(std::memory_order_acquire);
    }
    uint32_t busy_fall_isr_count() const
    {
        return busy_fall_isr_count_.load(std::memory_order_acquire);
    }
    uint32_t spi_xfer_count() const { return spi_xfer_count_; }
    uint32_t spi_error_count() const { return spi_error_count_; }
    uint32_t fem_write_count() const { return fem_write_count_; }
    uint32_t fem_violation_count() const { return fem_violation_count_; }
    uint32_t pa_clamp_reject_count() const { return pa_clamp_reject_count_; }
    bool fem_txen_state() const { return fem_txen_; }
    bool fem_rxen_state() const { return fem_rxen_; }
    const Esp32S3BusConfig &config() const { return cfg_; }

private:
    static void busy_isr_trampoline(void *ctx)
    {
        if (ctx != nullptr)
        {
            static_cast<Esp32S3Sx1280Hal *>(ctx)->on_busy_fall_isr();
        }
    }

    static void dio1_isr_trampoline(void *ctx)
    {
        if (ctx != nullptr)
        {
            static_cast<Esp32S3Sx1280Hal *>(ctx)->on_dio1_rise_isr();
        }
    }

    void on_busy_fall_isr()
    {
        busy_fall_pending_.store(true, std::memory_order_release);
        busy_fall_isr_count_.fetch_add(1u, std::memory_order_relaxed);
    }

    void on_dio1_rise_isr()
    {
        dio1_pending_.store(true, std::memory_order_release);
        dio1_isr_count_.fetch_add(1u, std::memory_order_relaxed);
    }

    bool check_role_pin_and_latch() const
    {
        if (role_fault_latched_.load(std::memory_order_acquire))
        {
            force_shutdown_pins();
            return false;
        }
        const bool high = platform_.gpio_read(cfg_.role_pin);
        if (!role_switch_matches(high, cfg_.compiled_as_rx))
        {
            role_fault_latched_.store(true, std::memory_order_release);
            force_shutdown_pins();
            return false;
        }
        return true;
    }

    void force_shutdown_pins() const
    {
        platform_.gpio_write(cfg_.fem_txen_pin, false);
        platform_.gpio_write(cfg_.fem_rxen_pin, false);
        fem_txen_ = false;
        fem_rxen_ = false;
    }

    Esp32S3PlatformOps &platform_;
    Esp32S3BusConfig cfg_;
    bool initialized_ = false;
    mutable std::atomic<bool> role_fault_latched_{false};
    mutable bool fem_txen_ = false;
    mutable bool fem_rxen_ = false;
    std::atomic<bool> dio1_pending_{false};
    std::atomic<bool> busy_fall_pending_{false};
    std::atomic<uint32_t> dio1_isr_count_{0u};
    std::atomic<uint32_t> busy_fall_isr_count_{0u};
    uint32_t spi_xfer_count_ = 0u;
    uint32_t spi_error_count_ = 0u;
    uint32_t fem_write_count_ = 0u;
    uint32_t fem_violation_count_ = 0u;
    uint32_t pa_clamp_reject_count_ = 0u;
};

#if defined(ESP_PLATFORM) && !defined(AK_LORA_NO_ESP_IDF)
// ESP-IDF concrete backend for physical ESP32-S3-MINI-1U hardware.
// Not yet compiled with ESP-IDF or flashed on a Rev A3 board.
class EspIdfPlatformOps final : public Esp32S3PlatformOps
{
public:
    bool spi_bus_init(uint8_t host, uint8_t sck, uint8_t mosi,
                      uint8_t miso, uint8_t nss, uint32_t clock_hz,
                      uint8_t mode) override
    {
        const spi_host_device_t spi_host = static_cast<spi_host_device_t>(host);
        spi_bus_config_t bus = {};
        bus.mosi_io_num = static_cast<int>(mosi);
        bus.miso_io_num = static_cast<int>(miso);
        bus.sclk_io_num = static_cast<int>(sck);
        bus.quadwp_io_num = -1;
        bus.quadhd_io_num = -1;
        bus.max_transfer_sz = static_cast<int>(kMaxSpiFrameBytes);
        const esp_err_t bus_err =
            spi_bus_initialize(spi_host, &bus, SPI_DMA_DISABLED);
        if (bus_err != ESP_OK && bus_err != ESP_ERR_INVALID_STATE)
        {
            return false;
        }
        spi_device_interface_config_t dev = {};
        dev.clock_speed_hz = static_cast<int>(clamp_spi_clock_hz(clock_hz));
        dev.mode = mode;
        dev.spics_io_num = static_cast<int>(nss);
        dev.queue_size = 1;
        return spi_bus_add_device(spi_host, &dev, &spi_dev_) == ESP_OK;
    }

    bool spi_bus_transfer(uint8_t host, uint8_t nss, const uint8_t *tx,
                          uint8_t *rx, size_t len) override
    {
        (void)host;
        (void)nss;
        if (spi_dev_ == nullptr || tx == nullptr || rx == nullptr || len == 0u)
        {
            return false;
        }
        spi_transaction_t txn = {};
        txn.length = len * 8u;
        txn.tx_buffer = tx;
        txn.rx_buffer = rx;
        return spi_device_polling_transmit(spi_dev_, &txn) == ESP_OK;
    }

    bool gpio_config(uint8_t pin, Esp32S3GpioMode mode,
                     Esp32S3PullMode pull) override
    {
        gpio_config_t io = {};
        io.pin_bit_mask = 1ULL << pin;
        io.mode = mode == Esp32S3GpioMode::Output ? GPIO_MODE_OUTPUT
                                                  : GPIO_MODE_INPUT;
        io.pull_up_en = pull == Esp32S3PullMode::Up ? GPIO_PULLUP_ENABLE
                                                    : GPIO_PULLUP_DISABLE;
        io.pull_down_en = pull == Esp32S3PullMode::Down ? GPIO_PULLDOWN_ENABLE
                                                        : GPIO_PULLDOWN_DISABLE;
        io.intr_type = GPIO_INTR_DISABLE;
        return ::gpio_config(&io) == ESP_OK;
    }

    bool gpio_attach_isr(uint8_t pin, Esp32S3IntrEdge edge,
                         Esp32S3IsrHandler handler, void *ctx) override
    {
        const esp_err_t svc = gpio_install_isr_service(0);
        if (svc != ESP_OK && svc != ESP_ERR_INVALID_STATE)
        {
            return false;
        }
        const gpio_num_t num = static_cast<gpio_num_t>(pin);
        gpio_int_type_t intr = GPIO_INTR_DISABLE;
        if (edge == Esp32S3IntrEdge::Rising)
        {
            intr = GPIO_INTR_POSEDGE;
        }
        else if (edge == Esp32S3IntrEdge::Falling)
        {
            intr = GPIO_INTR_NEGEDGE;
        }
        if (gpio_set_intr_type(num, intr) != ESP_OK)
        {
            return false;
        }
        return gpio_isr_handler_add(num, handler, ctx) == ESP_OK;
    }

    bool gpio_read(uint8_t pin) const override
    {
        return gpio_get_level(static_cast<gpio_num_t>(pin)) != 0;
    }

    void gpio_write(uint8_t pin, bool level) override
    {
        gpio_set_level(static_cast<gpio_num_t>(pin), level ? 1 : 0);
    }

    uint32_t timer_now_us() const override
    {
        return static_cast<uint32_t>(esp_timer_get_time());
    }

    uint32_t timer_now_ms() const override
    {
        return static_cast<uint32_t>(esp_timer_get_time() / 1000LL);
    }

private:
    spi_device_handle_t spi_dev_ = nullptr;
};
#endif // defined(ESP_PLATFORM) && !defined(AK_LORA_NO_ESP_IDF)

} // namespace ak_lora
