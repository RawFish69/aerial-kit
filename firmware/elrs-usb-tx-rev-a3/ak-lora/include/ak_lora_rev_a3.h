#pragma once

#include <stdint.h>

// Rev A3 hardware pinout and RF front-end safety limits for AK-Link 2.4.
// Cross-checked offline against hardware/overlays/elrs-usb-tx/rev-a3/data/esp32-pin-map.csv.

namespace ak_lora
{

constexpr uint8_t kPinBootButton = 0;
constexpr uint8_t kPinRoleSelect = 4;
constexpr uint8_t kPinFemTxEnable = 6;
constexpr uint8_t kPinFemRxEnable = 7;
constexpr uint8_t kPinRadioDio1 = 8;
constexpr uint8_t kPinRadioBusy = 9;
constexpr uint8_t kPinRadioNss = 10;
constexpr uint8_t kPinRadioMosi = 11;
constexpr uint8_t kPinRadioSck = 12;
constexpr uint8_t kPinRadioMiso = 13;
constexpr uint8_t kPinRadioReset = 14;
constexpr uint8_t kPinUsbDn = 19;
constexpr uint8_t kPinUsbDp = 20;
constexpr uint8_t kPinLedData = 21;
constexpr uint8_t kPinI2cSda = 34;
constexpr uint8_t kPinUartTx = 43;
constexpr uint8_t kPinUartRx = 44;
constexpr uint8_t kPinI2cScl = 48;

// RFX2401C absolute maximum SX1280 TX drive input is +5 dBm.
constexpr int8_t kSx1280MinDriveDbm = -18;
constexpr int8_t kSx1280MaxDriveDbm = 5;
constexpr int8_t kDefaultDriveDbm = -18;
constexpr uint8_t kLedBrightnessCap = 26;

enum class FemMode : uint8_t
{
    Shutdown = 0,
    Receive = 1,
    Transmit = 2,
};

struct FemPins
{
    bool txen;
    bool rxen;
};

constexpr int8_t clamp_sx1280_drive_dbm(int8_t requested_dbm)
{
    return requested_dbm < kSx1280MinDriveDbm   ? kSx1280MinDriveDbm
           : requested_dbm > kSx1280MaxDriveDbm ? kSx1280MaxDriveDbm
                                                : requested_dbm;
}

// Skyworks RFX2401C Table 6: TXEN=1 TX, TXEN=0/RXEN=1 RX, both 0 = shutdown.
// TXEN and RXEN are never both asserted.
constexpr FemPins fem_pins_for_mode(FemMode mode)
{
    switch (mode)
    {
    case FemMode::Transmit: return {true, false};
    case FemMode::Receive: return {false, true};
    case FemMode::Shutdown:
    default: return {false, false};
    }
}

// Rev A3 released switch mapping: GPIO4 high = TX, GPIO4 low = RX.
constexpr bool role_switch_matches(bool gpio4_high, bool compiled_as_rx)
{
    return gpio4_high != compiled_as_rx;
}

} // namespace ak_lora
