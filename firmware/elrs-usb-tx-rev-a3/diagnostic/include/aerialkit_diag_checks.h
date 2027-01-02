#pragma once

#include <stdint.h>

// Pure decision logic for Rev A3 non-RF board diagnostics.
// Uses weak internal pull-ups/pull-downs only so probing adjacent pins
// (especially RADIO_DIO1 GPIO8 and RADIO_BUSY GPIO9) never drives push-pull
// contention against the SX1280.

enum class AerialKitPinIsolation : uint8_t
{
    Ok,
    Bridged,
    StuckLow,
    StuckHigh,
    Indeterminate,
};

struct AerialKitPinPairProbe
{
    bool a_both_up;
    bool b_both_up;
    bool a_both_down;
    bool b_both_down;
    bool a_when_a_up_b_down;
    bool b_when_a_up_b_down;
    bool a_when_a_down_b_up;
    bool b_when_a_down_b_up;
};

constexpr const char *aerialkit_pin_isolation_name(AerialKitPinIsolation state)
{
    switch (state)
    {
    case AerialKitPinIsolation::Ok: return "ok";
    case AerialKitPinIsolation::Bridged: return "bridged";
    case AerialKitPinIsolation::StuckLow: return "stuck_low";
    case AerialKitPinIsolation::StuckHigh: return "stuck_high";
    case AerialKitPinIsolation::Indeterminate: return "indeterminate";
    }
    return "indeterminate";
}

constexpr AerialKitPinIsolation aerialkit_classify_pin_pair(
    const AerialKitPinPairProbe &probe)
{
    if (!probe.a_both_up || !probe.b_both_up)
    {
        return AerialKitPinIsolation::StuckLow;
    }
    if (probe.a_both_down || probe.b_both_down)
    {
        return AerialKitPinIsolation::StuckHigh;
    }
    if (probe.a_when_a_up_b_down && !probe.b_when_a_up_b_down &&
        !probe.a_when_a_down_b_up && probe.b_when_a_down_b_up)
    {
        return AerialKitPinIsolation::Ok;
    }
    if (probe.a_when_a_up_b_down == probe.b_when_a_up_b_down ||
        probe.a_when_a_down_b_up == probe.b_when_a_down_b_up)
    {
        return AerialKitPinIsolation::Bridged;
    }
    return AerialKitPinIsolation::Indeterminate;
}

struct AerialKitDiagSummaryInputs
{
    bool fem_txen_ok;
    bool fem_rxen_ok;
    bool fem_shutdown_ok;
    bool radio_spi_ok;
    uint16_t radio_version;
    bool radio_busy_idle_low;
    bool radio_dio1_idle_low;
    AerialKitPinIsolation busy_dio1_isolation;
    bool j5_all_isolated;
};

constexpr bool aerialkit_diag_overall_pass(
    const AerialKitDiagSummaryInputs &inputs)
{
    return inputs.fem_txen_ok && inputs.fem_rxen_ok &&
           inputs.fem_shutdown_ok && inputs.radio_spi_ok &&
           inputs.radio_version != 0x0000U &&
           inputs.radio_version != 0xFFFFU &&
           inputs.radio_busy_idle_low && inputs.radio_dio1_idle_low &&
           inputs.busy_dio1_isolation == AerialKitPinIsolation::Ok &&
           inputs.j5_all_isolated;
}
