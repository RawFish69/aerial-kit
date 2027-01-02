// Host test for Rev A3 diagnostic pin-bridge detection and summary gating.

#include "aerialkit_diag_checks.h"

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

void test_pin_isolation_states()
{
    const AerialKitPinPairProbe healthy = {
        true, true, false, false, true, false, false, true};
    check(aerialkit_classify_pin_pair(healthy) == AerialKitPinIsolation::Ok,
          "healthy pair");
    check(std::strcmp(aerialkit_pin_isolation_name(AerialKitPinIsolation::Ok), "ok") == 0,
          "ok name");

    // Bridged node floats together under opposite weak pulls (both low or both high).
    const AerialKitPinPairProbe bridged_low = {
        true, true, false, false, false, false, false, false};
    check(aerialkit_classify_pin_pair(bridged_low) == AerialKitPinIsolation::Bridged,
          "bridged low midpoint");

    const AerialKitPinPairProbe bridged_high = {
        true, true, false, false, true, true, true, true};
    check(aerialkit_classify_pin_pair(bridged_high) == AerialKitPinIsolation::Bridged,
          "bridged high midpoint");

    const AerialKitPinPairProbe bridged_asymmetric = {
        true, true, false, false, true, true, false, true};
    check(aerialkit_classify_pin_pair(bridged_asymmetric) == AerialKitPinIsolation::Bridged,
          "bridged one direction");

    const AerialKitPinPairProbe stuck_low = {
        false, true, false, false, false, false, false, true};
    check(aerialkit_classify_pin_pair(stuck_low) == AerialKitPinIsolation::StuckLow,
          "stuck low on pin A");

    const AerialKitPinPairProbe stuck_high = {
        true, true, false, true, true, true, false, true};
    check(aerialkit_classify_pin_pair(stuck_high) == AerialKitPinIsolation::StuckHigh,
          "stuck high on pin B");

    const AerialKitPinPairProbe inverted = {
        true, true, false, false, false, true, true, false};
    check(aerialkit_classify_pin_pair(inverted) == AerialKitPinIsolation::Indeterminate,
          "unexpected inverted response");
}

void test_summary_gating()
{
    const AerialKitDiagSummaryInputs good = {
        true, true, true, true, 0xA9B7, true, true,
        AerialKitPinIsolation::Ok, true};
    check(aerialkit_diag_overall_pass(good), "all healthy passes");

    AerialKitDiagSummaryInputs bridged = good;
    bridged.busy_dio1_isolation = AerialKitPinIsolation::Bridged;
    check(!aerialkit_diag_overall_pass(bridged), "BUSY-DIO1 bridge fails");

    AerialKitDiagSummaryInputs stuck = good;
    stuck.busy_dio1_isolation = AerialKitPinIsolation::StuckLow;
    check(!aerialkit_diag_overall_pass(stuck), "BUSY-DIO1 stuck_low fails");

    AerialKitDiagSummaryInputs bad_j5 = good;
    bad_j5.j5_all_isolated = false;
    check(!aerialkit_diag_overall_pass(bad_j5), "J5 bridge fails");

    AerialKitDiagSummaryInputs bad_spi = good;
    bad_spi.radio_version = 0xFFFF;
    check(!aerialkit_diag_overall_pass(bad_spi), "0xFFFF radio version fails");

    AerialKitDiagSummaryInputs bad_fem = good;
    bad_fem.fem_shutdown_ok = false;
    check(!aerialkit_diag_overall_pass(bad_fem), "FEM shutdown failure fails");

    AerialKitDiagSummaryInputs dio1_high = good;
    dio1_high.radio_dio1_idle_low = false;
    check(!aerialkit_diag_overall_pass(dio1_high), "DIO1 high idle fails");
}
} // namespace

int main()
{
    test_pin_isolation_states();
    test_summary_gating();
    if (failures == 0)
    {
        std::printf("OK\n");
    }
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
