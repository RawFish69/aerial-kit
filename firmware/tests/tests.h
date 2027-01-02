#ifndef AK_TESTS_H
#define AK_TESTS_H

/* Test groups that live in their own files, all linked into one binary with
 * tests/test_aerialkit.c's main(). */

void test_text(void);
void test_params_and_cli(void);
void test_dshot_timing(void);
/* The reply half of bidirectional DShot, which has no hardware under it yet:
 * the frames here are worked out by hand and built from a second transcription
 * of the reference's table, and the error-detection numbers are measured rather
 * than asserted. See tests/test_dshot_gcr.c for what a host cannot check. */
void test_dshot_gcr(void);
/* The console command that reads a capture a person typed, which lives in
 * test_params_cli.c because that is where the capturing console is. */
void test_dshot_console(void);
/* And the console command that reads the same levels for extended telemetry:
 * the other half of what one reply can be, and the two readings of it side by
 * side. Same file, same honesty boundary - no ESC, no wire. */
void test_dshot_edt_console(void);
/* The capture half of 3.1: the runs of the wire to the twenty-one levels
 * ak_dshot_gcr_decode() reads. It has no more hardware under it than the half
 * above - no ESC answers a frame on this bench - so the file's oracle is a
 * second transcription of the reference's own sample walk, held against the
 * run-based module on replies built to order. See tests/test_dshot_capture.c
 * for the one place the two walks disagree, and why. */
void test_dshot_capture(void);
void test_register_encodings(void);
void test_receive_path(void);
void test_crsf_telemetry(void);
void test_imu(void);
void test_align_and_calibration(void);
void test_mixer_authority(void);
void test_blackbox(void);
void test_gps(void);
void test_navigation(void);
void test_gps_config(void);
void test_protocol(void);
void test_proto_params_cli_hardening(void);
void test_rc_calibration(void);
void test_accel_calibration(void);
void test_mixer_parity(void);
void test_barometer(void);
void test_altitude(void);
void test_launch(void);
void test_flight_safety(void);
void test_rangefinder(void);
void test_gyro_arm_calibration(void);
void test_battery(void);
void test_sbus(void);
void test_i2c_timing(void);
void test_sensor_faults(void);
void test_bmi270(void);
void test_lsm6dso(void);
void test_bno055(void);
void test_bmp280(void);
void test_bmp388(void);
void test_arch(void);
void test_arch_esp32_output(void);
void test_arch_esp32_output_14bit(void);
void test_arch_esp32_bus(void);
void test_arch_esp32_uart(void);
void test_arch_esp32_adc(void);
void test_arch_esp32_net(void);
void test_fault(void);
void test_arch_esp32_fault(void);
void test_board_esp32c3(void);
/* The Feather board file, and the fixed wing flown with its answers. */
void test_board_feather(void);
void test_feather_fixed_wing(void);
void test_custom_radio(void);
/* The other board on the F405, the AT32F435 port and the board on it. */
void test_board_f405(void);
void test_arch_at32(void);
void test_board_ghf435(void);
void test_boot(void);

/* The filter library. It is the one test in the tree that measures a
 * filter rather than a number: a sine goes in and the steady-state gain and
 * phase come out, correlated against the drive's own sine and cosine over a
 * whole number of periods, and the answer is compared both with the transfer
 * function the coefficients describe and with the continuous prototype the
 * filter's name promises. It owns no clock and no register - a cutoff and a
 * sample interval are the whole of its input. */
void test_filter(void);

/* The transform the dynamic notch reads the gyro's spectrum with. It is the
 * second test in the tree that measures a spectrum rather than a number, and
 * the way it stays honest is by not comparing the FFT with anything the FFT
 * produced: the reference is the discrete Fourier transform evaluated straight
 * from its definition, in double precision, in this test file. The rest of the
 * file pins down conventions - the scale of a tone at an exact bin, Parseval,
 * an asymmetric signal staying asymmetric, and the window's own gain and
 * sidelobe positions, measured because the header quotes them. */
void test_fft(void);

/* The dynamic notch's measurement half: the decimated gyro buffer, the
 * transform in the slow tier, and the per-axis peak it tracks. It is the first
 * test in the tree that closes a signal path - a synthetic gyro in at the loop
 * rate, a frequency out - so its bars are stated against the frequency
 * actually generated rather than against a bin index, and the two cases it
 * exists for are a tone between two bins and silence. */
void test_dyn_notch(void);

/* The other notch bank: notches the *motors* put there, from the eRPM a
 * bidirectional ESC answers with, rather than peaks a transform found. Every
 * measurement in it is about the arithmetic and the filters, because there is
 * no ESC on the bench and no motor may be spun - see tests/test_rpm_filter.c
 * for what that leaves unmeasured and why the file says so at the top. */
void test_rpm_filter(void);
/* The blackbox's delta encoder (roadmap 4.2). It is the first test in the tree
 * whose subject is a wire format rather than a behaviour, so its bars are
 * stated against bytes: the keyframe asserted equal to what ak_log_encode_record
 * writes, the size bound asserted on an input that has no structure at all, and
 * a refusal asserted to leave the caller's record alone. The round trip is only
 * one case in it - a round trip is bit-exact on an encoder whose deltas are
 * wrong the same way twice, which is why the other cases exist. */
void test_logenc(void);

/* Extended DShot telemetry: what a reply is when it is not an eRPM, and how
 * often the replies are wrong. Its transcription check is the same shape
 * tests/test_dshot_capture.c's is - the reference's arithmetic written a second
 * time and held against the module over every value the field can carry - and
 * the same boundary: no ESC on the bench, no capture of one, so nothing in it
 * came off a wire. See tests/test_dshot_edt.c for the one part of it that is a
 * deliberate divergence rather than a transcription, and why. */
void test_dshot_edt(void);

/* Motor health (roadmap 3.4): whether a motor that has been asked to turn is
 * turning the way this aircraft's own experience says it should. The model is
 * the motor's own `eRPM / command` rather than any datasheet number, and the
 * cases that matter are the two an obvious implementation gets wrong - a model
 * that keeps learning while the motor is wrong, and a window of idleness being
 * read as a verdict on a launch. Same boundary as the two files above: no ESC
 * on the bench, nothing in it came off a wire. See tests/test_motor_health.c. */
void test_motor_health(void);
/* End-to-end integration of bidir DShot edge decoding, EDT, RPM filter, and
 * motor health, plus edge-case hardening checks. */
void test_dshot_chain(void);

/* The loop profiler. It drives the counter through the modelled seam
 * (tests/host_cycles_model.h) and it is the only test in the tree that calls
 * ak_perf_init, which is what lets its first case check the state a board is in
 * before anything initialises. A second test file that drove the profiler would
 * take that case away without failing anything, so: if one is ever added, its
 * ordering assumption has to be revisited and this comment is the pointer. */
void test_perf(void);

/* The task table. It owns its clock the way the profiler owns its cycles: a
 * deadline is handed to `ak_sched_run` rather than read, so every period, skip
 * and lateness in that file is arithmetic a reader can check - and the one
 * thing that does have to come from the clock, a run's own duration, is moved
 * by the task itself through `ak_host_tick_advance_us`. It is also the only
 * test that arms a deadline across the 32-bit microsecond wrap, which no flight
 * shorter than 71 minutes can reach. */
void test_sched(void);

/* The register pages, for the tests that run against them. test_arch.c maps
 * the F405's peripheral, private, USB and flash pages, and the board and fault
 * tests run against the same ones, so each establishes what it needs here
 * rather than depending on the order the tests run in. */
int ak_test_registers_mapped(void);
int ak_test_map_registers(void);
int ak_test_system_control_mapped(void);
int ak_test_map_system_control(void);

/*
 * A part a few hundred microseconds after reset, with its crystal up (or not):
 * the internal oscillator running, the PLL locked, the flash controller told
 * its divider, and the "which clock am I on" field already reporting the source
 * the clock code is about to ask for - that field is read-only on the part, so
 * a model can only answer it by saying the right thing in advance.
 *
 * test_arch.c needs this before it runs the port's clock code, and so does the
 * board test, whose banner's clock line is built from it.
 */
void ak_test_f405_crystal(int up);
/* The same for the AT32, up and failed; defined in test_arch_at32.c. */
void ak_test_at32_clock_up(void);
void ak_test_at32_no_crystal(void);

/* Assertion helpers shared by the test files. */
void expect(const char *name, int passed);
int  expect_failures(void);

/*
 * A flight core with a board attached, for the tests that fly one.
 *
 * Arming compares what the selected airframe's mix needs with what the board
 * says it drives (`ak_flight_set_board_outputs`), and a core nobody has told
 * refuses to arm - which is the safe direction in the firmware and an
 * inconvenient one in a test that is not about outputs at all. Four motors and
 * two servos is enough for either airframe's mix. It is this helper's choice of
 * a capable board and not any real board's answer: the Feather F405 drives two
 * motors and two servos.
 *
 * A test that is *about* that gate calls `ak_flight_init` and the setter
 * directly, which is how the mismatch cases are written.
 */
#include "ak_flight.h"

static inline ak_flight_t *flight_with_outputs(ak_flight_t *flight,
                                               const ak_mixer_t *mixer)
{
    ak_flight_init(flight, mixer);
    ak_flight_set_board_outputs(flight, 4u, 2u);
    /* And an IMU, for the same reason: the arm check refuses a core whose last
     * step had no usable sample (AK_ARM_NO_IMU), and a test that asks the
     * check a question before flying a step is not asking about the IMU. A
     * test that flies sets this itself with every step it takes. */
    flight->imu_valid = 1;
    /* And the arm switch seen off since power-up, for the same reason: arming
     * wants the switch to go off and on (AK_ARM_SWITCH_HELD), and a test that
     * arms is not, unless it says so, a test of that edge. The tests that are
     * clear this and drive the switch themselves. */
    flight->arm_released = 1;
    return flight;
}

#endif /* AK_TESTS_H */
