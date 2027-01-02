/*
 * The dynamic notch's measurement half: decimation, the transform in the slow
 * tier, and the tracked peak per axis.
 *
 * This is the first test in the tree that exercises a *closed* signal path -
 * a synthetic gyro goes in at the loop rate, and a frequency comes out the far
 * end - so it is also the first place where a wrong bin width, a wrong
 * decimation factor or a threshold in the wrong units shows up as a number
 * that is merely off rather than as a crash. Every case below therefore prints
 * the estimate next to the frequency that was actually generated.
 *
 * The two cases that matter most are the ones a plausible-looking
 * implementation fails:
 *
 *   - **A tone exactly between two bins**, which is the normal case on a real
 *     aircraft and the reason the parabola exists. The bar is a quarter of a
 *     bin, which the nearest-bin answer cannot reach by construction - so this
 *     case fails if the interpolation is removed, and the case next to it
 *     (a tone on a bin) passes either way.
 *   - **Silence**, which must produce no peak at all. This is the case a
 *     missing noise floor fails: without one, the largest bin of nothing is
 *     still a bin, and the notch would be parked on noise. tests/test_fft.c
 *     demonstrates that behaviour deliberately at the `ak_fft_peak_bin` level;
 *     here it is the module's floor that has to stop it.
 *
 * The rates are chosen to be the two that matter. 8 kHz is what a flight board
 * runs; 1 kHz is what every board in this tree *boots* at, and the case that
 * says the module refuses rather than quietly notching at a frequency it
 * cannot reach.
 */

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "tests.h"

#include "../src/core/filter/ak_dyn_notch.h"

#define M_PI 3.14159265358979323846

/* The band the reference defaults to, and the one the notches are wanted in. */
#define DN_MIN_HZ 100.0f
#define DN_MAX_HZ 600.0f

/* Loop rates worth naming. */
#define DN_LOOP_FLIGHT 8000.0f
#define DN_LOOP_BOOT   1000.0f

/* Push `count` loop-rate samples of a sine on all three axes. The signal is
 * generated at the *loop* rate and the module decimates it, which is the whole
 * point: a test that pre-decimated its own input would not be testing the
 * decimation. */
static void push_tone(ak_dyn_notch_t *d, int count, double loop_hz,
                      double hz, double amp)
{
    for (int i = 0; i < count; i++) {
        float s = (float)(amp * sin(2.0 * M_PI * hz * (double)i / loop_hz));
        float gyro[3] = { s, s, s };

        ak_dyn_notch_push(d, gyro);
    }
}

static void push_two_tones(ak_dyn_notch_t *d, int count, double loop_hz,
                           double f1, double a1, double f2, double a2)
{
    for (int i = 0; i < count; i++) {
        double t = (double)i / loop_hz;
        float s = (float)(a1 * sin(2.0 * M_PI * f1 * t) +
                          a2 * sin(2.0 * M_PI * f2 * t));
        float gyro[3] = { s, s, s };

        ak_dyn_notch_push(d, gyro);
    }
}

static void push_silence(ak_dyn_notch_t *d, int count)
{
    float gyro[3] = { 0.0f, 0.0f, 0.0f };

    for (int i = 0; i < count; i++) {
        ak_dyn_notch_push(d, gyro);
    }
}

/* How many loop samples make one whole analysis window. */
static int window_samples(const ak_dyn_notch_t *d)
{
    return (int)d->points * (int)d->decim_by;
}

/* ------------------------------------------------------------------------ */

/*
 * The gate. Below the rate at which a notch at the top of the band is even
 * representable, the module does nothing and says so - and the arithmetic is
 * worth stating: a biquad notch's centre is clamped to a quarter of its sample
 * rate, so at the 1 kHz loop every board here boots at, the highest notch that
 * exists is 250 Hz, under the 100-600 Hz band. The reference reaches the same
 * conclusion and sets its count to zero below 2 kHz.
 */
static void test_dn_the_gate(void)
{
    static ak_dyn_notch_t d;
    float gyro[3] = { 1.0f, 2.0f, 3.0f };

    ak_dyn_notch_init(&d, DN_LOOP_BOOT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("a 1 kHz loop leaves the dynamic notch off", d.enabled == 0u);

    ak_dyn_notch_push(&d, gyro);
    expect("a disabled module does not accumulate",
           d.decim == 0u && d.fill[0] == 0u);
    expect("and it refuses to transform", ak_dyn_notch_update(&d, 1000u) == -1);

    /* The gate is about the notch's reach, not a round number: at 1 kHz the
     * ceiling is 250 Hz, and the band starts at 100. Stated as arithmetic so a
     * later reader can check the claim against the filter library's own limit
     * rather than against this comment. */
    printf("        at 1 kHz a notch can reach %.0f Hz (a quarter of the rate)\n",
           (double)DN_LOOP_BOOT * 0.25);

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("an 8 kHz loop leaves it on", d.enabled == 1u);
}

/*
 * The decimation law - the reference's `MAX(1, nyquistHz / maxHz)`, truncated.
 * The property that matters is the one truncation protects: the analysis
 * Nyquist has to clear the top of the band, or the upper bins are the mirror
 * of the lower ones and the search reports a tone it has already seen.
 */
static void test_dn_the_decimation_law(void)
{
    static ak_dyn_notch_t d;

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);

    printf("        8 kHz loop, 600 Hz ceiling: decimate by %u, analysis %.1f Hz, "
           "%.2f Hz bins, band bins %u..%u\n",
           (unsigned)d.decim_by, (double)d.fs_hz, (double)d.bin_hz,
           (unsigned)d.first_bin, (unsigned)d.last_bin);

    expect("an 8 kHz loop with a 600 Hz ceiling decimates by six",
           d.decim_by == 6u);
    expect("the analysis rate is the loop rate over that",
           fabsf(d.fs_hz - DN_LOOP_FLIGHT / 6.0f) < 0.5f);
    expect("and its Nyquist clears the top of the band",
           d.fs_hz * 0.5f > DN_MAX_HZ);

    /* The rounding trap, asserted rather than described: rounding the quotient
     * (6.67) to 7 gives a Nyquist of 571 Hz, under the ceiling. */
    printf("        rounding would have given %.1f Hz of Nyquist, under the %.0f Hz ceiling\n",
           (double)DN_LOOP_FLIGHT / 14.0, (double)DN_MAX_HZ);
    expect("decimating by seven would not have cleared the ceiling",
           DN_LOOP_FLIGHT / 2.0f / 7.0f < DN_MAX_HZ);

    expect("the band starts at bin 1 or above, never at DC", d.first_bin >= 1u);
    expect("the band's top bin stays clear of the mirror",
           d.last_bin <= d.points / 2u - 1u);

    /* A 3 kHz loop: the quotient is 2.5, which truncates to 2 - an analysis
     * rate of 1500 Hz and a Nyquist of 750, still clear of the ceiling. */
    ak_dyn_notch_init(&d, 3000.0f, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    printf("        a 3 kHz loop decimates by %u (2.5 truncated)\n",
           (unsigned)d.decim_by);
    expect("a 3 kHz loop decimates by two, keeping the Nyquist clear",
           d.decim_by == 2u && d.fs_hz * 0.5f > DN_MAX_HZ);

    /* The clamp, and it can only be reached from *above* the gate: every loop
     * slow enough to divide down is already switched off, so the only caller
     * that sees a quotient under one is a fast loop asking for a band whose
     * ceiling is above its own Nyquist. 2 kHz with a 1.5 kHz ceiling: 1000/1500
     * is 0.67, which clamps up to one - and the ceiling is then pulled down to
     * the Nyquist, so the search cannot look into the mirror. */
    ak_dyn_notch_init(&d, 2000.0f, DN_MIN_HZ, 1500.0f, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    printf("        a 2 kHz loop asked for a 1500 Hz ceiling: decimate by %u, "
           "ceiling pulled to %.1f Hz\n",
           (unsigned)d.decim_by, (double)d.max_hz);
    expect("a quotient under one clamps to one, not to zero",
           d.decim_by == 1u && d.enabled == 1u);
    expect("and the ceiling is pulled down to the analysis Nyquist",
           d.max_hz == d.fs_hz * 0.5f);
    expect("so the band's top bin is still inside the transform",
           d.last_bin <= d.points / 2u - 1u);
}

/* One window, then a transform per axis in rotation. */
static void test_dn_a_window_and_a_rotation(void)
{
    static ak_dyn_notch_t d;

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);

    /* One short of a window: still nothing to do. */
    push_silence(&d, window_samples(&d) - 1);
    expect("a partial window is not transformed", ak_dyn_notch_update(&d, 1000u) == -1);

    push_silence(&d, 1);
    expect("a whole window fills every axis",
           d.fill[0] == d.points && d.fill[1] == d.points && d.fill[2] == d.points);

    /* Rotation: each call takes one axis, and the fourth wraps. The transform
     * runs even on silence - it is the peak search that finds nothing. */
    expect("the first call transforms axis 0", ak_dyn_notch_update(&d, 1000u) == 0);
    expect("the second axis 1", ak_dyn_notch_update(&d, 2000u) == 1);
    expect("the third axis 2", ak_dyn_notch_update(&d, 3000u) == 2);

    /* One window is three transforms - one per axis - so the fourth call has
     * nothing to work on until the caller pushes another window. That is the
     * consequence of a window that is filled and consumed rather than slid. */
    expect("with the window spent, the next call has nothing to do",
           ak_dyn_notch_update(&d, 3500u) == -1);

    push_silence(&d, window_samples(&d));
    expect("a fresh window lets the rotation wrap to axis 0",
           ak_dyn_notch_update(&d, 4000u) == 0);

    expect("four transforms ran in all", d.transforms == 4u);
    printf("        %u transforms, %u peaked at the floor, %u samples dropped\n",
           (unsigned)d.transforms, (unsigned)d.skipped, (unsigned)d.dropped);
}

/* A tone at a bin: the estimate should land on it. */
static void test_dn_finds_a_tone(void)
{
    static ak_dyn_notch_t d;
    double hz = 200.0;

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    push_tone(&d, window_samples(&d), DN_LOOP_FLIGHT, hz, 1.0);

    int axis = ak_dyn_notch_update(&d, 1000000u);

    printf("        a %.0f Hz tone came back as %.2f Hz (bin %.2f, %.2f Hz wide)\n",
           hz, (double)d.centre_hz[0][0],
           (double)d.centre_hz[0][0] / (double)d.bin_hz, (double)d.bin_hz);

    expect("a transform ran on axis 0", axis == 0);
    expect("one peak was found", d.have[0] == 1u);
    expect("and it is within half a bin of the tone",
           fabsf(d.centre_hz[0][0] - (float)hz) < d.bin_hz * 0.5f);

    /* The floor is a number a caller can read, and it must be well under the
     * peak for a loud tone. */
    printf("        the noise floor measured %.3e\n", (double)d.floor);
    expect("the floor is positive for a tone plus no noise", d.floor > 0.0f);
}

/*
 * Two tones, the phase's own acceptance shape. The tracked centres come back
 * in ascending frequency order - not in the order they were found - because a
 * slot that swaps when two peaks cross makes every notch jump the width of the
 * band.
 */
static void test_dn_finds_two_tones(void)
{
    static ak_dyn_notch_t d;
    double f1 = 200.0, f2 = 450.0;

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 2u,
                      AK_DYN_NOTCH_FFT_POINTS);
    push_two_tones(&d, window_samples(&d), DN_LOOP_FLIGHT, f1, 1.0, f2, 0.5);

    (void)ak_dyn_notch_update(&d, 1000000u);

    printf("        %.0f Hz and %.0f Hz came back as %.2f Hz and %.2f Hz\n",
           f1, f2, (double)d.centre_hz[0][0], (double)d.centre_hz[0][1]);

    expect("both tones were found", d.have[0] == 2u);
    expect("the lower slot is the lower tone",
           fabsf(d.centre_hz[0][0] - (float)f1) < d.bin_hz * 0.5f);
    expect("the upper slot is the upper tone",
           fabsf(d.centre_hz[0][1] - (float)f2) < d.bin_hz * 0.5f);
    expect("and the slots are in ascending frequency",
           d.centre_hz[0][0] < d.centre_hz[0][1]);
}

/*
 * A tone exactly between two bins - the case the parabola exists for, and the
 * one a nearest-bin implementation cannot pass. The halfway point of bins 10
 * and 11 at this rate is 218.75 Hz.
 */
static void test_dn_interpolates_between_bins(void)
{
    static ak_dyn_notch_t d;
    double bin_hz = 0.0, hz;
    int    lo_bin = 10;

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 1u,
                      AK_DYN_NOTCH_FFT_POINTS);
    bin_hz = (double)d.bin_hz;
    hz = ((double)lo_bin + 0.5) * bin_hz;

    push_tone(&d, window_samples(&d), DN_LOOP_FLIGHT, hz, 1.0);
    (void)ak_dyn_notch_update(&d, 1000000u);

    double err = fabs((double)d.centre_hz[0][0] - hz);
    double nearest_bin_err = 0.5 * bin_hz;

    printf("        a tone at %.2f Hz, exactly between bins %d and %d, came back "
           "as %.2f Hz - off by %.2f Hz\n", hz, lo_bin, lo_bin + 1,
           (double)d.centre_hz[0][0], err);
    printf("        picking the nearer bin would have been off by %.2f Hz by "
           "construction\n", nearest_bin_err);

    expect("the estimate beats the nearest bin by a wide margin",
           err < nearest_bin_err * 0.5);
    expect("and it is on the right side of the two bins",
           d.centre_hz[0][0] > (float)((double)lo_bin * bin_hz));
}

/*
 * Silence produces no peak. This is what the noise floor is for: without one
 * the largest bin of nothing is still a bin, and the notch parks on noise.
 */
static void test_dn_silence_is_not_a_peak(void)
{
    static ak_dyn_notch_t d;

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    push_silence(&d, window_samples(&d));

    (void)ak_dyn_notch_update(&d, 1000000u);

    printf("        silence: %u peaks, %u transforms skipped at the floor\n",
           (unsigned)d.have[0], (unsigned)d.skipped);
    expect("silence reports no peak", d.have[0] == 0u);
    expect("and the transform is counted as skipped, not as a measurement",
           d.skipped == 1u);
}

/*
 * The window is filled and consumed, not slid. Once it is full, further
 * decimated samples are counted as dropped rather than overwriting what the
 * transform is waiting for - and `dropped` is the number that says the
 * tracking is running slower than the caller thinks.
 */
static void test_dn_drops_rather_than_overwrites(void)
{
    static ak_dyn_notch_t d;

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);

    push_silence(&d, window_samples(&d) * 2);
    expect("a second window's worth is dropped, not written over the first",
           d.dropped > 0u);
    printf("        after two windows' worth of samples with no update: "
           "%u dropped\n", (unsigned)d.dropped);

    int before = (int)d.fill[0];
    expect("the first window is still intact", before == (int)d.points);

    (void)ak_dyn_notch_update(&d, 1000000u);
    expect("an update consumes it", d.fill[0] == 0u);
}

/* ------------------------------------------------------------------------ */
/*
 * The bank: the half that filters.
 *
 * Everything above tests the *measurement* - where the peaks are. These test
 * what is done about them, and the two properties worth having are opposites:
 * a slot with no measurement behind it must be a wire (nothing is notched at a
 * frequency nobody measured), and a slot with one must be a real notch at
 * exactly that frequency. A bank that got either wrong would pass the tests
 * above unchanged.
 */

/*
 * Fill every axis's window with `hz`, transform each axis once, `rounds` times
 * over. Returns the centre the first slot of axis 0 ended up at, which is the
 * number these cases are about.
 *
 * `rounds` exists because the tracker smooths: one window moves the centre most
 * of the way toward a new peak but not all of it, and a case that asserted the
 * exact frequency after a single window would be asserting the smoothing law
 * rather than the tracking.
 */
static float measure(ak_dyn_notch_t *d, double loop_hz, double hz, double amp,
                     int rounds)
{
    for (int r = 0; r < rounds; r++) {
        push_tone(d, window_samples(d), loop_hz, hz, amp);
        for (int a = 0; a < AK_DYN_NOTCH_AXES; a++) {
            (void)ak_dyn_notch_update(d, (uint32_t)(1000000 * (r * 3 + a + 1)));
        }
    }
    return d->centre_hz[0][0];
}

/* The peak-to-peak of `hz` as it comes out of one axis's bank, in dB relative
 * to the input's own amplitude. Measured on the last quarter of the run, after
 * the sections' state has settled - a notch's transient is short but it is not
 * zero, and a gain taken across the transient would report the startup rather
 * than the filter. */
static double notch_gain_db(ak_dyn_notch_t *d, uint8_t axis, double loop_hz,
                            double hz, double amp, int samples)
{
    double peak = 0.0;

    for (int i = 0; i < samples; i++) {
        float x = (float)(amp * sin(2.0 * M_PI * hz * (double)i / loop_hz));
        float y = ak_dyn_notch_filter(d, axis, x);

        if (i >= samples - samples / 4) {
            double m = (double)y < 0.0 ? -(double)y : (double)y;
            if (m > peak) {
                peak = m;
            }
        }
    }
    return 20.0 * log10(peak / amp);
}

static void test_dn_an_unmeasured_bank_is_a_wire(void)
{
    static ak_dyn_notch_t d;

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);

    expect("a bank on a fast enough loop is running", d.enabled == 1u);
    expect("and has nothing engaged on any axis",
           ak_dyn_notch_engaged_notches(&d, 0) == 0u &&
           ak_dyn_notch_engaged_notches(&d, 1) == 0u &&
           ak_dyn_notch_engaged_notches(&d, 2) == 0u);

    /* Not "close to" the input: exactly it. A slot with no measurement behind
     * it is skipped rather than applied, and that is a stronger statement than
     * a gain near one - it is the property the reference does *not* have, since
     * it seeds every slot at an even spread across the band and filters with
     * all of them from the first sample. */
    const float in[5] = { 1.0f, -2.5f, 0.125f, 0.0f, 7.0f };
    int exact = 1;
    for (int i = 0; i < 5; i++) {
        if (ak_dyn_notch_filter(&d, 0, in[i]) != in[i]) {
            exact = 0;
        }
    }
    expect("so a sample goes through an unmeasured bank untouched", exact);

    /* And a bank that has been switched off is the same wire, for a different
     * reason - the gate, not the absence of a measurement. */
    ak_dyn_notch_init(&d, DN_LOOP_BOOT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("a bank under the gate passes the same sample through",
           ak_dyn_notch_filter(&d, 0, 3.5f) == 3.5f);
    expect("and it is off, saying why",
           d.off == (uint8_t)AK_DYN_NOTCH_OFF_RATE);
}

static void test_dn_a_measured_peak_becomes_a_notch(void)
{
    static ak_dyn_notch_t d;
    const double hz = 450.0;   /* the phase's own acceptance frequency */

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    ak_dyn_notch_set_q(&d, 3.0f);

    const float centre = measure(&d, DN_LOOP_FLIGHT, hz, 100.0, 2);
    printf("        a %.0f Hz tone measured at %.1f Hz (bin width %.2f Hz)\n",
           hz, (double)centre, (double)d.bin_hz);

    expect("the measurement put a notch on every axis",
           ak_dyn_notch_engaged_notches(&d, 0) == 1u &&
           ak_dyn_notch_engaged_notches(&d, 1) == 1u &&
           ak_dyn_notch_engaged_notches(&d, 2) == 1u);
    expect("and the slot is where the measurement said",
           fabsf(centre - d.centre_hz[0][0]) < 0.001f);
    expect("which is the tone, to well inside a bin",
           fabsf(centre - (float)hz) < d.bin_hz);

    const double db = notch_gain_db(&d, 0, DN_LOOP_FLIGHT, hz, 100.0, 4000);
    printf("        450 Hz through its own notch: %.1f dB\n", db);
    expect("the tone is more than 20 dB down in the notch", db < -20.0);

    /* The negative control: the same filter at a frequency well outside the
     * notch is essentially a wire, so the attenuation above is the notch and
     * not a bank that happens to attenuate everything. 100 Hz is the bottom of
     * the band and a Q 3 notch at 450 has no reach there. */
    const double out_db = notch_gain_db(&d, 0, DN_LOOP_FLIGHT, 100.0, 100.0,
                                        4000);
    printf("        100 Hz through the same bank: %.1f dB\n", out_db);
    expect("while a tone outside the notch passes", out_db > -1.0);
}

static void test_dn_the_notch_follows_the_peak(void)
{
    static ak_dyn_notch_t d;

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 1u,
                      AK_DYN_NOTCH_FFT_POINTS);
    ak_dyn_notch_set_q(&d, 3.0f);

    const float first = measure(&d, DN_LOOP_FLIGHT, 450.0, 100.0, 2);
    const uint32_t sets = d.coefficient_sets;
    const float moved = measure(&d, DN_LOOP_FLIGHT, 250.0, 100.0, 8);
    printf("        450 Hz measured at %.1f, then 250 Hz at %.1f\n",
           (double)first, (double)moved);

    expect("the first measurement landed on 450", fabsf(first - 450.0f) < 15.0f);
    expect("and the second moved the notch to 250",
           fabsf(moved - 250.0f) < 15.0f);
    expect("the slot moved rather than a second slot opening",
           ak_dyn_notch_engaged_notches(&d, 0) == 1u);
    expect("and the coefficients were rebuilt on the way",
           d.coefficient_sets > sets);

    /* What the moved notch *does*, which is the point of moving it: the bank is
     * now deep on 250 and shallow on 450. Stated as a comparison rather than
     * against a constant, because the number depends on where the tracker
     * settled and the property that matters is the direction. */
    const double at_new = notch_gain_db(&d, 0, DN_LOOP_FLIGHT, 250.0, 100.0,
                                        4000);
    const double at_old = notch_gain_db(&d, 0, DN_LOOP_FLIGHT, 450.0, 100.0,
                                        4000);
    printf("        after the move: 250 Hz at %.1f dB, 450 Hz at %.1f dB\n",
           at_new, at_old);
    expect("the notch is deep on the new peak", at_new < -20.0);
    expect("and no longer deep on the old one", at_old > at_new + 20.0);
}

static void test_dn_q_moves_without_restarting_the_notch(void)
{
    static ak_dyn_notch_t d;

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 1u,
                      AK_DYN_NOTCH_FFT_POINTS);
    ak_dyn_notch_set_q(&d, 3.0f);
    (void)measure(&d, DN_LOOP_FLIGHT, 450.0, 100.0, 2);

    /* Run the notch so its state is something other than zero. A sine on the
     * notch's own null leaves a small residue rather than exactly zero, which
     * is what makes the state worth checking. */
    for (int i = 0; i < 200; i++) {
        float x = (float)sin(2.0 * M_PI * 450.0 * (double)i /
                            (double)DN_LOOP_FLIGHT);
        (void)ak_dyn_notch_filter(&d, 0, x);
    }
    const float s1 = d.notch[0][0].s1;
    const float s2 = d.notch[0][0].s2;
    expect("the notch has state to lose", s1 != 0.0f || s2 != 0.0f);

    const uint32_t sets = d.coefficient_sets;
    ak_dyn_notch_set_q(&d, 8.0f);
    (void)measure(&d, DN_LOOP_FLIGHT, 450.0, 100.0, 1);

    expect("the module holds the new Q", d.q == 8.0f);
    expect("and the bank was rebuilt at it", d.coefficient_sets > sets);
    /* Decision 10: `set` preserves a filter's state and `init` clears it, and
     * it is that contract which lets a tracking notch move its centre without
     * putting a step into the gyro. Asserted on the state itself, because a
     * small change in the output could also be a small coefficient change. */
    expect("without clearing the section's state",
           d.notch[0][0].s1 == s1 && d.notch[0][0].s2 == s2);

    /* The narrower Q is the narrower filter: the same notch at Q 8 takes out
     * less either side of its centre than Q 3 does. 550 Hz is 100 Hz above the
     * centre, which is inside a Q 3 notch's 150 Hz half-width and outside a
     * Q 8 one's 56 Hz. */
    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 1u,
                      AK_DYN_NOTCH_FFT_POINTS);
    ak_dyn_notch_set_q(&d, 3.0f);
    (void)measure(&d, DN_LOOP_FLIGHT, 450.0, 100.0, 2);
    const double wide = notch_gain_db(&d, 0, DN_LOOP_FLIGHT, 550.0, 100.0,
                                      4000);
    ak_dyn_notch_set_q(&d, 8.0f);
    (void)measure(&d, DN_LOOP_FLIGHT, 450.0, 100.0, 1);
    const double narrow = notch_gain_db(&d, 0, DN_LOOP_FLIGHT, 550.0, 100.0,
                                        4000);
    printf("        550 Hz, 100 Hz off the centre: Q 3 %.1f dB, Q 8 %.1f dB\n",
           wide, narrow);
    expect("a higher Q takes out less away from its centre", narrow > wide);
}

static void test_dn_an_oversized_window_falls_back(void)
{
    static ak_dyn_notch_t d;

    /* `ak_fft_size_ok` would accept 256, and every buffer this module owns is
     * AK_DYN_NOTCH_FFT_POINTS long. Accepting a longer transform here would
     * write past all four of them, so the argument is ignored rather than
     * honoured - and the case is here because the failure it guards against is
     * a heap overrun that no other case in this file would produce. */
    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u, 256u);
    expect("a 256-point window falls back to the module's own",
           d.points == (uint16_t)AK_DYN_NOTCH_FFT_POINTS);

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u, 128u);
    expect("and so does a 128-point one",
           d.points == (uint16_t)AK_DYN_NOTCH_FFT_POINTS);

    /* And the transform still runs at the fallback size, so the guard is a
     * fallback rather than a refusal: a module that quietly stopped working
     * would pass the two checks above. */
    const float centre = measure(&d, DN_LOOP_FLIGHT, 450.0, 100.0, 2);
    printf("        after a 128-point request the transform still finds %.1f Hz\n",
           (double)centre);
    expect("the fallback window still transforms",
           d.transforms == AK_DYN_NOTCH_AXES * 2u && d.axis == 0u);
    expect("and still finds the tone", fabsf(centre - 450.0f) < 15.0f);
}

static void test_dn_says_why_it_is_off(void)
{
    static ak_dyn_notch_t d;

    ak_dyn_notch_init(&d, DN_LOOP_BOOT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("a 1 kHz loop names the rate gate",
           d.enabled == 0u && d.off == (uint8_t)AK_DYN_NOTCH_OFF_RATE);
    expect("and the band it was given is still readable",
           d.min_hz == DN_MIN_HZ && d.max_hz == DN_MAX_HZ);

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, 600.0f, 100.0f, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("a crossed band is refused",
           d.enabled == 0u && d.off == (uint8_t)AK_DYN_NOTCH_OFF_BAND);

    /* Equal is not a band either: a search one bin wide, at a frequency nobody
     * chose, is a notch the configuration did not ask for. */
    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, 300.0f, 300.0f, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("a band whose two ends are equal is refused the same way",
           d.off == (uint8_t)AK_DYN_NOTCH_OFF_BAND);

    /* The rate gate is checked before the band, and a caller that reads `off`
     * gets the reason the module actually acted on rather than one it would
     * have reached next. Both here would refuse; the answer is the rate. */
    ak_dyn_notch_init(&d, DN_LOOP_BOOT, 600.0f, 100.0f, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("with both wrong, the gate is the reason reported",
           d.off == (uint8_t)AK_DYN_NOTCH_OFF_RATE);

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("and a band with width is running",
           d.off == (uint8_t)AK_DYN_NOTCH_RUNNING && d.enabled == 1u);
}

static void test_dn_hardening(void)
{
    static ak_dyn_notch_t d;

    /* Non-finite loop rates and bands are refused safely. */
    ak_dyn_notch_init(&d, (float)NAN, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("NaN loop_hz disables the dynamic notch",
           d.enabled == 0u && d.off == (uint8_t)AK_DYN_NOTCH_OFF_RATE);

    ak_dyn_notch_init(&d, (float)INFINITY, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("+Inf loop_hz disables the dynamic notch",
           d.enabled == 0u && d.off == (uint8_t)AK_DYN_NOTCH_OFF_RATE);

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, -50.0f, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("negative min_hz is refused",
           d.enabled == 0u && d.off == (uint8_t)AK_DYN_NOTCH_OFF_BAND);

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, (float)NAN, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("NaN min_hz is refused",
           d.enabled == 0u && d.off == (uint8_t)AK_DYN_NOTCH_OFF_BAND);

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, (float)INFINITY, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("+Inf max_hz is refused",
           d.enabled == 0u && d.off == (uint8_t)AK_DYN_NOTCH_OFF_BAND);

    /* Band wholly above Nyquist must be refused rather than leaving
     * max_hz < min_hz and first_bin past the mirror. */
    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, 5000.0f, 6000.0f, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("band wholly above Nyquist is refused",
           d.enabled == 0u && d.off == (uint8_t)AK_DYN_NOTCH_OFF_BAND);

    /* Extreme decimation ratio clamps to uint16_t max without UB. */
    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, 0.0f, 0.001f, 1u,
                      AK_DYN_NOTCH_FFT_POINTS);
    expect("tiny max_hz clamps decim_by to 65535 safely",
           d.enabled == 1u && d.decim_by == 65535u &&
           d.first_bin >= 1u && d.last_bin <= d.points / 2u - 1u &&
           d.first_bin <= d.last_bin);

    /* Non-finite Q is ignored; biquad rejects +Inf Q as OFF. */
    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 3u,
                      AK_DYN_NOTCH_FFT_POINTS);
    ak_dyn_notch_set_q(&d, 4.0f);
    ak_dyn_notch_set_q(&d, (float)NAN);
    ak_dyn_notch_set_q(&d, (float)INFINITY);
    ak_dyn_notch_set_q(&d, -(float)INFINITY);
    expect("non-finite Q leaves the configured Q intact", d.q == 4.0f);

    ak_filter_biquad_t bq;
    expect("biquad notch returns OFF for +Inf Q",
           ak_filter_biquad_notch_set(&bq, 300.0f, (float)INFINITY,
                                      1.0f / DN_LOOP_FLIGHT) == AK_FILTER_OFF);

    /* Non-finite gyro samples are dropped without poisoning the window or the
     * engaged notch state. */
    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 2u,
                      AK_DYN_NOTCH_FFT_POINTS);
    (void)measure(&d, DN_LOOP_FLIGHT, 450.0, 100.0, 2);
    expect("engaged notch rejects NaN input cleanly",
           ak_dyn_notch_filter(&d, 0u, (float)NAN) == 0.0f &&
           isfinite(d.notch[0][0].s1) && isfinite(d.notch[0][0].s2));
    expect("engaged notch rejects +Inf input cleanly",
           ak_dyn_notch_filter(&d, 0u, (float)INFINITY) == 0.0f &&
           isfinite(d.notch[0][0].s1) && isfinite(d.notch[0][0].s2));
    expect("subsequent finite sample stays finite after bad input",
           isfinite(ak_dyn_notch_filter(&d, 0u, 1.0f)));

    float bad_gyro[3] = { (float)NAN, 1.0f, 1.0f };
    ak_dyn_notch_push(&d, bad_gyro);
    expect("non-finite gyro sample is not accumulated",
           d.decim == 0u && d.fill[0] == 0u);

    /* Direct non-finite buffer injection is consumed and skipped safely. */
    for (int k = 0; k < AK_DYN_NOTCH_FFT_POINTS; k++) {
        d.buf[0][k] = 1.0f;
    }
    d.buf[0][10] = (float)INFINITY;
    d.fill[0] = AK_DYN_NOTCH_FFT_POINTS;
    d.axis = 0u;
    uint32_t prev_skip = d.skipped;
    expect("poisoned window is skipped cleanly",
           ak_dyn_notch_update(&d, 9000000u) == -1 &&
           d.skipped == prev_skip + 1u && d.fill[0] == 0u &&
           isfinite(d.centre_hz[0][0]));

    /* Huge finite tone (which would overflow re*re) and subnormal tone stay
     * finite and still locate the peak accurately. */
    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 1u,
                      AK_DYN_NOTCH_FFT_POINTS);
    push_tone(&d, window_samples(&d), DN_LOOP_FLIGHT, 450.0, 1e25);
    expect("huge finite tone updates without overflow",
           ak_dyn_notch_update(&d, 1000000u) == 0 && d.have[0] == 1u &&
           isfinite(d.floor) && fabsf(d.centre_hz[0][0] - 450.0f) < d.bin_hz);

    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, DN_MIN_HZ, DN_MAX_HZ, 1u,
                      AK_DYN_NOTCH_FFT_POINTS);
    push_tone(&d, window_samples(&d), DN_LOOP_FLIGHT, 450.0, 1e-25);
    expect("tiny finite tone updates without underflow",
           ak_dyn_notch_update(&d, 1000000u) == 0 && d.have[0] == 1u &&
           isfinite(d.floor) && fabsf(d.centre_hz[0][0] - 450.0f) < d.bin_hz);

    /* Large out-of-band DC energy must not drive the in-band floor negative. */
    ak_dyn_notch_init(&d, DN_LOOP_FLIGHT, 100.0f, 600.0f, 2u,
                      AK_DYN_NOTCH_FFT_POINTS);
    for (int i = 0; i < window_samples(&d); i++) {
        float s = (float)(1000.0 + 0.01 * sin(2.0 * M_PI * 104.0 *
                                              (double)i / (double)DN_LOOP_FLIGHT));
        float g[3] = { s, s, s };
        ak_dyn_notch_push(&d, g);
    }
    (void)ak_dyn_notch_update(&d, 1000000u);
    expect("strong DC never drives noise floor negative",
           isfinite(d.floor) && d.floor >= 0.0f);
}

void test_dyn_notch(void)
{
    test_dn_an_unmeasured_bank_is_a_wire();
    test_dn_a_measured_peak_becomes_a_notch();
    test_dn_the_notch_follows_the_peak();
    test_dn_q_moves_without_restarting_the_notch();
    test_dn_an_oversized_window_falls_back();
    test_dn_says_why_it_is_off();

    test_dn_the_gate();
    test_dn_the_decimation_law();
    test_dn_a_window_and_a_rotation();
    test_dn_finds_a_tone();
    test_dn_finds_two_tones();
    test_dn_interpolates_between_bins();
    test_dn_silence_is_not_a_peak();
    test_dn_drops_rather_than_overwrites();
    test_dn_hardening();
}
