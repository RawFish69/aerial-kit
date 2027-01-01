/*
 * The RPM notch bank, measured rather than asserted.
 *
 * There is no ESC on this bench and no motor may be spun, so nothing here is a
 * statement about an aircraft's vibration. What *can* be measured on a host is
 * the whole of what this module claims: that a number on a wire becomes the
 * motor's mechanical frequency by the law the header states, that a section
 * built at a frequency puts its null there and at the depth the weight says,
 * that the bank survives a frequency the filter library refuses to build a
 * biquad at, and that twelve sections are refreshed inside their deadline.
 *
 * Three kinds of measurement are used, and each is chosen for what it can say:
 *
 *   - **A correlation** with the drive's own sine and cosine, over a whole
 *     number of periods, for anything that is a gain. Every frequency checked
 *     this way is an exact bin of the window (1000 Hz is bin 512 of 4096 at
 *     8 kHz), so the answer is the steady-state gain to about 1e-6 and a
 *     tenth of a decibel is a real bar rather than a tolerance.
 *   - **The settled peak** where the frequency is deliberately *not* a bin (the
 *     3840 Hz ceiling, which is not on the grid at any usable window length).
 *     A notch that deep makes the residual small enough that the peak is the
 *     residual, and what is being asked there is "does it attenuate and does it
 *     stay bounded", not "by how many decibels".
 *   - **A sample-by-sample comparison** where the claim is exact rather than
 *     statistical: below the band's floor the weight is zero, so the output is
 *     the input untouched, bit for bit, and `==` is the right test.
 *
 * The eRPM under all of it is synthesized. That is the honest limit of this
 * file: the arithmetic from eRPM to a notch frequency is checked against
 * `ak_dshot_rpm` and against numbers worked out by hand, and the eRPM arriving
 * over a wire is phase 3.1's problem and is not measured here.
 */

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "tests.h"

#include "../src/core/filter/ak_filter.h"
#include "../src/core/filter/ak_rpm_filter.h"
#include "../src/core/flight/ak_dshot_gcr.h"

/* -std=c11 hides the maths header's pi; this file wants the double-precision one
 * for its reference arithmetic, and AK_PI is the firmware's float. */
#define M_PI 3.14159265358979323846

#define FS     8000.0f
#define DT     (1.0f / FS)

/* A twelve-slot fourteen-pole motor, which is what most of the small motors
 * this airframe would carry are: 30 * 14 = 420 eRPM per mechanical Hz, so
 * 420 000 eRPM is 1000 Hz of rotation and 60 000 rpm. */
#define POLES   14u
#define EPMS   (30.0 * 14.0)   /* eRPM per mechanical Hz */
#define ERPM_1KHZ 420000u

/* The window. Every correlated frequency below is a whole number of periods of
 * this many samples at FS. */
#define NSAMP 4096

/* The band and the depth the default configuration uses, and the number a
 * weight of 0.5 is worth at the centre of its own notch. */
#define MIN_HZ  100.0f
#define FADE_HZ 100.0f
#define Q_NOTCH 3.0f

/* How deep a section at full weight nulls its own centre, and how close a
 * measured depth has to be to the arithmetic for the measurement to be about
 * the filter rather than about the correlation. */
#define NULL_DB   -60.0
#define TOL_DB      0.10

/* ------------------------------------------------------------------ drive --- */

/* One loop iteration: move the bank on and put a sample through it. The two
 * calls are separate in the firmware too, and calling them in this order is
 * what a loop does. */
static float step(ak_rpm_filter_t *r, float x, float y, float z)
{
    float g[3] = { x, y, z };

    ak_rpm_filter_update(r);
    ak_rpm_filter_apply(r, g);
    return g[0];
}

/* The steady-state gain at `hz`, in dB, on axis 0. `hz` must be a whole number
 * of periods of NSAMP samples. */
static double gain_db(ak_rpm_filter_t *r, double hz)
{
    double sum_s = 0.0;
    double sum_c = 0.0;

    for (int i = 0; i < 2 * NSAMP; i++) {
        const double w = 2.0 * M_PI * hz * (double)i / (double)FS;
        const float y = step(r, (float)sin(w), (float)sin(w), (float)sin(w));

        /* The first window is the settle: a notch starts from rest and what is
         * wanted here is what it does once it has arrived. */
        if (i >= NSAMP) {
            sum_s += (double)y * sin(w);
            sum_c += (double)y * cos(w);
        }
    }

    const double amp = 2.0 * sqrt(sum_s * sum_s + sum_c * sum_c) / (double)NSAMP;
    return 20.0 * log10(amp);
}

/* The largest |output| once the section has settled, for a unit sine at `hz`.
 * Used where the frequency is deliberately off the correlation grid. */
static double settled_peak(ak_rpm_filter_t *r, double hz, int settle, int run)
{
    double peak = 0.0;

    for (int i = 0; i < settle + run; i++) {
        const double w = 2.0 * M_PI * hz * (double)i / (double)FS;
        const float y = step(r, (float)sin(w), (float)sin(w), (float)sin(w));

        if (i >= settle && fabs((double)y) > peak) {
            peak = fabs((double)y);
        }
    }
    return peak;
}

/* Exactly as many update calls as it takes to walk the bank once, so the
 * counters afterwards are one per section and not one per call. */
static void refresh(ak_rpm_filter_t *r)
{
    const unsigned notches = (unsigned)r->motors * (unsigned)r->harmonics;
    const unsigned calls =
        (notches + r->updates_per_call - 1u) / r->updates_per_call;

    for (unsigned i = 0; i < calls; i++) {
        ak_rpm_filter_update(r);
    }
}

/* Tell the bank one motor is turning at `hz` mechanical, in the unit the wire
 * uses, and refresh the whole bank so every section has seen it. */
static void spin(ak_rpm_filter_t *r, unsigned motor, double hz)
{
    ak_rpm_filter_set_erpm(r, (uint8_t)motor, (uint32_t)(hz * EPMS + 0.5), 1);
    refresh(r);
}

/* ------------------------------------------------------------ the law ------ */

/* The one arithmetic that turns a wire's number into a frequency. It is checked
 * against `ak_dshot_rpm`, which is the same law read the other way - not against
 * a constant, because a constant here would be this test agreeing with itself. */
static void the_frequency_law(void)
{
    ak_rpm_filter_t r;

    ak_rpm_filter_init(&r, FS, 1u, POLES, 3u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);

    /* Nothing has been read, so there is nothing to report. */
    expect("an unread motor's first notch reads 0 Hz",
           ak_rpm_filter_notch_hz(&r, 0u, 0u) == 0.0f);

    /* 420 000 eRPM on a fourteen-pole motor, worked out by hand and then by
     * the DShot module's own rpm law: rpm = erpm * 2 / poles = 60 000, and
     * 60 000 rpm is 1000 turns a second. */
    ak_rpm_filter_set_erpm(&r, 0u, ERPM_1KHZ, 1);
    refresh(&r);

    const float hz0 = ak_rpm_filter_notch_hz(&r, 0u, 0u);
    const uint32_t rpm = ak_dshot_rpm(ERPM_1KHZ, POLES);

    printf("  %u eRPM over %u poles: ak_dshot_rpm says %u rpm, "
           "the bank says %.4f Hz\n",
           ERPM_1KHZ, POLES, rpm, (double)hz0);

    expect("the DShot rpm law agrees: 60 000 rpm",
           rpm == 60000u);
    expect("the bank's first notch is at the motor's own frequency",
           fabs((double)hz0 - 1000.0) < 0.1);

    /* Decision 2: the harmonics are the fundamental, twice it and three times
     * it. Checked rather than assumed, because a bank that put them at 2f and
     * 4f would still look plausible on a spectrum plot. */
    expect("the second notch is at twice the motor's frequency",
           fabs((double)ak_rpm_filter_notch_hz(&r, 0u, 1u) - 2000.0) < 0.2);
    expect("and the third at three times it",
           fabs((double)ak_rpm_filter_notch_hz(&r, 0u, 2u) - 3000.0) < 0.3);

    /* The same for a motor whose frequency is not a round number: 200 000 eRPM
     * is 200000/420 = 476.1905 Hz, which is not a number anyone would pick. */
    ak_rpm_filter_set_erpm(&r, 0u, 200000u, 1);
    refresh(&r);
    printf("  200 000 eRPM is %.4f Hz, and twice it is %.4f Hz\n",
           (double)ak_rpm_filter_notch_hz(&r, 0u, 0u),
           (double)ak_rpm_filter_notch_hz(&r, 0u, 1u));
    expect("an odd frequency lands where the law puts it",
           fabs((double)ak_rpm_filter_notch_hz(&r, 0u, 0u) - 200000.0 / EPMS) <
               0.1);

    /* Out-of-range indices answer zero instead of reading past the bank. */
    expect("a harmonic past the configured count reads 0 Hz",
           ak_rpm_filter_notch_hz(&r, 0u, 3u) == 0.0f);
    expect("and a motor past the configured count does too",
           ak_rpm_filter_notch_hz(&r, 1u, 0u) == 0.0f);
}

/* ----------------------------------------------------------- the fade ------ */

/*
 * Decision 3, at the four points that define the law: nothing at the floor, a
 * half at half the fade, everything at the top of the fade, and nothing again
 * once the frequency has been clamped *up* onto the floor.
 *
 * The clamp is the half of it that is easy to get wrong. A fade applied before
 * the clamp would read a negative margin below the floor and produce a negative
 * depth - a notch that *amplifies*, which is a filter nobody asked for.
 */
static void the_fade(void)
{
    ak_rpm_filter_t r;

    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, 200.0f, 100.0f, Q_NOTCH, 0.0f);

    spin(&r, 0u, 250.0);
    printf("  motor at 250 Hz, floor 200, fade 100: depth %.6f\n",
           (double)ak_rpm_filter_notch_weight(&r, 0u, 0u));
    expect("half way up the fade is half depth",
           fabs((double)ak_rpm_filter_notch_weight(&r, 0u, 0u) - 0.5) < 1e-3);
    expect("and the notch is at the motor, not on the floor",
           fabs((double)ak_rpm_filter_notch_hz(&r, 0u, 0u) - 250.0) < 0.1);
    expect("no clamp was counted", r.min_clamps == 0u && r.max_clamps == 0u);

    spin(&r, 0u, 300.0);
    expect("at the top of the fade the notch is at full depth",
           fabs((double)ak_rpm_filter_notch_weight(&r, 0u, 0u) - 1.0) < 1e-6);
    expect("and that is where the band's floor stops mattering",
           r.min_clamps == 0u);

    /* On the floor the depth is zero, to within the float rounding that decides
     * which side of `min_hz` the converted eRPM lands on - 200 Hz arrives as
     * `84000 * (1/420)` and that is not exactly 200. */
    spin(&r, 0u, 200.0);
    printf("  motor on the floor: the bank reads %.6f Hz, depth %.3e\n",
           (double)ak_rpm_filter_notch_hz(&r, 0u, 0u),
           (double)ak_rpm_filter_notch_weight(&r, 0u, 0u));
    expect("on the floor itself the depth is zero",
           ak_rpm_filter_notch_weight(&r, 0u, 0u) < 1e-5f);

    const uint32_t clamps_before = r.min_clamps;

    spin(&r, 0u, 150.0);
    expect("a motor below the floor is clamped up onto it",
           fabs((double)ak_rpm_filter_notch_hz(&r, 0u, 0u) - 200.0) < 0.1);
    expect("with no depth, and not a negative one",
           ak_rpm_filter_notch_weight(&r, 0u, 0u) == 0.0f);
    expect("and the clamp is counted rather than left to be discovered",
           r.min_clamps == clamps_before + 1u);
    expect("while the ceiling's counter stays at nothing",
           r.max_clamps == 0u);

    /* And the exactness that the zero depth is worth: the section is still
     * applied - that is decision 8's deliberate exception, so its state keeps
     * running - but subtracting zero from the input leaves the input. */
    {
        int identical = 1;

        for (int i = 0; i < 2000; i++) {
            const double w = 2.0 * M_PI * 150.0 * (double)i / (double)FS;
            const float x = (float)sin(w);
            const float y = step(&r, x, 0.0f, 0.0f);

            if (y != x) {
                identical = 0;
                break;
            }
        }
        expect("a notch at zero depth passes its input through bit for bit",
               identical);
    }
    expect("and it is still being applied, so its state keeps running",
           r.passes > 0u);
}

/* ------------------------------------------------------- the depth law ----- */

/*
 * Decision 7: the weight is a depth, so the gain at the centre is `1 - weight`
 * and a harmonic configured at 50 % is a -6.02 dB notch and not a bypassed one.
 * This is the claim that makes every number in the reference's parameter table
 * mean what it says, so it is measured against the consumer's own arithmetic
 * rather than against a constant: `20 * log10(1 - w)`.
 */
static void the_depth_law(void)
{
    ak_rpm_filter_t r;
    double db;

    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    spin(&r, 0u, 1000.0);

    expect("a 1000 Hz motor puts its first notch at 1000 Hz",
           fabs((double)ak_rpm_filter_notch_hz(&r, 0u, 0u) - 1000.0) < 0.1);
    expect("at full depth", ak_rpm_filter_notch_weight(&r, 0u, 0u) == 1.0f);

    db = gain_db(&r, 1000.0);
    printf("  full depth at the centre: %.2f dB (a null)\n", db);
    expect("full depth nulls its own centre", db < NULL_DB);

    /* The notch's skirt, which is a fact about Q and not a defect: a Q of 3
     * means a bandwidth of centre/3 - 333 Hz on a 1000 Hz notch - so an octave
     * down is inside the skirt and two octaves down is on its edge. Both
     * numbers are printed because the bar has to be one the filter can meet:
     * an octave below measures about a fifth of a decibel and two octaves
     * below about a thirtieth, so a bar at a hundredth of a decibel two
     * octaves down is a bar nothing could pass, and a bar at a decibel would
     * pass a bank that was filtering the whole band. The bar below is the
     * second-octave number with room, and it is the tightest that is honest. */
    db = gain_db(&r, 500.0);
    printf("  an octave below the notch: %.4f dB\n", db);
    db = gain_db(&r, 250.0);
    printf("  two octaves below it: %.4f dB\n", db);
    expect("two octaves below the notch the band is essentially left alone",
           fabs(db) < 0.05);

    /* Half depth. The reference's arithmetic says -6.0206 dB and this is the
     * measurement of it. */
    ak_rpm_filter_set_weight(&r, 0u, 0.5f);
    spin(&r, 0u, 1000.0);
    expect("half weight rebuilds the section at half depth",
           fabs((double)ak_rpm_filter_notch_weight(&r, 0u, 0u) - 0.5) < 1e-6);

    db = gain_db(&r, 1000.0);
    printf("  half depth at the centre: %.4f dB, against 20*log10(1-0.5) = "
           "%.4f dB\n", db, 20.0 * log10(0.5));
    expect("half depth is 20*log10(1 - weight) dB at the centre",
           fabs(db - 20.0 * log10(0.5)) < TOL_DB);

    /* A quarter. */
    ak_rpm_filter_set_weight(&r, 0u, 0.25f);
    spin(&r, 0u, 1000.0);
    db = gain_db(&r, 1000.0);
    printf("  quarter depth at the centre: %.4f dB, against %.4f dB\n",
           db, 20.0 * log10(0.75));
    expect("and so is a quarter",
           fabs(db - 20.0 * log10(0.75)) < TOL_DB);

    /* Zero weight is decision 8's skip: not applied at all, so the gain is
     * exactly one and the section's state is not even read. */
    ak_rpm_filter_set_weight(&r, 0u, 0.0f);
    spin(&r, 0u, 1000.0);
    db = gain_db(&r, 1000.0);
    printf("  a harmonic at zero weight: %.4f dB (bypassed)\n", db);
    expect("a harmonic configured at zero is bypassed",
           fabs(db) < 0.01);
}

/*
 * Decision 1: one coefficient set per (motor, harmonic) and one *state* per
 * axis underneath it. A bank that shared one set of states across the three
 * axes would leak a tone on one axis into the other two, which no other test
 * here would notice - every other case drives all three axes identically.
 */
static void the_axes_are_separate(void)
{
    ak_rpm_filter_t r;

    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    spin(&r, 0u, 1000.0);

    int quiet = 1;

    for (int i = 0; i < 2 * NSAMP; i++) {
        const double w = 2.0 * M_PI * 1000.0 * (double)i / (double)FS;
        float g[3] = { (float)sin(w), 0.0f, 0.0f };

        ak_rpm_filter_update(&r);
        ak_rpm_filter_apply(&r, g);

        if (g[1] != 0.0f || g[2] != 0.0f) {
            quiet = 0;
            break;
        }
    }
    expect("a tone on one axis leaves the other two exactly alone", quiet);
}

/*
 * Two motors, two frequencies, one pass - which is the whole point of a bank
 * rather than a notch. Both tones go in and both come out small; the control is
 * a bank told about only one of them, where the other tone has to arrive
 * untouched at its own amplitude.
 */
static void two_motors(void)
{
    ak_rpm_filter_t r;

    /* Only motor 0 is told to the bank, so the 2000 Hz tone is a bystander. */
    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    spin(&r, 0u, 1000.0);

    {
        double s1 = 0.0, c1 = 0.0, s2 = 0.0, c2 = 0.0;

        for (int i = 0; i < 2 * NSAMP; i++) {
            const double w1 = 2.0 * M_PI * 1000.0 * (double)i / (double)FS;
            const double w2 = 2.0 * M_PI * 2000.0 * (double)i / (double)FS;
            const float x = (float)(0.5 * sin(w1) + 0.5 * sin(w2));
            const float y = step(&r, x, 0.0f, 0.0f);

            if (i >= NSAMP) {
                s1 += (double)y * sin(w1);
                c1 += (double)y * cos(w1);
                s2 += (double)y * sin(w2);
                c2 += (double)y * cos(w2);
            }
        }

        const double a1 = 2.0 * sqrt(s1 * s1 + c1 * c1) / (double)NSAMP;
        const double a2 = 2.0 * sqrt(s2 * s2 + c2 * c2) / (double)NSAMP;

        printf("  a bank told about 1000 Hz only: 1000 Hz residual %.3f dB, "
               "2000 Hz survives at %.4f of its amplitude\n",
               20.0 * log10(a1), a2);
        expect("the tone the bank was told about is nulled",
               20.0 * log10(a1) < NULL_DB);
        /* Not *untouched*: the 1000 Hz notch's own skirt is 0.12 dB at
         * 2000 Hz, which is the 1.4 % below. What is being checked is that the
         * bank took out the tone it was told about and did not take out the
         * other one - a bar at 98 % of the amplitude says exactly that. */
        expect("and the tone it was not told about comes through nearly whole",
               a2 > 0.49);
    }

    /* Now both motors, both frequencies. */
    ak_rpm_filter_init(&r, FS, 2u, POLES, 1u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    spin(&r, 0u, 1000.0);
    spin(&r, 1u, 2000.0);

    {
        double s1 = 0.0, c1 = 0.0, s2 = 0.0, c2 = 0.0;

        for (int i = 0; i < 2 * NSAMP; i++) {
            const double w1 = 2.0 * M_PI * 1000.0 * (double)i / (double)FS;
            const double w2 = 2.0 * M_PI * 2000.0 * (double)i / (double)FS;
            const float x = (float)(0.5 * sin(w1) + 0.5 * sin(w2));
            const float y = step(&r, x, 0.0f, 0.0f);

            if (i >= NSAMP) {
                s1 += (double)y * sin(w1);
                c1 += (double)y * cos(w1);
                s2 += (double)y * sin(w2);
                c2 += (double)y * cos(w2);
            }
        }

        const double a1 = 2.0 * sqrt(s1 * s1 + c1 * c1) / (double)NSAMP;
        const double a2 = 2.0 * sqrt(s2 * s2 + c2 * c2) / (double)NSAMP;

        printf("  both motors, one pass: 1000 Hz %.2f dB, 2000 Hz %.2f dB\n",
               20.0 * log10(a1), 20.0 * log10(a2));
        expect("two motors are nulled in the same pass",
               20.0 * log10(a1) < NULL_DB && 20.0 * log10(a2) < NULL_DB);
    }
}

/* ---------------------------------------------------------- the ceiling ---- */

/*
 * Decision 6, which is the one decision this module makes *against* the filter
 * library, and it is measured rather than argued.
 *
 * The library stops at a quarter of the sample rate. The claim is that this is
 * the wrong ceiling for a TPT notch and that a high-KV motor's third harmonic
 * needs the higher one, so the test does three things: it asks the library what
 * it does with a 3840 Hz notch on an 8 kHz loop, it asks this module for the
 * same notch, and it sweeps the whole band checking nothing blows up.
 */
static void the_ceiling(void)
{
    ak_rpm_filter_t r;
    ak_filter_biquad_t bq;

    /* The library's answer first, as a measurement of the contrast rather than
     * as a claim about it. `AK_FILTER_CUTOFF_MAX_RATIO / DT` is 1999.99 in
     * single precision and not 2000 exactly - which is itself worth printing,
     * because it is the same rounding that makes "the ceiling" a number to
     * compare with a tolerance and never with `==`. */
    const float lib_max_hz = AK_FILTER_CUTOFF_MAX_RATIO / DT;

    ak_filter_biquad_notch_init(&bq, 3840.0f, Q_NOTCH, DT);
    printf("  a library biquad notch asked for 3840 Hz on an 8 kHz loop "
           "answers %.2f Hz (the library's ceiling is %.2f Hz)\n",
           2000.0, (double)lib_max_hz);
    expect("the library's ceiling is a quarter of the sample rate",
           fabs((double)lib_max_hz - 2000.0) < 1.0);
    expect("so a 3840 Hz biquad is not the filter that was asked for",
           ak_filter_biquad_notch_set(&bq, 3840.0f, Q_NOTCH, DT) ==
               AK_FILTER_CLAMPED);

    /* This module's answer: the same notch, built, and pulling 3840 Hz out.
     * 5000 Hz on the motor puts the *first* harmonic past the ceiling, so the
     * notch is clamped onto it and the clamp is counted. */
    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    expect("the ceiling is 0.48 of the sample rate, not a quarter",
           fabs((double)r.max_hz - 3840.0) < 0.01);

    spin(&r, 0u, 5000.0);
    printf("  the same notch here is at %.2f Hz, after %u rebuild(s) and "
           "%u clamp(s)\n",
           (double)ak_rpm_filter_notch_hz(&r, 0u, 0u), r.updates,
           r.max_clamps);
    expect("the bank clamps it onto the ceiling rather than refusing",
           fabs((double)ak_rpm_filter_notch_hz(&r, 0u, 0u) - 3840.0) < 0.5);
    expect("and counts one clamp per rebuild, which is one here",
           r.updates == 1u && r.max_clamps == 1u);

    {
        const double peak = settled_peak(&r, 3840.0, 4000, 4000);

        printf("  a 3840 Hz tone into it settles at a peak of %.6f "
               "(from 1.0)\n", peak);
        expect("a notch at 0.48 of the sample rate still attenuates",
               peak < 0.05);
    }

    /* Two sweeps, because "bounded" needs a signal that is not being nulled.
     *
     * The first puts the notch on each frequency in turn and drives that
     * frequency - the attenuation, all the way up the band. It stops short of
     * the ceiling at 0.48 of the sample rate (3840 Hz here) because *above* it
     * the bank cannot aim: `notch_aim` clamps, so a tone at 3900 Hz is met by a
     * notch at 3840 Hz that is 60 Hz away, and a notch this narrow leaves it
     * nearly whole - which is the clamp's cost and is measured as such in the
     * ceiling group above, not a nulling claim to be asserted here. The second
     * drives
     * broadband noise into a bank whose sections are spread across the whole
     * band, which is the case a section that grows without bound fails: a
     * direct-form filter with a cutoff too close to Nyquist does not go quiet,
     * it accumulates, and the only sign of it is that the output keeps
     * climbing. A fixed pseudo-random sequence rather than `rand`, so a
     * failure is the same failure on every machine. */
    {
        int attenuating = 1;
        double worst_attenuation = 0.0;
        double worst_hz = 0.0;

        for (double hz = 100.0; hz <= 3800.0; hz += 100.0) {
            ak_rpm_filter_t s;

            ak_rpm_filter_init(&s, FS, 1u, POLES, 1u, 50.0f, 50.0f, Q_NOTCH,
                               0.0f);
            spin(&s, 0u, hz);

            const double peak = settled_peak(&s, hz, 4000, 4000);

            if (peak > worst_attenuation) {
                worst_attenuation = peak;
                worst_hz = hz;
            }
            if (!(peak < 0.05)) {
                attenuating = 0;
            }
        }

        printf("  swept 100..3800 Hz, notch and tone on each: worst settled "
               "peak %.6f at %.0f Hz\n", worst_attenuation, worst_hz);
        expect("every centre from the floor to the ceiling nulls its own tone",
               attenuating);
    }

    {
        int bounded = 1;
        double worst = 0.0;
        unsigned lcg = 12345u;

        ak_rpm_filter_init(&r, FS, 1u, POLES, 3u, MIN_HZ, FADE_HZ, Q_NOTCH,
                           0.0f);
        /* A motor whose three harmonics are 3000, 6000 and 9000 Hz: the last
         * two are past the ceiling and are clamped onto it, so this bank has
         * its sections as high as they go. */
        spin(&r, 0u, 3000.0);
        printf("  three harmonics from a 3000 Hz motor: %.1f, %.1f, %.1f Hz\n",
               (double)ak_rpm_filter_notch_hz(&r, 0u, 0u),
               (double)ak_rpm_filter_notch_hz(&r, 0u, 1u),
               (double)ak_rpm_filter_notch_hz(&r, 0u, 2u));

        for (int i = 0; i < 40000; i++) {
            lcg = lcg * 1103515245u + 12345u;
            const float x = (lcg & 0x8000u) ? 1.0f : -1.0f;
            const float y = step(&r, x, x, x);

            if (fabs((double)y) > worst) {
                worst = fabs((double)y);
            }
            if (!(fabs((double)y) < 3.0)) {
                bounded = 0;
            }
        }
        printf("  40 000 samples of broadband noise into it: worst |out| "
               "%.4f (from |in| 1)\n", worst);
        expect("a bank at the ceiling driven with noise stays bounded",
               bounded);
    }
}

/* ------------------------------------------------------------ the spread --- */

/*
 * Decision 9: the bank is refreshed inside AK_RPM_FILTER_UPDATE_US and not in
 * one iteration. The numbers are checked at the three loop rates that matter -
 * the flight rate, the boot rate, and a fast one - because the arithmetic
 * divides by the period and the three land on different sides of one.
 */
static void the_spread(void)
{
    ak_rpm_filter_t r;
    static const float rates[3] = { 8000.0f, 1000.0f, 32000.0f };
    static const char *names[3] = { "8 kHz", "1 kHz", "32 kHz" };
    static const unsigned want[3] = { 2u, 12u, 1u };

    for (int i = 0; i < 3; i++) {
        ak_rpm_filter_init(&r, rates[i], 4u, POLES, 3u, 50.0f, 50.0f,
                           Q_NOTCH, 0.0f);
        printf("  %s: %u of 12 sections per call\n",
               names[i], (unsigned)r.updates_per_call);
        expect("the per-call count is the reference's ceiling",
               r.updates_per_call == want[i]);

        const unsigned per_call = r.updates_per_call;
        const unsigned calls = (12u + per_call - 1u) / per_call;

        for (unsigned c = 0; c < calls; c++) {
            ak_rpm_filter_update(&r);
        }
        expect("one deadline's worth of calls refreshes the whole bank",
               r.updates == 12u);
        expect("and the pointer comes back to the first section",
               r.motor == 0u && r.harmonic == 0u);

        /* The cost, as a number rather than a claim: the calls it took times
         * the period, against the deadline. */
        const double us = (double)calls * (1000000.0 / (double)rates[i]);
        printf("    %u call(s) x %.2f us = %.1f us, against a %u us deadline\n",
               calls, 1000000.0 / (double)rates[i], us,
               (unsigned)AK_RPM_FILTER_UPDATE_US);
        expect("which is inside the deadline", us <= 1000.0);
    }

    /* One section is one call wherever the deadline is shorter than the bank,
     * and a bank smaller than the deadline takes the whole bank at once. */
    ak_rpm_filter_init(&r, 8000.0f, 1u, POLES, 1u, 50.0f, 50.0f, Q_NOTCH, 0.0f);
    expect("one section is one update per call", r.updates_per_call == 1u);

    /* And the floor of the arithmetic: below about 1 kHz a deadline is shorter
     * than one iteration, so there is nothing to spread over and the whole bank
     * goes in one call. This is the branch the `per_call > notches` clamp
     * exists for, and at 500 Hz the quotient is 24 - two whole banks' worth -
     * without it. */
    ak_rpm_filter_init(&r, 500.0f, 4u, POLES, 3u, 50.0f, 50.0f, Q_NOTCH, 0.0f);
    printf("  500 Hz: %u of 12 sections per call, and a deadline is %.0f us "
           "against a %.0f us period\n",
           (unsigned)r.updates_per_call, (double)AK_RPM_FILTER_UPDATE_US,
           1000000.0 / 500.0);
    expect("below the deadline's own rate the whole bank goes at once",
           r.updates_per_call == 12u);
    expect("so one call refreshes everything",
           ak_rpm_filter_update(&r) == 12u && r.updates == 12u);
}

/*
 * Decision 8's other half: a harmonic configured at zero weight is skipped by
 * the update *as well as* by the apply, so the deadline's budget is spent on
 * sections that do something.
 */
static void zero_weight_is_skipped(void)
{
    ak_rpm_filter_t r;

    ak_rpm_filter_init(&r, FS, 1u, POLES, 2u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    ak_rpm_filter_set_weight(&r, 1u, 0.0f);
    expect("the second harmonic's weight is zero",
           r.weights[1] == 0.0f);

    spin(&r, 0u, 1000.0);

    printf("  one motor, two harmonics, one of them at zero weight: "
           "%u section rebuild(s)\n", r.updates);
    expect("only the harmonic with a weight is rebuilt", r.updates == 1u);
    expect("the skipped harmonic's section was never aimed at the motor",
           ak_rpm_filter_notch_weight(&r, 0u, 1u) == 0.0f);
    expect("and the one with a weight was",
           ak_rpm_filter_notch_weight(&r, 0u, 0u) == 1.0f);

    /* The skipped section is where `ak_rpm_filter_init` left it - parked on the
     * floor - which is how "never aimed" is visible from outside. A harmonic
     * skipped only in `apply` would have been built at 2000 Hz here and would
     * read as such. */
    printf("  and its section is still parked on the floor at %.2f Hz, not "
           "at the 2000 Hz it would have been aimed at\n",
           (double)ak_rpm_filter_notch_hz(&r, 0u, 1u));
    expect("so it is still where the init left it",
           fabs((double)ak_rpm_filter_notch_hz(&r, 0u, 1u) - (double)MIN_HZ) < 0.1);

    /* Turning it back on aims it at the motor on the next pass, which is what
     * makes the skip a configuration fact rather than a latch. */
    /* `updates` is a running count of section rebuilds and not a per-pass one,
     * so the second half is stated against the count where the skip left it. */
    const uint32_t rebuilt = r.updates;

    ak_rpm_filter_set_weight(&r, 1u, 1.0f);
    spin(&r, 0u, 1000.0);
    expect("setting the weight back aims the section at the motor",
           fabs((double)ak_rpm_filter_notch_hz(&r, 0u, 1u) - 2000.0) < 0.2);
    expect("at full depth, with the pass now rebuilding both harmonics",
           r.notch[0][1].w == 1.0f && r.updates == rebuilt + 2u);

    /* The skip must not stop the walk. A bank with a second motor still has to
     * reach that motor's sections, and this is the case that tells the two
     * designs apart: advancing the round-robin pointer only when a section was
     * rebuilt leaves the walk parked on the skipped harmonic for good, and the
     * second motor's notch is then never aimed at anything - it stays where
     * `init` parked it. Nothing else in this file has a skipped harmonic and a
     * second motor at the same time, so nothing else could see it. */
    {
        ak_rpm_filter_t t;

        ak_rpm_filter_init(&t, FS, 2u, POLES, 2u, MIN_HZ, FADE_HZ, Q_NOTCH,
                           0.0f);
        ak_rpm_filter_set_weight(&t, 1u, 0.0f);
        spin(&t, 0u, 1000.0);
        spin(&t, 1u, 2000.0);

        printf("  two motors, harmonic 2 at zero weight: motor 1's first notch "
               "is at %.2f Hz, motor 2's at %.2f Hz\n",
               (double)ak_rpm_filter_notch_hz(&t, 0u, 0u),
               (double)ak_rpm_filter_notch_hz(&t, 1u, 0u));
        expect("a skipped harmonic does not stop the walk to the next motor",
               fabs((double)ak_rpm_filter_notch_hz(&t, 1u, 0u) - 2000.0) < 0.2);
    }
}

/* ------------------------------------------------------- read and hold ----- */

/*
 * Decisions 4 and 5: the reported frequency is low-passed before it moves a
 * notch, and a reply that does not decode holds the last good reading instead
 * of driving the notch to zero.
 *
 * The low-pass is checked against the library's own coefficient rather than
 * against a constant, which is the same discipline test_filter.c applies: the
 * number a filter produces is not the point, the number its coefficients
 * describe is.
 */
static void read_and_hold(void)
{
    ak_rpm_filter_t r;

    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, MIN_HZ, FADE_HZ, Q_NOTCH, 100.0f);

    /* The first reading primes the section rather than walking up to it from
     * zero, so the notch starts where the motor is. */
    ak_rpm_filter_set_erpm(&r, 0u, ERPM_1KHZ, 1);
    expect("the first reading is not low-passed up from zero",
           fabs((double)r.motor_hz[0] - 1000.0) < 0.1);

    /* A second reading is: the step from 1000 Hz to 0 Hz comes out as one
     * coefficient's worth of the way there. */
    ak_rpm_filter_set_erpm(&r, 0u, 0u, 1);
    {
        const ak_filter_pt1_t *f = &r.freq_lpf[0];
        const double alpha = (double)(1.0f - f->p) / 2.0;
        const double want = 1000.0 * (1.0 - alpha);

        printf("  a step from 1000 Hz to 0: the bank reads %.3f Hz, and its "
               "own low-pass coefficient says %.3f Hz\n",
               (double)r.motor_hz[0], want);
        expect("the next reading moves through the low-pass, not past it",
               fabs((double)r.motor_hz[0] - want) < 0.5);
    }

    /* And an invalid reply changes nothing at all. */
    {
        const float held = r.motor_hz[0];

        for (int i = 0; i < 7; i++) {
            ak_rpm_filter_set_erpm(&r, 0u, 0u, 0);
        }
        expect("an unreadable reply holds the last good frequency",
               r.motor_hz[0] == held);
        expect("and is counted, so a silent motor is visible",
               r.invalid[0] == 7u);
        expect("the other motors' counters are untouched",
               r.invalid[1] == 0u && r.invalid[3] == 0u);
    }

    /* A stopped motor is a *valid* reading of zero and drives the frequency
     * down like any other - the fade then takes the notch out on its own. */
    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    spin(&r, 0u, 1000.0);
    for (int i = 0; i < 400; i++) {
        ak_rpm_filter_set_erpm(&r, 0u, 0u, 1);
    }
    spin(&r, 0u, 0.0);
    printf("  a stopped motor: the frequency follows it down to %.4f Hz, "
           "the notch ends up on the floor at %.2f Hz with depth %.4f\n",
           (double)r.motor_hz[0],
           (double)ak_rpm_filter_notch_hz(&r, 0u, 0u),
           (double)ak_rpm_filter_notch_weight(&r, 0u, 0u));
    expect("a valid reading of zero is followed all the way down",
           r.motor_hz[0] == 0.0f);
    expect("where the floor catches the notch and the fade takes its depth out",
           fabs((double)ak_rpm_filter_notch_hz(&r, 0u, 0u) - (double)MIN_HZ) < 0.1);
    expect("and the holds were not counted as failures", r.invalid[0] == 0u);
}

/* --------------------------------------------------------- the refusals ---- */

/*
 * Every way this module can be configured into having nothing to do, and the
 * one that is not obvious: a floor at or above the ceiling, which is refused
 * because the sections divide by the cosine and a frequency above half the
 * sample rate is a negative one.
 */
static void the_refusals(void)
{
    ak_rpm_filter_t r;
    float g[3];

    ak_rpm_filter_init(&r, FS, 0u, POLES, 3u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    expect("no motors is nothing to filter", r.enabled == 0u);
    expect("and it says so", r.off == (uint8_t)AK_RPM_FILTER_OFF_COUNT);

    ak_rpm_filter_init(&r, FS, 4u, POLES, 0u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    expect("no harmonics is nothing to filter", r.enabled == 0u);
    expect("and it says so the same way",
           r.off == (uint8_t)AK_RPM_FILTER_OFF_COUNT);

    /* The band refusals. */
    ak_rpm_filter_init(&r, FS, 1u, 1u, 1u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    expect("a pole count below two is not a motor", r.enabled == 0u);
    expect("and that is a band refusal",
           r.off == (uint8_t)AK_RPM_FILTER_OFF_BAND);

    ak_rpm_filter_init(&r, 0.0f, 1u, POLES, 1u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    expect("a loop rate of zero is refused", r.enabled == 0u);

    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, 0.0f, FADE_HZ, Q_NOTCH, 0.0f);
    expect("a floor of zero is refused", r.enabled == 0u);

    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, MIN_HZ, -1.0f, Q_NOTCH, 0.0f);
    expect("a negative fade is refused", r.enabled == 0u);

    /* The reachable case the refusal exists for. 5000 Hz is a perfectly
     * ordinary floor for someone to type and 5000 is above 0.48 * 8000 = 3840;
     * without the refusal every section would be built from a negative cosine,
     * and a section that alternates instead of filtering reports nothing. */
    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, 5000.0f, FADE_HZ, Q_NOTCH, 0.0f);
    printf("  a 5000 Hz floor on an 8 kHz loop (ceiling 3840): enabled %u, "
           "off %u\n", r.enabled, r.off);
    expect("a floor above the ceiling is refused, not clamped",
           r.enabled == 0u &&
           r.off == (uint8_t)AK_RPM_FILTER_OFF_BAND);

    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, 3840.0f, FADE_HZ, Q_NOTCH, 0.0f);
    expect("and so is a floor exactly on the ceiling, which has no width",
           r.enabled == 0u);

    /* A fade of zero is legal: it is a step at the floor. */
    ak_rpm_filter_init(&r, FS, 1u, POLES, 1u, MIN_HZ, 0.0f, Q_NOTCH, 0.0f);
    expect("a fade of zero is a step and is allowed", r.enabled == 1u);

    /* Everything disabled means every call is a no-op, and the two that could
     * quietly do something are checked. */
    ak_rpm_filter_init(&r, FS, 0u, POLES, 3u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    g[0] = 1.0f;
    g[1] = -2.0f;
    g[2] = 3.0f;
    ak_rpm_filter_apply(&r, g);
    expect("a module with nothing to filter passes its gyro through",
           g[0] == 1.0f && g[1] == -2.0f && g[2] == 3.0f);
    expect("and updates nothing", ak_rpm_filter_update(&r) == 0u);
    expect("and reports no notch", ak_rpm_filter_notch_hz(&r, 0u, 0u) == 0.0f);
    expect("and no depth", ak_rpm_filter_notch_weight(&r, 0u, 0u) == 0.0f);

    ak_rpm_filter_set_erpm(&r, 0u, ERPM_1KHZ, 1);
    expect("a reading into a disabled module changes nothing",
           r.motor_hz[0] == 0.0f);
    ak_rpm_filter_set_erpm(&r, 0u, 0u, 0);
    expect("but holds are still counted, so a silent motor is visible",
           r.invalid[0] == 1u);

    /* Counts are clamped instead of being written past the bank. */
    ak_rpm_filter_init(&r, FS, 9u, POLES, 9u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    expect("more motors than the bank holds is clamped to the bank",
           r.motors == AK_RPM_FILTER_MOTOR_MAX);
    expect("and so is more harmonics",
           r.harmonics == AK_RPM_FILTER_HARMONIC_MAX);
    ak_rpm_filter_set_erpm(&r, 9u, ERPM_1KHZ, 1);
    expect("a motor index past the bank is ignored, not written past",
           r.motor_hz[3] == 0.0f);

    /* The weight setter's own guards, including the NaN that a
     * `weight < 0` test would let through. */
    ak_rpm_filter_init(&r, FS, 1u, POLES, 3u, MIN_HZ, FADE_HZ, Q_NOTCH, 0.0f);
    ak_rpm_filter_set_weight(&r, 3u, 0.25f);
    expect("a harmonic past the bank's count is ignored", r.weights[2] == 1.0f);
    ak_rpm_filter_set_weight(&r, 0u, -0.25f);
    expect("a negative weight is refused", r.weights[0] == 1.0f);
    ak_rpm_filter_set_weight(&r, 0u, 1.25f);
    expect("a weight above one is refused", r.weights[0] == 1.0f);
    ak_rpm_filter_set_weight(&r, 0u, nanf(""));
    expect("and a NaN weight is refused, not stored", r.weights[0] == 1.0f);
    ak_rpm_filter_set_weight(&r, 0u, 0.0f);
    expect("while a weight inside the range is kept", r.weights[0] == 0.0f);
}

void test_rpm_filter(void)
{
    printf("\nthe law that turns an eRPM into a frequency\n");
    the_frequency_law();

    printf("\nand the fade that takes a notch out below the floor\n");
    the_fade();

    printf("\nand the depth a harmonic is running at\n");
    the_depth_law();

    printf("\nand the three axes' states, which are three\n");
    the_axes_are_separate();

    printf("\ntwo motors, two frequencies, one pass\n");
    two_motors();

    printf("\nthe ceiling, against the one the filter library uses\n");
    the_ceiling();

    printf("\nand the deadline the bank is spread across\n");
    the_spread();

    printf("\na harmonic nobody asked for\n");
    zero_weight_is_skipped();

    printf("\nreading a frequency, and holding one\n");
    read_and_hold();

    printf("\nevery way there is nothing to filter\n");
    the_refusals();
}
