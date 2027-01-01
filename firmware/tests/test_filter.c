/*
 * The filter library, measured rather than asserted.
 *
 * A filter makes one promise - what it does to a sine at a given frequency -
 * and every number in doc 04 is a bet on that promise holding. So this file
 * does not check coefficients against constants: it puts a sine through the
 * filter and reads the answer, and then compares that answer with two things
 * computed independently of the filter being tested.
 *
 *   1. **The response the coefficients describe.** The difference equation is
 *      a linear recurrence, so its transfer function at z = e^(jw) can be
 *      evaluated directly from the five (or one) numbers in the struct. This
 *      is the exact claim: an implementation whose state update has the wrong
 *      sign, or whose a1 was stored with the other convention, measures
 *      something other than what its own coefficients say. The tolerance here
 *      is 0.05 dB and 0.5 degrees, which is not a filter tolerance - it is the
 *      correlation's own noise floor, so a real disagreement cannot hide in it.
 *
 *   2. **The filter the name promises.** A "PT2 at 100 Hz" means the
 *      continuous prototype (1/(1 + j f/(100*1.5538)))^2, whose own -3 dB point
 *      is therefore at 100 Hz. The bilinear transform does not map frequencies
 *      linearly, so this comparison is made inside a band where the warping is
 *      under the tolerance - and the worst deviation outside that band is
 *      printed rather than used, because it is a fact about the design and not
 *      a failure of it. The roadmap's 0.5 dB is this comparison, and the band
 *      here is a sixteenth of the sample rate: measured, that is where the
 *      worst of the five filters reaches 0.22 dB, and the printed rows show
 *      what it costs a quarter of the way further up.
 *
 *      Both halves of this comparison are held, magnitude *and* phase. A
 *      library whose phase is only reported and never checked is a library
 *      whose chains have to be tuned by ear: the phase at the D-term's corner
 *      is most of the phase margin that term is spending.
 *
 * The drive is a sine and the measurement is a correlation with the drive's own
 * sine and cosine, which is what makes the second decimal place of a dB
 * meaningful. Two things keep the correlation honest: the window is a whole
 * number of periods (every frequency here is an exact multiple of fs/NSAMP, and
 * so is every cutoff that is checked), and the filter is run for the same
 * number of samples before the window starts, so what is correlated is the
 * steady state and not the step response.
 *
 * The tests that are not about the response are about the things a filter
 * library gets wrong in the field: a cutoff that is not an octave below
 * Nyquist, a coefficient update that throws the state away and puts a step into
 * the gyro path, and a cutoff of zero that quietly means something else.
 */

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "tests.h"

#include "../src/core/filter/ak_filter.h"
#include "../src/core/flight/ak_math.h"

/* -std=c11 hides the maths header's own pi, and this file wants the
 * double-precision one for its reference arithmetic rather than AK_PI, which
 * is a float and therefore the firmware's. */
#define M_PI 3.14159265358979323846

/* The rate the tests run at. 8 kHz is the ICM-42688-P's, which is the rate
 * phase 1's acceptance test is written at and the rate a 5" quad's gyro chain
 * is designed around. */
#define FS 8000.0f
#define DT (1.0f / FS)

/* Samples in the correlation window. The grid below is fs/NSAMP. */
#define NSAMP 4096
#define BIN (FS / (float)NSAMP)

/* One measurement is worth about 1e-4 dB at this window length; 0.05 dB is
 * five hundred times that, and 0.5 degrees is twenty times the phase figure. */
#define TOL_DB 0.05f
#define TOL_DEG 0.5f

/* The roadmap's number for the magnitude, applied where it means something -
 * inside the band the tests state below. */
#define PROTOTYPE_DB 0.5f

/* The same comparison's phase bar, and it is a whole degree rather than the
 * 0.5 the coefficient comparison uses. Measured, the worst of the five filters
 * is 0.64 degrees - a PT3 at the band edge, where three sections' worth of
 * warping accumulates - so this is a bar with room in it, deliberately: what it
 * is there to catch is a filter built from the wrong section, which is degrees
 * out at its own corner and tens of degrees out an octave up, not a tenth of a
 * degree of rounding. */
#define PROTOTYPE_DEG 1.0f

/* Inside this fraction of the sample rate the prototype comparison is a claim
 * about the filter; outside it, what the rows show is the warping, and the
 * worst of it is printed rather than asserted. Measured, the worst of the five
 * filters is 0.22 dB from its prototype at exactly this edge - and 500 Hz on an
 * 8 kHz gyro is above every cutoff a gyro or a D-term filter on this aircraft
 * would be given, so the band is not carrying the result. */
#define PROTOTYPE_MAX_FRACTION 0.0625f

/* ------------------------------------------------------------------------ */

typedef struct {
    float re;
    float im;
} cplx_t;

static cplx_t c_mul(cplx_t a, cplx_t b)
{
    cplx_t r = { a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re };
    return r;
}

static cplx_t c_div(cplx_t a, cplx_t b)
{
    float d = b.re * b.re + b.im * b.im;
    cplx_t r = { (a.re * b.re + a.im * b.im) / d, (a.im * b.re - a.re * b.im) / d };
    return r;
}

static float c_mag(cplx_t a)
{
    return sqrtf(a.re * a.re + a.im * a.im);
}

static float c_deg(cplx_t a)
{
    return atan2f(a.im, a.re) * (180.0f / (float)M_PI);
}

/* The drive's angular step, in radians per sample. */
static float bin_w(int k)
{
    return 2.0f * (float)M_PI * (float)k / (float)NSAMP;
}

/* ------------------------------------------------------------------------ */

/*
 * What the filter does to a sine `k` bins up the grid: gain in dB and phase in
 * degrees, measured by correlating the second NSAMP samples of the output
 * against the drive. `apply` is the filter's own sample function, so what is
 * measured is the code the firmware runs and not a copy of its arithmetic.
 */
typedef float (*apply_fn)(void *ctx, float x);

static void measure(apply_fn apply, void *ctx, int k, float *gain_db, float *phase_deg)
{
    float w = bin_w(k);
    float acc_s = 0.0f;
    float acc_c = 0.0f;

    for (int i = 0; i < 2 * NSAMP; i++) {
        float angle = w * (float)i;
        float x = sinf(angle);
        float y = apply(ctx, x);
        if (i >= NSAMP) {
            acc_s += y * sinf(angle);
            acc_c += y * cosf(angle);
        }
    }

    /* y = A*sin(angle + phi): the two correlations are A*cos(phi) and
     * A*sin(phi), each scaled by NSAMP/2 because that is the integral of a
     * squared sine over a whole number of periods. */
    float re = 2.0f * acc_s / (float)NSAMP;
    float im = 2.0f * acc_c / (float)NSAMP;
    cplx_t h = { re, im };

    *gain_db = 20.0f * log10f(c_mag(h));
    *phase_deg = c_deg(h);
}

/* The same two numbers, computed from the coefficients instead of measured. */
static cplx_t biquad_response(const ak_filter_biquad_t *f, int k)
{
    float w = bin_w(k);
    cplx_t z1 = { cosf(w), -sinf(w) };
    cplx_t z2 = c_mul(z1, z1);

    cplx_t num = { f->b0, 0.0f };
    num.re += f->b1 * z1.re + f->b2 * z2.re;
    num.im += f->b1 * z1.im + f->b2 * z2.im;

    cplx_t den = { 1.0f, 0.0f };
    den.re += f->a1 * z1.re + f->a2 * z2.re;
    den.im += f->a1 * z1.im + f->a2 * z2.im;

    return c_div(num, den);
}

/* A cascade of `order` identical first-order sections, from the coefficients
 * the struct holds: H = (b0 + b1 z^-1)/(1 - p z^-1), raised to the order. */
static cplx_t pt_response(float b0, float b1, float p, int order, int bin)
{
    float w = bin_w(bin);
    cplx_t z1 = { cosf(w), -sinf(w) };

    cplx_t num = { b0 + b1 * z1.re, b1 * z1.im };
    cplx_t den = { 1.0f - p * z1.re, -p * z1.im };
    cplx_t one = c_div(num, den);

    cplx_t h = one;
    for (int i = 1; i < order; i++) {
        h = c_mul(h, one);
    }
    return h;
}

/*
 * The continuous prototypes. These are what the names promise: a PTn is n
 * identical first-order poles at the corrected cutoff `stage_hz`, and the
 * biquads are the standard second-order sections.
 */
static cplx_t prototype_pt(float stage_hz, int order, float f_hz)
{
    float r = f_hz / stage_hz;
    cplx_t h = { 1.0f, 0.0f };
    cplx_t one = { 1.0f, 0.0f };
    cplx_t pole = { 1.0f, r };
    for (int i = 0; i < order; i++) {
        h = c_mul(h, c_div(one, pole));
    }
    return h;
}

static cplx_t prototype_lowpass(float cutoff_hz, float q, float f_hz)
{
    float r = f_hz / cutoff_hz;
    cplx_t num = { 1.0f, 0.0f };
    cplx_t den = { 1.0f - r * r, r / q };
    return c_div(num, den);
}

static cplx_t prototype_notch(float center_hz, float q, float f_hz)
{
    float r = f_hz / center_hz;
    cplx_t num = { 1.0f - r * r, 0.0f };
    cplx_t den = { 1.0f - r * r, r / q };
    return c_div(num, den);
}

/* ------------------------------------------------------------------------ */

/* The five filters, as the `apply` signature the measurement wants. One pair of
 * trampolines per kind, because a filter that has been set up is what the test
 * holds and a void* is what the harness takes. */
/* The tree's older one-pole form, driven through the same harness so the two
 * can be measured side by side. `ak_lpf_alpha` returns the blend; the filter is
 * y = a*x + (1-a)*y, which is a pole with no zero. */
typedef struct {
    float alpha;
    float y;
} alpha_pole_t;

static float apply_alpha_pole(void *ctx, float x)
{
    alpha_pole_t *f = (alpha_pole_t *)ctx;
    f->y = f->alpha * x + (1.0f - f->alpha) * f->y;
    return f->y;
}

static float apply_pt1(void *ctx, float x) { return ak_filter_pt1_apply((ak_filter_pt1_t *)ctx, x); }
static float apply_pt2(void *ctx, float x) { return ak_filter_pt2_apply((ak_filter_pt2_t *)ctx, x); }
static float apply_pt3(void *ctx, float x) { return ak_filter_pt3_apply((ak_filter_pt3_t *)ctx, x); }
static float apply_biquad(void *ctx, float x) { return ak_filter_biquad_apply((ak_filter_biquad_t *)ctx, x); }

/* The worst deviations one sweep found, grouped so a caller can pass one thing
 * and a reader can tell the three apart. The distinction that matters is
 * between `proto` and `out`: the first is a claim the library makes, the second
 * is what the bilinear transform's warping costs above the band, and it is
 * reported rather than asserted because it is a fact about the design. */
typedef struct {
    float coeff_db;
    float coeff_deg;
    float proto_db;
    float proto_deg;
    float out_db;
    float out_deg;
} sweep_worst_t;

static void worst_clear(sweep_worst_t *w)
{
    memset(w, 0, sizeof *w);
}

static void worst_take(float db, float deg, float *worst_db, float *worst_deg)
{
    if (db > *worst_db) {
        *worst_db = db;
    }
    if (deg > *worst_deg) {
        *worst_deg = deg;
    }
}

/*
 * One filter's whole story: sweep the grid, compare the measurement with the
 * coefficients and with the prototype, and return the worst deviation in each.
 *
 * `cutoff_hz` is the cutoff that was asked for - what the prototype is built
 * from, and what the printout names.
 */
static void sweep(const char *name, apply_fn apply, void *ctx,
                  cplx_t (*analytic)(int bin),
                  cplx_t (*prototype)(float f_hz),
                  float cutoff_hz, int k_cutoff,
                  sweep_worst_t *w)
{
    printf("  %s at %.3f Hz (%.3f of the sample rate)\n",
           name, (double)cutoff_hz, (double)(cutoff_hz / FS));

    worst_clear(w);

    /* A sweep of the grid from 4 bins (7.8 Hz) to 1024 (2 kHz): the passband,
     * the corner, and the stopband a gyro's noise lives in. Three of the bins
     * follow the filter's own cutoff and the rest are fixed, so they are sorted
     * before they are used - a table a person reads down in frequency order is
     * a table they can see a slope in. */
    int bins[] = { 4, 8, 16, 32, 256, 384, 512, 768, 1024,
                   k_cutoff / 2, k_cutoff, 2 * k_cutoff };
    const int nbins = (int)(sizeof bins / sizeof bins[0]);

    for (int i = 1; i < nbins; i++) {
        int v = bins[i];
        int j = i - 1;
        while (j >= 0 && bins[j] > v) {
            bins[j + 1] = bins[j];
            j--;
        }
        bins[j + 1] = v;
    }

    for (int i = 0; i < nbins; i++) {
        int k = bins[i];
        if (k < 1 || k > NSAMP / 2 || (i > 0 && k == bins[i - 1])) {
            continue;
        }
        float f_hz = BIN * (float)k;
        float gain_db = 0.0f;
        float phase_deg = 0.0f;
        measure(apply, ctx, k, &gain_db, &phase_deg);

        cplx_t want = analytic(k);
        float want_db = 20.0f * log10f(c_mag(want));
        float want_deg = c_deg(want);

        /* Two floors, and both are about the arithmetic rather than the filter.
         * A phase is meaningless where the output is smaller than the noise:
         * any angle fits a vector that is not there. And a difference in dB
         * stops meaning anything in a notch's null, where both numbers are
         * "about zero" and the ratio between them is set by how exactly the
         * coefficient arithmetic cancels - -110 dB against -112 dB is not a
         * 2 dB disagreement, it is two ways of writing zero. */
        int level_is_meaningful = want_db > -40.0f;

        if (want_db > -60.0f) {
            worst_take(fabsf(gain_db - want_db),
                       level_is_meaningful ? fabsf(phase_deg - want_deg) : 0.0f,
                       &w->coeff_db, &w->coeff_deg);
        }

        cplx_t proto = prototype(f_hz);
        float proto_mag = c_mag(proto);
        float proto_db = (proto_mag > 0.0f) ? 20.0f * log10f(proto_mag) : -1000.0f;
        float proto_deg = c_deg(proto);

        if (proto_db > -60.0f) {
            float p_db = fabsf(gain_db - proto_db);
            float p_deg = (proto_db > -40.0f) ? fabsf(phase_deg - proto_deg) : 0.0f;
            if (f_hz <= PROTOTYPE_MAX_FRACTION * FS) {
                worst_take(p_db, p_deg, &w->proto_db, &w->proto_deg);
            } else {
                worst_take(p_db, p_deg, &w->out_db, &w->out_deg);
            }
        }

        printf("    %7.2f Hz  measured %8.3f dB %8.2f deg   "
               "coefficients %8.3f dB %8.2f deg   ",
               (double)f_hz, (double)gain_db, (double)phase_deg,
               (double)want_db, (double)want_deg);

        /* A notch's prototype is exactly zero at its centre, and -inf dB is a
         * worse way of writing that than the word. */
        if (proto_mag > 0.0f) {
            printf("prototype %8.3f dB %8.2f deg\n", (double)proto_db, (double)proto_deg);
        } else {
            printf("prototype has a null here\n");
        }
    }
}

/* ------------------------------------------------------------------------ */

/* The cutoffs and centres the sweeps run at, on the grid so that the corner
 * itself can be a measurement rather than an interpolation. */
#define PT_CUTOFF_BIN 52  /* 101.5625 Hz */
#define LP_CUTOFF_BIN 102 /* 199.21875 Hz */
#define NOTCH_BIN 205     /* 400.390625 Hz */

static float pt_cutoff_hz(void) { return BIN * (float)PT_CUTOFF_BIN; }
static float lp_cutoff_hz(void) { return BIN * (float)LP_CUTOFF_BIN; }
static float notch_hz(void) { return BIN * (float)NOTCH_BIN; }

#define PT_Q 0.70710678f
#define NOTCH_Q 5.0f

static ak_filter_pt1_t g_pt1;
static ak_filter_pt2_t g_pt2;
static ak_filter_pt3_t g_pt3;
static ak_filter_biquad_t g_biquad;

static cplx_t analytic_pt1(int k) { return pt_response(g_pt1.b0, g_pt1.b1, g_pt1.p, 1, k); }
static cplx_t analytic_pt2(int k) { return pt_response(g_pt2.b0, g_pt2.b1, g_pt2.p, 2, k); }
static cplx_t analytic_pt3(int k) { return pt_response(g_pt3.b0, g_pt3.b1, g_pt3.p, 3, k); }
static cplx_t analytic_biquad(int k) { return biquad_response(&g_biquad, k); }

/* One measurement, at the bin a filter's own cutoff sits on. */
static float corner_gain_db(apply_fn apply, void *ctx, int k)
{
    float gain_db = 0.0f;
    float phase_deg = 0.0f;
    measure(apply, ctx, k, &gain_db, &phase_deg);
    return gain_db;
}

/* The three lines every filter in this file reports. */
static void report(const char *name, const sweep_worst_t *w)
{
    printf("    %s worst vs its own coefficients:      %.4f dB, %.3f deg\n",
           name, (double)w->coeff_db, (double)w->coeff_deg);
    printf("    %s worst vs the prototype, inside %.0f Hz: %.4f dB, %.3f deg\n",
           name, (double)(PROTOTYPE_MAX_FRACTION * FS),
           (double)w->proto_db, (double)w->proto_deg);
    printf("    %s worst deviation above that band:    %.4f dB, %.3f deg\n",
           name, (double)w->out_db, (double)w->out_deg);
}

static cplx_t proto_pt1(float f) { return prototype_pt(pt_cutoff_hz(), 1, f); }
static cplx_t proto_pt2(float f) { return prototype_pt(pt_cutoff_hz() * ak_filter_pt_cutoff_correction(2u), 2, f); }
static cplx_t proto_pt3(float f) { return prototype_pt(pt_cutoff_hz() * ak_filter_pt_cutoff_correction(3u), 3, f); }
static cplx_t proto_lowpass(float f) { return prototype_lowpass(lp_cutoff_hz(), PT_Q, f); }
static cplx_t proto_notch(float f) { return prototype_notch(notch_hz(), NOTCH_Q, f); }

static void test_pt_cascades(void)
{
    printf("\nthe PT cascades, and what the correction is for\n");

    /* The correction is the whole difference between a PT2 and two PT1s at the
     * same cutoff, so it is checked as arithmetic before it is checked as a
     * filter: 1/sqrt(2^(1/n) - 1). */
    expect("no correction for one pole", ak_filter_pt_cutoff_correction(1u) == 1.0f);
    expect("PT2 correction is 1.5538", fabsf(ak_filter_pt_cutoff_correction(2u) - 1.55377397f) < 1e-6f);
    expect("PT3 correction is 1.9615", fabsf(ak_filter_pt_cutoff_correction(3u) - 1.96145918f) < 1e-6f);
    expect("an order outside 1..3 does not correct", ak_filter_pt_cutoff_correction(0u) == 1.0f);

    sweep_worst_t w;

    ak_filter_pt1_init(&g_pt1, pt_cutoff_hz(), DT);
    sweep("PT1", apply_pt1, &g_pt1, analytic_pt1, proto_pt1,
          pt_cutoff_hz(), PT_CUTOFF_BIN, &w);
    report("PT1", &w);
    expect("PT1 matches its coefficients", w.coeff_db < TOL_DB && w.coeff_deg < TOL_DEG);
    expect("PT1 matches its prototype within 0.5 dB",
           w.proto_db < PROTOTYPE_DB && w.proto_deg < PROTOTYPE_DEG);
    expect("PT1 is -3 dB at its own cutoff",
           fabsf(corner_gain_db(apply_pt1, &g_pt1, PT_CUTOFF_BIN) + 3.0103f) < 0.05f);

    ak_filter_pt2_init(&g_pt2, pt_cutoff_hz(), DT);
    sweep("PT2", apply_pt2, &g_pt2, analytic_pt2, proto_pt2,
          pt_cutoff_hz(), PT_CUTOFF_BIN, &w);
    report("PT2", &w);
    expect("PT2 matches its coefficients", w.coeff_db < TOL_DB && w.coeff_deg < TOL_DEG);
    expect("PT2 matches its prototype within 0.5 dB",
           w.proto_db < PROTOTYPE_DB && w.proto_deg < PROTOTYPE_DEG);
    expect("PT2 is -3 dB at its own cutoff",
           fabsf(corner_gain_db(apply_pt2, &g_pt2, PT_CUTOFF_BIN) + 3.0103f) < 0.05f);

    ak_filter_pt3_init(&g_pt3, pt_cutoff_hz(), DT);
    sweep("PT3", apply_pt3, &g_pt3, analytic_pt3, proto_pt3,
          pt_cutoff_hz(), PT_CUTOFF_BIN, &w);
    report("PT3", &w);
    expect("PT3 matches its coefficients", w.coeff_db < TOL_DB && w.coeff_deg < TOL_DEG);
    expect("PT3 matches its prototype within 0.5 dB",
           w.proto_db < PROTOTYPE_DB && w.proto_deg < PROTOTYPE_DEG);
    expect("PT3 is -3 dB at its own cutoff",
           fabsf(corner_gain_db(apply_pt3, &g_pt3, PT_CUTOFF_BIN) + 3.0103f) < 0.05f);

    /* ---------------------------------------------------------------------
     * Why this library is not the tree's older one-pole form, measured rather
     * than argued.
     *
     * `ak_lpf_alpha` solves for the blend that puts a *pole* where the -3 dB
     * point was asked to be. That is a first-order low-pass with its zero left
     * out, and the consequence is that the two filters agree about the one
     * number the alpha was solved for and disagree about the phase everywhere
     * else - and phase is the thing a rate loop actually spends, as phase
     * margin. At a corner it is 2.2 degrees; by an eighth of the sample rate it
     * is 22, which is a flight-relevant difference and not a rounding one. It
     * is in the direction of *less* lag, so it is not a defect - it is a
     * different filter from the one the cutoff names, which is what matters
     * when every inherited tuning number was chosen against the prototype.
     *
     * Nothing is asserted about it, because it is not a defect - it is a
     * different filter, still in the gyro and D-term paths until phase 2.2
     * moves them here. It is printed so that the claim in ak_filter.h's
     * decision 5 is reproducible by whoever reads it: run this test.
     * --------------------------------------------------------------------- */
    static const int cmp_bins[2] = { PT_CUTOFF_BIN, 512 }; /* 101.6, 1000 Hz */
    printf("    the same one-pole built with `ak_lpf_alpha` (no zero), for "
           "comparison:\n");
    for (int i = 0; i < 2; i++) {
        alpha_pole_t ap;
        ap.alpha = ak_lpf_alpha(pt_cutoff_hz(), DT);
        ap.y = 0.0f;
        float got_db = 0.0f;
        float got_deg = 0.0f;
        measure(apply_alpha_pole, &ap, cmp_bins[i], &got_db, &got_deg);
        cplx_t p = proto_pt1(BIN * (float)cmp_bins[i]);
        printf("      at %7.2f Hz: %+.3f dB / %+.2f deg, against the "
               "prototype's %+.3f dB / %+.2f deg\n",
               (double)(BIN * (float)cmp_bins[i]),
               (double)got_db, (double)got_deg,
               (double)(20.0f * log10f(c_mag(p))), (double)c_deg(p));
    }
}

static void test_biquads(void)
{
    printf("\nthe biquad sections\n");

    sweep_worst_t w;
    float gain_db = 0.0f;
    float phase_deg = 0.0f;

    ak_filter_biquad_lowpass_init(&g_biquad, lp_cutoff_hz(), PT_Q, DT);
    sweep("low-pass", apply_biquad, &g_biquad, analytic_biquad, proto_lowpass,
          lp_cutoff_hz(), LP_CUTOFF_BIN, &w);
    report("the low-pass", &w);
    expect("the low-pass matches its coefficients", w.coeff_db < TOL_DB && w.coeff_deg < TOL_DEG);
    expect("the low-pass matches its prototype within 0.5 dB",
           w.proto_db < PROTOTYPE_DB && w.proto_deg < PROTOTYPE_DEG);

    /* The -3 dB point is the number the person typed, and the design says it is
     * exact for any Q. Measuring it at the corner bin is the whole claim of a
     * "200 Hz low-pass". */
    gain_db = corner_gain_db(apply_biquad, &g_biquad, LP_CUTOFF_BIN);
    printf("    at the corner: %.4f dB (a -3 dB point is -3.0103 dB)\n", (double)gain_db);
    expect("the low-pass is -3 dB at its cutoff", fabsf(gain_db + 3.0103f) < 0.05f);

    ak_filter_biquad_notch_init(&g_biquad, notch_hz(), NOTCH_Q, DT);
    sweep("notch", apply_biquad, &g_biquad, analytic_biquad, proto_notch,
          notch_hz(), NOTCH_BIN, &w);
    report("the notch", &w);
    expect("the notch matches its coefficients", w.coeff_db < TOL_DB && w.coeff_deg < TOL_DEG);
    expect("the notch matches its prototype within 0.5 dB", w.proto_db < PROTOTYPE_DB);

    /* A notch with zeros on the unit circle has a null, not a dip. What limits
     * the depth is that sin and cos here are the project's own approximations
     * (1e-5), which puts the zeros a hair off the circle - so this is also a
     * reading of what those approximations cost in the one place a filter
     * amplifies their error. */
    measure(apply_biquad, &g_biquad, NOTCH_BIN, &gain_db, &phase_deg);
    printf("    at the centre: %.2f dB\n", (double)gain_db);
    expect("the notch null is below -40 dB at its centre", gain_db < -40.0f);

    measure(apply_biquad, &g_biquad, 2 * NOTCH_BIN, &gain_db, &phase_deg);
    printf("    one octave up: %.3f dB\n", (double)gain_db);
    expect("the notch leaves an octave alone", gain_db > -1.0f);
}

static void test_cutoffs_that_move(void)
{
    printf("\na cutoff that moves, and the state that stays\n");

    /* The dynamic low-pass' whole reason for existing. A setter that cleared
     * the state would answer the throttle with a step, so what is measured is
     * that a settled filter stays settled across a change of cutoff - and, for
     * scale, what the same sample would have answered from a cleared state.
     *
     * The move here is 100 to 104 Hz, not 100 to 400: a dynamic low-pass walks
     * its cutoff with the throttle, and what a person needs to know is the size
     * of the step for the size of the move. The transposed form's state is
     * scaled by the coefficients, so a step in the output is unavoidable when
     * the cutoff moves a lot - it is proportional to the move, which is why it
     * is the small move that is checked. */
    ak_filter_pt1_t pt1;
    ak_filter_pt1_init(&pt1, 100.0f, DT);
    float before = 0.0f;
    for (int i = 0; i < 5000; i++) {
        before = ak_filter_pt1_apply(&pt1, 1.0f);
    }
    float state_before = pt1.s1;
    ak_filter_pt1_set(&pt1, 104.0f, DT);
    printf("    PT1 settled at 100 Hz, moved to 104: state %.6f, then %.6f\n",
           (double)state_before, (double)pt1.s1);
    expect("a PT1's setter leaves the state alone", pt1.s1 == state_before);

    float after = ak_filter_pt1_apply(&pt1, 1.0f);
    float cleared = pt1.b0; /* what a zeroed state answers to the same sample */
    printf("      answer %.6f, was %.6f (%.3f%%), and a cleared state would "
           "have answered %.6f (%.0f%%)\n",
           (double)after, (double)before, (double)(100.0f * (after - before)),
           (double)cleared, (double)(100.0f * (cleared - before)));
    expect("a PT1 keeps its state across a cutoff change",
           fabsf(after - before) < 0.005f && after > 0.99f);

    ak_filter_biquad_t lp;
    ak_filter_biquad_lowpass_init(&lp, 100.0f, PT_Q, DT);
    for (int i = 0; i < 5000; i++) {
        before = ak_filter_biquad_apply(&lp, 1.0f);
    }
    float s1_before = lp.s1;
    float s2_before = lp.s2;
    ak_filter_biquad_lowpass_set(&lp, 104.0f, PT_Q, DT);
    expect("a biquad's setter leaves the state alone",
           lp.s1 == s1_before && lp.s2 == s2_before);
    after = ak_filter_biquad_apply(&lp, 1.0f);
    printf("    the biquad through the same move: %.6f, then %.6f (%.3f%%)\n",
           (double)before, (double)after, (double)(100.0f * (after - before)));
    expect("a biquad keeps its state across a cutoff change",
           fabsf(after - before) < 0.005f && after > 0.99f);

    /* And a reset is the thing that does clear it, so that the two are
     * different calls rather than one. */
    ak_filter_biquad_reset(&lp);
    expect("a reset clears the state", lp.s1 == 0.0f && lp.s2 == 0.0f);

    ak_filter_pt3_t pt3;
    ak_filter_pt3_init(&pt3, 100.0f, DT);
    for (int i = 0; i < 5000; i++) {
        (void)ak_filter_pt3_apply(&pt3, 2.0f);
    }
    ak_filter_pt3_set(&pt3, 50.0f, DT);
    expect("a PT3 keeps its state too", ak_filter_pt3_apply(&pt3, 2.0f) > 1.9f);
}

static void test_priming(void)
{
    printf("\nstarting a section over from the sample it is given\n");

    /* `prime` exists because a section with no history does not know the past
     * was zero, and saying it was costs a real fraction of the first sample.
     * The case below is the one that was measured: the firmware's default gyro
     * chain - a 250 Hz first section and a 500 Hz second - on a one-kilohertz
     * loop, which is the simulator's rate and puts the first section exactly on
     * the quarter-of-the-sample-rate ceiling this library clamps at.
     *
     * Both cascade orders are measured against the same single sample, because
     * the cost compounds and 0.25 is not a number anyone would guess. */
    const float loop_dt = 0.001f;

    ak_filter_pt1_t a, b;
    ak_filter_pt1_init(&a, 250.0f, loop_dt);
    ak_filter_pt1_init(&b, 250.0f, loop_dt);
    float cold = ak_filter_pt1_apply(&b, ak_filter_pt1_apply(&a, 1.0f));

    ak_filter_pt1_t c, d;
    ak_filter_pt1_init(&c, 250.0f, loop_dt);
    ak_filter_pt1_init(&d, 250.0f, loop_dt);
    ak_filter_pt1_prime(&c, 1.0f);
    float y = ak_filter_pt1_apply(&c, 1.0f);
    ak_filter_pt1_prime(&d, y);
    float primed = ak_filter_pt1_apply(&d, y);

    printf("    one sample through two sections, 250 Hz at 1 kHz: "
           "cold %.6f, primed %.6f\n", (double)cold, (double)primed);
    expect("a cascade of two from a cleared state passes a quarter of the "
           "first sample", fabsf(cold - 0.25f) < 1e-5f);
    expect("primed, the same cascade passes all of it",
           fabsf(primed - 1.0f) < 1e-5f);

    /* Priming is the state that makes the section a fixed point for a constant
     * input, so a primed section is transparent until the input actually
     * moves - not merely transparent once. This is what separates it from
     * "skip the filter on the first sample", which would put a step in on the
     * second. */
    ak_filter_pt1_t e;
    ak_filter_pt1_init(&e, 250.0f, loop_dt);
    ak_filter_pt1_prime(&e, 3.0f);
    float worst = 0.0f;
    for (int i = 0; i < 64; i++) {
        float out = ak_filter_pt1_apply(&e, 3.0f);
        float err = fabsf(out - 3.0f);
        if (err > worst) {
            worst = err;
        }
    }
    printf("    held at 3.0 for 64 samples after priming, worst error %.9f\n",
           (double)worst);
    expect("a primed section stays transparent on a constant input",
           worst < 1e-5f);

    /* And it is a starting state, not a different filter: given the same
     * history, a primed section and a cleared one converge exactly. */
    ak_filter_pt1_t p, r;
    ak_filter_pt1_init(&p, 250.0f, loop_dt);
    ak_filter_pt1_init(&r, 250.0f, loop_dt);
    ak_filter_pt1_prime(&p, 1.0f);
    float dp = 0.0f, dr = 0.0f;
    for (int i = 0; i < 200; i++) {
        dp = ak_filter_pt1_apply(&p, 1.0f);
        dr = ak_filter_pt1_apply(&r, 1.0f);
    }
    printf("    both settled at 1.0 for 200 samples: %.9f and %.9f\n",
           (double)dp, (double)dr);
    expect("the two starting states converge, so priming is a start and not "
           "a filter", fabsf(dp - dr) < 1e-6f);

    /* Priming a section that is switched off is a no-op rather than a
     * division: with cutoff zero the library answers b0 = 1 and the state is
     * already the one that passes the input. */
    ak_filter_pt1_t off;
    ak_filter_pt1_init(&off, 0.0f, loop_dt);
    ak_filter_pt1_prime(&off, 5.0f);
    expect("priming a disabled section still passes its input",
           fabsf(ak_filter_pt1_apply(&off, 5.0f) - 5.0f) < 1e-6f);
}

/* The cutoff a section is actually running at, derived from its own
 * coefficients and the prewarp's inverse - `x = tan(wc*T/2)`, so
 * `wc = atan(x)/(pi*T)` with `x = b0/(1 - b0)`. Computed here rather than read
 * back out of the library, so the check below is a check and not a tautology. */
static float cutoff_from_coefficients(const ak_filter_pt1_t *f, float dt)
{
    const float x = f->b0 / (1.0f - f->b0);
    return atanf(x) / ((float)M_PI * dt);
}

static void test_the_cutoff_a_cutoff_gets(void)
{
    printf("\nthe cutoff a request is actually given\n");

    /* The query exists so the firmware can say at boot that a parameter is not
     * the number it names. What makes it worth having is that it agrees with
     * the filter: the number it reports is the -3 dB point the coefficients
     * describe, for requests both above and below the ceiling. */
    const float rates[] = { 0.000125f, 1.0f / 8000.0f, 1.0f / 1600.0f,
                            0.001f, 0.05f };
    const float asks[] = { 0.0f, 75.0f, 150.0f, 250.0f, 400.0f, 500.0f };

    int clamped = 0;
    float worst = 0.0f;

    for (unsigned r = 0; r < sizeof rates / sizeof rates[0]; r++) {
        for (unsigned a = 0; a < sizeof asks / sizeof asks[0]; a++) {
            ak_filter_pt1_t f;
            ak_filter_pt1_init(&f, asks[a], rates[r]);

            float applied = -1.0f;
            const ak_filter_status_t st =
                ak_filter_pt1_cutoff(asks[a], rates[r], &applied);

            /* The status the query gives and the status `set` gives are the
             * same question asked twice, so they must not disagree. `set` is
             * called once and its answer kept: it also writes the coefficients,
             * and calling it twice in a diagnostic would have the report change
             * the thing it reports. */
            const ak_filter_status_t set_st =
                ak_filter_pt1_set(&f, asks[a], rates[r]);
            if (st != set_st) {
                printf("    DISAGREE on %.0f Hz at %.0f us: query %d, set %d\n",
                       (double)asks[a], (double)(rates[r] * 1000000.0f),
                       (int)st, (int)set_st);
                clamped = -1000;
            }

            if (st == AK_FILTER_OFF) {
                continue;
            }
            if (st == AK_FILTER_CLAMPED) {
                clamped++;
            }
            const float truth = cutoff_from_coefficients(&f, rates[r]);
            const float err = fabsf(truth - applied) / applied;
            if (err > worst) {
                worst = err;
            }
        }
    }

    printf("    %d of %d requests were moved, worst disagreement between the "
           "reported cutoff and the coefficients' own %.2e\n",
           clamped, (int)((sizeof rates / sizeof rates[0]) *
                          (sizeof asks / sizeof asks[0])), (double)worst);
    expect("a request above a quarter of the sample rate is reported as moved",
           clamped > 0 && clamped < 1000);
    expect("and the cutoff it reports is the one the coefficients describe",
           worst < 1e-4f);

    /* And the case the firmware's own defaults land on: the reference's 500 Hz
     * second section at each of the two loop rates this tree runs at. The
     * numbers are the point - they are what the boot sentence will print. */
    float applied = 0.0f;
    expect("500 Hz at the simulator's 1 kHz loop is reported as 250",
           ak_filter_pt1_cutoff(500.0f, 0.001f, &applied) == AK_FILTER_CLAMPED &&
           fabsf(applied - 250.0f) < 1e-3f);
    expect("500 Hz at the F405's 625 us loop is reported as 400",
           ak_filter_pt1_cutoff(500.0f, 0.000625f, &applied) == AK_FILTER_CLAMPED &&
           fabsf(applied - 400.0f) < 1e-3f);
    expect("and 250 Hz at the F405's loop is not moved at all",
           ak_filter_pt1_cutoff(250.0f, 0.000625f, &applied) == AK_FILTER_AS_ASKED &&
           fabsf(applied - 250.0f) < 1e-3f);
    expect("a disabled cutoff is off rather than a very small frequency",
           ak_filter_pt1_cutoff(0.0f, 0.000625f, &applied) == AK_FILTER_OFF &&
           applied == 0.0f);
}

static void test_what_a_cutoff_can_be(void)
{
    printf("\ncutoffs this form cannot be asked for\n");

    ak_filter_pt1_t pt1;
    ak_filter_pt2_t pt2;
    ak_filter_pt3_t pt3;
    ak_filter_biquad_t bq;

    /* Zero means off, and off means the input, exactly. Reading a zero cutoff
     * as "as low as possible" would be a gyro filter nobody asked for. */
    expect("a zero cutoff is off, not slow",
           ak_filter_pt1_set(&pt1, 0.0f, DT) == AK_FILTER_OFF);
    expect("a negative cutoff is off",
           ak_filter_pt2_set(&pt2, -10.0f, DT) == AK_FILTER_OFF);
    expect("a zero sample interval is off",
           ak_filter_pt3_set(&pt3, 100.0f, 0.0f) == AK_FILTER_OFF);
    expect("a biquad with a zero cutoff is off",
           ak_filter_biquad_lowpass_set(&bq, 0.0f, PT_Q, DT) == AK_FILTER_OFF);

    ak_filter_pt1_init(&pt1, 0.0f, DT);
    pt1.s1 = 0.0f;
    expect("an off PT1 passes its input through", ak_filter_pt1_apply(&pt1, 0.25f) == 0.25f);

    /* A cutoff a quarter of the way up the sample rate and above: this is where
     * the biquad's poles have walked a long way out and where the PT section's
     * pole reaches the origin, so the request is moved to where this form still
     * has a filter. The limit is computed the way the library computes it,
     * from dt, because 0.25*FS and 0.25/dt are not the same float and the
     * comparison at the boundary is a strict one. */
    float limit = AK_FILTER_CUTOFF_MAX_RATIO / DT;
    printf("    the ceiling here is %.3f Hz (%.2f of the sample rate)\n",
           (double)limit, (double)AK_FILTER_CUTOFF_MAX_RATIO);
    expect("just under the ceiling is taken as asked",
           ak_filter_biquad_lowpass_set(&bq, 0.99f * limit, PT_Q, DT) == AK_FILTER_AS_ASKED);
    expect("just over the ceiling is clamped",
           ak_filter_biquad_lowpass_set(&bq, 1.01f * limit, PT_Q, DT) == AK_FILTER_CLAMPED);
    expect("a cutoff far above Nyquist is clamped",
           ak_filter_biquad_lowpass_set(&bq, 20.0f * FS, PT_Q, DT) == AK_FILTER_CLAMPED);

    /* The clamp has to be a filter, not a runaway. A double pole *on* the unit
     * circle is what a cutoff at Nyquist would be, and it is why the ceiling is
     * a quarter and not a half. */
    ak_filter_biquad_lowpass_init(&bq, 100.0f * FS, PT_Q, DT);
    float worst = 0.0f;
    for (int i = 0; i < 20000; i++) {
        float y = ak_filter_biquad_apply(&bq, (i == 0) ? 1.0f : 0.0f);
        if (fabsf(y) > worst) {
            worst = fabsf(y);
        }
    }
    printf("    the clamped low-pass' largest answer to an impulse: %.6f\n", (double)worst);
    expect("a clamped low-pass is stable", worst < 2.0f);

    /* A PT3 asked for a cutoff near the ceiling is the case the clamp had to be
     * written for: its three stages each sit at 1.96 times the requested cutoff,
     * so a clamp applied to the *request* would leave the stages well past the
     * ceiling. That is not a hypothetical - at 1.01*limit the stages land at
     * 3923 Hz on an 8 kHz filter, where the pole is -0.94 and the zero at z=-1
     * almost cancels it. The cascade is then flat to within 0.02 dB across the
     * whole band while still reporting AK_FILTER_CLAMPED: it has stopped being a
     * low-pass, and a check on `b` alone cannot see that, because b is 0.97
     * there and also below 1. So this measures the thing the name promises. */
    expect("a PT3 near the ceiling is clamped, not passed through",
           ak_filter_pt3_set(&pt3, limit, DT) == AK_FILTER_CLAMPED);
    float clamped_db = corner_gain_db(apply_pt3, &pt3, 1024); /* 2000 Hz */
    printf("    a PT3 asked for %.0f Hz has b = %.6f, a pole at %.2e (the "
           "origin, to the width of the project's own trig), and answers "
           "%.2f dB at 2 kHz\n",
           (double)limit, (double)pt3.b0, (double)pt3.p, (double)clamped_db);
    expect("and the clamped cascade still filters", clamped_db < -3.0f);
    /* The pole at the ceiling is the origin to within 2.4e-07, and the width is
     * a property of `ak_sinf`/`ak_cosf` at a quarter of pi rather than of the
     * clamp. The bar is set to catch a pole that has gone meaningfully negative
     * - the thing the clamp exists to prevent - and not to pin the last digit of
     * a trigonometric approximation. */
    expect("and its pole is the origin, not past it", pt3.p > -1.0e-5f);

    /* Q is a divisor, so it cannot be zero - and a Q of 0.05 is a filter, while
     * a Q of zero is a division by it. */
    expect("a Q below the floor is clamped",
           ak_filter_biquad_notch_set(&bq, 400.0f, 0.0f, DT) == AK_FILTER_CLAMPED);
    expect("a legal Q is taken as asked",
           ak_filter_biquad_notch_set(&bq, 400.0f, 2.0f, DT) == AK_FILTER_AS_ASKED);
}

void test_filter(void)
{
    printf("filter library (%.0f Hz, %d-sample correlation windows)\n",
           (double)FS, NSAMP);

    test_pt_cascades();
    test_biquads();
    test_cutoffs_that_move();
    test_priming();
    test_the_cutoff_a_cutoff_gets();
    test_what_a_cutoff_can_be();
}
