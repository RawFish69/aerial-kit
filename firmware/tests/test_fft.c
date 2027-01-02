/*
 * The radix-2 FFT, measured against a transform computed a different way.
 *
 * An FFT is easy to test badly. Comparing it with itself, or with a table of
 * coefficients, checks that the code is the code; what a reader needs to know
 * is whether the *spectrum* is right, and the only way to know that is to
 * compute the same spectrum by a method that shares no arithmetic with it.
 *
 * So the central check in this file is a direct evaluation of the discrete
 * Fourier transform - the O(n^2) sum, in double precision, straight from the
 * definition - against the FFT's answer, bin by bin, for a signal with many
 * non-zero bins at once. The FFT knows about bit-reversal and butterflies and
 * twiddles; the sum knows about none of them. If they agree, the FFT computed
 * the transform.
 *
 * Everything else here pins down a *convention*, because a transform that is
 * right except for a sign is a transform that will be wrong in a way nobody
 * notices until a notch sits on the wrong frequency:
 *
 *   - a sine at an exact bin has magnitude A*n/2 in that bin and nothing in
 *     any other, which fixes the scale and the direction of the exponent
 *     together;
 *   - Parseval's identity holds, which fixes the scale globally;
 *   - an asymmetric signal comes out asymmetric, which is the ramp below;
 *   - the Hann window's coherent gain is exactly 0.5 and its sidelobes sit
 *     where the header says they do, measured here because the header quotes
 *     a number.
 *
 * The last two sections are the boundary: which sizes are refused, that a
 * refused call writes nothing, and where a peak search may and may not look -
 * including the one property of that search a caller has to know to use it
 * safely, which is that it has no threshold and will happily name the largest
 * of a band of noise.
 *
 * Every frequency here is an exact multiple of the bin width except where the
 * window section says otherwise, and then it says why. A tone between two bins
 * is a different measurement, and mixing it into the exact-bin cases above
 * would turn a check of the transform into a check of the window.
 */

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "tests.h"

#include "../src/core/filter/ak_fft.h"

/* -std=c11 hides the maths header's own pi, and this file wants the
 * double-precision one for its reference arithmetic rather than the firmware's
 * single-precision AK_PI. Same reason tests/test_filter.c defines it. */
#define M_PI 3.14159265358979323846

/* The largest transform this file exercises, and the transform's own ceiling. */
#define N_MAX AK_FFT_MAX_POINTS

/* ------------------------------------------------------------------------ */
/* Signal generators, in double precision - the test's own arithmetic, not the
 * firmware's. A reference computed with the project's single-precision `sinf`
 * would be measuring the thing it is supposed to be independent of. */

/* A sine at `freq_hz` sampled at `fs_hz`, amplitude `amp`. */
static void fill_tone(float *x, int n, double fs_hz, double freq_hz, double amp)
{
    for (int i = 0; i < n; i++) {
        x[i] = (float)(amp * sin(2.0 * M_PI * freq_hz * (double)i / fs_hz));
    }
}

/* Two tones, added - the acceptance test's own shape, at the FFT's level. */
static void fill_two_tones(float *x, int n, double fs_hz, double f1, double a1,
                           double f2, double a2)
{
    for (int i = 0; i < n; i++) {
        double t = (double)i / fs_hz;
        x[i] = (float)(a1 * sin(2.0 * M_PI * f1 * t) +
                       a2 * sin(2.0 * M_PI * f2 * t));
    }
}

/* A deterministic signal with many non-zero bins and no symmetry under time
 * reversal: a sum of twelve tones at assorted exact bins with falling
 * amplitudes. Twelve rather than one so the comparison against the direct
 * transform is not vacuous, and falling amplitudes so the bins span decades
 * and a leak cannot hide under the peak. */
static void fill_mixed(float *x, int n, double fs_hz)
{
    double bin = fs_hz / (double)n;

    for (int i = 0; i < n; i++) {
        double v = 0.0;
        for (int k = 1; k <= 12; k++) {
            double f = bin * (double)(k * 4 + 1);
            double a = 1.0 / (double)k;
            v += a * sin(2.0 * M_PI * f * (double)i / fs_hz);
        }
        x[i] = (float)v;
    }
}

/*
 * The discrete Fourier transform, from the definition, in double precision.
 * This is the file's independent reference: no bit-reversal, no butterflies,
 * no twiddles - just the sum the transform is defined to be.
 */
static void direct_dft(const float *x, int n, double *re, double *im)
{
    for (int k = 0; k < n; k++) {
        double sr = 0.0, si = 0.0;
        for (int i = 0; i < n; i++) {
            double ang = -2.0 * M_PI * (double)k * (double)i / (double)n;
            sr += (double)x[i] * cos(ang);
            si += (double)x[i] * sin(ang);
        }
        re[k] = sr;
        im[k] = si;
    }
}

/* Print a measured number under the bar it is measured against. The number is
 * the point of the file: a passing check that does not say how much room it
 * had is a check nobody but its author can tighten later. */
static void report(const char *what, double measured, double bar)
{
    printf("        %s: %.3e (bar %.1e)\n", what, measured, bar);
}

/* ------------------------------------------------------------------------ */

/*
 * The FFT against the direct transform, bin by bin, on a signal with twelve
 * non-zero bins. Every bin is compared, including the empty ones - a transform
 * that is right where the signal is and wrong where it is not is a transform
 * with a leak, and a leak is what a peak tracker follows.
 */
static void test_fft_against_the_definition(void)
{
    static float  x[N_MAX];
    static float  re[N_MAX], im[N_MAX];
    static double dr[N_MAX], di[N_MAX];
    int n = (int)N_MAX;
    double fs = 2560.0;   /* 10 Hz bins */
    double worst = 0.0, biggest = 0.0;
    /* Measured at 1.5e-7, so the bar sits two orders above the measurement:
     * high enough that a different compiler's rounding cannot make this flaky,
     * low enough that a wrong twiddle or a dropped stage - which move a bin by
     * O(1), not by 1e-7 - cannot hide under it. A bar of 1e-4 would have been
     * loose enough to pass some genuinely wrong transforms. */
    const double tol = 1e-5;

    fill_mixed(x, n, fs);
    memcpy(re, x, sizeof(float) * (size_t)n);
    memset(im, 0, sizeof(float) * (size_t)n);

    expect("a 256-point transform is accepted",
           ak_fft_forward(re, im, (uint16_t)n) == 0);

    direct_dft(x, n, dr, di);

    /* Relative to the largest bin: an absolute tolerance on a spectrum whose
     * bins span decades would mean nothing at the top and be impossible at the
     * bottom. */
    for (int k = 0; k < n; k++) {
        double m = sqrt(dr[k] * dr[k] + di[k] * di[k]);
        if (m > biggest) biggest = m;
    }
    for (int k = 0; k < n; k++) {
        double er = fabs((double)re[k] - dr[k]);
        double ei = fabs((double)im[k] - di[k]);
        double e = sqrt(er * er + ei * ei) / biggest;
        if (e > worst) worst = e;
    }

    report("worst bin error, relative to the largest bin", worst, tol);
    expect("every bin agrees with the direct transform", worst < tol);

    /* The check the above would pass vacuously if the signal were a single
     * tone or silence. */
    int nonzero = 0;
    for (int k = 1; k <= n / 2; k++) {
        double m = sqrt(dr[k] * dr[k] + di[k] * di[k]);
        if (m > biggest * 1e-3) nonzero++;
    }
    printf("        the reference itself has %d bins above a thousandth of the peak\n",
           nonzero);
    expect("the reference is not a single tone, so the comparison is not vacuous",
           nonzero >= 10);
}

/* A sine at an exact bin: magnitude A*n/2 there, and the arithmetic's own floor
 * everywhere else. */
static void test_fft_exact_bin_tone(void)
{
    static float x[N_MAX], re[N_MAX], im[N_MAX];
    int n = 256;
    double fs = 2560.0;          /* 10 Hz bins */
    int k0 = 20;                 /* 200 Hz */
    double amp = 0.75;

    fill_tone(x, n, fs, fs * (double)k0 / (double)n, amp);
    memcpy(re, x, sizeof(float) * (size_t)n);
    memset(im, 0, sizeof(float) * (size_t)n);
    (void)ak_fft_forward(re, im, (uint16_t)n);

    double want = amp * (double)n / 2.0;
    double got  = (double)ak_fft_bin_magnitude(re, im, (uint16_t)k0);

    printf("        bin %d: %.5f, the arithmetic says %.5f\n", k0, got, want);
    expect("a sine at an exact bin has magnitude A*n/2",
           fabs(got - want) < want * 2e-5);

    /* Nothing anywhere else, judged against the peak. */
    double worst_other = 0.0;
    int worst_bin = -1;
    for (int k = 1; k <= n / 2; k++) {
        if (k == k0) continue;
        double m = (double)ak_fft_bin_magnitude(re, im, (uint16_t)k);
        if (m > worst_other) { worst_other = m; worst_bin = k; }
    }
    printf("        the largest bin that is not the tone: bin %d at %.3e (%.1f dB down)\n",
           worst_bin, worst_other, 20.0 * log10(worst_other / want));
    expect("and every other bin is at the arithmetic's floor",
           worst_other < want * 1e-4);
}

/*
 * Two tones at once, which is the shape the acceptance test takes and the
 * shape a real gyro's spectrum is. Both peaks must be found, and the weaker
 * one must not be swallowed by the stronger one's window.
 */
static void test_fft_two_tones(void)
{
    static float x[N_MAX], re[N_MAX], im[N_MAX];
    int n = 256;
    double fs = 2560.0;          /* 10 Hz bins */
    int k1 = 20;                 /* 200 Hz */
    int k2 = 45;                 /* 450 Hz */
    double a1 = 1.0, a2 = 0.25;  /* the second is 12 dB down */

    fill_two_tones(x, n, fs, fs * k1 / n, a1, fs * k2 / n, a2);
    memcpy(re, x, sizeof(float) * (size_t)n);
    memset(im, 0, sizeof(float) * (size_t)n);
    (void)ak_fft_forward(re, im, (uint16_t)n);

    double m1 = (double)ak_fft_bin_magnitude(re, im, (uint16_t)k1);
    double m2 = (double)ak_fft_bin_magnitude(re, im, (uint16_t)k2);

    printf("        200 Hz (bin %d) %.4f, 450 Hz (bin %d) %.4f, ratio %.2f dB\n",
           k1, m1, k2, m2, 20.0 * log10(m2 / m1));

    expect("both tones are at their own bins, in the right proportion",
           fabs(m1 - a1 * n / 2.0) < 0.05 && fabs(m2 - a2 * n / 2.0) < 0.05);

    int peak_all = ak_fft_peak_bin(re, im, (uint16_t)n, 1u, (uint16_t)(n / 2));
    printf("        the peak of the whole band is bin %d\n", peak_all);
    expect("the peak of the whole band is the stronger tone", peak_all == k1);

    /* Why the search range exists at all: the 450 Hz tone is not the largest
     * bin in the spectrum, so a search that only ever reported the global
     * maximum would never track it. */
    int peak_high = ak_fft_peak_bin(re, im, (uint16_t)n, (uint16_t)(k1 + 10),
                                    (uint16_t)(n / 2));
    printf("        searching above bin %d finds bin %d\n", k1 + 10, peak_high);
    expect("a search above the first tone finds the second", peak_high == k2);
}

/* Parseval: the energy in the spectrum is n times the energy in the signal. */
static void test_fft_parseval(void)
{
    static float x[N_MAX], re[N_MAX], im[N_MAX];
    int n = 128;
    double fs = 1280.0;

    fill_mixed(x, n, fs);
    memcpy(re, x, sizeof(float) * (size_t)n);
    memset(im, 0, sizeof(float) * (size_t)n);
    (void)ak_fft_forward(re, im, (uint16_t)n);

    double time_energy = 0.0, freq_energy = 0.0;

    for (int i = 0; i < n; i++) {
        time_energy += (double)x[i] * (double)x[i];
    }
    for (int k = 0; k < n; k++) {
        freq_energy += (double)re[k] * (double)re[k] + (double)im[k] * (double)im[k];
    }

    double ratio = freq_energy / (time_energy * (double)n);
    report("sum|X|^2 / (n * sum x^2), one means the scale is right", ratio, 1e-4);
    expect("Parseval's identity holds", fabs(ratio - 1.0) < 1e-4);
}

/* A ramp from 0 to 1: real, and not symmetric under time reversal, so its
 * transform is not symmetric under k -> n-k. Comparing both parts against the
 * direct transform is what fixes the direction of the exponent - a transform
 * using the conjugate convention would disagree in the imaginary part of every
 * bin. */
static void test_fft_asymmetric_signal(void)
{
    static float  x[N_MAX], re[N_MAX], im[N_MAX];
    static double dr[N_MAX], di[N_MAX];
    int n = 64;
    double worst = 0.0;
    /* Measured at 2.3e-6; see the note on the same bar above. */
    const double tol = 1e-5;

    for (int i = 0; i < n; i++) {
        x[i] = (float)i / (float)(n - 1);
    }
    memcpy(re, x, sizeof(float) * (size_t)n);
    memset(im, 0, sizeof(float) * (size_t)n);
    (void)ak_fft_forward(re, im, (uint16_t)n);

    direct_dft(x, n, dr, di);

    for (int k = 0; k < n; k++) {
        double er = fabs((double)re[k] - dr[k]);
        double ei = fabs((double)im[k] - di[k]);
        if (er > worst) worst = er;
        if (ei > worst) worst = ei;
    }
    report("the ramp's largest absolute bin error", worst, tol);
    expect("an asymmetric signal is not mirrored, so the exponent runs the way the DFT's does",
           worst < tol);
}

/*
 * The window. The header quotes the Hann window's coherent gain as exactly 0.5
 * and its sidelobes as 31 dB down; both are measured here rather than taken on
 * the header's word, and the rectangular window's leak is measured beside them
 * so the reason the window exists is a number and not a claim.
 *
 * The tone is deliberately *between* bins, and that is the whole point of the
 * section. On a bin a rectangular window has no leak worth speaking of and the
 * window has nothing to fix - which is exactly why the exact-bin cases above
 * can use it.
 */
static void test_fft_the_window(void)
{
    static float x[N_MAX], re[N_MAX], im[N_MAX], w[N_MAX];
    int n = 256;
    double fs = 2560.0;
    /* Halfway between bin 20 and bin 21, so neither window can make it land on
     * a bin and the leak is the window's own. */
    double f_mid = fs * 20.5 / (double)n;
    const int main_bin = 20, guard = 3;
    double peak_rect = 0.0, far_rect = 0.0;
    double peak_hann = 0.0, far_hann = 0.0;

    /* Coherent gain, from the definition: the window's mean. Hann, periodic, is
     * exactly 0.5 by construction - this checks the construction. */
    double gain = 0.0;

    for (int i = 0; i < n; i++) {
        gain += 0.5 * (1.0 - cos(2.0 * M_PI * (double)i / (double)n));
    }
    gain /= (double)n;
    printf("        the Hann window's coherent gain: %.9f\n", gain);
    expect("the Hann window's coherent gain is exactly 0.5", fabs(gain - 0.5) < 1e-9);

    /* And the library's own window is that window. */
    double lib_gain = 0.0;

    for (int i = 0; i < n; i++) w[i] = 1.0f;
    ak_fft_window_apply(w, (uint16_t)n, AK_FFT_WINDOW_HANN);
    for (int i = 0; i < n; i++) lib_gain += (double)w[i];
    lib_gain /= (double)n;
    printf("        the library's window measures %.9f\n", lib_gain);
    expect("the library's Hann window is the same window", fabs(lib_gain - 0.5) < 1e-6);

    /* Sidelobe level: the largest bin away from the main lobe, in dB relative
     * to the peak. Rectangular is the leak; Hann is the fix. */
    fill_tone(x, n, fs, f_mid, 1.0);
    memcpy(re, x, sizeof(float) * (size_t)n);
    memset(im, 0, sizeof(float) * (size_t)n);
    (void)ak_fft_forward(re, im, (uint16_t)n);
    for (int k = 1; k <= n / 2; k++) {
        double m = (double)ak_fft_bin_magnitude(re, im, (uint16_t)k);
        if (m > peak_rect) peak_rect = m;
        if (k >= main_bin + guard || k <= main_bin - guard) {
            if (m > far_rect) far_rect = m;
        }
    }

    fill_tone(x, n, fs, f_mid, 1.0);
    ak_fft_window_apply(x, (uint16_t)n, AK_FFT_WINDOW_HANN);
    memcpy(re, x, sizeof(float) * (size_t)n);
    memset(im, 0, sizeof(float) * (size_t)n);
    (void)ak_fft_forward(re, im, (uint16_t)n);
    for (int k = 1; k <= n / 2; k++) {
        double m = (double)ak_fft_bin_magnitude(re, im, (uint16_t)k);
        if (m > peak_hann) peak_hann = m;
        if (k >= main_bin + guard || k <= main_bin - guard) {
            if (m > far_hann) far_hann = m;
        }
    }

    double rect_db = 20.0 * log10(far_rect / peak_rect);
    double hann_db = 20.0 * log10(far_hann / peak_hann);
    printf("        a tone between bins, worst bin outside the main lobe: "
           "rectangular %.1f dB down, Hann %.1f dB\n", rect_db, hann_db);

    /* A rectangular window's first sidelobe is 13.3 dB down and a Hann's is
     * 31.5; measured here at 205 Hz they come out -14.5 and -30.9, which is
     * those values seen through the three-bin guard that keeps the main lobe
     * out of the measurement - not a discrepancy, a measurement of a slightly
     * different thing, and the printed numbers are what a later reader compares
     * against. The bars accept the textbook values with room for where the tone
     * sits between the two bins. */
    expect("a tone between bins leaks badly through a rectangular window",
           rect_db > -22.0);
    expect("the Hann window puts its sidelobes more than 25 dB down",
           hann_db < -25.0);
    expect("and the window is the better one by a margin worth having",
           hann_db < rect_db - 12.0);
}

/* The boundary: what is refused, and that a refusal writes nothing. */
static void test_fft_the_boundary(void)
{
    static float re[8], im[8];

    expect("64 points are accepted", ak_fft_size_ok(64u));
    expect("256 points are accepted", ak_fft_size_ok(256u));
    expect("32 points are too few", !ak_fft_size_ok(32u));
    expect("512 points are too many", !ak_fft_size_ok(512u));
    expect("96 points are not a power of two", !ak_fft_size_ok(96u));
    expect("0 points are refused", !ak_fft_size_ok(0u));

    /* A refused transform leaves the arrays exactly as they were. A transform
     * that half-wrote and then refused would corrupt the caller's buffer on a
     * path the caller believes is a no-op. */
    for (int i = 0; i < 8; i++) { re[i] = (float)i; im[i] = 0.0f; }
    expect("96 points are refused by the transform", ak_fft_forward(re, im, 96u) == -1);

    int unchanged = 1;
    for (int i = 0; i < 8; i++) {
        if (re[i] != (float)i || im[i] != 0.0f) unchanged = 0;
    }
    expect("and a refusal writes nothing", unchanged);

    expect("a null real array is refused", ak_fft_forward(NULL, im, 64u) == -1);
    expect("a null imaginary array is refused", ak_fft_forward(re, NULL, 64u) == -1);
    expect("a null array is refused by the peak search",
           ak_fft_peak_bin(NULL, im, 64u, 1u, 32u) == -1);
}

/*
 * Where a peak search may look, and the one thing about it a caller has to
 * know: it has no threshold. Given any non-empty range it names the largest bin
 * in it, however small that bin is - so a caller that must not track noise
 * applies a magnitude floor of its own, and the range is what keeps a tracker
 * from reporting the same tone twice.
 */
static void test_fft_where_a_peak_may_be_found(void)
{
    static float x[N_MAX], re[N_MAX], im[N_MAX];
    int n = 64;
    double fs = 640.0;   /* 10 Hz bins */
    int k0 = 20;         /* 200 Hz */

    fill_tone(x, n, fs, fs * (double)k0 / (double)n, 1.0);
    memcpy(re, x, sizeof(float) * (size_t)n);
    memset(im, 0, sizeof(float) * (size_t)n);
    (void)ak_fft_forward(re, im, (uint16_t)n);

    expect("the peak is found", ak_fft_peak_bin(re, im, (uint16_t)n, 1u, 32u) == k0);

    /* A range that excludes the tone still answers - with a bin inside the
     * range and a magnitude far below the tone's. There is no threshold here,
     * and a caller that needs one supplies it. */
    int off_tone = ak_fft_peak_bin(re, im, (uint16_t)n, 1u, 10u);
    double off_mag = off_tone >= 0
        ? (double)ak_fft_bin_magnitude(re, im, (uint16_t)off_tone) : -1.0;
    double tone_mag = (double)ak_fft_bin_magnitude(re, im, (uint16_t)k0);
    printf("        a range under the tone answers bin %d at %.3e (%.1f dB below the tone)\n",
           off_tone, off_mag, 20.0 * log10(off_mag / tone_mag));
    expect("a range that excludes the tone answers a bin inside itself",
           off_tone >= 1 && off_tone <= 10);
    expect("and that bin is the arithmetic's floor, not the tone",
           off_mag < tone_mag * 1e-4);

    expect("a reversed range finds nothing",
           ak_fft_peak_bin(re, im, (uint16_t)n, 30u, 5u) == -1);
    expect("a range naming only bin 0 finds nothing",
           ak_fft_peak_bin(re, im, (uint16_t)n, 0u, 0u) == -1);

    /* A range that names bin 0 starts at 1. The mean of the window is the bias
     * the calibration already removed, not a vibration, and returning it would
     * make every silent axis "peak" at DC. */
    int with_dc = ak_fft_peak_bin(re, im, (uint16_t)n, 0u, 32u);
    printf("        a range that includes bin 0 answers bin %d\n", with_dc);
    expect("a range that includes bin 0 does not answer bin 0", with_dc == k0);

    /* A range reaching past n/2 is clamped, not followed into the mirror, where
     * it would report the same tone a second time. */
    int past_mirror = ak_fft_peak_bin(re, im, (uint16_t)n, 1u, 63u);
    printf("        a range reaching past the mirror answers bin %d\n", past_mirror);
    expect("a range reaching past n/2 is clamped and still finds the tone",
           past_mirror == k0);
}

static void test_fft_hardening(void)
{
    static float re[64], im[64], save_re[64], save_im[64];

    /* Zero input transforms cleanly to all zeros. */
    memset(re, 0, sizeof re);
    memset(im, 0, sizeof im);
    expect("zero FFT input succeeds", ak_fft_forward(re, im, 64u) == 0);
    int all_zero = 1;
    for (int i = 0; i < 64; i++) {
        if (re[i] != 0.0f || im[i] != 0.0f) {
            all_zero = 0;
        }
    }
    expect("zero FFT output stays zero", all_zero);

    /* Subnormal input stays finite and yields accurate scaled magnitude. */
    for (int i = 0; i < 64; i++) {
        re[i] = 1e-40f * (float)sin(2.0 * M_PI * 8.0 * (double)i / 64.0);
        im[i] = 0.0f;
    }
    expect("subnormal FFT input succeeds", ak_fft_forward(re, im, 64u) == 0);
    int all_finite = 1;
    for (int i = 0; i < 64; i++) {
        if (!isfinite(re[i]) || !isfinite(im[i])) {
            all_finite = 0;
        }
    }
    expect("subnormal FFT output stays finite", all_finite);

    re[10] = 1e-40f;
    im[10] = 0.0f;
    expect("subnormal bin magnitude avoids underflow to zero",
           ak_fft_bin_magnitude(re, im, 10u) > 5e-41f);
    re[11] = 1e30f;
    im[11] = 1e30f;
    float big_mag = ak_fft_bin_magnitude(re, im, 11u);
    expect("huge finite bin magnitude avoids overflow to Inf",
           isfinite(big_mag) && big_mag > 1.3e30f && big_mag < 1.5e30f);

    /* Non-finite and butterfly-overflowing inputs fail cleanly without
     * modifying the caller's buffers. */
    const float bad_vals[4] = { (float)NAN, (float)INFINITY, -(float)INFINITY,
                                FLT_MAX };
    for (int c = 0; c < 4; c++) {
        for (int i = 0; i < 64; i++) {
            re[i] = (float)i * 0.25f;
            im[i] = 0.0f;
        }
        if (c == 3) {
            re[7] = bad_vals[c];
        } else {
            im[19] = bad_vals[c];
        }
        memcpy(save_re, re, sizeof re);
        memcpy(save_im, im, sizeof im);
        expect("non-finite or overflowing FFT input is rejected",
               ak_fft_forward(re, im, 64u) == -1);
        expect("rejected FFT input leaves buffers untouched",
               memcmp(re, save_re, sizeof re) == 0 &&
               memcmp(im, save_im, sizeof im) == 0);
    }

    /* Non-finite bins are skipped by peak search; NULL arrays return 0. */
    memset(re, 0, sizeof re);
    memset(im, 0, sizeof im);
    re[5] = (float)INFINITY;
    re[6] = (float)NAN;
    re[12] = 2.0f;
    expect("peak search skips NaN and Inf bins",
           ak_fft_peak_bin(re, im, 64u, 1u, 32u) == 12);
    expect("bin magnitude handles NULL safely",
           ak_fft_bin_magnitude(NULL, im, 0u) == 0.0f &&
           ak_fft_bin_magnitude(re, NULL, 0u) == 0.0f);
    for (int i = 0; i < 64; i++) {
        re[i] = (float)NAN;
        im[i] = 0.0f;
    }
    expect("peak search returns -1 when every bin is non-finite",
           ak_fft_peak_bin(re, im, 64u, 1u, 32u) == -1);
}

void test_fft(void)
{
    test_fft_against_the_definition();
    test_fft_exact_bin_tone();
    test_fft_two_tones();
    test_fft_parseval();
    test_fft_asymmetric_signal();
    test_fft_the_window();
    test_fft_the_boundary();
    test_fft_where_a_peak_may_be_found();
    test_fft_hardening();
}
