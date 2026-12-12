/* Liza's analyser on the PC: sines land in their band at the right level, pink noise is flat, white
 * noise rises 3 dB an octave, A and C weighting, Fast and Slow, the peak hold, 44.1 kHz, and a
 * microphone's PCM to float.
 *   cc -O2 -Wall -I../core rta_test.c ../core/rta.c ../core/fft.c ../core/pcm.c -lm -o rta_test && ./rta_test */
#include "rta.h"
#include "pcm.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d: %s\n", __LINE__, #c); fails++; } } while (0)

static int s_rate = 48000;
static double s_ph;
static unsigned s_seed = 1;
static double rnd(void) { s_seed = s_seed * 1664525u + 1013904223u; return (s_seed >> 8) / 8388608.0 - 1; }
static double s_pk[7];                   /* (pink noise: Paul Kellet's filter) */

/* feeds secs of: a sine at hz and amplitude amp (kind 0), white (1) or pink noise (2), and analyses */
static void feed(int kind, double hz, double amp, double secs)
{
    float b[512];
    const int n = (int)(secs * s_rate);
    for (int i = 0; i < n; i += 512) {
        const int k = n - i < 512 ? n - i : 512;
        for (int j = 0; j < k; j++) {
            double v = 0;
            if (kind == 0) { v = amp * sin(s_ph); s_ph += 2 * M_PI * hz / s_rate; }
            else if (kind == 1) v = amp * rnd();
            else {
                const double w = rnd();
                s_pk[0] = 0.99886 * s_pk[0] + w * 0.0555179; s_pk[1] = 0.99332 * s_pk[1] + w * 0.0750759;
                s_pk[2] = 0.96900 * s_pk[2] + w * 0.1538520; s_pk[3] = 0.86650 * s_pk[3] + w * 0.3104856;
                s_pk[4] = 0.55000 * s_pk[4] + w * 0.5329522; s_pk[5] = -0.7616 * s_pk[5] - w * 0.0168980;
                v = amp * (s_pk[0] + s_pk[1] + s_pk[2] + s_pk[3] + s_pk[4] + s_pk[5] + s_pk[6] + w * 0.5362) * 0.11;
                s_pk[6] = w * 0.115926;
            }
            b[j] = (float)v;
        }
        rta_feed(b, k);
        while (rta_step()) { }
    }
}
static int band(float hz) { for (int b = 0; b < RTA_BANDS; b++) if (fabsf(RTA_FC[b] - hz) < 0.01f * hz) return b; return -1; }

int main(void)
{
    rta_view_t v;
    /* sines, full scale, at band centres: 0 dB in their band, little in the next ones */
    CHECK(rta_init(48000));
    rta_settings(RTA_FAST, RTA_FLAT);
    static const float hz[] = { 31.5f, 63, 125, 250, 1000, 4000, 16000 };
    for (int i = 0; i < 7; i++) {
        rta_init(48000);
        feed(0, hz[i], 1.0, 1.5);
        rta_view(&v);
        const int b = band(hz[i]);
        const float nb = fmaxf(b > 0 ? v.level[b - 1] : -200, b < RTA_BANDS - 1 ? v.level[b + 1] : -200);
        printf("sine %6.1f Hz: its band %+.2f dB, the next %+.1f dB, total %+.2f\n", hz[i], v.level[b], nb, v.total);
        CHECK(fabsf(v.level[b]) < (hz[i] < 100 ? 1.0f : 0.3f));
        CHECK(nb < (hz[i] < 100 ? -8 : -20));
        CHECK(fabsf(v.total) < 0.3f);
    }
    /* level follows amplitude: -20 dB */
    rta_init(48000);
    feed(0, 1000, 0.1, 1.5);
    rta_view(&v);
    CHECK(fabsf(v.level[band(1000)] + 20) < 0.3f);
    /* pink noise: flat (within 2.5 dB of its mean, 31.5 Hz - 16 kHz) on Slow */
    rta_init(48000);
    rta_settings(RTA_SLOW, RTA_FLAT);
    feed(2, 0, 0.5, 20);
    rta_view(&v);
    double mean = 0; int nb = 0;
    for (int b = band(31.5f); b <= band(16000); b++) { mean += v.level[b]; nb++; }
    mean /= nb;
    float worst = 0;
    for (int b = band(31.5f); b <= band(16000); b++) worst = fmaxf(worst, fabsf(v.level[b] - (float)mean));
    printf("pink noise: bands within %.2f dB of their mean (%.1f dB)\n", worst, mean);
    CHECK(worst < 2.5f);
    /* white noise: 3 dB an octave: 1 kHz to 8 kHz, 9 dB */
    rta_init(48000);
    feed(1, 0, 0.3, 10);
    rta_view(&v);
    const float slope = v.level[band(8000)] - v.level[band(1000)];
    printf("white noise: 8 kHz is %.2f dB above 1 kHz (want 9)\n", slope);
    CHECK(fabsf(slope - 9) < 1.0f);
    /* weighting: A at 100 Hz -19.1, at 1 kHz 0; C at 31.5 Hz -3.0 */
    CHECK(fabsf(rta_weight_db(100, RTA_A) + 19.1f) < 0.1f && fabsf(rta_weight_db(1000, RTA_A)) < 0.05f);
    CHECK(fabsf(rta_weight_db(31.5f, RTA_C) + 3.0f) < 0.1f && fabsf(rta_weight_db(1000, RTA_C)) < 0.05f);
    rta_init(48000);
    rta_settings(RTA_FAST, RTA_A);
    feed(0, 100, 1.0, 1.5);
    rta_view(&v);
    printf("100 Hz sine, A-weighted: %+.2f dB (want -19.1)\n", v.level[band(100)]);
    CHECK(fabsf(v.level[band(100)] + 19.1f) < 0.4f);
    /* Fast and Slow: a tone after silence; how close after 0.6 s and 3 s */
    for (int r = 0; r < 2; r++) {
        rta_init(48000);
        rta_settings(r ? RTA_SLOW : RTA_FAST, RTA_FLAT);
        feed(0, 1000, 0.0, 1.0);
        feed(0, 1000, 1.0, 0.6);
        rta_view(&v);
        const float at06 = v.level[band(1000)];
        feed(0, 1000, 1.0, 2.4);
        rta_view(&v);
        printf("%s: 0.6 s after a tone starts %+.1f dB, 3 s after %+.2f dB\n", r ? "Slow" : "Fast", at06, v.level[band(1000)]);
        if (r == 0) CHECK(at06 > -1.0f);
        else CHECK(at06 < -2.0f && v.level[band(1000)] > -1.0f);
    }
    /* the peak hold: 2 s at the tone's level after it stops, then falling 20 dB a second */
    rta_init(48000);
    rta_settings(RTA_FAST, RTA_FLAT);
    feed(0, 1000, 1.0, 1.0);
    feed(0, 1000, 0.0, 1.6);
    rta_view(&v);
    const float held = v.peak[band(1000)], now = v.level[band(1000)];
    feed(0, 1000, 0.0, 1.5);
    rta_view(&v);
    printf("peak hold: %+.1f dB held 1.6 s on (level %+.1f); then %+.1f dB\n", held, now, v.peak[band(1000)]);
    CHECK(held > -0.5f && now < -40 && v.peak[band(1000)] < -10 && v.peak[band(1000)] > -40);
    rta_hold_clear();
    feed(0, 1000, 0.0, 0.1);
    rta_view(&v);
    CHECK(v.peak[band(1000)] < -60);
    /* 44.1 kHz: the 20 kHz band still there (just under Nyquist); 1 kHz right */
    s_rate = 44100;
    rta_init(44100);
    feed(0, 1000, 1.0, 1.5);
    rta_view(&v);
    CHECK(fabsf(v.level[band(1000)]) < 0.3f);
    /* the spectrogram: a 1 kHz sine at full scale and one at 100 Hz, -20 dB: their rows near 0 and -20 dB,
     * rows an octave away far below; the columns come in order, one a set; far behind, it skips */
    s_rate = 48000;
    rta_init(48000);
    rta_settings(RTA_FAST, RTA_FLAT);
    {
        unsigned seen = rta_spec_count();
        feed(0, 1000, 1.0, 1.0);
        unsigned char col[RTA_ROWS];
        int got = 0;
        while (rta_spec_next(&seen, col)) got++;
        int r1k = 0, best = 0;
        for (int r = 0; r < RTA_ROWS; r++) if (col[r] > best) { best = col[r]; r1k = r; }
        const float d1k = best / 2.0f - 120, f = RTA_ROW_HZ(r1k);
        const int r500 = (int)lroundf((RTA_ROWS - 1) * log10f(500 / 20.0f) / 3);
        printf("spectrogram: %d columns after 1 s (want %d at most); loudest row %d (%.0f Hz) at %+.1f dB; 500 Hz row %+.1f dB\n",
               got, RTA_COLS - 2, r1k, f, d1k, col[r500] / 2.0f - 120);
        CHECK(got >= 20 && got <= RTA_COLS - 2);
        CHECK(fabsf(f - 1000) < 15 && fabsf(d1k) < 0.6f && col[r500] / 2.0f - 120 < -60);
        feed(0, 100, 0.1, 1.0);
        while (rta_spec_next(&seen, col)) { }
        const int r100 = (int)lroundf((RTA_ROWS - 1) * log10f(100 / 20.0f) / 3);
        float b100 = -200;
        for (int r = r100 - 2; r <= r100 + 2; r++) b100 = fmaxf(b100, col[r] / 2.0f - 120);
        printf("  100 Hz at -20 dB: its rows %+.1f dB\n", b100);
        CHECK(fabsf(b100 + 20) < 1.0f);
        CHECK(!rta_spec_next(&seen, col));
    }
    /* the line: a 1 kHz sine at -6 dB peaks at its point at -6 dB (within the Hann window's scalloping, up to 1.4 dB off a bin centre); an octave away far below; Slow is slower */
    rta_init(48000);
    rta_settings(RTA_FAST, RTA_FLAT);
    feed(0, 1000, 0.5, 1.5);
    {
        static float lv[RTA_LINE_PTS], pk[RTA_LINE_PTS];
        rta_line(lv, pk);
        int best = 0;
        for (int i = 1; i < RTA_LINE_PTS; i++) if (lv[i] > lv[best]) best = i;
        const int i500 = (int)lroundf((RTA_LINE_PTS - 1) * log10f(500 / 20.0f) / 3);
        printf("line: loudest point %d (%.0f Hz) at %+.2f dB (want -6); 500 Hz %+.1f dB; its peak %+.2f\n",
               best, RTA_LINE_HZ(best), lv[best], lv[i500], pk[best]);
        CHECK(fabsf(RTA_LINE_HZ(best) - 1000) < 8 && fabsf(lv[best] + 6) < 1.5f && lv[i500] < -60 && fabsf(pk[best] - lv[best]) < 0.3f);
    }
    /* the sizes: each allowed pair reads a 1 kHz sine at 0 dB in its band and about -6 dB on the line
     * (a half-scale one), after the change is taken up; 16384 every 512 is too much work */
    CHECK(!rta_size_ok(16384, 512) && rta_size_ok(16384, 1024) && rta_size_ok(4096, 256) && !rta_size_ok(4096, 4096));
    {
        static const int sz[4][2] = { { 4096, 256 }, { 8192, 512 }, { 8192, 2048 }, { 16384, 1024 } };
        for (int t = 0; t < 4; t++) {
            rta_init(48000);
            rta_settings(RTA_FAST, RTA_FLAT);
            rta_size(sz[t][0], sz[t][1]);
            feed(0, 1000, 1.0, 1.5);
            rta_view_t v;
            rta_view(&v);
            static float lv[RTA_LINE_PTS], pk[RTA_LINE_PTS];
            rta_line(lv, pk);
            int best = 0;
            for (int i = 1; i < RTA_LINE_PTS; i++) if (lv[i] > lv[best]) best = i;
            printf("size %5d every %4d (load ~%2.0f%%): 1 kHz band %+.2f dB, line %+.2f dB at %.0f Hz\n", rta_n(), rta_hop(),
                   (double)(100 * rta_load_est(sz[t][0], sz[t][1])), v.level[band(1000)], lv[best], RTA_LINE_HZ(best));
            CHECK(rta_n() == sz[t][0] && rta_hop() == sz[t][1]);
            CHECK(fabsf(v.level[band(1000)]) < 0.3f && fabsf(lv[best]) < 1.5f && fabsf(RTA_LINE_HZ(best) - 1000) < 15);
        }
        rta_size(RTA_N_DEF, RTA_HOP_DEF);
    }
    /* the average: 4 s of a tone at 0 dB then 4 s of silence reads -3 dB (half the power), and keeps
     * reading it; the time it holds; Clear starts it again */
    rta_init(48000);
    rta_settings(RTA_AVG, RTA_FLAT);
    feed(0, 1000, 1.0, 4.0);
    feed(0, 1000, 0.0, 4.0);
    {
        rta_view_t va;
        rta_view(&va);
        const float secs = rta_avg_secs();
        feed(0, 1000, 0.0, 0.5);
        rta_view(&v);
        printf("average: tone 4 s, silence 4 s: %+.2f dB over %.1f s; 0.5 s more silence %+.2f dB\n", va.level[band(1000)], secs, v.level[band(1000)]);
        CHECK(fabsf(va.level[band(1000)] + 3.0f) < 0.3f && fabsf(secs - 8.0f) < 0.3f && v.level[band(1000)] < va.level[band(1000)] - 0.15f
              && v.level[band(1000)] > -3.6f);
        rta_hold_clear();
        feed(0, 1000, 1.0, 3.0);
        rta_view(&v);
        printf("  after Clear and 3 s of the tone: %+.2f dB over %.1f s (its first sets still held some silence)\n",
               v.level[band(1000)], rta_avg_secs());
        CHECK(v.level[band(1000)] > -0.4f && v.level[band(1000)] < 0.01f && fabsf(rta_avg_secs() - 3.0f) < 0.1f);
    }
    /* PCM: 16-bit mono, 24-bit stereo, 24-in-32 */
    {
        const uint8_t a[4] = { 0x00, 0x40, 0x00, 0xC0 };                     /* +0.5, -0.5 */
        const uint8_t b[6] = { 0, 0, 0x40, 0, 0, 0x20 };                       /* L 0.5, R 0.25 */
        const uint8_t c[4] = { 0, 0, 0, 0x40 };                                /* 0.5 */
        float o[4];
        CHECK(pcm_to_float(a, 4, 2, 1, o, 4) == 2 && fabsf(o[0] - 0.5f) < 1e-6f && fabsf(o[1] + 0.5f) < 1e-6f);
        CHECK(pcm_to_float(b, 6, 3, 2, o, 4) == 1 && fabsf(o[0] - 0.375f) < 1e-6f);
        CHECK(pcm_to_float(c, 4, 4, 1, o, 4) == 1 && fabsf(o[0] - 0.5f) < 1e-6f);
    }
    /* the fine bands: 61 at 1/6 octave, 121 at 1/12; a full-scale sine at a centre reads 0 dB in its band
     * (from about 100 Hz up at 1/12, 50 Hz at 1/6, with a 16384 FFT: lower, the bands are narrower than
     * the window's spread, so a tone reads low and spills into its neighbours), its neighbours well below; back at 1/3: none */
    s_rate = 48000;
    rta_settings(RTA_FAST, RTA_FLAT);
    for (int r = 6; r <= 12; r += 6) {
        static float fc[RTA_FINE_MAX], lv[RTA_FINE_MAX], pk[RTA_FINE_MAX];
        static const int ks[] = { -60, -48, -36, -24, 0, 48 };      /* 31.25, 62.5, 125, 250, 1000, 16000 Hz */
        for (int i = 0; i < 6; i++) {
            rta_init(48000);
            rta_bars_res(r);
            const double hz = 1000 * pow(2, ks[i] / 12.0);
            if (hz < 19) continue;
            feed(0, hz, 1.0, 1.5);
            const int nb = rta_fine(fc, lv, pk);
            int b = 0;
            for (int j = 1; j < nb; j++) if (fabsf(fc[j] - (float)hz) < fabsf(fc[b] - (float)hz)) b = j;
            printf("1/%d oct: %d bands, %.1f Hz to %.0f Hz; a sine at %.0f Hz: %+.2f dB, neighbours %+.1f %+.1f\n", r, nb,
                   (double)fc[0], (double)fc[nb - 1], hz, (double)lv[b], (double)lv[b - 1], (double)lv[b + 1]);
            CHECK(nb == (r == 6 ? 61 : 121) && fabsf(fc[b] - (float)hz) < 0.01f * (float)hz);
            if (hz > (r == 6 ? 50 : 100)) CHECK(fabsf(lv[b]) < 0.5f && lv[b - 1] < -6 && lv[b + 1] < -6);
        }
    }
    rta_bars_res(3);
    feed(0, 1000, 1.0, 0.1);
    { float a[RTA_FINE_MAX], b2[RTA_FINE_MAX], c[RTA_FINE_MAX]; CHECK(rta_fine(a, b2, c) == 0); }
    /* pink noise: each band a share of its octave (the same level in every 1/12, 6 dB under the 1/3) */
    rta_init(48000);
    rta_bars_res(12);
    rta_settings(RTA_AVG, RTA_FLAT);
    feed(2, 0, 0.5, 8);
    {
        static float fc[RTA_FINE_MAX], lv[RTA_FINE_MAX], pk[RTA_FINE_MAX];
        const int nb = rta_fine(fc, lv, pk);
        rta_view(&v);
        float lo = 0, hi = -200;
        for (int j = 0; j < nb; j++) if (fc[j] > 200 && fc[j] < 10000) { lo = fminf(lo, lv[j]); hi = fmaxf(hi, lv[j]); }
        const float d = v.level[band(1000)] - lv[60];
        printf("pink at 1/12: bands from 200 Hz to 10 kHz %+.1f to %+.1f dB; 1/3 at 1 kHz %.2f dB above its 1/12\n", lo, hi, d);
        CHECK(hi - lo < 2.0f && fabsf(d - 6.02f) < 1.0f);
    }
    rta_bars_res(3);
    rta_settings(RTA_FAST, RTA_FLAT);
    /* the visualiser: 128 bars at 4096 points; a full-scale tone at its bar's level (1 kHz, bars about 3 bins: within 3 dB;
     * 50 Hz, where a bar is one bin: within 4 dB, the window spreading it), then falling 50 dB/s; off again */
    {
        static float lv[RTA_VIS_MAX], pk[RTA_VIS_MAX];
        rta_init(48000);
        rta_size(4096, 512);
        rta_vis(128);
        static const double hz[2] = { 1000, 50 };
        for (int t = 0; t < 2; t++) {
            feed(0, hz[t], 1.0, 0.5);
            unsigned c0 = 0;
            int nb = rta_vis_get(lv, pk, &c0);
            int b = 0;
            for (int j = 0; j < nb; j++) if (lv[j] > lv[b]) b = j;
            const float top = lv[b];
            feed(0, hz[t], 0.0, 0.2);
            unsigned c1 = 0;
            rta_vis_get(lv, pk, &c1);
            printf("visualiser: %d bars, %u sets in 0.2 s; %.0f Hz in bar %d at %+.2f dB, 0.2 s after %+.1f dB (cap %+.1f)\n",
                   nb, c1 - c0, hz[t], b, (double)top, (double)lv[b], (double)pk[b]);
            CHECK(nb == 128 && c1 - c0 >= 18 && c1 - c0 <= 19);
            CHECK(top < 0.3f && top > (t ? -4.0f : -3.0f));
            CHECK(fabsf((top - lv[b]) - 50 * 0.2f) < 1.5f && pk[b] > lv[b]);
        }
        rta_vis(0);
        feed(0, 1000, 1.0, 0.05);
        CHECK(rta_vis_get(lv, pk, NULL) == 0);
        rta_size(RTA_N_DEF, RTA_HOP_DEF);
    }
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
