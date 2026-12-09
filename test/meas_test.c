/* The measurement: a simulated speaker (5 ms away, -6 dB, a one-pole roll-off at 5 kHz, and a known
 * 2nd and 3rd harmonic), measured with the sweep. */
#include "meas.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d: %s\n", __LINE__, #c); fails++; } } while (0)

static float onepole_db(float f, float a)
{
    const double w = 2 * M_PI * f / MEAS_RATE, re = 1 - (1 - a) * cos(w), im = (1 - a) * sin(w);
    return (float)(20 * log10(a / sqrt(re * re + im * im)));
}
static int idx(float hz) { return (int)lroundf((MEAS_PTS - 1) * log10f(hz / 20) / 3); }

int main(void)
{
    static float sw[MEAS_SWEEP_N], rec[MEAS_REC_N];
    static meas_result_t r;
    const float A = 0.1f, a2 = 0.2f, a3 = 2.0f, g = 0.5f, a = 1 - expf(-2 * (float)M_PI * 5000 / MEAS_RATE);
    const int delay = MEAS_RATE * 5 / 1000;
    meas_make_sweep(sw, A);
    unsigned seed = 7;
    float y = 0;
    for (int i = 0; i < MEAS_REC_N; i++) {
        const int j = i - MEAS_PRE - delay;
        const float x = j >= 0 && j < MEAS_SWEEP_N ? sw[j] : 0;
        const float nl = x + a2 * x * x + a3 * x * x * x;     /* the distortion, then the roll-off */
        y += a * (nl - y);
        seed = seed * 1664525u + 1013904223u;
        rec[i] = g * y + 3e-5f * ((float)(seed >> 8) / 8388608.0f - 1);   /* noise about -94 dBFS */
    }
    clock_t t0 = clock();
    const int ret = meas_analyse(sw, rec, MEAS_REC_N, &r, NULL);
    printf("analysis %.2f s on the PC; result %d\n", (double)(clock() - t0) / CLOCKS_PER_SEC, ret);
    CHECK(ret == MEAS_OK);
    printf("arrival %.2f ms (want 5.00), peak to noise %.0f dB, recording peak %.3f\n", r.delay_ms, r.snr_db, r.rec_peak);
    CHECK(fabsf(r.delay_ms - 5) < 0.1f && r.snr_db > 40);
    static const float fs[] = { 30, 100, 300, 1000, 3000, 10000, 18000 };
    for (int i = 0; i < 7; i++) {
        const float want = 20 * log10f(g) + onepole_db(fs[i], a);
        const float got = r.resp[idx(fs[i])];
        printf("  %5.0f Hz: %+.2f dB (want %+.2f)\n", fs[i], got, want);
        CHECK(fabsf(got - want) < (fs[i] < 50 ? 0.5f : 0.25f));
    }
    /* the harmonics at 300 Hz: H2 a2 A/2 = -40 dB, H3 a3 A^2/4 = -46 dB, below the fundamental */
    const int k = idx(300);
    const float d2 = r.h2[k] - r.resp[k], d3 = r.h3[k] - r.resp[k], dt = r.thd[k] - r.resp[k];
    printf("at 300 Hz: H2 %+.1f dB (want -40.0), H3 %+.1f dB (want -46.0), THD %+.1f dB (%.2f%%; want %.2f%%)\n",
           d2, d3, dt, 100 * pow(10, dt / 20), 100 * sqrt(0.01 * 0.01 + 0.005 * 0.005));
    CHECK(fabsf(d2 + 40) < 1.0f && fabsf(d3 + 46) < 1.0f && fabsf(dt - 20 * log10f(sqrtf(1e-4f + 2.5e-5f))) < 1.0f);
    printf("the noise floor at 300 Hz: %+.1f dB below the response (the noise was about -94 dBFS)\n", r.noise[k] - r.resp[k]);
    CHECK(r.noise[k] - r.resp[k] < -60 && r.h2[k] > r.noise[k] + 20 && r.noise[idx(15000)] == MEAS_NONE);
    const int k2 = idx(2000);
    printf("at 2 kHz: H2 %+.1f dB, H3 %+.1f dB (the roll-off takes a little off them)\n", r.h2[k2] - r.resp[k2], r.h3[k2] - r.resp[k2]);
    CHECK(fabsf(r.h2[k2] - r.resp[k2] + 40 - (onepole_db(4000, a) - onepole_db(2000, a))) < 1.0f);
    CHECK(r.h2[idx(15000)] == MEAS_NONE && r.h3[idx(8000)] == MEAS_NONE);
    /* a clean system: no harmonics to speak of */
    for (int i = 0; i < MEAS_REC_N; i++) {
        const int j = i - MEAS_PRE - delay;
        rec[i] = j >= 0 && j < MEAS_SWEEP_N ? sw[j] : 0;
    }
    meas_analyse(sw, rec, MEAS_REC_N, &r, NULL);
    printf("clean: the impulse response kept: its peak %.3f at %d (an impulse, band-limited to 18 Hz - 21 kHz), 10 before it %+.4f\n",
           r.ir[MEAS_IR_PRE], MEAS_IR_PRE, r.ir[MEAS_IR_PRE - 10]);
    CHECK(r.ir[MEAS_IR_PRE] > 0.8f && r.ir[MEAS_IR_PRE] < 1.0f && fabsf(r.ir[MEAS_IR_PRE - 10]) < 0.05f);
    printf("clean: 1 kHz %+.2f dB, H2 at 300 Hz %+.1f dB, THD at 1 kHz %+.1f dB\n", r.resp[idx(1000)], r.h2[k] - r.resp[k], r.thd[idx(1000)] - r.resp[idx(1000)]);
    CHECK(fabsf(r.resp[idx(1000)]) < 0.05f && r.h2[k] - r.resp[k] < -90 && r.thd[idx(1000)] - r.resp[idx(1000)] < -90);
    /* silence: too quiet */
    for (int i = 0; i < MEAS_REC_N; i++) { seed = seed * 1664525u + 1013904223u; rec[i] = 1e-3f * ((float)(seed >> 8) / 8388608.0f - 1); }
    CHECK(meas_analyse(sw, rec, MEAS_REC_N, &r, NULL) == MEAS_QUIET);
    printf("silence: peak to noise %.0f dB: too quiet\n", r.snr_db);
    /* reverberation time: a room made of a direct sound and a tail of noise dying away exponentially,
     * over a floor of noise; RT60 0.5 s, then 0.25 s */
    for (int run = 0; run < 2; run++) {
        const float want = run ? 0.25f : 0.5f;
        static float ir[MEAS_RT_LEN];
        for (int i = 0; i < MEAS_RT_LEN; i++) ir[i] = 0;
        ir[0] = 1;
        unsigned sd = 5;
        for (int i = 1; i < MEAS_RT_LEN; i++) {           /* the tail: noise dying away */
            sd = sd * 1664525u + 1013904223u;
            ir[i] += 0.05f * expf(-6.9078f * (float)i / MEAS_RATE / want) * ((float)(sd >> 8) / 8388608.0f - 1);
        }
        for (int i = 0; i < MEAS_RT_LEN; i++) { sd = sd * 1664525u + 1013904223u; ir[i] += 1e-5f * ((float)(sd >> 8) / 8388608.0f - 1); }
        float rt[MEAS_RT_BANDS];
        meas_rt(ir, MEAS_RT_LEN, rt);
        printf("reverberation time (want %.2f s):", (double)want);
        for (int b = 0; b < MEAS_RT_BANDS; b++) printf(" %g Hz %.3f;", (double)MEAS_RT_FC[b], (double)rt[b]);
        printf("\n");
        for (int b = 0; b < MEAS_RT_BANDS; b++)        /* (the bass varies more: few modes in a short, narrow band) */
            CHECK(fabsf(rt[b] - want) < (b == 0 ? 0.3f : b == 1 ? 0.15f : 0.1f) * want);
    }
    /* smoothing: a notch is filled in by 1/3 octave */
    static float c[MEAS_PTS], s3[MEAS_PTS];
    for (int i = 0; i < MEAS_PTS; i++) c[i] = (i == 500) ? -30 : 0;
    meas_smooth(c, s3, 1.0f / 3);
    printf("smoothing: a one-point -30 dB notch is %+.2f dB at 1/3 octave\n", s3[500]);
    CHECK(s3[500] > -0.2f && s3[500] < -0.01f);
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
