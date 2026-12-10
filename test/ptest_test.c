/* Production testing: three standards make a reference; units within the limits pass, a quiet one,
 * one with a dip and one with a peak fail, each for the right reason; the files. */
#include "ptest.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <sys/stat.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d: %s\n", __LINE__, #c); fails++; } } while (0)

/* a speaker's curve: a bass roll-off at 60 Hz, a treble one at 15 kHz, a little wobble; plus a change */
static void make(float *c, float level, float wob, float dip_hz, float dip_db)
{
    for (int i = 0; i < MEAS_PTS; i++) {
        const float f = MEAS_HZ(i);
        float d = level - 10 * log10f(1 + powf(60 / f, 4)) - 10 * log10f(1 + powf(f / 15000, 2)) + wob * sinf(i * 0.05f);
        if (dip_hz > 0) d += dip_db * expf(-powf(log2f(f / dip_hz) / 0.25f, 2));
        c[i] = d;
    }
}

int main(void)
{
    ptest_t t;
    ptest_defaults(&t);
    static float s1[MEAS_PTS], s2[MEAS_PTS], s3[MEAS_PTS], u[MEAS_PTS];
    make(s1, -10.0f, 0.3f, 0, 0); make(s2, -10.5f, -0.2f, 0, 0); make(s3, -9.6f, 0.1f, 0, 0);
    const float *st[3] = { s1, s2, s3 };
    ptest_build(&t, st, 3);
    printf("reference: sensitivity %.2f dB; the standards stray up to %.2f dB from it (100 Hz - 10 kHz)\n", t.ref_sens, ptest_spread_max(&t));
    CHECK(fabsf(t.ref_sens + 10.03f) < 0.3f && ptest_spread_max(&t) < 0.8f && t.have == 3);
    ptest_result_t r;
    make(u, -11.0f, 0.2f, 0, 0);                      /* 1 dB quieter (the microphone a little further), same shape */
    ptest_check(&t, u, NULL, &r);
    printf("good unit, 1 dB quieter: %s - %s\n", r.pass ? "PASS" : "FAIL", r.why);
    CHECK(r.pass && fabsf(r.sens_dev + 0.97f) < 0.2f);
    make(u, -14.0f, 0, 0, 0);                         /* 4 dB quieter: sensitivity */
    ptest_check(&t, u, NULL, &r);
    printf("4 dB quiet: %s - %s\n", r.pass ? "PASS" : "FAIL", r.why);
    CHECK(!r.pass && !r.sens_ok && r.resp_ok && strstr(r.why, "low"));
    make(u, -10.0f, 0, 2500, -6);                     /* a 6 dB dip at 2.5 kHz: response */
    ptest_check(&t, u, NULL, &r);
    printf("dip at 2.5 kHz: %s - %s\n", r.pass ? "PASS" : "FAIL", r.why);
    CHECK(!r.pass && r.sens_ok && !r.resp_ok && fabsf(r.worst_hz - 2500) < 150 && r.worst_dev < -4.5f && r.bad_lo > 1800 && r.bad_hi < 3500);
    make(u, -10.0f, 0, 150, 5);                       /* a 5 dB peak at 150 Hz */
    ptest_check(&t, u, NULL, &r);
    printf("peak at 150 Hz: %s - %s\n", r.pass ? "PASS" : "FAIL", r.why);
    CHECK(!r.pass && !r.resp_ok && r.worst_dev > 3 && strstr(r.why, "high"));
    make(u, -10.0f, 0, 40, -10);                      /* outside the range checked (40 Hz): ignored */
    ptest_check(&t, u, NULL, &r);
    printf("dip at 40 Hz (below the range): %s - %s\n", r.pass ? "PASS" : "FAIL", r.why);
    CHECK(r.pass);
    /* woofer polarity: a two-way speaker's impulse response (a woofer's 150 Hz-ish ringing, and a
     * tweeter's spike at the arrival); three standards; a good unit (a little shifted and noisy), one
     * with the woofer reversed, one wholly reversed, one with the tweeter reversed (left to the response
     * check: its polarity, rightly, passes) */
    {
        static meas_result_t m;
        static float seg[4][PT_POL_N], useg[PT_POL_N];
        unsigned sd = 9;
        #define MAKE_IR(wsign, tsign, shift, noise) do { \
            for (int i = 0; i < MEAS_IR_N; i++) { \
                const float tt = (float)(i - MEAS_IR_PRE - (shift)) / MEAS_RATE; \
                float v = 0; \
                if (tt >= 0) v += (wsign) * 0.4f * expf(-tt / 0.004f) * sinf(2 * 3.14159f * 150 * tt + 0.3f); \
                if (i == MEAS_IR_PRE + (shift)) v += (tsign) * 1.0f; \
                sd = sd * 1664525u + 1013904223u; \
                m.ir[i] = v + (noise) * ((float)(sd >> 8) / 8388608.0f - 1); } } while (0)
        const float *sg[3];
        for (int k = 0; k < 3; k++) { MAKE_IR(1, 1, k, 0.002f); ptest_polband(&t, &m, seg[k]); sg[k] = seg[k]; }
        ptest_build_pol(&t, sg, 3);
        printf("polarity reference: the standards match it at %.2f or better\n", t.pol_worst);
        CHECK(t.pol_have && t.pol_worst > 0.95f);
        make(u, -10.0f, 0, 0, 0);
        const struct { const char *what; float ws, ts; int sh; int want; } cases[] = {
            { "good, 0.3 ms later", 1, 1, 14, 1 }, { "woofer reversed", -1, 1, 0, 0 }, { "all reversed", -1, -1, 0, 0 }, { "tweeter reversed", 1, -1, 0, 1 },
        };
        for (int c = 0; c < 4; c++) {
            MAKE_IR(cases[c].ws, cases[c].ts, cases[c].sh, 0.002f);
            ptest_polband(&t, &m, useg);
            ptest_check(&t, u, useg, &r);
            printf("  %s: match %+.2f: %s - %s\n", cases[c].what, r.pol_r, r.pass ? "PASS" : "FAIL", r.why);
            CHECK(r.pol_checked && r.pass == (cases[c].want != 0));
            if (!cases[c].want) CHECK(r.pol_r < -0.9f && strstr(r.why, "reversed"));
        }
        /* nothing like it (noise only): unclear, so it fails and asks for another go */
        for (int i = 0; i < MEAS_IR_N; i++) { sd = sd * 1664525u + 1013904223u; m.ir[i] = 0.01f * ((float)(sd >> 8) / 8388608.0f - 1); }
        ptest_polband(&t, &m, useg);
        ptest_check(&t, u, useg, &r);
        printf("  noise only: match %+.2f: %s - %s\n", r.pol_r, r.pass ? "PASS" : "FAIL", r.why);
        CHECK(!r.pass && strstr(r.why, "unclear"));
        ptest_check(&t, u, NULL, &r);              /* (not given: not checked) */
        CHECK(r.pass && !r.pol_checked);
    }
    /* the files */
    mkdir("/tmp/liza_pt", 0777);
    snprintf(t.product, sizeof(t.product), "LS50 woofer");
    CHECK(ptest_save("/tmp/liza_pt/LS50 woofer.lzt", &t));
    ptest_t b;
    CHECK(ptest_load("/tmp/liza_pt/LS50 woofer.lzt", &b));
    CHECK(!strcmp(b.product, t.product) && b.nstd == t.nstd && b.have == 3 && !memcmp(b.ref, t.ref, sizeof(t.ref)) && b.ref_sens == t.ref_sens && b.tol_db == t.tol_db);
    CHECK(b.pol_on && b.pol_have && !memcmp(b.pol_ref, t.pol_ref, sizeof(t.pol_ref)) && b.p_lo == 80 && b.p_hi == 400);
    remove("/tmp/liza_pt/LS50 woofer_log.csv");
    CHECK(ptest_log_count("/tmp/liza_pt/LS50 woofer_log.csv") == 0);
    make(u, -10.0f, 0, 2500, -6); ptest_check(&t, u, NULL, &r);
    CHECK(!ptest_log_has("/tmp/liza_pt/LS50 woofer_log.csv", "A1001"));
    CHECK(ptest_log("/tmp/liza_pt/LS50 woofer_log.csv", "A1001", false, &r));
    make(u, -10.2f, 0, 0, 0); ptest_check(&t, u, NULL, &r);
    CHECK(ptest_log_has("/tmp/liza_pt/LS50 woofer_log.csv", "A1001") && !ptest_log_has("/tmp/liza_pt/LS50 woofer_log.csv", "A100"));
    CHECK(ptest_log("/tmp/liza_pt/LS50 woofer_log.csv", "A1001", true, &r));
    printf("log: %d units\n", ptest_log_count("/tmp/liza_pt/LS50 woofer_log.csv"));
    CHECK(ptest_log_count("/tmp/liza_pt/LS50 woofer_log.csv") == 2);
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
