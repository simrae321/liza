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
    ptest_check(&t, u, &r);
    printf("good unit, 1 dB quieter: %s - %s\n", r.pass ? "PASS" : "FAIL", r.why);
    CHECK(r.pass && fabsf(r.sens_dev + 0.97f) < 0.2f);
    make(u, -14.0f, 0, 0, 0);                         /* 4 dB quieter: sensitivity */
    ptest_check(&t, u, &r);
    printf("4 dB quiet: %s - %s\n", r.pass ? "PASS" : "FAIL", r.why);
    CHECK(!r.pass && !r.sens_ok && r.resp_ok && strstr(r.why, "low"));
    make(u, -10.0f, 0, 2500, -6);                     /* a 6 dB dip at 2.5 kHz: response */
    ptest_check(&t, u, &r);
    printf("dip at 2.5 kHz: %s - %s\n", r.pass ? "PASS" : "FAIL", r.why);
    CHECK(!r.pass && r.sens_ok && !r.resp_ok && fabsf(r.worst_hz - 2500) < 150 && r.worst_dev < -4.5f && r.bad_lo > 1800 && r.bad_hi < 3500);
    make(u, -10.0f, 0, 150, 5);                       /* a 5 dB peak at 150 Hz */
    ptest_check(&t, u, &r);
    printf("peak at 150 Hz: %s - %s\n", r.pass ? "PASS" : "FAIL", r.why);
    CHECK(!r.pass && !r.resp_ok && r.worst_dev > 3 && strstr(r.why, "high"));
    make(u, -10.0f, 0, 40, -10);                      /* outside the range checked (40 Hz): ignored */
    ptest_check(&t, u, &r);
    printf("dip at 40 Hz (below the range): %s - %s\n", r.pass ? "PASS" : "FAIL", r.why);
    CHECK(r.pass);
    /* the files */
    mkdir("/tmp/liza_pt", 0777);
    snprintf(t.product, sizeof(t.product), "LS50 woofer");
    CHECK(ptest_save("/tmp/liza_pt/LS50 woofer.lzt", &t));
    ptest_t b;
    CHECK(ptest_load("/tmp/liza_pt/LS50 woofer.lzt", &b));
    CHECK(!strcmp(b.product, t.product) && b.nstd == t.nstd && b.have == 3 && !memcmp(b.ref, t.ref, sizeof(t.ref)) && b.ref_sens == t.ref_sens && b.tol_db == t.tol_db);
    remove("/tmp/liza_pt/LS50 woofer_log.csv");
    CHECK(ptest_log_count("/tmp/liza_pt/LS50 woofer_log.csv") == 0);
    make(u, -10.0f, 0, 2500, -6); ptest_check(&t, u, &r);
    CHECK(ptest_log("/tmp/liza_pt/LS50 woofer_log.csv", 1, &r));
    make(u, -10.2f, 0, 0, 0); ptest_check(&t, u, &r);
    CHECK(ptest_log("/tmp/liza_pt/LS50 woofer_log.csv", 2, &r));
    printf("log: %d units\n", ptest_log_count("/tmp/liza_pt/LS50 woofer_log.csv"));
    CHECK(ptest_log_count("/tmp/liza_pt/LS50 woofer_log.csv") == 2);
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
