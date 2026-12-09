/* The generator: levels read by the analyser, no clicks, the pink filter's RMS. */
#include "gen.h"
#include "rta.h"
#include <stdio.h>
#include <math.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d\n", __LINE__); fails++; } } while (0)
static float l[256], r[256], m[256];

static void run(float secs, double *rms, float *maxstep)
{
    double s = 0; long n = 0; float prev = 0, ms = 0;
    for (int k = 0; k < (int)(secs * 48000 / 256); k++) {
        gen_render(l, r, m, 256);
        rta_feed(m, 256);
        while (rta_step()) {}
        for (int i = 0; i < 256; i++) { s += (double)m[i] * m[i]; n++; float d = fabsf(m[i] - prev); if (d > ms) ms = d; prev = m[i]; }
    }
    if (rms) *rms = sqrt(s / n);
    if (maxstep) *maxstep = ms;
}

int main(void)
{
    gen_init(48000);
    rta_init(48000);
    rta_settings(RTA_SLOW, RTA_FLAT);
    /* the pink filter's own RMS (for PINK_RMS) */
    gen_cfg_t c = { true, GEN_PINK, 1000, -12, GEN_BOTH };
    gen_set(&c);
    double rms; float st;
    run(20, &rms, NULL);
    rta_view_t v; rta_view(&v);
    printf("pink at -12: RMS %.5f (want %.5f), total %+.2f dBFS\n", rms, 0.2512 * 0.7071, v.total);
    CHECK(fabs(rms - 0.2512 * 0.7071) < 0.005 && fabsf(v.total + 12) < 1.5f);   /* (the total is 20 Hz - 20 kHz only) */
    /* a sine at -20 and 1 kHz: its band, total; the left output only */
    c.kind = GEN_SINE; c.db = -20; c.out = GEN_LEFT;
    gen_set(&c);
    run(8, NULL, &st);              /* (Slow: the pink to die away) */
    rta_view(&v);
    float lr = 0, rr = 0; for (int i = 0; i < 256; i++) { lr += fabsf(l[i]); rr += fabsf(r[i]); }
    printf("sine -20 dBFS: 1 kHz band %+.2f, total %+.2f; left %.1f right %.1f; largest step %.4f\n", v.level[17], v.total, lr, rr, st);
    CHECK(fabsf(v.level[17] + 20) < 0.2f && fabsf(v.total + 20) < 0.3f && lr > 1 && rr == 0);
    /* switching on from off: a ramp, not a jump */
    c.on = false; gen_set(&c); run(0.1f, NULL, NULL);
    c.on = true; c.kind = GEN_SINE; c.db = 0; c.hz = 20000; c.out = GEN_BOTH; gen_set(&c);
    gen_render(l, r, m, 48);
    float mx = 0; for (int i = 0; i < 48; i++) if (fabsf(m[i]) > mx) mx = fabsf(m[i]);
    printf("first 1 ms after switching on at 0 dBFS: peak %.3f (a 20 ms ramp)\n", mx);
    CHECK(mx < 0.06f);
    /* noise is held at -12 */
    c.kind = GEN_WHITE; c.db = 0; gen_set(&c); gen_get(&c);
    CHECK(c.db == GEN_NOISE_MAX_DB);
    run(2, &rms, NULL);
    printf("white asked 0, held at %.0f: RMS %.4f (want %.4f)\n", c.db, rms, 0.2512 * 0.7071);
    CHECK(fabs(rms - 0.2512 * 0.7071) < 0.01);
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
