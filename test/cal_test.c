/* The microphone's calibration: a UMIK-1 style file read onto the grid; the measurements and the
 * analyser take it off. */
#include "cal.h"
#include "meas.h"
#include "rta.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d: %s\n", __LINE__, #c); fails++; } } while (0)
static int idx(float hz) { return (int)lroundf((MEAS_PTS - 1) * log10f(hz / 20) / 3); }

int main(void)
{
    const char *path = "/tmp/liza_cal.txt";
    FILE *f = fopen(path, "w");
    fprintf(f, "\"Sens Factor =-1.578dB, AGain =18dB, SERNO: 7000000\"\n* a comment\n");
    fprintf(f, "10.054 -6.0 0\n50 -1.0 0\n100 0.0\n1000 0.0\n5000 2.0\n10000 4.0\n20000 -2.0\n24000 -3.0\n");
    fclose(f);
    static float pts[MEAS_PTS];
    char info[96];
    CHECK(cal_parse(path, pts, info, sizeof(info)));
    printf("parsed: %s\n", info);
    printf("at 20 Hz %+.2f, 50 %+.2f, 1k %+.2f, 7071 Hz %+.2f (halfway between 5k and 10k on a log scale: want +3), 20k %+.2f\n",
           pts[0], pts[idx(50)], pts[idx(1000)], pts[idx(7071)], pts[MEAS_PTS - 1]);
    CHECK(fabsf(pts[idx(50)] + 1) < 0.05f && fabsf(pts[idx(1000)]) < 0.01f && fabsf(pts[idx(7071)] - 3) < 0.05f && fabsf(pts[MEAS_PTS - 1] + 2) < 0.05f);
    CHECK(pts[0] < -3.5f && pts[0] > -5.5f);           /* (20 Hz: between 10 Hz's -6 and 50 Hz's -1) */
    f = fopen("/tmp/liza_notcal.txt", "w"); fputs("hello\nworld\n", f); fclose(f);
    CHECK(!cal_parse("/tmp/liza_notcal.txt", pts, info, sizeof(info)));
    cal_parse(path, pts, info, sizeof(info));

    /* a measurement of a clean system: flat, until the calibration is in use; then the microphone's
     * own level is taken off (a microphone 4 dB up at 10 kHz: the speaker reads 4 dB less there) */
    static float sw[MEAS_SWEEP_N], rec[MEAS_REC_N];
    static meas_result_t r;
    meas_make_sweep(sw, 0.1f);
    for (int i = 0; i < MEAS_REC_N; i++) { const int j = i - MEAS_PRE - 100; rec[i] = j >= 0 && j < MEAS_SWEEP_N ? sw[j] : 0; }
    meas_analyse(sw, rec, MEAS_REC_N, &r, NULL);
    const float before = r.resp[idx(10000)];
    cal_set(pts);
    CHECK(cal_get() != NULL && fabsf(cal_db(10000) - 4) < 0.05f);
    meas_analyse(sw, rec, MEAS_REC_N, &r, NULL);
    printf("measured, 10 kHz: %+.2f dB without, %+.2f with the calibration; 1 kHz %+.2f\n", before, r.resp[idx(10000)], r.resp[idx(1000)]);
    CHECK(fabsf(before) < 0.1f && fabsf(r.resp[idx(10000)] + 4) < 0.1f && fabsf(r.resp[idx(1000)]) < 0.1f);
    static float g[MEAS_PTS];
    meas_gate(r.ir, 5, g);
    printf("gated (5 ms), 10 kHz: %+.2f\n", g[idx(10000)]);
    CHECK(fabsf(g[idx(10000)] + 4) < 0.3f);

    /* the analyser: a 5 kHz tone at 0 dBFS reads -2 (the microphone's +2 taken off), once it's seen the change */
    rta_init(48000);
    rta_settings(RTA_FAST, RTA_FLAT);
    static float x[480];
    double ph = 0;
    for (int k = 0; k < 300; k++) {
        for (int i = 0; i < 480; i++) { x[i] = (float)sin(ph); ph += 2 * M_PI * 5000 / 48000; }
        rta_feed(x, 480);
        while (rta_step()) {}
    }
    rta_view_t v;
    rta_view(&v);
    int b5 = 0;
    for (int b = 0; b < RTA_BANDS; b++) if (fabsf(RTA_FC[b] - 5000) < 1) b5 = b;
    printf("analyser, 5 kHz tone at 0 dBFS: its band reads %+.2f dB (want -2)\n", v.level[b5]);
    CHECK(fabsf(v.level[b5] + 2) < 0.2f);
    cal_set(NULL);
    CHECK(cal_get() == NULL && cal_db(10000) == 0);
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
