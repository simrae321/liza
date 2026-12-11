/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* Production testing (core/ptest.c): two pages.
 *
 *   LIZA  Production test: <product>                                         [Test][Setup]
 *
 * Setup: the graph (each standard, the reference in white, the tolerance shaded), then
 *   Product [name]   Standards [-] 3 [+]   [Measure standard 2 of 3]  [Start again]   [Save] [Load]
 *   Window, Smoothing (the level and the channel: Settings, the same for every test)
 *   Response: from [-]100 Hz[+] to [-]10 kHz[+] within +- [-]3.0 dB[+]
 *   Sensitivity: from [-]315 Hz[+] to [-]3.2 kHz[+] within +- [-]2.0 dB[+]
 *   Woofer polarity [On] from [-]80 Hz[+] to [-]400 Hz[+]
 *
 * Test: the graph (the reference's band; the unit as measured, green or red, with the reference moved to
 * its level dashed: the shape the response is checked against),
 * a big PASS or FAIL with the reason, the unit's serial number (it must be typed for each unit: the
 * keyboard's tick starts the test), how many passed and failed, and TEST. Each unit goes into the log
 * on the card (liza/tests/PRODUCT_log.csv), and its measurement into liza/tests/PRODUCT/SERIAL.lzm and
 * .txt. A serial number already in the log is tested again, and marked a retest.
 *
 * The standards' measurements are kept (PSRAM) while Liza is on, so a new window or smoothing makes the
 * reference again from them; a test loaded from the card has only its reference, so those two can't
 * change without measuring the standards again. */
#include "ui.h"
#include "ui_kit.h"
#include "ptest.h"
#include "meas.h"
#include "measure.h"
#include "mfile.h"
#include "sd.h"
#include "mic.h"
#include "rta.h"
#include "gen.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <sys/stat.h>
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#define BIG_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)
#else
#include <stdlib.h>
#define BIG_ALLOC(n) malloc(n)
#endif

#define PX 64                           /* the graphs */
#define PY 80
#define PW 600
#define PH_TEST 360
#define PH_SETUP 260
#define TDIR SD_DIR "/tests"
#define C_PASS 0x48BB78
#define C_FAIL 0xF56565
static const uint32_t SCOL[PT_MAX_STD] = { 0xB48CFF, 0x4FD1C5, 0xF6AD55, 0xF687B3, 0x63B3ED, 0x68D391, 0xFC8181, 0xFAF089, 0x9F7AEA, 0x81E6D9 };

static ptest_t s_t;                     /* the test (its settings and reference) */
static meas_result_t *s_std[PT_MAX_STD];  /* the standards measured this time (PSRAM) */
static float (*s_stdc)[MEAS_PTS];       /* their curves */
static float (*s_stdp)[PT_POL_N];       /* their pieces of impulse response for the polarity */
static float *s_useg;                   /* the last unit's */
static int s_nraw;                      /* standards with a measurement kept */
static float *s_unit;                   /* the last unit's curve */
static ptest_result_t s_res;
static bool s_have_res;
static int s_npass, s_nfail;
static char s_cur_sn[MFILE_TEXT];       /* the serial number being tested */
static bool s_cur_retest;
static int s_busy;                      /* 0, 1 measuring a standard, 2 measuring a unit */

static lv_obj_t *s_scr, *s_title, *s_tabs[2], *s_page[2];
static lv_obj_t *s_cv[2];               /* the two graphs */
static lv_obj_t *s_ylab[2][9];          /* their dB, every 5 */
static uint16_t *s_px[2];
static lv_obj_t *s_res_box, *s_res_txt, *s_why, *s_count, *s_testb, *s_tinfo, *s_sn;
static lv_obj_t *s_name, *s_kb, *s_nstd, *s_mstd, *s_sstat, *s_lvlinfo, *s_win, *s_sm, *s_val[8], *s_pol;
static lv_obj_t *s_ldlg, *s_llist, *s_lstat;
static char (*s_lnames)[MFILE_TEXT];
static int s_ln, s_lsel = -1;

static const float WINS[6] = { 0, 500, 2, 5, 10, 20 };
static const char *const WIN_N[6] = { "Auto", "Room", "2 ms", "5 ms", "10 ms", "20 ms" };
static const float SMS[4] = { 0, 1.0f / 12, 1.0f / 6, 1.0f / 3 };
static const char *const SM_N[4] = { "None", "1/12 oct", "1/6 oct", "1/3 oct" };

/* ------------------------------------------------------------ helpers */
static void lit(lv_obj_t *b, bool on)
{
    lv_obj_set_style_bg_color(b, lv_color_hex(on ? C_ACCENT : C_KEY), 0);
    lv_obj_set_style_text_color(lv_obj_get_child(b, 0), lv_color_hex(on ? C_BG : C_TEXT), 0);
}
static void fmt_hz(float hz, char *b, size_t n)
{
    if (hz >= 1000) snprintf(b, n, "%g kHz", (double)(roundf(hz / 100) / 10)); else snprintf(b, n, "%g Hz", (double)roundf(hz));
}
static int fc_index(float hz)                   /* the nearest 1/3-octave centre */
{
    int best = 0;
    for (int i = 1; i < RTA_BANDS; i++) if (fabsf(log2f(RTA_FC[i] / hz)) < fabsf(log2f(RTA_FC[best] / hz))) best = i;
    return best;
}
static bool complete(void) { return s_t.have >= s_t.nstd && s_t.nstd >= 1; }
static void set_label(lv_obj_t *b, const char *t) { lv_label_set_text(lv_obj_get_child(b, 0), t); }

/* ------------------------------------------------------------ the graphs */
static int gx(float hz) { return (int)lroundf((PW - 1) * log10f(hz / 20.0f) / 3.0f); }
static float s_top[2], s_span[2] = { 40, 40 };
static int gy(int g, float db, int h) { float f = (s_top[g] - db) / s_span[g]; f = f < 0 ? 0 : f > 1 ? 1 : f; return (int)(f * (h - 1)); }
static inline uint16_t px(uint32_t c) { return lv_color_to_u16(lv_color_hex(c)); }
static void rect(uint16_t *p, int h, int x0, int y0, int x1, int y1, uint16_t c)
{
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > PW) x1 = PW;
    if (y1 > h) y1 = h;
    for (int y = y0; y < y1; y++) for (int x = x0; x < x1; x++) p[y * PW + x] = c;
}
static void curve_d(int g, const float *c, float shift, uint16_t col, int thick, int h, bool dashed)
{
    int prev = -1;
    for (int x = 0; x < PW; x++) {
        const int i = (int)lroundf((float)x * (MEAS_PTS - 1) / (PW - 1));
        if (c[i] <= MEAS_NONE || (dashed && (x / 6) % 2)) { prev = -1; continue; }
        const int y = gy(g, c[i] - shift, h), q = prev < 0 ? y : prev;
        rect(s_px[g], h, x, y < q ? y : q, x + 1, (y < q ? q : y) + thick, col);
        prev = y;
    }
}
static void curve(int g, const float *c, float shift, uint16_t col, int thick, int h) { curve_d(g, c, shift, col, thick, h, false); }
/* g 0: the test's graph, 1: the setup's. The band (reference +- tolerance, over the check's range),
 * the reference, then the standards (setup) or the unit (test). */
static void draw(int g)
{
    const int h = g ? PH_SETUP : PH_TEST;
    uint16_t *p = s_px[g];
    if (!p) return;
    float mx = -1000;
    for (int i = 0; i < MEAS_PTS; i++) if (s_t.ref[i] > mx) mx = s_t.ref[i];
    if (g == 1) for (int k = 0; k < s_nraw && k < s_t.nstd; k++) for (int i = 0; i < MEAS_PTS; i++) if (s_stdc[k][i] > mx) mx = s_stdc[k][i];
    if (g == 0 && s_have_res) for (int i = 0; i < MEAS_PTS; i++) if (s_unit[i] > mx) mx = s_unit[i];
    s_top[g] = mx > -1000 ? 5 * ceilf((mx + s_t.tol_db + 4) / 5) : 0;
    const uint16_t bg = px(C_PANEL), ln = px(C_LINE), band = lv_color_to_u16(lv_color_mix(lv_color_hex(C_ACCENT), lv_color_hex(C_PANEL), 50));
    static uint8_t hl[PH_TEST], vl[PW];
    memset(hl, 0, sizeof(hl));
    memset(vl, 0, sizeof(vl));
    for (float d = s_top[g]; d >= s_top[g] - s_span[g]; d -= 5) hl[gy(g, d, h)] = 1;
    for (int k = 0; k < 9; k++) {
        char b[12];
        const float d = s_top[g] - 5.0f * (float)k;
        snprintf(b, sizeof(b), "%.0f", (double)(d + 0.0f));
        lv_label_set_text(s_ylab[g][k], b);
        lv_obj_set_y(s_ylab[g][k], PY + gy(g, d, h) - 8);
    }
    for (float d = 10; d <= 10000; d *= 10) for (int m = 1; m <= 10; m++) { const int x = gx(d * (float)m); if (x > 0 && x < PW && (m == 1 || m == 2 || m == 5 || m == 10)) vl[x] = 1; }
    for (int y = 0; y < h; y++) for (int x = 0; x < PW; x++) p[y * PW + x] = vl[x] || hl[y] ? ln : bg;
    const int x0 = gx(s_t.f_lo), x1 = gx(s_t.f_hi);
    for (int x = x0 < 0 ? 0 : x0; x <= x1 && x < PW; x++) {   /* the band */
        const int i = (int)lroundf((float)x * (MEAS_PTS - 1) / (PW - 1));
        if (s_t.ref[i] <= MEAS_NONE) continue;
        const int ya = gy(g, s_t.ref[i] + s_t.tol_db, h), yb = gy(g, s_t.ref[i] - s_t.tol_db, h);
        for (int y = ya; y <= yb; y++) if (!vl[x] && !hl[y]) p[y * PW + x] = band;
    }
    if (g == 1) for (int k = 0; k < s_nraw && k < s_t.nstd; k++) curve(g, s_stdc[k], 0, px(SCOL[k]), 1, h);
    curve(g, s_t.ref, 0, px(C_TEXT), g ? 2 : 1, h);
    /* the unit as measured; over it, dashed, the reference moved to the unit's level (by its sensitivity
     * difference): the shape the response is checked against, within +- the tolerance */
    if (g == 0 && s_have_res) {
        const uint32_t uc = s_res.pass ? C_PASS : C_FAIL;
        curve(g, s_unit, 0, px(uc), 2, h);
        curve_d(g, s_t.ref, -s_res.sens_dev, px(C_TEXT), 1, h, true);    /* (on top: where the unit follows it, both show) */
    }
    lv_obj_invalidate(s_cv[g]);
}
static lv_obj_t *graph(lv_obj_t *page, int g, int h)
{
    s_px[g] = BIG_ALLOC(sizeof(uint16_t) * PW * (size_t)h);
    for (int k = 0; k < 9; k++) {
        s_ylab[g][k] = kit_text(page, 8, PY, &lv_font_montserrat_12, C_DIM, "");
        lv_obj_set_width(s_ylab[g][k], PX - 14);
        lv_obj_set_style_text_align(s_ylab[g][k], LV_TEXT_ALIGN_RIGHT, 0);
    }
    lv_obj_t *cv = lv_canvas_create(page);
    lv_obj_set_pos(cv, PX, PY);
    if (s_px[g]) lv_canvas_set_buffer(cv, s_px[g], PW, h, LV_COLOR_FORMAT_RGB565);
    static const float fl[6] = { 20, 100, 1000, 10000, 20000, 200 };
    for (int i = 0; i < 6; i++) {
        char b[16];
        if (fl[i] >= 1000) snprintf(b, sizeof(b), "%gk", (double)fl[i] / 1000); else snprintf(b, sizeof(b), "%g", (double)fl[i]);
        lv_obj_t *l = kit_text(page, PX + gx(fl[i]) - 20, PY + h + 4, &lv_font_montserrat_12, C_DIM, b);
        lv_obj_set_width(l, 40);
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    }
    return cv;
}

/* ------------------------------------------------------------ showing */
static void show_title(void)
{
    char b[96];
    snprintf(b, sizeof(b), "Production test: %s", s_t.product);
    lv_label_set_text(s_title, b);
}
static void show_setup(void)
{
    char b[200], a[24], c[24];
    snprintf(b, sizeof(b), "%d", s_t.nstd);
    lv_label_set_text(s_nstd, b);
    if (s_busy == 1) snprintf(b, sizeof(b), "Measuring standard %d...", s_t.have + 1);
    else if (complete()) snprintf(b, sizeof(b), "Reference done (%d)", s_t.nstd);
    else snprintf(b, sizeof(b), "Measure standard %d of %d", s_t.have + 1, s_t.nstd);
    set_label(s_mstd, b);
    lit(s_mstd, s_busy == 1);
    snprintf(b, sizeof(b), "%d dBFS, %s\n(in Settings)", settings_plevel(), settings_pchan() == 2 ? "right" : "left");
    lv_label_set_text(s_lvlinfo, b);
    int w = 0;
    for (int i = 0; i < 6; i++) if (fabsf(WINS[i] - s_t.win_ms) < 0.01f) w = i;
    set_label(s_win, WIN_N[w]);
    int m = 0;
    for (int i = 0; i < 4; i++) if (fabsf(SMS[i] - s_t.smooth_oct) < 0.001f) m = i;
    set_label(s_sm, SM_N[m]);
    const float v[8] = { s_t.f_lo, s_t.f_hi, s_t.tol_db, s_t.s_lo, s_t.s_hi, s_t.s_tol_db, s_t.p_lo, s_t.p_hi };
    set_label(s_pol, s_t.pol_on ? "On" : "Off");
    lit(s_pol, s_t.pol_on);
    for (int i = 0; i < 8; i++) {
        if (i == 2 || i == 5) snprintf(a, sizeof(a), "%.1f dB", (double)v[i]); else fmt_hz(v[i], a, sizeof(a));
        lv_label_set_text(s_val[i], a);
    }
    if (s_t.have == 0) snprintf(b, sizeof(b), "Measure each standard in turn, in the same place as the units will be.");
    else {
        const float sp = ptest_spread_max(&s_t);
        fmt_hz(s_t.f_lo, a, sizeof(a)); fmt_hz(s_t.f_hi, c, sizeof(c));
        if (s_t.have < 2) snprintf(b, sizeof(b), "%d of %d measured.", s_t.have, s_t.nstd);
        else snprintf(b, sizeof(b), "%d of %d measured: they differ from their average by up to %.1f dB (%s to %s)%s", s_t.have,
                      s_t.nstd, (double)sp, a, c, sp > s_t.tol_db * 0.7f ? ": close to the tolerance!" : ".");
        const size_t n = strlen(b);
        if (s_t.pol_on && !s_t.pol_have) snprintf(b + n, sizeof(b) - n, " Woofer polarity: measure the standards again for it.");
        else if (s_t.pol_on && s_t.have >= 2)
            snprintf(b + n, sizeof(b) - n, s_t.pol_worst < 0.8f ? " Woofer polarity: a standard doesn't match the others (%.2f)!"
                                                                : " Woofer polarity: they agree (%.2f or better).", (double)s_t.pol_worst);
    }
    lv_label_set_text(s_sstat, b);
    show_title();
    draw(1);
}
static void show_test(void)
{
    char b[400];
    if (!complete()) {
        lv_label_set_text(s_res_txt, "NOT READY");
        lv_obj_set_style_bg_color(s_res_box, lv_color_hex(C_KEY), 0);
        snprintf(b, sizeof(b), "Make the reference first (Setup): %d of %d standards measured.", s_t.have, s_t.nstd);
        lv_label_set_text(s_why, b);
    } else if (s_busy == 2) {
        lv_label_set_text(s_res_txt, "TESTING");
        lv_obj_set_style_bg_color(s_res_box, lv_color_hex(C_KEY), 0);
        lv_label_set_text(s_why, "Keep quiet...");
    } else if (s_have_res) {
        lv_label_set_text(s_res_txt, s_res.pass ? "PASS" : "FAIL");
        lv_obj_set_style_bg_color(s_res_box, lv_color_hex(s_res.pass ? C_PASS : C_FAIL), 0);
        lv_label_set_text(s_why, s_res.why);
    } else {
        lv_label_set_text(s_res_txt, "READY");
        lv_obj_set_style_bg_color(s_res_box, lv_color_hex(C_KEY), 0);
        lv_label_set_text(s_why, "Put the unit in place, type its serial number, then TEST.");
    }
    snprintf(b, sizeof(b), "Tested %d:   passed %d, failed %d", s_npass + s_nfail, s_npass, s_nfail);
    lv_label_set_text(s_count, b);
    lit(s_testb, s_busy == 2);
    char a[24], c[24], d[24], e[24];
    fmt_hz(s_t.f_lo, a, sizeof(a)); fmt_hz(s_t.f_hi, c, sizeof(c)); fmt_hz(s_t.s_lo, d, sizeof(d)); fmt_hz(s_t.s_hi, e, sizeof(e));
    snprintf(b, sizeof(b), "Response %s to %s within +-%.1f dB (shaded); sensitivity %s to %s within +-%.1f dB; woofer polarity %s. "
             "%d standards. The unit as measured; dashed, the reference at the unit's level (its shape is checked against that).",
             a, c, (double)s_t.tol_db, d, e, (double)s_t.s_tol_db,
             !s_t.pol_on ? "off" : s_t.pol_have ? "on" : "not checked (measure the standards again)", s_t.nstd);
    lv_label_set_text(s_tinfo, b);
    show_title();
    draw(0);
}
static void show_page(int p)
{
    for (int i = 0; i < 2; i++) {
        lit(s_tabs[i], i == p);
        if (i == p) lv_obj_remove_flag(s_page[i], LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(s_page[i], LV_OBJ_FLAG_HIDDEN);
    }
    if (p == 0) show_test(); else show_setup();
}

/* ------------------------------------------------------------ the reference */
static void rebuild(void)                       /* from the standards measured (as many as wanted) */
{
    const int n = s_nraw < s_t.nstd ? s_nraw : s_t.nstd;
    if (n == 0) {                               /* (none here: a loaded reference stays as it was) */
        return;
    }
    const float *c[PT_MAX_STD], *pg[PT_MAX_STD];
    for (int k = 0; k < n; k++) {
        ptest_curve(&s_t, s_std[k], s_stdc[k]);
        c[k] = s_stdc[k];
        ptest_polband(&s_t, s_std[k], s_stdp[k]);
        pg[k] = s_stdp[k];
    }
    ptest_build(&s_t, c, n);
    ptest_build_pol(&s_t, pg, n);
}
static void forget(void)                        /* no reference: start again */
{
    s_nraw = 0;
    s_t.have = 0;
    for (int i = 0; i < MEAS_PTS; i++) { s_t.ref[i] = MEAS_NONE; s_t.spread[i] = 0; }
    s_t.ref_sens = MEAS_NONE;
    s_t.pol_have = false;
    s_have_res = false;
}
/* a change to the window or smoothing: the reference again from the standards here, or none */
static void curves_changed(void)
{
    if (s_nraw > 0) rebuild();
    else if (s_t.have > 0) { forget(); lv_label_set_text(s_sstat, "The reference was loaded: measure the standards again for a new window or smoothing."); }
    s_have_res = false;
}

/* ------------------------------------------------------------ setup's controls */
static void nstd_cb(lv_event_t *e)
{
    const int d = (int)(intptr_t)lv_event_get_user_data(e);
    const int n = s_t.nstd + d;
    if (n < 1 || n > PT_MAX_STD) return;
    s_t.nstd = n;
    if (s_nraw > 0) rebuild();
    else if (s_t.have > n) s_t.have = n;
    show_setup();
}
static bool start_measure(void)                 /* at Settings' level, on its channel (and noted in the test) */
{
    s_t.level_db = settings_plevel();
    s_t.out = settings_pchan();
    return measure_start((float)s_t.level_db, s_t.out);
}
static void mstd_cb(lv_event_t *e)
{
    (void)e;
    if (s_busy) return;
    if (complete()) { lv_label_set_text(s_sstat, "All the standards are measured: Start again for a new reference, or add one (+)."); return; }
    if (s_nraw < s_t.have) { forget(); }       /* (a loaded reference: this starts a new one) */
    gen_cfg_t g;
    gen_get(&g);
    if (g.on) { g.on = false; gen_set(&g); }
    if (start_measure()) { s_busy = 1; show_setup(); }
}
static void again_cb(lv_event_t *e) { (void)e; if (!s_busy) { forget(); show_setup(); } }
static void win_cb(lv_event_t *e)
{
    (void)e;
    int w = 0;
    for (int i = 0; i < 6; i++) if (fabsf(WINS[i] - s_t.win_ms) < 0.01f) w = i;
    s_t.win_ms = WINS[(w + 1) % 6];
    curves_changed();
    show_setup();
}
static void sm_cb(lv_event_t *e)
{
    (void)e;
    int m = 0;
    for (int i = 0; i < 4; i++) if (fabsf(SMS[i] - s_t.smooth_oct) < 0.001f) m = i;
    s_t.smooth_oct = SMS[(m + 1) % 4];
    curves_changed();
    show_setup();
}
static void step_cb(lv_event_t *e)              /* the steppers: which (0..7) and which way, in the data */
{
    const int v = (int)(intptr_t)lv_event_get_user_data(e), which = v / 2, up = v & 1;
    float *f[8] = { &s_t.f_lo, &s_t.f_hi, &s_t.tol_db, &s_t.s_lo, &s_t.s_hi, &s_t.s_tol_db, &s_t.p_lo, &s_t.p_hi };
    if (which == 2 || which == 5) {             /* tolerances: 0.5 dB a step */
        const float n = *f[which] + (up ? 0.5f : -0.5f);
        if (n >= 0.5f && n <= 12) *f[which] = n;
    } else {                                    /* frequencies: a third of an octave a step, low below high */
        int i = fc_index(*f[which]) + (up ? 1 : -1);
        if (i < 0 || i >= RTA_BANDS) return;
        const float n = RTA_FC[i];
        if ((which == 0 && n >= s_t.f_hi) || (which == 1 && n <= s_t.f_lo) || (which == 3 && n >= s_t.s_hi) || (which == 4 && n <= s_t.s_lo)) return;
        if ((which == 6 && n >= s_t.p_hi / 1.9f) || (which == 7 && (n <= s_t.p_lo * 1.9f || n > 2000))) return;   /* (an octave at least) */
        *f[which] = n;
        if (which >= 6) {                       /* the polarity's band: its reference again, or none */
            if (s_nraw > 0) rebuild(); else s_t.pol_have = false;
        }
        if (which >= 3 && s_t.have) s_t.ref_sens = ptest_sens(&s_t, s_t.ref);   /* (the reference's own, for the new band) */
    }
    s_have_res = false;
    show_setup();
}
static void pol_cb(lv_event_t *e) { (void)e; s_t.pol_on = !s_t.pol_on; if (s_t.pol_on && s_nraw > 0) rebuild(); s_have_res = false; show_setup(); }
static void name_cb(lv_event_t *e)
{
    const lv_event_code_t c = lv_event_get_code(e);
    if (c == LV_EVENT_FOCUSED) { lv_keyboard_set_mode(s_kb, LV_KEYBOARD_MODE_TEXT_LOWER); lv_keyboard_set_textarea(s_kb, s_name); lv_obj_remove_flag(s_kb, LV_OBJ_FLAG_HIDDEN); }
}
static void test_cb(lv_event_t *e);
static void kb_cb(lv_event_t *e)
{
    const lv_event_code_t c = lv_event_get_code(e);
    if (c != LV_EVENT_READY && c != LV_EVENT_CANCEL) return;
    lv_obj_t *ta = lv_keyboard_get_textarea(s_kb);
    lv_obj_add_flag(s_kb, LV_OBJ_FLAG_HIDDEN);
    if (ta) lv_obj_remove_state(ta, LV_STATE_FOCUSED);
    if (ta == s_sn) {                           /* the serial number: the tick starts the test */
        if (c == LV_EVENT_READY && lv_textarea_get_text(s_sn)[0]) test_cb(NULL);
        return;
    }
    const char *t = lv_textarea_get_text(s_name);
    if (t[0]) snprintf(s_t.product, sizeof(s_t.product), "%s", t);
    show_setup();
}
static void sn_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) == LV_EVENT_FOCUSED) {
        lv_keyboard_set_mode(s_kb, LV_KEYBOARD_MODE_TEXT_UPPER);   /* (serial numbers: capitals, mostly) */
        lv_keyboard_set_textarea(s_kb, s_sn);
        lv_obj_remove_flag(s_kb, LV_OBJ_FLAG_HIDDEN);
    }
}
static void paths(char *lzt, char *log, size_t n)
{
    char fn[MFILE_TEXT];
    mfile_safe_name(s_t.product, fn, sizeof(fn));
    if (!fn[0]) snprintf(fn, sizeof(fn), "Test");
    snprintf(lzt, n, "%s/%s.lzt", TDIR, fn);
    snprintf(log, n, "%s/%s_log.csv", TDIR, fn);
}
static void unit_dir(char *d, size_t n)         /* liza/tests/PRODUCT: each unit's measurement */
{
    char fn[MFILE_TEXT];
    mfile_safe_name(s_t.product, fn, sizeof(fn));
    if (!fn[0]) snprintf(fn, sizeof(fn), "Test");
    snprintf(d, n, "%s/%s", TDIR, fn);
}
static void save_cb(lv_event_t *e)
{
    (void)e;
    char msg[160], lzt[300], log[300];
    if (!sd_mount(msg, sizeof(msg))) { lv_label_set_text(s_sstat, msg); return; }
    mkdir(TDIR, 0777);
    paths(lzt, log, sizeof(lzt));
    const bool ok = ptest_save(lzt, &s_t);
    sd_unmount();
    snprintf(msg, sizeof(msg), ok ? "Saved: liza/tests on the card. Units will be logged there too." : "Couldn't save it: is the card full, or locked?");
    lv_label_set_text(s_sstat, msg);
}
static void lrow_cb(lv_event_t *e)
{
    s_lsel = (int)(intptr_t)lv_event_get_user_data(e);
    for (uint32_t k = 0; k < lv_obj_get_child_count(s_llist); k++) {
        lv_obj_t *b = lv_obj_get_child(s_llist, (int32_t)k);
        lit(b, (int)(intptr_t)lv_obj_get_user_data(b) == s_lsel);
    }
}
static void load_open_cb(lv_event_t *e)
{
    (void)e;
    char msg[96];
    lv_obj_clean(s_llist);
    s_lsel = -1;
    lv_obj_remove_flag(s_ldlg, LV_OBJ_FLAG_HIDDEN);
    if (!s_lnames) s_lnames = BIG_ALLOC(sizeof(*s_lnames) * 64);
    if (!s_lnames) return;
    if (!sd_mount(msg, sizeof(msg))) { s_ln = 0; lv_label_set_text(s_lstat, msg); return; }
    s_ln = mfile_list_ext(TDIR, ".lzt", s_lnames, 64);
    sd_unmount();
    for (int i = 0; i < s_ln; i++) {
        lv_obj_t *b = kit_button(s_llist, 0, i * 52, 600, 46, s_lnames[i], lrow_cb, (void *)(intptr_t)i);
        lv_obj_set_user_data(b, (void *)(intptr_t)i);
        lv_obj_align(lv_obj_get_child(b, 0), LV_ALIGN_LEFT_MID, 12, 0);
    }
    lv_label_set_text(s_lstat, s_ln ? "Choose a test, then Load." : "No tests saved yet: set one up, then Save.");
}
static void load_cb(lv_event_t *e)
{
    (void)e;
    if (s_lsel < 0 || s_lsel >= s_ln) { lv_label_set_text(s_lstat, "Choose one first."); return; }
    char msg[96], p[300];
    if (!sd_mount(msg, sizeof(msg))) { lv_label_set_text(s_lstat, msg); return; }
    snprintf(p, sizeof(p), "%s/%s.lzt", TDIR, s_lnames[s_lsel]);
    static ptest_t *t;                          /* (13 KB: never on the screen task's stack, which is 12 KB) */
    if (!t) t = BIG_ALLOC(sizeof(ptest_t));
    const bool ok = t && ptest_load(p, t);
    if (ok) {
        s_t = *t;
        s_nraw = 0;                             /* (its reference only: no standards' measurements) */
        s_have_res = false;
        s_npass = s_nfail = 0;
        lv_textarea_set_text(s_name, s_t.product);
    }
    sd_unmount();
    if (!ok) { lv_label_set_text(s_lstat, "That one can't be read."); return; }
    lv_obj_add_flag(s_ldlg, LV_OBJ_FLAG_HIDDEN);
    show_setup();
}
static void lclose_cb(lv_event_t *e) { (void)e; lv_obj_add_flag(s_ldlg, LV_OBJ_FLAG_HIDDEN); }

/* ------------------------------------------------------------ testing */
static void test_cb(lv_event_t *e)
{
    (void)e;
    if (s_busy || !complete()) { show_test(); return; }
    mfile_safe_name(lv_textarea_get_text(s_sn), s_cur_sn, sizeof(s_cur_sn));   /* (letters, digits, - _ . ( ) and spaces) */
    if (!s_cur_sn[0]) {                         /* a serial number first */
        lv_label_set_text(s_res_txt, "SERIAL?");
        lv_obj_set_style_bg_color(s_res_box, lv_color_hex(C_KEY), 0);
        lv_label_set_text(s_why, "Type the unit's serial number first (the keyboard's tick then starts the test).");
        lv_obj_add_state(s_sn, LV_STATE_FOCUSED);
        lv_keyboard_set_mode(s_kb, LV_KEYBOARD_MODE_TEXT_UPPER);
        lv_keyboard_set_textarea(s_kb, s_sn);
        lv_obj_remove_flag(s_kb, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    lv_obj_add_flag(s_kb, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_state(s_sn, LV_STATE_FOCUSED);
    lv_textarea_set_text(s_sn, s_cur_sn);
    char lzt[300], log[300], m[96];             /* tested before? (then a retest) */
    paths(lzt, log, sizeof(lzt));
    s_cur_retest = false;
    if (sd_mount(m, sizeof(m))) { s_cur_retest = ptest_log_has(log, s_cur_sn); sd_unmount(); }
    gen_cfg_t g;
    gen_get(&g);
    if (g.on) { g.on = false; gen_set(&g); }
    if (start_measure()) { s_busy = 2; show_test(); }
}

static void tab_cb(lv_event_t *e) { show_page((int)(intptr_t)lv_event_get_user_data(e)); }
static void home_cb(lv_event_t *e) { (void)e; ui_home(); }

void prod_tick(void)
{
    if (!s_busy) return;
    int pct;
    char msg[96];
    const int st = measure_status(&pct, msg, sizeof(msg));
    static meas_result_t *r;
    if (st == MEASURE_RECORDING || st == MEASURE_ANALYSING) {
        char b[48];
        snprintf(b, sizeof(b), "%s %d%%", st == MEASURE_RECORDING ? "Sweep" : "Working", pct);
        set_label(s_busy == 1 ? s_mstd : s_testb, b);
        return;
    }
    if (st == MEASURE_FAILED) {
        const int was = s_busy;
        s_busy = 0;
        set_label(s_testb, "TEST");
        if (was == 1) { show_setup(); lv_label_set_text(s_sstat, msg); }
        else { show_test(); lv_label_set_text(s_res_txt, "ERROR"); lv_label_set_text(s_why, msg); }
        return;
    }
    if (st != MEASURE_DONE) return;
    if (!r) r = BIG_ALLOC(sizeof(meas_result_t));
    if (!r || !measure_result(r)) return;
    const int was = s_busy;
    s_busy = 0;
    set_label(s_testb, "TEST");
    if (was == 1) {                             /* a standard: kept, and the reference made again */
        const int k = s_nraw;
        if (k < PT_MAX_STD) {
            if (!s_std[k]) s_std[k] = BIG_ALLOC(sizeof(meas_result_t));
            if (s_std[k]) { *s_std[k] = *r; s_nraw = k + 1; rebuild(); }
        }
        show_setup();
        if (msg[0]) lv_label_set_text(s_sstat, msg);
        return;
    }
    if (!ptest_curve(&s_t, r, s_unit)) { lv_label_set_text(s_why, "Not enough memory."); return; }   /* a unit */
    ptest_polband(&s_t, r, s_useg);
    ptest_check(&s_t, s_unit, s_t.pol_on ? s_useg : NULL, &s_res);
    s_have_res = true;
    if (s_res.pass) s_npass++; else s_nfail++;
    static char lzt[300], log[300], dir[200], p[300], b[300];   /* (static: the screen task's stack is small) */
    char m2[96];
    paths(lzt, log, sizeof(lzt));
    unit_dir(dir, sizeof(dir));
    bool logged = false, saved = false;
    if (sd_mount(m2, sizeof(m2))) {             /* the log, and the unit's measurement (the last test of it) */
        mkdir(TDIR, 0777);
        mkdir(dir, 0777);
        logged = ptest_log(log, s_cur_sn, s_cur_retest, &s_res);
        meas_meta_t mm;
        memset(&mm, 0, sizeof(mm));
        snprintf(mm.name, sizeof(mm.name), "%s", s_cur_sn);
        snprintf(mm.speaker, sizeof(mm.speaker), "%s", s_t.product);
        mic_info_t mi;
        mic_info(&mi);
        snprintf(mm.mic, sizeof(mm.mic), "%s", mi.name);
        snprintf(mm.notes, sizeof(mm.notes), "%s%s: %.80s", s_res.pass ? "PASS" : "FAIL", s_cur_retest ? " (retest)" : "", s_res.why);
        mm.level_db = s_t.level_db;
        mm.out = s_t.out;
        snprintf(p, sizeof(p), "%s/%s.lzm", dir, s_cur_sn);
        saved = mfile_save(p, &mm, r);
        snprintf(p, sizeof(p), "%s/%s.txt", dir, s_cur_sn);
        saved = saved && mfile_export_txt(p, &mm, r);
        sd_unmount();
    }
    lv_textarea_set_text(s_sn, "");             /* (the next unit's to be typed) */
    show_test();
    snprintf(b, sizeof(b), "%s: %s%s%s", s_cur_sn, s_res.why, s_cur_retest ? " (retest)" : "",
             !logged ? "\n(Not logged: no card.)" : !saved ? "\n(Logged, but its measurement couldn't be saved.)" : "");
    lv_label_set_text(s_why, b);
    if (msg[0]) lv_label_set_text(s_why, msg);  /* (the microphone clipped) */
}

/* ------------------------------------------------------------ building it */
static lv_obj_t *stepper(lv_obj_t *p, int x, int y, int which, int w)
{
    kit_button(p, x, y, 36, 46, "-", step_cb, (void *)(intptr_t)(which * 2));
    lv_obj_t *v = kit_text(p, x + 38, y + 14, &lv_font_montserrat_16, C_TEXT, "");
    lv_obj_set_width(v, w);
    lv_obj_set_style_text_align(v, LV_TEXT_ALIGN_CENTER, 0);
    kit_button(p, x + 40 + w, y, 36, 46, "+", step_cb, (void *)(intptr_t)(which * 2 + 1));
    return v;
}
lv_obj_t *prod_screen(void) { return s_scr; }
void prod_show(void) { lv_screen_load(s_scr); show_page(0); }

void prod_build(void)
{
    ptest_defaults(&s_t);
    s_stdc = BIG_ALLOC(sizeof(*s_stdc) * PT_MAX_STD);
    s_stdp = BIG_ALLOC(sizeof(*s_stdp) * PT_MAX_STD);
    s_useg = BIG_ALLOC(sizeof(float) * PT_POL_N);
    s_unit = BIG_ALLOC(sizeof(float) * MEAS_PTS);
    s_scr = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr, lv_color_hex(C_BG), 0);
    lv_obj_remove_flag(s_scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *lz = kit_text(s_scr, 16, 16, &lv_font_montserrat_28, C_ACCENT, "LIZA");
    lv_obj_add_flag(lz, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_ext_click_area(lz, 12);
    lv_obj_add_event_cb(lz, home_cb, LV_EVENT_CLICKED, NULL);
    s_title = kit_text(s_scr, 120, 22, &lv_font_montserrat_22, C_TEXT, "");
    lv_obj_set_width(s_title, 640);
    lv_label_set_long_mode(s_title, LV_LABEL_LONG_DOT);
    s_tabs[0] = kit_button(s_scr, 790, 14, 100, 46, "Test", tab_cb, (void *)0);
    s_tabs[1] = kit_button(s_scr, 896, 14, 112, 46, "Setup", tab_cb, (void *)1);
    for (int i = 0; i < 2; i++) {
        s_page[i] = kit_box(s_scr, 0, 0, 1024, 600, C_BG);
        lv_obj_set_style_bg_opa(s_page[i], LV_OPA_TRANSP, 0);
        lv_obj_remove_flag(s_page[i], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_move_background(s_page[i]);
    }

    /* the test page */
    lv_obj_t *t = s_page[0];
    s_cv[0] = graph(t, 0, PH_TEST);
    s_res_box = kit_box(t, 680, 80, 328, 110, C_KEY);
    lv_obj_set_style_radius(s_res_box, 12, 0);
    s_res_txt = kit_text(s_res_box, 0, 0, &lv_font_montserrat_28, C_BG, "READY");
    lv_obj_set_style_text_letter_space(s_res_txt, 6, 0);
    lv_obj_center(s_res_txt);
    s_why = kit_text(t, 680, 196, &lv_font_montserrat_16, C_TEXT, "");
    lv_obj_set_width(s_why, 328);
    kit_text(t, 680, 262, &lv_font_montserrat_12, C_DIM, "Serial number");   /* (above where the keyboard comes) */
    s_sn = lv_textarea_create(t);
    lv_obj_set_pos(s_sn, 680, 280);
    lv_obj_set_size(s_sn, 328, 44);
    lv_textarea_set_one_line(s_sn, true);
    lv_textarea_set_max_length(s_sn, MFILE_TEXT - 1);
    lv_textarea_set_placeholder_text(s_sn, "Type it for each unit");
    lv_obj_set_style_text_font(s_sn, &lv_font_montserrat_22, 0);
    lv_obj_set_style_bg_color(s_sn, lv_color_hex(C_PANEL), 0);
    lv_obj_set_style_text_color(s_sn, lv_color_hex(C_TEXT), 0);
    lv_obj_set_style_border_color(s_sn, lv_color_hex(C_LINE), 0);
    lv_obj_add_event_cb(s_sn, sn_cb, LV_EVENT_FOCUSED, NULL);
    s_count = kit_text(t, 680, 332, &lv_font_montserrat_12, C_DIM, "");
    s_testb = kit_button(t, 680, 356, 328, 160, "TEST", test_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(s_testb, 0), &lv_font_montserrat_28, 0);
    s_tinfo = kit_text(t, PX, PY + PH_TEST + 26, &lv_font_montserrat_12, C_DIM, "");
    lv_obj_set_width(s_tinfo, PW);

    /* the setup page */
    lv_obj_t *s = s_page[1];
    s_cv[1] = graph(s, 1, PH_SETUP);
    kit_text(s, 680, 64, &lv_font_montserrat_12, C_DIM, "Product (its name for the files)");
    s_name = lv_textarea_create(s);
    lv_obj_set_pos(s_name, 680, 82);
    lv_obj_set_size(s_name, 328, 44);
    lv_textarea_set_one_line(s_name, true);
    lv_textarea_set_max_length(s_name, PT_TEXT - 1);
    lv_textarea_set_text(s_name, s_t.product);
    lv_obj_set_style_text_font(s_name, &lv_font_montserrat_16, 0);
    lv_obj_set_style_bg_color(s_name, lv_color_hex(C_PANEL), 0);
    lv_obj_set_style_text_color(s_name, lv_color_hex(C_TEXT), 0);
    lv_obj_set_style_border_color(s_name, lv_color_hex(C_LINE), 0);
    lv_obj_add_event_cb(s_name, name_cb, LV_EVENT_FOCUSED, NULL);
    kit_text(s, 680, 140, &lv_font_montserrat_12, C_DIM, "Standards");
    kit_button(s, 680, 158, 46, 46, "-", nstd_cb, (void *)(intptr_t)-1);
    s_nstd = kit_text(s, 730, 170, &lv_font_montserrat_22, C_TEXT, "");
    lv_obj_set_width(s_nstd, 50);
    lv_obj_set_style_text_align(s_nstd, LV_TEXT_ALIGN_CENTER, 0);
    kit_button(s, 784, 158, 46, 46, "+", nstd_cb, (void *)(intptr_t)1);
    s_mstd = kit_button(s, 680, 214, 328, 56, "", mstd_cb, NULL);
    kit_button(s, 680, 278, 160, 46, "Start again", again_cb, NULL);
    kit_button(s, 680, 336, 160, 46, "Save test", save_cb, NULL);
    kit_button(s, 848, 336, 160, 46, "Load test", load_open_cb, NULL);
    s_sstat = kit_text(s, 680, 388, &lv_font_montserrat_12, C_DIM, "");
    lv_obj_set_width(s_sstat, 328);
    kit_text(s, 680, 476, &lv_font_montserrat_12, C_DIM, "Woofer polarity: check it, from, to");
    s_pol = kit_button(s, 680, 494, 46, 46, "", pol_cb, NULL);
    s_val[6] = stepper(s, 730, 494, 6, 62);
    s_val[7] = stepper(s, 870, 494, 7, 62);

    const int r1 = 372, r2 = 446, r3 = 520;     /* the rows under the graph: each group's name above it */
    kit_text(s, 16, r1, &lv_font_montserrat_12, C_DIM, "Level, channel");
    s_lvlinfo = kit_text(s, 16, r1 + 22, &lv_font_montserrat_16, C_TEXT, "");
    kit_text(s, 262, r1, &lv_font_montserrat_12, C_DIM, "Window");
    s_win = kit_button(s, 262, r1 + 18, 84, 46, "", win_cb, NULL);
    kit_text(s, 358, r1, &lv_font_montserrat_12, C_DIM, "Smoothing");
    s_sm = kit_button(s, 358, r1 + 18, 90, 46, "", sm_cb, NULL);
    kit_text(s, 16, r2, &lv_font_montserrat_12, C_DIM, "Response: from, to, and within +-");
    s_val[0] = stepper(s, 16, r2 + 18, 0, 76);
    s_val[1] = stepper(s, 216, r2 + 18, 1, 76);
    s_val[2] = stepper(s, 416, r2 + 18, 2, 70);
    kit_text(s, 16, r3, &lv_font_montserrat_12, C_DIM, "Sensitivity: from, to, and within +-");
    s_val[3] = stepper(s, 16, r3 + 18, 3, 76);
    s_val[4] = stepper(s, 216, r3 + 18, 4, 76);
    s_val[5] = stepper(s, 416, r3 + 18, 5, 70);

    /* loading a test */
    s_ldlg = kit_box(s_scr, 0, 0, 1024, 600, C_BG);
    lv_obj_set_style_bg_opa(s_ldlg, LV_OPA_70, 0);
    lv_obj_add_flag(s_ldlg, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *p = kit_box(s_ldlg, 112, 40, 800, 520, C_PANEL);
    lv_obj_set_style_radius(p, 12, 0);
    kit_text(p, 24, 16, &lv_font_montserrat_22, C_TEXT, "Saved tests");
    s_llist = kit_box(p, 24, 60, 620, 400, C_PANEL);
    lv_obj_add_flag(s_llist, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scroll_dir(s_llist, LV_DIR_VER);
    kit_button(p, 660, 60, 116, 46, "Load", load_cb, NULL);
    kit_button(p, 660, 414, 116, 46, "Close", lclose_cb, NULL);
    s_lstat = kit_text(p, 24, 478, &lv_font_montserrat_12, C_DIM, "");
    lv_obj_add_flag(s_ldlg, LV_OBJ_FLAG_HIDDEN);

    s_kb = lv_keyboard_create(s_scr);
    lv_obj_set_size(s_kb, 1024, 256);
    lv_obj_align(s_kb, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_add_event_cb(s_kb, kb_cb, LV_EVENT_ALL, NULL);
    lv_obj_add_flag(s_kb, LV_OBJ_FLAG_HIDDEN);
    show_page(0);
}
