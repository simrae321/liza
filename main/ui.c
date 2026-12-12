/* Liza's screen: the bars, the line, the spectrogram, or a measurement.
 *
 *   LIZA   Mic: USB MICROPHONE, 48 kHz 16-bit   [Bars][Line][Spectrogram]   -32.4 dBFS  (A)
 *    0 |  .  .                                                                      |
 *  -10 |  |  |  .  :                        ___                                     |
 *      |  31 bars, one a third of an octave, 20 Hz to 20 kHz, with a peak mark each  |
 *  -90 |__|__|__|__|___________________________________________________________________|
 *        20 31.5   63  125  250  500   1k   2k   4k   8k  16k
 *   Response [Fast]  Weighting [Flat][A][C]  [Peaks][Clear]  [Freeze]  Range [60][90][120]  Analysis [16k, 23/s]  Signal [Off]
 *
 * Response opens a panel: Fast (125 ms), 250 ms, 500 ms, Slow (1 s), 2 s, 5 s, 10 s, or Average, which
 * counts every set the same for as long as it runs (its time on the button; Clear starts it again).
 *
 * Window Cursor: on the impulse view, tap or drag where the response's window should end (it's shaded);
 * let go and every curve's response is worked out again for it. Show Resp. to see the result.
 *
 * Show [Resp.][IR] switches the measurement's graph to its impulse response (the chosen curve): Zoom
 * 5, 20, 100 or 500 ms from 1 ms before the arrival, on a dB scale (the energy-time curve, against the
 * peak) or Linear. The line above gives the reverberation time (RT60) in octaves; tap a reflection for
 * its time after the direct sound, its level and how much further it came.
 *
 * Measure (the fourth view) plays a sweep through the output and records it with the microphone:
 *
 *   [Measure][Files]  Level [-20 dB]  Output [L][R][Both]  Show [Resp.][IR]  Window  Smoothing  [H2 H3]  Curves [1][2][3][4]
 *
 * It draws the frequency response (dB against the sweep), and with Dist. the 2nd and 3rd harmonics of
 * the curve last chosen, at the fundamental's frequency (so 40 dB below the response is 1%), over the
 * noise floor (dotted) as the 2nd harmonic would read it: where they're near it, they're noise. Up to four
 * curves are shown at once; a fifth replaces the oldest. Tap a curve's button to show or hide it (and
 * choose it); hold it for its details (name, speaker, microphone, notes), Save (to the SD card) and
 * Remove. Files lists those saved on the card, to Load (as a curve) or Delete. Tap the graph for a readout: frequency, level, and the
 * harmonics in %.
 *
 * Analysis opens a panel for the FFT's size (4096, 8192, 16384) and how often a new set is worked out
 * (every 2048, 1024, 512 or 256 samples), with the load on the analysis's core.
 *
 * Signal opens the generator's panel: Play/Stop, pink or white noise or a sine (at the 1/3-octave
 * centres, 20 Hz to 20 kHz), the level (-40 to -6 dBFS; noise -12 at most), and left, right or both.
 * It always starts stopped; the rest is kept.
 *
 * The line: the FFT's detail, a point a pixel across (RTA_LINE_PTS), 20 Hz to 20 kHz on a log scale,
 * shaded underneath, with its peak hold as a thin white line. Tap the graph for a marker and a readout
 * (frequency, level, the nearest note); drag it along; tap the marker again to take it away. On a tap
 * (not a drag) it moves to the loudest point within 8 pixels, so a tone is read at its top.
 *
 * The spectrogram: a column a set (23 a second at 48 kHz), 2 pixels wide, scrolling left: about 20 s
 * across. Frequency up the side on a log scale, 20 Hz to 20 kHz (a row each of the analyser's
 * RTA_ROWS); colour for level, black to pale yellow over the range chosen. Freeze stops it scrolling.
 *
 * The graph is one picture (a canvas in PSRAM), drawn again for each new set of levels: the screen's
 * driver then has one changed area a frame. (With 62 objects moving, one area each, it crashed: the
 * driver's partial-update tracker overran its stack.)
 *
 * Levels are dB from a full-scale sine (dBFS), not sound pressure: the microphone isn't calibrated.
 * The settings are kept in NVS ("liza"). */
#include "ui.h"
#include "ui_kit.h"
#include "board.h"
#include "rta.h"
#include "mic.h"
#include "analyser.h"
#include "audio_out.h"
#include "gen.h"
#include "meas.h"
#include "measure.h"
#include "mfile.h"
#include "sd.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#ifdef ESP_PLATFORM
#include "nvs.h"
#include "esp_heap_caps.h"
#define BIG_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)
#else
#include <stdlib.h>
#define BIG_ALLOC(n) malloc(n)
#endif

#define GX 64                           /* the graph */
#define GY 80
#define GW (1008 - GX)
#define GH 400
#define C_HOT 0xFF6B6B                  /* a band near full scale */

static lv_obj_t *s_mic, *s_total, *s_graph, *s_db[13];
static uint16_t *s_px;                  /* the graph's pixels */
static lv_obj_t *s_resp, *s_rdlg, *s_rb[RTA_RESPONSES], *s_wt[3], *s_peaks, *s_clear, *s_freeze, *s_rangeb, *s_ctxl, *s_ctxb;
static lv_obj_t *s_tab[4], *s_line_lbl[10], *s_read, *s_hint, *s_band_lbl[12], *s_hz, *s_time[3], *s_key[12], *s_key_lo, *s_key_hi;
static int s_view;                      /* 0 the bars, 1 the spectrogram, 2 the line, 3 measure (as kept in NVS) */
static lv_obj_t *s_row_rta, *s_row_meas;  /* the controls: the analyser's, or the measurement's */
static float *s_ll, *s_lp;              /* the line's latest levels and peaks as shown (RTA_LINE_PTS each, PSRAM) ... */
static float *s_lr, *s_lrp;             /* ... and as they came, before the smoothing */
static int s_bres_v, s_lsm_v;           /* the bars: 1/3, 1/6, 1/12 octave; the line's smoothing: none, 1/12, 1/6, 1/3 */
static const int BRES[3] = { 3, 6, 12 };
static const char *const BRES_N[3] = { "1/3 oct", "1/6 oct", "1/12 oct" };
static const float LSM[4] = { 0, 1.0f / 12, 1.0f / 6, 1.0f / 3 };
static const char *const LSM_N[4] = { "None", "1/12 oct", "1/6 oct", "1/3 oct" };
static float s_bfc[RTA_FINE_MAX], s_blv[RTA_FINE_MAX], s_bpk[RTA_FINE_MAX];   /* the fine bars last shown */
static int s_bn;                        /* (how many; 0: the 31) */
static bool s_have_line;                /* (s_ll holds a set) */
static int s_mark = -1;                 /* the marker's x on the graph, or -1 */
static bool s_drag;
_Static_assert(RTA_LINE_PTS == GW, "a line point a pixel");
static unsigned s_spec_seen;            /* the spectrogram's columns drawn so far */
static uint16_t s_pal[256];             /* a column's level (0..255) to its colour, for the range shown */
_Static_assert(RTA_ROWS == GH, "a spectrogram row a pixel");
static int s_resp_v = RTA_FAST, s_wt_v = RTA_FLAT, s_range_v = 1;   /* range: 60, 90, 120 dB */
static bool s_peaks_on = true, s_frozen;
static lv_obj_t *s_an, *s_dlg, *s_dn[3], *s_dh[4], *s_dn_txt, *s_dh_txt, *s_load;
static const int SIZES[3] = { 4096, 8192, 16384 }, HOPS[4] = { 2048, 1024, 512, 256 };
static unsigned s_seen;

static const int RANGES[3] = { 60, 90, 120 };

static void keep(const char *key, int v)
{
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    if (nvs_open("liza", NVS_READWRITE, &h) == ESP_OK) { nvs_set_i32(h, key, v); nvs_commit(h); nvs_close(h); }
#else
    (void)key; (void)v;
#endif
}
static void keep_str(const char *key, const char *v)
{
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    if (nvs_open("liza", NVS_READWRITE, &h) == ESP_OK) { nvs_set_str(h, key, v); nvs_commit(h); nvs_close(h); }
#else
    (void)key; (void)v;
#endif
}
static void kept_str(const char *key, char *out, size_t cap, const char *dflt)
{
    snprintf(out, cap, "%s", dflt);
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    if (nvs_open("liza", NVS_READONLY, &h) == ESP_OK) { size_t n = cap; if (nvs_get_str(h, key, out, &n) != ESP_OK) snprintf(out, cap, "%s", dflt); nvs_close(h); }
#else
    (void)key;
#endif
}
static int kept(const char *key, int dflt)
{
    int32_t v = dflt;
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    if (nvs_open("liza", NVS_READONLY, &h) == ESP_OK) { nvs_get_i32(h, key, &v); nvs_close(h); }
#else
    (void)key;
#endif
    return (int)v;
}

static float s_mtop, s_mspan = 50;      /* the measurement's scale: its top and span, dB */
static int my_of(float db)              /* a level's place on the measurement's graph */
{
    float f = (s_mtop - db) / s_mspan;
    f = f < 0 ? 0 : f > 1 ? 1 : f;
    return (int)(f * (GH - 1));
}

static int y_of(float db)               /* a level's place on the graph, from its top (0 dB at the top) */
{
    const float r = (float)RANGES[s_range_v];
    float f = -db / r;
    f = f < 0 ? 0 : f > 1 ? 1 : f;
    return (int)(f * (GH - 1));
}

static inline uint16_t px(uint32_t rgb) { return lv_color_to_u16(lv_color_hex(rgb)); }
static void rect(int x0, int y0, int x1, int y1, uint16_t c)   /* [x0, x1) x [y0, y1) on the graph */
{
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > GW) x1 = GW;
    if (y1 > GH) y1 = GH;
    for (int y = y0; y < y1; y++) {
        uint16_t *p = s_px + y * GW;
        for (int x = x0; x < x1; x++) p[x] = c;
    }
}

static int line_x(float hz) { return (int)lroundf((GW - 1) * log10f(hz / 20.0f) / 3.0f); }

/* the graph: the background, the dB lines, a bar and a peak mark for each band */
static void draw_graph(const float *level, const float *peak)
{
    if (!s_px) return;
    const int r = RANGES[s_range_v], step = r > 90 ? 20 : 10;
    const uint16_t bg = px(C_PANEL), line = px(C_LINE), bar = px(C_ACCENT), hot = px(C_HOT), pk = px(C_TEXT);
    rect(0, 0, GW, GH, bg);
    for (int db = 0; db >= -r; db -= step) { const int y = y_of((float)db); rect(0, y, GW, y + 1, line); }
    if (s_bn > 0) {                             /* the fine bars: each over its band, on the line's scale of frequency */
        const float half = powf(2, 0.5f / (float)BRES[s_bres_v]);
        const int gap = s_bres_v == 2 ? 1 : 2;
        for (int i = 0; i < s_bn; i++) {
            const int x = line_x(s_bfc[i] / half) + gap, x1 = line_x(s_bfc[i] * half) - gap + 1;
            if (level && level[i] > -(float)r) rect(x, y_of(level[i]), x1, GH, level[i] > -3 ? hot : bar);
            if (peak && s_peaks_on && peak[i] > -(float)r) { const int y = y_of(peak[i]); rect(x, y - 1, x1, y + 2, pk); }
        }
        lv_obj_invalidate(s_graph);
        return;
    }
    const float slot = (float)GW / RTA_BANDS;
    for (int i = 0; i < RTA_BANDS; i++) {
        const int x = (int)(i * slot) + 3, w = (int)slot - 6;
        if (level) {
            const int y = y_of(level[i]);
            if (level[i] > -(float)r) rect(x, y, x + w, GH, level[i] > -3 ? hot : bar);
        }
        if (peak && s_peaks_on && peak[i] > -(float)r) {
            const int y = y_of(peak[i]);
            rect(x, y - 1, x + w, y + 2, pk);
        }
    }
    lv_obj_invalidate(s_graph);
}


static void note_of(float hz, char *b, size_t n)    /* the nearest note (A4 = 440 Hz, C4 middle C) */
{
    static const char *const nm[12] = { "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B" };
    const float m = 69 + 12 * log2f(hz / 440.0f);
    const int k = (int)lroundf(m);
    snprintf(b, n, "%s%d %+d cents", nm[k % 12], k / 12 - 1, (int)lroundf((m - (float)k) * 100));
}

static void fmt_freq(float hz, char *f, size_t n)
{
    if (hz >= 999.5f) snprintf(f, n, "%.2f kHz", (double)hz / 1000);
    else if (hz >= 99.95f) snprintf(f, n, "%.0f Hz", (double)hz);
    else snprintf(f, n, "%.1f Hz", (double)hz);
}
static void place_readout(void)                 /* shown, away from the marker */
{
    lv_obj_remove_flag(s_read, LV_OBJ_FLAG_HIDDEN);
    lv_obj_update_layout(s_read);
    const int w = lv_obj_get_width(s_read);
    lv_obj_set_x(s_read, s_mark > GW / 2 ? GX + 10 : GX + GW - 10 - w);
}
static bool meas_readout(void);                 /* (the measurement's: below) */
static void draw_scale(void);

static void show_readout(void)
{
    if (s_view == 3) {
        const bool any = meas_readout();
        if (any && s_mark < 0) lv_obj_remove_flag(s_hint, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(s_hint, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    lv_obj_set_y(s_read, GY + 10);
    if (s_view != 2 || s_mark < 0) {
        lv_obj_add_flag(s_read, LV_OBJ_FLAG_HIDDEN);
        if (s_view == 2) lv_obj_remove_flag(s_hint, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(s_hint, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    lv_obj_add_flag(s_hint, LV_OBJ_FLAG_HIDDEN);
    const float hz = RTA_LINE_HZ(s_mark);
    char f[24], lv[24], nt[32], b[96];
    fmt_freq(hz, f, sizeof(f));
    if (s_have_line && s_ll[s_mark] > -(float)RANGES[s_range_v]) snprintf(lv, sizeof(lv), "%.1f dB", (double)s_ll[s_mark]);
    else snprintf(lv, sizeof(lv), "-- dB");
    note_of(hz, nt, sizeof(nt));
    snprintf(b, sizeof(b), "%s   %s   %s", f, lv, nt);
    if (strcmp(b, lv_label_get_text(s_read))) lv_label_set_text(s_read, b);
    place_readout();
}

/* the line: the background with its grid, the shading under the curve, the peak line, the curve, the marker */
static const uint8_t *freq_lines(void)  /* for each x, the frequency lines: 1 at 2 and 5, 2 at each decade */
{
    static uint8_t vl[GW];
    static int done;
    if (!done) {
        done = 1;
        for (float d = 10; d <= 10000; d *= 10) {
            const float m[3] = { 2, 5, 10 };
            for (int i = 0; i < 3; i++) { const int x = line_x(d * m[i]); if (x > 0 && x < GW) vl[x] = i == 2 ? 2 : 1; }
        }
    }
    return vl;
}

static void line_smooth(void)                   /* the line as shown: as it came, or smoothed */
{
    if (!s_ll) return;
    if (s_lsm_v > 0) { meas_smooth(s_lr, s_ll, LSM[s_lsm_v]); meas_smooth(s_lrp, s_lp, LSM[s_lsm_v]); }
    else { memcpy(s_ll, s_lr, sizeof(float) * RTA_LINE_PTS); memcpy(s_lp, s_lrp, sizeof(float) * RTA_LINE_PTS); }
}

static void draw_line(void)
{
    if (!s_px) return;
    static int16_t yl[GW], yp[GW];
    const uint8_t *vl = freq_lines();
    const int r = RANGES[s_range_v], step = r > 90 ? 20 : 10;
    const lv_color_t acc = lv_color_hex(C_ACCENT), pan = lv_color_hex(C_PANEL), ln = lv_color_hex(C_LINE);
    const uint16_t bg = px(C_PANEL), line = px(C_LINE), dec = lv_color_to_u16(lv_color_mix(lv_color_hex(C_DIM), ln, 90));
    const uint16_t fill = lv_color_to_u16(lv_color_mix(acc, pan, 70)), fill_ln = lv_color_to_u16(lv_color_mix(acc, ln, 100));
    const uint16_t curve = px(C_ACCENT), hot = px(C_HOT), pk = px(C_TEXT);
    const bool on = s_have_line;
    for (int x = 0; x < GW; x++) {
        yl[x] = on && s_ll[x] > -(float)r ? (int16_t)y_of(s_ll[x]) : GH;
        yp[x] = on && s_peaks_on && s_lp[x] > -(float)r ? (int16_t)y_of(s_lp[x]) : -1;
    }
    static uint8_t hl[GH];
    memset(hl, 0, sizeof(hl));
    for (int db = 0; db >= -r; db -= step) hl[y_of((float)db)] = 1;
    for (int y = 0; y < GH; y++) {
        uint16_t *p = s_px + y * GW;
        const uint16_t rc = hl[y] ? line : bg, fc = hl[y] ? fill_ln : fill;
        for (int x = 0; x < GW; x++) p[x] = y >= yl[x] ? fc : vl[x] == 2 ? dec : vl[x] ? line : rc;
    }
    for (int x = 0; x < GW; x++) {              /* the peak line: 1 pixel, joined up */
        if (yp[x] < 0) continue;
        int a = yp[x], b = a;
        if (x > 0 && yp[x - 1] >= 0) { if (yp[x - 1] < a) a = yp[x - 1] + 1; else if (yp[x - 1] > b) b = yp[x - 1] - 1; }
        rect(x, a, x + 1, b + 1, pk);
    }
    for (int x = 0; x < GW; x++) {              /* the curve: 2 pixels, joined up */
        if (yl[x] >= GH && (x == 0 || yl[x - 1] >= GH)) continue;
        const int y0 = yl[x] >= GH ? GH - 1 : yl[x], yq = x == 0 ? y0 : yl[x - 1] >= GH ? GH - 1 : yl[x - 1];
        const int a = y0 < yq ? y0 : yq, b = y0 < yq ? yq : y0;
        rect(x, a, x + 1, b + 2, on && s_ll[x] > -3 ? hot : curve);
    }
    if (s_mark >= 0) {                          /* the marker: a dotted line, a square on the curve */
        for (int y = 0; y < GH; y += 6) rect(s_mark, y, s_mark + 1, y + 3, pk);
        if (yl[s_mark] < GH) rect(s_mark - 3, yl[s_mark] - 3, s_mark + 4, yl[s_mark] + 4, pk);
    }
    lv_obj_invalidate(s_graph);
    show_readout();
}

/* ------------------------------------------------------------ the measurements */
#define MCURVES 4
#define C_H2 0x63B3ED                           /* the 2nd harmonic: blue */
#define C_H3 0x68D391                           /* the 3rd: green */
#define C_NOISE 0x8A949E                        /* the noise floor: grey, dotted */
static const uint32_t MCOL[MCURVES] = { C_ACCENT, 0x4FD1C5, 0xF6AD55, 0xF687B3 };
static meas_result_t *s_m[MCURVES], *s_msm[MCURVES];   /* each curve as measured, and smoothed (PSRAM) */
static bool s_mused[MCURVES], s_mvis[MCURVES];
static meas_meta_t s_mmeta[MCURVES];            /* each curve's name, speaker, microphone, notes (name "" = "Curve N") */
static int s_mno[MCURVES], s_mout[MCURVES], s_mlev[MCURVES], s_mcount, s_msel = -1;
static int s_mlev_v = 3, s_mout_v = 2, s_msm_v = 4;
static bool s_mdist = true;
static bool s_mir, s_metc = true;               /* showing the impulse response; on a dB scale (energy-time) */
static int s_mz_v = 1;                          /* its zoom: MZOOM[s_mz_v] ms */
static const int MZOOM[4] = { 5, 20, 100, 500 };
/* the response's window (gating): the room's 500 ms, up to the first reflection, or a fixed time */
static int s_mw_v;
#define MW_N 6
#define MW_CURSOR 2                             /* the window ends where the impulse view's cursor was put */
static const char *const MWIN_N[MW_N] = { "Room", "Auto", "Cursor", "2 ms", "5 ms", "10 ms" };
static const float MWIN[MW_N] = { 500, 0, 0, 2, 5, 10 };
static float s_mcut = 5;                        /* the cursor's window, ms */
static float *s_gr[4];                          /* each curve's response through its window (PSRAM) */
static float s_gwin[4], s_glo[4];               /* the window, ms; the lowest frequency it holds (0: the room's) */
static bool s_gnone[4];                         /* Auto found no reflection */
#define NMLEV 5
static const int MLEVELS[NMLEV] = { -50, -40, -30, -20, -12 };
static const float MSMOOTH[6] = { 0, 1.0f / 48, 1.0f / 24, 1.0f / 12, 1.0f / 6, 1.0f / 3 };
static const char *const MSMOOTH_N[6] = { "None", "1/48 oct", "1/24 oct", "1/12 oct", "1/6 oct", "1/3 oct" };
static lv_obj_t *s_mbtn, *s_mob[3], *s_msmb, *s_mdb, *s_mcb[MCURVES], *s_minfo, *s_lh2, *s_lh3, *s_lnz;
static lv_obj_t *s_mshow[2], *s_mzb, *s_mscb, *s_mctx[2], *s_tl[5], *s_mwb, *s_mlvb, *s_mfiles;

static void apply_window(int i)                 /* a curve's response through the window chosen */
{
    if (!s_gr[i]) s_gr[i] = BIG_ALLOC(sizeof(float) * MEAS_PTS);
    if (!s_gr[i]) return;
    s_gnone[i] = false;
    float w = s_mw_v == MW_CURSOR ? s_mcut : MWIN[s_mw_v];
    if (s_mw_v == 1) {                          /* Auto: a quarter of a millisecond before the first reflection */
        const float fr = meas_first_reflection(s_m[i]->ir);
        if (fr > 0) w = fmaxf(0.5f, fr - 0.25f);
        else { w = 50; s_gnone[i] = true; }
    }
    float lo = 0;
    if (w < 500) lo = meas_gate(s_m[i]->ir, w, s_gr[i]);
    if (w >= 500 || lo < 0) { memcpy(s_gr[i], s_m[i]->resp, sizeof(float) * MEAS_PTS); w = 500; lo = 0; }
    s_gwin[i] = w;
    s_glo[i] = lo;
}

static void meas_resmooth(int i)
{
    const float o = MSMOOTH[s_msm_v];
    meas_smooth(s_gr[i] ? s_gr[i] : s_m[i]->resp, s_msm[i]->resp, o);
    meas_smooth(s_m[i]->h2, s_msm[i]->h2, o);
    meas_smooth(s_m[i]->h3, s_msm[i]->h3, o);
    meas_smooth(s_m[i]->thd, s_msm[i]->thd, o);
    meas_smooth(s_m[i]->noise, s_msm[i]->noise, o);
}

static void meas_scale(void)                    /* the top: 5 dB or more above the loudest curve shown, to 10 dB */
{
    float mx = -1000;
    for (int i = 0; i < MCURVES; i++)
        if (s_mused[i] && s_mvis[i]) for (int x = 0; x < MEAS_PTS; x++) if (s_msm[i]->resp[x] > mx) mx = s_msm[i]->resp[x];
    s_mtop = mx > -1000 ? 10 * ceilf((mx + 5) / 10) : 0;
    s_mspan = s_mdist ? 80 : 50;
}

/* a curve, dotted to the left of x = split (below what a window holds) */
static void meas_curve_split(const float *c, uint16_t col, int thick, int split)
{
    int prev = -1;
    for (int x = 0; x < GW; x++) {
        if (c[x] <= MEAS_NONE || (x < split && (x & 4))) { prev = -1; continue; }
        const int y = my_of(c[x]), q = prev < 0 ? y : prev;
        rect(x, (y < q ? y : q), x + 1, (y < q ? q : y) + thick, col);
        prev = y;
    }
}
static void meas_curve(const float *c, uint16_t col, int thick, bool dotted) { meas_curve_split(c, col, thick, dotted ? GW : 0); }
static int split_x(int i) { return s_glo[i] > 20 ? line_x(s_glo[i]) : 0; }

/* the measurement's graph: the grid, each curve shown (the chosen one last, with its harmonics), the marker */
static void draw_ir(void);

static void draw_meas(void)
{
    if (!s_px) return;
    if (s_mir) { draw_ir(); return; }
    meas_scale();
    draw_scale();
    const uint8_t *vl = freq_lines();
    const uint16_t bg = px(C_PANEL), line = px(C_LINE), dec = lv_color_to_u16(lv_color_mix(lv_color_hex(C_DIM), lv_color_hex(C_LINE), 90));
    static uint8_t hl[GH];
    memset(hl, 0, sizeof(hl));
    for (float db = s_mtop; db >= s_mtop - s_mspan; db -= 10) hl[my_of(db)] = 1;
    for (int y = 0; y < GH; y++) {
        uint16_t *p = s_px + y * GW;
        const uint16_t rc = hl[y] ? line : bg;
        for (int x = 0; x < GW; x++) p[x] = vl[x] == 2 ? dec : vl[x] ? line : rc;
    }
    for (int n = 0; n <= s_mcount; n++)         /* oldest first; the chosen one last */
        for (int i = 0; i < MCURVES; i++)
            if (s_mused[i] && s_mvis[i] && s_mno[i] == n && i != s_msel) meas_curve_split(s_msm[i]->resp, px(MCOL[i]), 2, split_x(i));
    const bool sel = s_msel >= 0 && s_mused[s_msel] && s_mvis[s_msel];
    if (sel) {
        if (s_mdist) {
            meas_curve(s_msm[s_msel]->noise, px(C_NOISE), 1, true);
            meas_curve(s_msm[s_msel]->h3, px(C_H3), 1, false);
            meas_curve(s_msm[s_msel]->h2, px(C_H2), 1, false);
        }
        meas_curve_split(s_msm[s_msel]->resp, px(MCOL[s_msel]), 2, split_x(s_msel));
    }
    lv_obj_t *const lg[3] = { s_lh2, s_lh3, s_lnz };
    for (int i = 0; i < 3; i++) { if (s_mdist && sel) lv_obj_remove_flag(lg[i], LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(lg[i], LV_OBJ_FLAG_HIDDEN); }
    if (s_mark >= 0) {
        const uint16_t pk = px(C_TEXT);
        for (int y = 0; y < GH; y += 6) rect(s_mark, y, s_mark + 1, y + 3, pk);
        if (sel && s_msm[s_msel]->resp[s_mark] > MEAS_NONE) {
            const int y = my_of(s_msm[s_msel]->resp[s_mark]);
            rect(s_mark - 3, y - 3, s_mark + 4, y + 4, pk);
        }
    }
    lv_obj_invalidate(s_graph);
    show_readout();
}

/* ---- the impulse response: from 1 ms before the arrival, over the zoom's span */
static float ir_ms_at(int x) { return -1.0f + (float)x / (GW - 1) * (float)MZOOM[s_mz_v]; }
static int ir_x_of(float ms) { return (int)lroundf((ms + 1.0f) / (float)MZOOM[s_mz_v] * (GW - 1)); }
/* a column's samples: their lowest and highest (against the peak), and the loudest in dB */
static void ir_col(const meas_result_t *m, float pk, int x, float *lo, float *hi, float *dbmax)
{
    const float spp = (float)MZOOM[s_mz_v] * (MEAS_RATE / 1000) / (GW - 1), p0 = (float)x * spp;
    float a, b;
    if (spp < 1) {                                  /* (closer than a sample a pixel: between samples) */
        const int k = (int)p0;
        const float f = p0 - (float)k, v = k + 1 < MEAS_IR_N ? m->ir[k] * (1 - f) + m->ir[k + 1] * f : 0;
        a = b = v;
    } else {
        int k0 = (int)p0, k1 = (int)(p0 + spp);
        if (k1 >= MEAS_IR_N) k1 = MEAS_IR_N - 1;
        a = b = k0 < MEAS_IR_N ? m->ir[k0] : 0;
        for (int k = k0 + 1; k <= k1; k++) { if (m->ir[k] < a) a = m->ir[k]; if (m->ir[k] > b) b = m->ir[k]; }
    }
    *lo = a / pk; *hi = b / pk;
    const float mx = fmaxf(fabsf(*lo), fabsf(*hi));
    *dbmax = mx > 1e-6f ? 20 * log10f(mx) : -120;
}
static float ir_peak(const meas_result_t *m)
{
    float pk = 1e-9f;
    for (int k = 0; k < MEAS_IR_N; k++) if (fabsf(m->ir[k]) > pk) pk = fabsf(m->ir[k]);
    return pk;
}
static int lin_y(float v) { float f = (1 - v) / 2; f = f < 0 ? 0 : f > 1 ? 1 : f; return (int)(f * (GH - 1)); }

static void draw_ir(void)
{
    s_mtop = 0; s_mspan = 60;                       /* (the energy-time curve: dB against the peak) */
    draw_scale();
    const uint16_t bg = px(C_PANEL), line = px(C_LINE), zero = lv_color_to_u16(lv_color_mix(lv_color_hex(C_DIM), lv_color_hex(C_LINE), 90));
    static uint8_t hl[GH], vl[GW];
    memset(hl, 0, sizeof(hl));
    memset(vl, 0, sizeof(vl));
    if (s_metc) for (int db = 0; db >= -60; db -= 10) hl[my_of((float)db)] = 1;
    else for (int i = 0; i <= 4; i++) hl[lin_y(1 - 0.5f * (float)i)] = 1;
    static const float step[4] = { 1, 5, 20, 100 };
    for (float t = 0; t < (float)MZOOM[s_mz_v]; t += step[s_mz_v]) { const int x = ir_x_of(t); if (x >= 0 && x < GW) vl[x] = t == 0 ? 2 : 1; }
    const bool sel0 = s_msel >= 0 && s_mused[s_msel] && s_mvis[s_msel];
    const float wn = s_mw_v == MW_CURSOR ? s_mcut : sel0 ? s_gwin[s_msel] : 500;   /* (the cursor's, as it's dragged) */
    const int wx = sel0 && wn < 500 ? ir_x_of(wn) : -1;   /* the response's window, shaded */
    const uint16_t gbg = lv_color_to_u16(lv_color_mix(lv_color_hex(MCOL[sel0 ? s_msel : 0]), lv_color_hex(C_PANEL), 40));
    for (int y = 0; y < GH; y++) {
        uint16_t *p = s_px + y * GW;
        const uint16_t rc = hl[y] ? line : bg;
        for (int x = 0; x < GW; x++) p[x] = vl[x] == 2 ? zero : vl[x] ? line : x <= wx ? (hl[y] ? line : gbg) : rc;
    }
    lv_obj_add_flag(s_lh2, LV_OBJ_FLAG_HIDDEN); lv_obj_add_flag(s_lh3, LV_OBJ_FLAG_HIDDEN); lv_obj_add_flag(s_lnz, LV_OBJ_FLAG_HIDDEN);
    const bool sel = s_msel >= 0 && s_mused[s_msel] && s_mvis[s_msel];
    if (sel) {
        const meas_result_t *m = s_m[s_msel];
        const float pk = ir_peak(m);
        const uint16_t col = px(MCOL[s_msel]);
        int prev = -1;
        for (int x = 0; x < GW; x++) {
            float lo, hi, d;
            ir_col(m, pk, x, &lo, &hi, &d);
            if (s_metc) {                           /* the loudest in each column, joined */
                const int y = my_of(d), q = prev < 0 ? y : prev;
                rect(x, y < q ? y : q, x + 1, (y < q ? q : y) + 2, col);
                prev = y;
            } else {                                /* the samples' spread in each column, joined */
                int y0 = lin_y(hi), y1 = lin_y(lo);
                if (prev >= 0) { if (prev < y0) y0 = prev; if (prev > y1) y1 = prev; }
                rect(x, y0, x + 1, y1 + 2, col);
                prev = lin_y((lo + hi) / 2);
            }
        }
    }
    if (s_mark >= 0) {
        const uint16_t pkc = px(C_TEXT);
        for (int y = 0; y < GH; y += 6) rect(s_mark, y, s_mark + 1, y + 3, pkc);
    }
    lv_obj_invalidate(s_graph);
    show_readout();
}

static bool ir_readout(void)                    /* time after the arrival, level, the extra distance */
{
    const bool sel = s_msel >= 0 && s_mused[s_msel] && s_mvis[s_msel];
    if (!sel || s_mark < 0) { lv_obj_add_flag(s_read, LV_OBJ_FLAG_HIDDEN); return sel; }
    const meas_result_t *m = s_m[s_msel];
    float lo, hi, d;
    ir_col(m, ir_peak(m), s_mark, &lo, &hi, &d);
    const float t = ir_ms_at(s_mark);
    char b[128];
    if (s_mw_v == MW_CURSOR && t >= 0.3f)
        snprintf(b, sizeof(b), "Window to %.2f ms   %.1f dB   the speaker alone above %.0f Hz", (double)t, (double)d, (double)(1000 / t));
    else if (fabsf(t) < 0.06f) snprintf(b, sizeof(b), "Arrival (%.1f ms after the sweep left)   %.1f dB", (double)m->delay_ms, (double)d);
    else snprintf(b, sizeof(b), "%+.2f ms   %.1f dB   %s%.2f m %s", (double)t, (double)d, "", (double)fabsf(t * 0.343f),
                  t > 0 ? "further" : "before");
    if (strcmp(b, lv_label_get_text(s_read))) lv_label_set_text(s_read, b);
    lv_obj_set_y(s_read, GY + 48);
    place_readout();
    return true;
}

static bool meas_readout(void)                  /* the readout for the chosen curve; whether there's a curve */
{
    if (s_mir) return ir_readout();
    const bool sel = s_msel >= 0 && s_mused[s_msel] && s_mvis[s_msel];
    if (!sel || s_mark < 0) { lv_obj_add_flag(s_read, LV_OBJ_FLAG_HIDDEN); return sel; }
    const meas_result_t *m = s_msm[s_msel];
    char f[24], b[128];
    fmt_freq(MEAS_HZ(s_mark), f, sizeof(f));
    const float l = m->resp[s_mark];
    int n = snprintf(b, sizeof(b), "%s   %.1f dB", f, (double)l);
    if (m->h2[s_mark] > MEAS_NONE) {
        const float p2 = 100 * powf(10, (m->h2[s_mark] - l) / 20), p3 = m->h3[s_mark] > MEAS_NONE ? 100 * powf(10, (m->h3[s_mark] - l) / 20) : -1;
        const float pt = 100 * powf(10, (m->thd[s_mark] - l) / 20);
        const float nz = m->noise[s_mark];       /* (within 6 dB of the noise floor: mostly noise, "<") */
        const bool n2 = nz > MEAS_NONE && m->h2[s_mark] < nz + 6, n3 = nz > MEAS_NONE && m->h3[s_mark] < nz + 6;
        n += snprintf(b + n, sizeof(b) - (size_t)n, "   H2 %s%.2f%%", n2 ? "<" : "", (double)p2);
        if (p3 >= 0) n += snprintf(b + n, sizeof(b) - (size_t)n, "  H3 %s%.2f%%", n3 ? "<" : "", (double)p3);
        snprintf(b + n, sizeof(b) - (size_t)n, "  THD %.2f%%", (double)pt);
    }
    if (strcmp(b, lv_label_get_text(s_read))) lv_label_set_text(s_read, b);
    lv_obj_set_y(s_read, GY + 48);
    place_readout();
    return true;
}

static void graph_cb(lv_event_t *e)             /* a tap or a drag on the line or a measurement */
{
    if (s_view != 2 && s_view != 3) return;
    const lv_event_code_t c = lv_event_get_code(e);
    lv_point_t p;
    lv_indev_get_point(lv_indev_active(), &p);
    lv_area_t a;
    lv_obj_get_coords(s_graph, &a);
    int x = p.x - a.x1;
    x = x < 0 ? 0 : x >= GW ? GW - 1 : x;
    const bool cut = s_view == 3 && s_mir && s_mw_v == MW_CURSOR;   /* the cursor sets the response's window */
    if (c == LV_EVENT_PRESSED) {
        if (s_mark >= 0 && abs(x - s_mark) <= 12 && !cut) { s_mark = -1; s_drag = false; }
        else { s_mark = x; s_drag = true; }
    } else if (c == LV_EVENT_PRESSING) {
        if (!s_drag || x == s_mark) return;
        s_mark = x;
    } else if (c == LV_EVENT_RELEASED) {
        if (!s_drag) return;
        s_drag = false;
        if (cut) {                              /* the window: worked out again for every curve, once let go */
            keep("mcut", (int)lroundf(s_mcut * 100));
            for (int i = 0; i < MCURVES; i++) if (s_mused[i]) { apply_window(i); meas_resmooth(i); }
            draw_meas();
            return;
        }
        if (s_view == 2 && s_have_line) {       /* to the top of a tone near it */
            int best = s_mark;
            for (int i = s_mark - 8; i <= s_mark + 8; i++) if (i >= 0 && i < GW && s_ll[i] > s_ll[best]) best = i;
            if (s_ll[best] > s_ll[s_mark] + 3) s_mark = best;
        }
        if (s_view == 3 && s_mir && s_msel >= 0 && s_mused[s_msel] && !cut) {   /* to the top of a reflection near it */
            const meas_result_t *m = s_m[s_msel];
            const float pk = ir_peak(m);
            float lo, hi, d0, d, bd = -1000;
            int best = s_mark;
            ir_col(m, pk, s_mark, &lo, &hi, &d0);
            for (int i = s_mark - 6; i <= s_mark + 6; i++)
                if (i >= 0 && i < GW) { ir_col(m, pk, i, &lo, &hi, &d); if (d > bd) { bd = d; best = i; } }
            if (bd > d0 + 3) s_mark = best;
        }
    } else return;
    if (cut) s_mcut = fminf(500, fmaxf(0.3f, ir_ms_at(s_mark)));   /* (shaded as it moves) */
    if (s_view == 3) draw_meas(); else draw_line();
}

static void lit(lv_obj_t *b, bool on)
{
    lv_obj_set_style_bg_color(b, lv_color_hex(on ? C_ACCENT : C_KEY), 0);
    lv_obj_set_style_text_color(lv_obj_get_child(b, 0), lv_color_hex(on ? C_BG : C_TEXT), 0);
}

/* the spectrogram's colours: black, purple, red, orange, pale yellow (like matplotlib's "inferno") */
static lv_color_t heat(float t)
{
    static const uint8_t st[8][3] = { { 0, 0, 4 }, { 40, 11, 84 }, { 101, 21, 110 }, { 159, 42, 99 },
                                      { 212, 72, 66 }, { 245, 125, 21 }, { 250, 193, 39 }, { 252, 255, 164 } };
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    const float p = t * 7;
    const int i = p >= 7 ? 6 : (int)p;
    const float f = p - (float)i;
    return lv_color_make((uint8_t)(st[i][0] + (st[i + 1][0] - st[i][0]) * f), (uint8_t)(st[i][1] + (st[i + 1][1] - st[i][1]) * f),
                         (uint8_t)(st[i][2] + (st[i + 1][2] - st[i][2]) * f));
}
static void make_palette(void)
{
    const float r = (float)RANGES[s_range_v];
    for (int u = 0; u < 256; u++) s_pal[u] = lv_color_to_u16(heat((u / 2.0f - 120 + r) / r));
    for (int k = 0; k < 12; k++) lv_obj_set_style_bg_color(s_key[k], heat((k + 0.5f) / 12), 0);
    char b[16];
    snprintf(b, sizeof(b), "-%d", RANGES[s_range_v]);
    lv_label_set_text(s_key_lo, b);
}

static int row_y(float hz)              /* a frequency's place on the spectrogram, from its top */
{
    return GH - 1 - (int)lroundf((RTA_ROWS - 1) * log10f(hz / 20.0f) / 3.0f);
}

static void draw_scale(void)            /* the labels round the graph: dB and bands, or frequency and time */
{
    const bool sp = s_view == 1, ms = s_view == 3, ir = ms && s_mir, ln = s_view == 2 || (ms && !ir) || (s_view == 0 && s_bres_v > 0);   /* (the measurement and the fine bars: the line's frequencies) */
    for (int i = 0; i < 5; i++) {               /* the impulse response's time along the bottom */
        if (!ir) { lv_obj_add_flag(s_tl[i], LV_OBJ_FLAG_HIDDEN); continue; }
        static const float step[4] = { 1, 5, 20, 100 };
        const float t = step[s_mz_v] * (float)i;
        char b[16];
        snprintf(b, sizeof(b), i == 0 ? "0" : "%g ms", (double)t);
        const int x = ir_x_of(t);
        if (x > GW - 24) { lv_obj_add_flag(s_tl[i], LV_OBJ_FLAG_HIDDEN); continue; }   /* (past the end) */
        lv_label_set_text(s_tl[i], b);
        lv_obj_set_x(s_tl[i], GX + x - 30);
        lv_obj_remove_flag(s_tl[i], LV_OBJ_FLAG_HIDDEN);
    }
    for (int i = 0; i < 10; i++) { if (ln) lv_obj_remove_flag(s_line_lbl[i], LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(s_line_lbl[i], LV_OBJ_FLAG_HIDDEN); }
    for (int i = 0; i < 12; i++) if (s_band_lbl[i]) { if (sp || ln || ir) lv_obj_add_flag(s_band_lbl[i], LV_OBJ_FLAG_HIDDEN); else lv_obj_remove_flag(s_band_lbl[i], LV_OBJ_FLAG_HIDDEN); }
    if (sp || ln || ir) lv_obj_add_flag(s_hz, LV_OBJ_FLAG_HIDDEN); else lv_obj_remove_flag(s_hz, LV_OBJ_FLAG_HIDDEN);
    for (int i = 0; i < 3; i++) { if (sp) lv_obj_remove_flag(s_time[i], LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(s_time[i], LV_OBJ_FLAG_HIDDEN); }
    for (int k = 0; k < 12; k++) { if (sp) lv_obj_remove_flag(s_key[k], LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(s_key[k], LV_OBJ_FLAG_HIDDEN); }
    if (sp) { lv_obj_remove_flag(s_key_lo, LV_OBJ_FLAG_HIDDEN); lv_obj_remove_flag(s_key_hi, LV_OBJ_FLAG_HIDDEN); }
    else { lv_obj_add_flag(s_key_lo, LV_OBJ_FLAG_HIDDEN); lv_obj_add_flag(s_key_hi, LV_OBJ_FLAG_HIDDEN); }
    if (sp) {                                   /* the time along the bottom, for the hop and rate in use */
        const float span = (GW / 2) * (float)rta_hop() / (float)(g_rta_rate > 0 ? g_rta_rate : 48000);
        char b[16];
        snprintf(b, sizeof(b), "-%.*f s", span < 10 ? 1 : 0, (double)span);
        lv_label_set_text(s_time[0], b);
        snprintf(b, sizeof(b), "-%.*f s", span < 10 ? 1 : 0, (double)span / 2);
        lv_label_set_text(s_time[1], b);
    }
    if (sp) {                                   /* frequencies up the side */
        static const float fl[10] = { 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000 };
        for (int i = 0; i < 13; i++) {
            if (i >= 10) { lv_obj_add_flag(s_db[i], LV_OBJ_FLAG_HIDDEN); continue; }
            char b[16];
            if (fl[i] >= 1000) snprintf(b, sizeof(b), "%gk", (double)fl[i] / 1000); else snprintf(b, sizeof(b), "%g", (double)fl[i]);
            lv_label_set_text(s_db[i], b);
            lv_obj_set_y(s_db[i], GY + row_y(fl[i]) - 8);
            lv_obj_remove_flag(s_db[i], LV_OBJ_FLAG_HIDDEN);
        }
        return;
    }
    if (ir && !s_metc) {                        /* the impulse response against its peak */
        static const char *const lv[5] = { "1", "0.5", "0", "-0.5", "-1" };
        for (int i = 0; i < 13; i++) {
            if (i >= 5) { lv_obj_add_flag(s_db[i], LV_OBJ_FLAG_HIDDEN); continue; }
            lv_label_set_text(s_db[i], lv[i]);
            lv_obj_set_y(s_db[i], GY + lin_y(1 - 0.5f * (float)i) - 8);
            lv_obj_remove_flag(s_db[i], LV_OBJ_FLAG_HIDDEN);
        }
        return;
    }
    if (ms) {                                   /* the measurement's dB, every 10 from its top */
        for (int i = 0; i < 13; i++) {
            const float db = s_mtop - 10.0f * (float)i;
            if (db < s_mtop - s_mspan) { lv_obj_add_flag(s_db[i], LV_OBJ_FLAG_HIDDEN); continue; }
            char b[16];
            snprintf(b, sizeof(b), "%.0f", (double)(db + 0.0f));   /* (no "-0") */
            lv_label_set_text(s_db[i], b);
            lv_obj_set_y(s_db[i], GY + my_of(db) - 8);
            lv_obj_remove_flag(s_db[i], LV_OBJ_FLAG_HIDDEN);
        }
        return;
    }
    const int r = RANGES[s_range_v], step = r > 90 ? 20 : 10;
    for (int i = 0; i < 13; i++) {
        const int db = -i * step;
        if (db < -r) { lv_obj_add_flag(s_db[i], LV_OBJ_FLAG_HIDDEN); continue; }
        const int y = GY + y_of((float)db);
        char b[16];
        snprintf(b, sizeof(b), "%d", db);
        lv_label_set_text(s_db[i], b);
        lv_obj_set_y(s_db[i], y - 8);
        lv_obj_remove_flag(s_db[i], LV_OBJ_FLAG_HIDDEN);
    }
}

static void resp_label(void)            /* the Response button: its choice, or the average's time so far */
{
    char b[24];
    const float t = RTA_TAU[s_resp_v];
    if (s_resp_v == RTA_FAST) snprintf(b, sizeof(b), "Fast");
    else if (s_resp_v == RTA_SLOW) snprintf(b, sizeof(b), "Slow");
    else if (s_resp_v == RTA_AVG) {
        const int sec = (int)rta_avg_secs();
        if (sec < 3600) snprintf(b, sizeof(b), "Avg %d:%02d", sec / 60, sec % 60);
        else snprintf(b, sizeof(b), "Avg %dh%02d", sec / 3600, sec / 60 % 60);
    } else if (t < 1) snprintf(b, sizeof(b), "%.0f ms", (double)t * 1000);
    else snprintf(b, sizeof(b), "%.0f s", (double)t);
    lv_obj_t *l = lv_obj_get_child(s_resp, 0);
    if (strcmp(b, lv_label_get_text(l))) lv_label_set_text(l, b);
}

static void show_settings(void)
{
    for (int i = 0; i < 4; i++) lit(s_tab[i], (int)(intptr_t)lv_obj_get_user_data(s_tab[i]) == s_view);
    if (s_view == 3) { lv_obj_add_flag(s_row_rta, LV_OBJ_FLAG_HIDDEN); lv_obj_remove_flag(s_row_meas, LV_OBJ_FLAG_HIDDEN); lv_obj_remove_flag(s_minfo, LV_OBJ_FLAG_HIDDEN); }
    else { lv_obj_remove_flag(s_row_rta, LV_OBJ_FLAG_HIDDEN); lv_obj_add_flag(s_row_meas, LV_OBJ_FLAG_HIDDEN); lv_obj_add_flag(s_minfo, LV_OBJ_FLAG_HIDDEN); lv_obj_add_flag(s_lh2, LV_OBJ_FLAG_HIDDEN); lv_obj_add_flag(s_lh3, LV_OBJ_FLAG_HIDDEN); lv_obj_add_flag(s_lnz, LV_OBJ_FLAG_HIDDEN); }
    const lv_opa_t bars_only = s_view == 1 ? LV_OPA_40 : LV_OPA_COVER;   /* (no meaning on the spectrogram) */
    lv_obj_set_style_opa(s_resp, bars_only, 0);
    lv_obj_set_style_opa(s_peaks, bars_only, 0);
    lv_obj_set_style_opa(s_clear, bars_only, 0);
    make_palette();
    for (int i = 0; i < RTA_RESPONSES; i++) lit(s_rb[i], i == s_resp_v);
    lit(s_resp, s_resp_v == RTA_AVG);
    resp_label();
    for (int i = 0; i < 3; i++) lit(s_wt[i], i == s_wt_v);
    {
        char b[16];
        snprintf(b, sizeof(b), "%d dB", RANGES[s_range_v]);
        lv_label_set_text(lv_obj_get_child(s_rangeb, 0), b);
        lv_label_set_text(s_ctxl, s_view == 2 ? "Smoothing" : "Bands");
        lv_label_set_text(lv_obj_get_child(s_ctxb, 0), s_view == 2 ? LSM_N[s_lsm_v] : BRES_N[s_bres_v]);
        lit(s_ctxb, s_view == 2 ? s_lsm_v > 0 : s_bres_v > 0);
        lv_obj_set_style_opa(s_ctxb, s_view == 1 ? LV_OPA_40 : LV_OPA_COVER, 0);
        lv_obj_set_style_opa(s_ctxl, s_view == 1 ? LV_OPA_40 : LV_OPA_COVER, 0);
        rta_bars_res(BRES[s_bres_v]);
    }
    lit(s_peaks, s_peaks_on);
    lit(s_freeze, s_frozen);
    rta_settings(s_resp_v, s_wt_v);
    draw_scale();
    s_seen = 0;                         /* (drawn again at the next set) */
    if (s_view == 2) draw_line();       /* (now, in case it's frozen) */
    if (s_view == 3) draw_meas();
    show_readout();
}

static void resp_cb(lv_event_t *e)      /* a choice in the panel: taken, and the panel closes */
{
    s_resp_v = (int)(intptr_t)lv_event_get_user_data(e);
    keep("resp2", s_resp_v);
    lv_obj_add_flag(s_rdlg, LV_OBJ_FLAG_HIDDEN);
    show_settings();
}
static void respb_cb(lv_event_t *e) { (void)e; if (s_view != 1) lv_obj_remove_flag(s_rdlg, LV_OBJ_FLAG_HIDDEN); }
static void rclose_cb(lv_event_t *e) { (void)e; lv_obj_add_flag(s_rdlg, LV_OBJ_FLAG_HIDDEN); }
static void make_resp_dialog(lv_obj_t *scr)
{
    s_rdlg = kit_box(scr, 0, 0, 1024, 600, C_BG);
    lv_obj_set_style_bg_opa(s_rdlg, LV_OPA_70, 0);
    lv_obj_add_flag(s_rdlg, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *p = kit_box(s_rdlg, 172, 120, 680, 340, C_PANEL);
    lv_obj_set_style_radius(p, 12, 0);
    lv_obj_set_style_border_width(p, 1, 0);
    lv_obj_set_style_border_color(p, lv_color_hex(C_LINE), 0);
    kit_text(p, 24, 18, &lv_font_montserrat_22, C_TEXT, "Response");
    static const char *const nm[RTA_RESPONSES] = { "Fast 125 ms", "250 ms", "500 ms", "Slow 1 s", "2 s", "5 s", "10 s", "Average" };
    for (int i = 0; i < RTA_RESPONSES; i++)
        s_rb[i] = kit_button(p, 24 + (i % 4) * 160, 70 + (i / 4) * 62, 152, 50, nm[i], resp_cb, (void *)(intptr_t)i);
    lv_obj_t *t = kit_text(p, 24, 206, &lv_font_montserrat_12, C_DIM,
                           "The times smooth the levels: each is how long a change takes to come most of the way (as a\n"
                           "sound level meter's Fast and Slow). Average counts every set the same, for as long as it runs:\n"
                           "its time shows on the button, and Clear (or a new weighting or FFT size) starts it again.");
    lv_obj_set_width(t, 632);
    kit_button(p, 680 - 24 - 120, 340 - 24 - 50, 120, 50, "Close", rclose_cb, NULL);
    lv_obj_add_flag(s_rdlg, LV_OBJ_FLAG_HIDDEN);
}
static void wt_cb(lv_event_t *e) { s_wt_v = (int)(intptr_t)lv_event_get_user_data(e); keep("weight", s_wt_v); show_settings(); }
static void range_cb(lv_event_t *e) { (void)e; s_range_v = (s_range_v + 1) % 3; keep("range", s_range_v); show_settings(); }
static void ctx_cb(lv_event_t *e)       /* the bars' bands, or the line's smoothing */
{
    (void)e;
    if (s_view == 1) return;
    if (s_view == 2) {
        s_lsm_v = (s_lsm_v + 1) % 4;
        keep("lsm", s_lsm_v);
        if (s_have_line) line_smooth();
    } else {
        s_bres_v = (s_bres_v + 1) % 3;
        keep("bres", s_bres_v);
        s_bn = 0;                       /* (the old bars no longer meant: the new ones at the next set) */
        s_seen = 0;
        if (s_frozen) draw_graph(NULL, NULL);
    }
    show_settings();
}
static void peaks_cb(lv_event_t *e) { (void)e; s_peaks_on = !s_peaks_on; keep("peaks", s_peaks_on); show_settings(); }
static void clear_cb(lv_event_t *e) { (void)e; rta_hold_clear(); }
static void freeze_cb(lv_event_t *e)
{
    (void)e;
    s_frozen = !s_frozen;
    if (!s_frozen) s_spec_seen = rta_spec_count();      /* (going on from now, not from where it stopped) */
    show_settings();
}
static void clear_spec(void)
{
    if (s_px) for (int i = 0; i < GW * GH; i++) s_px[i] = s_pal[0];
    lv_obj_invalidate(s_graph);
    s_spec_seen = rta_spec_count();
}
static void view_cb(lv_event_t *e)
{
    const int v = (int)(intptr_t)lv_event_get_user_data(e);
    if (v == s_view) return;
    s_view = v;
    keep("view", v);
    s_mark = -1;
    show_settings();
    if (v == 1) clear_spec();
}

/* the spectrogram: the new columns at the right, the rest moved left */
static void draw_spec(void)
{
    static unsigned char cols[16][RTA_ROWS];
    int n = 0;
    while (n < 16 && rta_spec_next(&s_spec_seen, cols[n])) n++;
    if (!n || !s_px) return;
    const int sh = 2 * n;
    for (int y = 0; y < GH; y++) memmove(s_px + y * GW, s_px + y * GW + sh, sizeof(uint16_t) * (size_t)(GW - sh));
    for (int c = 0; c < n; c++) {
        const int x = GW - sh + 2 * c;
        for (int r = 0; r < RTA_ROWS; r++) {
            uint16_t *p = s_px + (GH - 1 - r) * GW + x;
            p[0] = p[1] = s_pal[cols[c][r]];
        }
    }
    lv_obj_invalidate(s_graph);
}

/* the analysis panel: the FFT's size and the hop */
static int s_n_v = RTA_N_DEF, s_hop_v = RTA_HOP_DEF;

static void show_analysis(void)
{
    const int rate = g_rta_rate > 0 ? g_rta_rate : 48000;
    char b[96];
    snprintf(b, sizeof(b), "%dk, %.0f/s", s_n_v / 1024, (double)rate / s_hop_v);
    lv_label_set_text(lv_obj_get_child(s_an, 0), b);
    for (int i = 0; i < 3; i++) lit(s_dn[i], SIZES[i] == s_n_v);
    for (int i = 0; i < 4; i++) {
        lit(s_dh[i], HOPS[i] == s_hop_v);
        const bool ok = rta_size_ok(s_n_v, HOPS[i]);
        lv_obj_set_style_opa(s_dh[i], ok ? LV_OPA_COVER : LV_OPA_30, 0);
        char t[32];
        snprintf(t, sizeof(t), "%.0f/s", (double)rate / HOPS[i]);
        lv_label_set_text(lv_obj_get_child(s_dh[i], 0), t);
    }
    snprintf(b, sizeof(b), "A bin every %.1f Hz; each set looks at the last %.0f ms", (double)rate / s_n_v, 1000.0 * s_n_v / rate);
    lv_label_set_text(s_dn_txt, b);
    snprintf(b, sizeof(b), "A new set every %d samples (%.1f ms)", s_hop_v, 1000.0 * s_hop_v / rate);
    lv_label_set_text(s_dh_txt, b);
}
static void show_load(void)
{
    char b[96];
    snprintf(b, sizeof(b), "Analysis load: %.0f%% of its core (about %.0f%% expected)", 100.0 * g_rta_load,
             100.0 * rta_load_est(s_n_v, s_hop_v));
    if (strcmp(b, lv_label_get_text(s_load))) lv_label_set_text(s_load, b);
}
static void set_analysis(int n, int hop)
{
    if (!rta_size_ok(n, hop)) {                 /* (a size too big for this hop: the next slower hop that fits) */
        int h = hop;
        while (h < n / 2 && !rta_size_ok(n, h)) h *= 2;
        if (h > n / 2) h = n / 2;
        hop = h;
        if (!rta_size_ok(n, hop)) return;
    }
    s_n_v = n; s_hop_v = hop;
    keep("fftn", n);
    keep("hop", hop);
    rta_size(n, hop);
    show_analysis();
    draw_scale();
}
static void dn_cb(lv_event_t *e) { set_analysis(SIZES[(int)(intptr_t)lv_event_get_user_data(e)], s_hop_v); }
static void dh_cb(lv_event_t *e)
{
    const int h = HOPS[(int)(intptr_t)lv_event_get_user_data(e)];
    if (rta_size_ok(s_n_v, h)) set_analysis(s_n_v, h);
}
static void an_cb(lv_event_t *e) { (void)e; show_analysis(); show_load(); lv_obj_remove_flag(s_dlg, LV_OBJ_FLAG_HIDDEN); }
static void done_cb(lv_event_t *e) { (void)e; lv_obj_add_flag(s_dlg, LV_OBJ_FLAG_HIDDEN); }
static void make_dialog(lv_obj_t *scr)
{
    s_dlg = kit_box(scr, 0, 0, 1024, 600, C_BG);
    lv_obj_set_style_bg_opa(s_dlg, LV_OPA_70, 0);
    lv_obj_add_flag(s_dlg, LV_OBJ_FLAG_CLICKABLE);      /* (taps don't reach what's under it) */
    lv_obj_t *p = kit_box(s_dlg, 172, 90, 680, 400, C_PANEL);
    lv_obj_set_style_radius(p, 12, 0);
    lv_obj_set_style_border_width(p, 1, 0);
    lv_obj_set_style_border_color(p, lv_color_hex(C_LINE), 0);
    kit_text(p, 24, 18, &lv_font_montserrat_22, C_TEXT, "Analysis");
    kit_text(p, 24, 74, &lv_font_montserrat_16, C_DIM, "FFT size");
    for (int i = 0; i < 3; i++) {
        char b[16];
        snprintf(b, sizeof(b), "%d", SIZES[i]);
        s_dn[i] = kit_button(p, 180 + i * 104, 62, 98, 46, b, dn_cb, (void *)(intptr_t)i);
    }
    s_dn_txt = kit_text(p, 180, 114, &lv_font_montserrat_12, C_DIM, "");
    kit_text(p, 24, 162, &lv_font_montserrat_16, C_DIM, "New sets");
    for (int i = 0; i < 4; i++) s_dh[i] = kit_button(p, 180 + i * 104, 150, 98, 46, "", dh_cb, (void *)(intptr_t)i);
    s_dh_txt = kit_text(p, 180, 202, &lv_font_montserrat_12, C_DIM, "");
    s_load = kit_text(p, 24, 244, &lv_font_montserrat_16, C_TEXT, "");
    lv_obj_t *t = kit_text(p, 24, 276, &lv_font_montserrat_12, C_DIM,
                           "A bigger FFT shows finer detail (most in the bass) but follows changes more slowly.\n"
                           "More sets a second make the line and bars move more smoothly and the spectrogram\n"
                           "scroll faster, for more work. Pairs over about half a core are greyed out.");
    lv_obj_set_width(t, 632);
    kit_button(p, 680 - 24 - 120, 400 - 24 - 50, 120, 50, "Done", done_cb, NULL);
    lv_obj_add_flag(s_dlg, LV_OBJ_FLAG_HIDDEN);
}

/* the generator's panel */
static gen_cfg_t s_g;                       /* as set here (s_g.on starts false) */
static int s_gfi = 17;                      /* the sine's frequency: RTA_FC[s_gfi] (1 kHz) */
static lv_obj_t *s_sig, *s_gdlg, *s_gplay, *s_gk[3], *s_gf[4], *s_gfreq, *s_gl[5], *s_go[3], *s_gnote;
static const int GLEVELS[5] = { -40, -30, -20, -12, -6 };

static void fmt_hz(float hz, char *b, size_t n)
{
    if (hz >= 1000) snprintf(b, n, "%gk", (double)hz / 1000); else snprintf(b, n, "%g", (double)hz);
}
static void show_gen(void)
{
    char b[48], f[16];
    fmt_hz(RTA_FC[s_gfi], f, sizeof(f));
    if (!s_g.on) snprintf(b, sizeof(b), "Off");
    else if (s_g.kind == GEN_SINE) snprintf(b, sizeof(b), "%s %.0f", f, (double)s_g.db);
    else snprintf(b, sizeof(b), "%s %.0f", s_g.kind == GEN_PINK ? "Pink" : "White", (double)s_g.db);
    lv_label_set_text(lv_obj_get_child(s_sig, 0), b);
    lit(s_sig, s_g.on);
    lit(s_gplay, s_g.on);
    lv_label_set_text(lv_obj_get_child(s_gplay, 0), s_g.on ? "Stop" : "Play");
    for (int i = 0; i < 3; i++) lit(s_gk[i], s_g.kind == i);
    const bool sine = s_g.kind == GEN_SINE;
    for (int i = 0; i < 4; i++) lv_obj_set_style_opa(s_gf[i], sine ? LV_OPA_COVER : LV_OPA_30, 0);
    const float hz = RTA_FC[s_gfi];
    if (hz >= 1000) snprintf(b, sizeof(b), "%g kHz", (double)hz / 1000); else snprintf(b, sizeof(b), "%g Hz", (double)hz);
    lv_label_set_text(s_gfreq, b);
    lv_obj_set_style_opa(s_gfreq, sine ? LV_OPA_COVER : LV_OPA_30, 0);
    for (int i = 0; i < 5; i++) {
        lit(s_gl[i], (int)s_g.db == GLEVELS[i]);
        lv_obj_set_style_opa(s_gl[i], sine || GLEVELS[i] <= GEN_NOISE_MAX_DB ? LV_OPA_COVER : LV_OPA_30, 0);
    }
    for (int i = 0; i < 3; i++) lit(s_go[i], s_g.out == i + 1);
}
static void gen_apply(void)
{
    s_g.hz = RTA_FC[s_gfi];
    if (s_g.kind != GEN_SINE && s_g.db > GEN_NOISE_MAX_DB) s_g.db = GEN_NOISE_MAX_DB;
    gen_set(&s_g);
    keep("gkind", s_g.kind); keep("gfi", s_gfi); keep("gdb", (int)s_g.db); keep("gout", s_g.out);
    show_gen();
}
static void gplay_cb(lv_event_t *e) { (void)e; s_g.on = !s_g.on; gen_apply(); }
static void gk_cb(lv_event_t *e) { s_g.kind = (int)(intptr_t)lv_event_get_user_data(e); gen_apply(); }
static void gf_cb(lv_event_t *e)
{
    if (s_g.kind != GEN_SINE) return;
    static const int d[4] = { -3, -1, 1, 3 };
    s_gfi += d[(int)(intptr_t)lv_event_get_user_data(e)];
    s_gfi = s_gfi < 0 ? 0 : s_gfi >= RTA_BANDS ? RTA_BANDS - 1 : s_gfi;
    gen_apply();
}
static void gl_cb(lv_event_t *e)
{
    const int lv = GLEVELS[(int)(intptr_t)lv_event_get_user_data(e)];
    if (s_g.kind != GEN_SINE && lv > GEN_NOISE_MAX_DB) return;
    s_g.db = (float)lv;
    gen_apply();
}
static void go_cb(lv_event_t *e) { s_g.out = (int)(intptr_t)lv_event_get_user_data(e) + 1; gen_apply(); }
static void sig_cb(lv_event_t *e)
{
    (void)e;
    char b[160];
    snprintf(b, sizeof(b), "Out: the speaker connector and the DAC on the header (%s). "
             "Start quiet: a loud tone (a high one most of all) can damage a speaker.", audio_out_dac_name());
    lv_label_set_text(s_gnote, b);
    show_gen();
    lv_obj_remove_flag(s_gdlg, LV_OBJ_FLAG_HIDDEN);
}
static void gdone_cb(lv_event_t *e) { (void)e; lv_obj_add_flag(s_gdlg, LV_OBJ_FLAG_HIDDEN); }
static void make_gen_dialog(lv_obj_t *scr)
{
    s_g = (gen_cfg_t){ false, kept("gkind", GEN_PINK), 1000, (float)kept("gdb", -30), kept("gout", GEN_BOTH) };
    s_gfi = kept("gfi", 17);
    if (s_g.kind < 0 || s_g.kind >= GEN_KINDS) s_g.kind = GEN_PINK;
    if (s_gfi < 0 || s_gfi >= RTA_BANDS) s_gfi = 17;
    if (s_g.db < -40 || s_g.db > -6) s_g.db = -30;
    if (s_g.out < GEN_LEFT || s_g.out > GEN_BOTH) s_g.out = GEN_BOTH;
    s_gdlg = kit_box(scr, 0, 0, 1024, 600, C_BG);
    lv_obj_set_style_bg_opa(s_gdlg, LV_OPA_70, 0);
    lv_obj_add_flag(s_gdlg, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *p = kit_box(s_gdlg, 172, 80, 680, 420, C_PANEL);
    lv_obj_set_style_radius(p, 12, 0);
    lv_obj_set_style_border_width(p, 1, 0);
    lv_obj_set_style_border_color(p, lv_color_hex(C_LINE), 0);
    kit_text(p, 24, 18, &lv_font_montserrat_22, C_TEXT, "Signal");
    s_gplay = kit_button(p, 680 - 24 - 140, 14, 140, 50, "Play", gplay_cb, NULL);
    static const char *const kn[3] = { "Pink", "White", "Sine" };
    kit_text(p, 24, 96, &lv_font_montserrat_16, C_DIM, "Signal");
    for (int i = 0; i < 3; i++) s_gk[i] = kit_button(p, 180 + i * 104, 84, 98, 46, kn[i], gk_cb, (void *)(intptr_t)i);
    kit_text(p, 24, 168, &lv_font_montserrat_16, C_DIM, "Frequency");
    static const char *const fn[4] = { "-oct", "-1/3", "+1/3", "+oct" };
    static const int fx[4] = { 180, 256, 476, 552 };
    for (int i = 0; i < 4; i++) s_gf[i] = kit_button(p, fx[i], 156, 72, 46, fn[i], gf_cb, (void *)(intptr_t)i);
    s_gfreq = kit_text(p, 332, 166, &lv_font_montserrat_22, C_TEXT, "");
    lv_obj_set_width(s_gfreq, 140);
    lv_obj_set_style_text_align(s_gfreq, LV_TEXT_ALIGN_CENTER, 0);
    kit_text(p, 24, 240, &lv_font_montserrat_16, C_DIM, "Level (dBFS)");
    for (int i = 0; i < 5; i++) {
        char b[8];
        snprintf(b, sizeof(b), "%d", GLEVELS[i]);
        s_gl[i] = kit_button(p, 180 + i * 84, 228, 78, 46, b, gl_cb, (void *)(intptr_t)i);
    }
    kit_text(p, 24, 312, &lv_font_montserrat_16, C_DIM, "Output");
    static const char *const on[3] = { "Left", "Right", "Both" };
    for (int i = 0; i < 3; i++) s_go[i] = kit_button(p, 180 + i * 104, 300, 98, 46, on[i], go_cb, (void *)(intptr_t)i);
    s_gnote = kit_text(p, 24, 362, &lv_font_montserrat_12, C_DIM, "");
    lv_obj_set_width(s_gnote, 480);
    kit_button(p, 680 - 24 - 120, 420 - 24 - 50, 120, 50, "Done", gdone_cb, NULL);
    lv_obj_add_flag(s_gdlg, LV_OBJ_FLAG_HIDDEN);
    s_g.hz = RTA_FC[s_gfi];
    gen_set(&s_g);                              /* (stopped) */
}

/* the measurement's controls */
static void chip_style(int i)                   /* a curve's button: its colour when shown; a ring when chosen */
{
    lv_obj_t *b = s_mcb[i], *l = lv_obj_get_child(b, 0);
    char t[8];
    if (!s_mused[i]) {
        lv_label_set_text(l, "-");
        lv_obj_set_style_bg_color(b, lv_color_hex(C_KEY), 0);
        lv_obj_set_style_text_color(l, lv_color_hex(C_DIM), 0);
        lv_obj_set_style_border_width(b, 0, 0);
        return;
    }
    snprintf(t, sizeof(t), "%d%s", s_mno[i], s_mout[i] == GEN_LEFT ? " L" : s_mout[i] == GEN_RIGHT ? " R" : "");
    lv_label_set_text(l, t);
    lv_obj_set_style_bg_color(b, lv_color_hex(s_mvis[i] ? MCOL[i] : C_KEY), 0);
    lv_obj_set_style_text_color(l, lv_color_hex(s_mvis[i] ? C_BG : MCOL[i]), 0);
    lv_obj_set_style_border_color(b, lv_color_hex(C_TEXT), 0);
    lv_obj_set_style_border_width(b, i == s_msel && s_mvis[i] ? 3 : 0, 0);
}
static void show_meas(void)
{
    {
        char lb[16];
        snprintf(lb, sizeof(lb), "%d dB", MLEVELS[s_mlev_v]);
        lv_label_set_text(lv_obj_get_child(s_mlvb, 0), lb);
    }
    for (int i = 0; i < 3; i++) lit(s_mob[i], i == s_mout_v);
    lv_label_set_text(lv_obj_get_child(s_msmb, 0), MSMOOTH_N[s_msm_v]);   /* ("1/6 oct" etc.) */
    lit(s_mdb, s_mdist);
    lv_label_set_text(lv_obj_get_child(s_mwb, 0), MWIN_N[s_mw_v]);
    lv_label_set_text(s_hint, s_mw_v == MW_CURSOR ? (s_mir ? "Tap or drag where the window should end" : "Set the window on the IR view")
                                                 : "Tap the graph for a readout");
    lit(s_mwb, s_mw_v != 0);
    lit(s_mshow[0], !s_mir);
    lit(s_mshow[1], s_mir);
    char zb[16];
    snprintf(zb, sizeof(zb), "%d ms", MZOOM[s_mz_v]);
    lv_label_set_text(lv_obj_get_child(s_mzb, 0), zb);
    lv_label_set_text(lv_obj_get_child(s_mscb, 0), s_metc ? "dB" : "Linear");
    lv_obj_t *const resp_only[2] = { s_msmb, s_mdb }, *const ir_only[2] = { s_mzb, s_mscb };
    for (int i = 0; i < 2; i++) {
        if (s_mir) { lv_obj_add_flag(resp_only[i], LV_OBJ_FLAG_HIDDEN); lv_obj_remove_flag(ir_only[i], LV_OBJ_FLAG_HIDDEN); }
        else { lv_obj_remove_flag(resp_only[i], LV_OBJ_FLAG_HIDDEN); lv_obj_add_flag(ir_only[i], LV_OBJ_FLAG_HIDDEN); }
    }
    lv_obj_set_width(s_minfo, s_mir ? GW - 20 : GW - 240);   /* (the response's legend is at the top right) */
    lv_label_set_text(s_mctx[0], s_mir ? "Zoom" : "Smoothing");
    lv_label_set_text(s_mctx[1], s_mir ? "Scale" : "Harm.");
    for (int i = 0; i < MCURVES; i++) chip_style(i);
    if (s_view == 3) draw_meas();
}
static void info(const char *t)                 /* the line at the top of the measurement's graph */
{
    lv_label_set_text(s_minfo, t);
}
static void info_curve(int i)
{
    char b[200];
    const meas_result_t *m = s_m[i];
    if (s_mir) {                                /* the reverberation time, in octaves */
        int n = s_mmeta[i].name[0] ? snprintf(b, sizeof(b), "%s, reverberation time RT60 (s):", s_mmeta[i].name)
                                   : snprintf(b, sizeof(b), "Curve %d, reverberation time RT60 (s):", s_mno[i]);
        for (int k = 0; k < MEAS_RT_BANDS; k++) {
            const float f = MEAS_RT_FC[k];
            char fn[16];
            if (f >= 1000) snprintf(fn, sizeof(fn), "%gk", (double)f / 1000); else snprintf(fn, sizeof(fn), "%g", (double)f);
            if (m->rt[k] > 0) n += snprintf(b + n, sizeof(b) - (size_t)n, "%s %s%s %.2f", k ? "," : "", fn, k ? "" : " Hz", (double)m->rt[k]);
            else n += snprintf(b + n, sizeof(b) - (size_t)n, "%s %s%s --", k ? "," : "", fn, k ? "" : " Hz");
            if (n >= (int)sizeof(b)) break;
        }
        info(b);
        return;
    }
    char nm[64];
    if (s_mmeta[i].name[0]) snprintf(nm, sizeof(nm), "%d %s", s_mno[i], s_mmeta[i].name); else snprintf(nm, sizeof(nm), "Curve %d", s_mno[i]);
    int n = snprintf(b, sizeof(b), "%s: %s, %d dBFS, arrival %.1f ms, %.0f dB over the noise.", nm,
                     s_mout[i] == GEN_LEFT ? "left" : s_mout[i] == GEN_RIGHT ? "right" : "both", s_mlev[i], (double)m->delay_ms, (double)m->snr_db);
    if (s_gnone[i]) snprintf(b + n, sizeof(b) - (size_t)n, " No reflection found: windowed at 50 ms.");
    else if (s_gwin[i] < 500)
        snprintf(b + n, sizeof(b) - (size_t)n, " Window %.1f ms%s: the speaker alone above %.0f Hz (dotted below).", (double)s_gwin[i],
                 s_mw_v == 1 ? " (auto)" : s_mw_v == MW_CURSOR ? " (cursor)" : "", (double)s_glo[i]);
    info(b);
}
static void pick_newest_shown(void)
{
    s_msel = -1;
    for (int i = 0; i < MCURVES; i++) if (s_mused[i] && s_mvis[i] && (s_msel < 0 || s_mno[i] > s_mno[s_msel])) s_msel = i;
    if (s_msel >= 0) info_curve(s_msel);
}
static void mbtn_cb(lv_event_t *e)
{
    (void)e;
    if (s_g.on) { s_g.on = false; gen_apply(); }  /* (the generator fades out while the measurement listens first) */
    if (measure_start((float)MLEVELS[s_mlev_v], s_mout_v + 1)) info("Measuring: keep quiet for 4 seconds...");
}
static void mlev_cb(lv_event_t *e) { (void)e; s_mlev_v = (s_mlev_v + 1) % NMLEV; keep("mlev2", s_mlev_v); show_meas(); }
static void mout_cb(lv_event_t *e) { s_mout_v = (int)(intptr_t)lv_event_get_user_data(e); keep("mout", s_mout_v); show_meas(); }
static void msm_cb(lv_event_t *e)
{
    (void)e;
    s_msm_v = (s_msm_v + 1) % 6;
    keep("msm", s_msm_v);
    for (int i = 0; i < MCURVES; i++) if (s_mused[i]) meas_resmooth(i);   /* (the smoothing) */
    show_meas();
}
static void mdist_cb(lv_event_t *e) { (void)e; s_mdist = !s_mdist; keep("mdist", s_mdist); show_meas(); }
static void mshow_cb(lv_event_t *e)
{
    const bool ir = lv_event_get_user_data(e) != NULL;
    if (ir == s_mir) return;
    s_mir = ir;
    keep("mir", s_mir);
    s_mark = -1;
    if (s_msel >= 0 && s_mused[s_msel]) info_curve(s_msel);
    show_meas();
}
static void mzoom_cb(lv_event_t *e) { (void)e; s_mz_v = (s_mz_v + 1) % 4; keep("mzoom", s_mz_v); s_mark = -1; show_meas(); }
static void mscale_cb(lv_event_t *e) { (void)e; s_metc = !s_metc; keep("metc", s_metc); show_meas(); }
static void mwin_cb(lv_event_t *e)              /* the window: Room, Auto, 2, 5, 10 ms (every curve, again) */
{
    (void)e;
    s_mw_v = (s_mw_v + 1) % MW_N;
    keep("mwin2", s_mw_v);
    for (int i = 0; i < MCURVES; i++) if (s_mused[i]) { apply_window(i); meas_resmooth(i); }
    if (s_msel >= 0 && s_mused[s_msel] && !s_mir) info_curve(s_msel);
    show_meas();
}
static void open_curve(int i);
static void mchip_cb(lv_event_t *e)
{
    const int i = (int)(intptr_t)lv_event_get_user_data(e);
    if (!s_mused[i]) return;
    if (lv_event_get_code(e) == LV_EVENT_LONG_PRESSED) { open_curve(i); return; }   /* held: its details, Save, Remove */
    else if (!s_mvis[i]) { s_mvis[i] = true; s_msel = i; info_curve(i); }   /* hidden: shown, and chosen */
    else if (s_msel != i) { s_msel = i; info_curve(i); }                      /* shown: chosen */
    else { s_mvis[i] = false; pick_newest_shown(); }                           /* chosen: hidden */
    show_meas();
}
/* ------------------------------------------------------------ a curve's details, and saving it */
static lv_obj_t *s_cdlg, *s_ctitle, *s_cta[4], *s_cstat, *s_kb, *s_crm;
static int s_cur = -1;                          /* the curve the panel is for */
static bool s_rm_sure;

static void kb_show(lv_obj_t *ta)               /* the keyboard, for a text box (NULL: away) */
{
    lv_keyboard_set_textarea(s_kb, ta);
    if (ta) { lv_obj_move_foreground(s_kb); lv_obj_remove_flag(s_kb, LV_OBJ_FLAG_HIDDEN); }
    else lv_obj_add_flag(s_kb, LV_OBJ_FLAG_HIDDEN);
}
static void curve_fields_out(void)              /* the text boxes into the curve's details */
{
    if (s_cur < 0) return;
    meas_meta_t *m = &s_mmeta[s_cur];
    snprintf(m->name, sizeof(m->name), "%s", lv_textarea_get_text(s_cta[0]));
    snprintf(m->speaker, sizeof(m->speaker), "%s", lv_textarea_get_text(s_cta[1]));
    snprintf(m->mic, sizeof(m->mic), "%s", lv_textarea_get_text(s_cta[2]));
    snprintf(m->notes, sizeof(m->notes), "%s", lv_textarea_get_text(s_cta[3]));
    keep_str("spkr", m->speaker);               /* (the next measurement starts with these) */
    keep_str("micn", m->mic);
}
static void ta_cb(lv_event_t *e)
{
    lv_obj_t *ta = lv_event_get_target_obj(e);
    if (lv_event_get_code(e) == LV_EVENT_FOCUSED) kb_show(ta);
}
static void kb_cb(lv_event_t *e)                /* the keyboard's tick or close: done with that box */
{
    const lv_event_code_t c = lv_event_get_code(e);
    if (c == LV_EVENT_READY || c == LV_EVENT_CANCEL) { curve_fields_out(); kb_show(NULL); if (s_cur >= 0) info_curve(s_cur); }
}
static void open_curve(int i)
{
    s_cur = i;
    s_rm_sure = false;
    lv_label_set_text(lv_obj_get_child(s_crm, 0), "Remove");
    char t[96];
    snprintf(t, sizeof(t), "Curve %d: %s, %d dBFS", s_mno[i], s_mout[i] == GEN_LEFT ? "left" : s_mout[i] == GEN_RIGHT ? "right" : "both", s_mlev[i]);
    lv_label_set_text(s_ctitle, t);
    lv_textarea_set_text(s_cta[0], s_mmeta[i].name);
    lv_textarea_set_text(s_cta[1], s_mmeta[i].speaker);
    lv_textarea_set_text(s_cta[2], s_mmeta[i].mic);
    lv_textarea_set_text(s_cta[3], s_mmeta[i].notes);
    lv_label_set_text(s_cstat, "Name it, then Save: it goes on the SD card (as .lzm, .txt and _ir.wav).");
    lv_obj_remove_flag(s_cdlg, LV_OBJ_FLAG_HIDDEN);
}
static void cclose_cb(lv_event_t *e)
{
    (void)e;
    curve_fields_out();
    kb_show(NULL);
    lv_obj_add_flag(s_cdlg, LV_OBJ_FLAG_HIDDEN);
    if (s_cur >= 0 && s_mused[s_cur]) info_curve(s_cur);
    show_meas();
}
static void csave_cb(lv_event_t *e)
{
    (void)e;
    if (s_cur < 0) return;
    curve_fields_out();
    kb_show(NULL);
    meas_meta_t *m = &s_mmeta[s_cur];
    if (!m->name[0]) snprintf(m->name, sizeof(m->name), "Measurement %d", s_mno[s_cur]);
    lv_textarea_set_text(s_cta[0], m->name);
    m->level_db = s_mlev[s_cur];
    m->out = s_mout[s_cur];
    char fn[MFILE_TEXT], msg[160];
    mfile_safe_name(m->name, fn, sizeof(fn));
    if (!fn[0]) snprintf(fn, sizeof(fn), "Measurement %d", s_mno[s_cur]);
    if (!sd_mount(msg, sizeof(msg))) { lv_label_set_text(s_cstat, msg); return; }
    char path[300];
    snprintf(path, sizeof(path), "%s/%s.lzm", SD_DIR, fn);
    FILE *old = fopen(path, "rb");
    const bool existed = old != NULL;
    if (old) fclose(old);
    bool ok = mfile_save(path, m, s_m[s_cur]);
    snprintf(path, sizeof(path), "%s/%s.txt", SD_DIR, fn);
    ok = ok && mfile_export_txt(path, m, s_m[s_cur]);
    snprintf(path, sizeof(path), "%s/%s_ir.wav", SD_DIR, fn);
    ok = ok && mfile_export_wav(path, s_m[s_cur]);
    sd_unmount();
    if (ok) snprintf(msg, sizeof(msg), "Saved as \"%s\" in liza on the card%s.", fn, existed ? " (replacing the one of that name)" : "");
    else snprintf(msg, sizeof(msg), "Couldn't save it: is the card full, or locked?");
    lv_label_set_text(s_cstat, msg);
    info_curve(s_cur);
}
static void crm_cb(lv_event_t *e)               /* Remove (from the screen; a file saved stays): tap twice */
{
    (void)e;
    if (s_cur < 0) return;
    if (!s_rm_sure) { s_rm_sure = true; lv_label_set_text(lv_obj_get_child(s_crm, 0), "Sure?"); return; }
    s_mused[s_cur] = false;
    if (s_msel == s_cur) pick_newest_shown();
    if (s_msel < 0) info("Curve removed.");
    s_cur = -1;
    kb_show(NULL);
    lv_obj_add_flag(s_cdlg, LV_OBJ_FLAG_HIDDEN);
    show_meas();
}
static lv_obj_t *dialog_panel(lv_obj_t *scr, lv_obj_t **dlg, int x, int y, int w, int h)
{
    *dlg = kit_box(scr, 0, 0, 1024, 600, C_BG);
    lv_obj_set_style_bg_opa(*dlg, LV_OPA_70, 0);
    lv_obj_add_flag(*dlg, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *p = kit_box(*dlg, x, y, w, h, C_PANEL);
    lv_obj_set_style_radius(p, 12, 0);
    lv_obj_set_style_border_width(p, 1, 0);
    lv_obj_set_style_border_color(p, lv_color_hex(C_LINE), 0);
    lv_obj_add_flag(*dlg, LV_OBJ_FLAG_HIDDEN);
    return p;
}
static void make_curve_dialog(lv_obj_t *scr)
{
    lv_obj_t *p = dialog_panel(scr, &s_cdlg, 112, 24, 800, 310);
    s_ctitle = kit_text(p, 24, 16, &lv_font_montserrat_22, C_TEXT, "");
    static const char *const fl[4] = { "Name", "Speaker", "Microphone", "Notes" };
    static const int mx[4] = { MFILE_TEXT - 1, MFILE_TEXT - 1, MFILE_TEXT - 1, 95 };
    for (int i = 0; i < 4; i++) {
        kit_text(p, 24, 70 + i * 52, &lv_font_montserrat_16, C_DIM, fl[i]);
        lv_obj_t *ta = lv_textarea_create(p);
        lv_obj_set_pos(ta, 140, 58 + i * 52);
        lv_obj_set_size(ta, 500, 44);
        lv_textarea_set_one_line(ta, true);
        lv_textarea_set_max_length(ta, (uint32_t)mx[i]);
        lv_obj_set_style_text_font(ta, &lv_font_montserrat_16, 0);
        lv_obj_set_style_bg_color(ta, lv_color_hex(C_BG), 0);
        lv_obj_set_style_text_color(ta, lv_color_hex(C_TEXT), 0);
        lv_obj_set_style_border_color(ta, lv_color_hex(C_LINE), 0);
        lv_obj_add_event_cb(ta, ta_cb, LV_EVENT_FOCUSED, NULL);
        s_cta[i] = ta;
    }
    lv_textarea_set_placeholder_text(s_cta[0], "e.g. Living room, left");
    lv_textarea_set_placeholder_text(s_cta[1], "e.g. KEF LS50");
    lv_textarea_set_placeholder_text(s_cta[3], "e.g. 1 m, tweeter height");
    kit_button(p, 660, 58, 116, 46, "Save", csave_cb, NULL);
    s_crm = kit_button(p, 660, 110, 116, 46, "Remove", crm_cb, NULL);
    kit_button(p, 660, 214, 116, 46, "Close", cclose_cb, NULL);
    s_cstat = kit_text(p, 24, 274, &lv_font_montserrat_12, C_DIM, "");
    lv_obj_set_width(s_cstat, 752);
    s_kb = lv_keyboard_create(s_cdlg);
    lv_obj_set_size(s_kb, 1024, 256);
    lv_obj_align(s_kb, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_add_event_cb(s_kb, kb_cb, LV_EVENT_ALL, NULL);
    lv_obj_add_flag(s_kb, LV_OBJ_FLAG_HIDDEN);
}

/* ------------------------------------------------------------ the measurements saved on the card */
#define FMAX 64
static lv_obj_t *s_fdlg, *s_flist, *s_fstat, *s_fdel;
static char (*s_fnames)[MFILE_TEXT];            /* (PSRAM) */
static int s_fn, s_fsel = -1;
static bool s_fdel_sure;

static void frow_cb(lv_event_t *e)
{
    s_fsel = (int)(intptr_t)lv_event_get_user_data(e);
    s_fdel_sure = false;
    lv_label_set_text(lv_obj_get_child(s_fdel, 0), "Delete");
    for (uint32_t k = 0; k < lv_obj_get_child_count(s_flist); k++) {
        lv_obj_t *b = lv_obj_get_child(s_flist, (int32_t)k);
        lit(b, (int)(intptr_t)lv_obj_get_user_data(b) == s_fsel);
    }
}
static void files_refresh(void)                 /* the list from the card: each name, with its speaker */
{
    lv_obj_clean(s_flist);
    s_fsel = -1;
    char msg[96];
    if (!s_fnames) s_fnames = BIG_ALLOC(sizeof(*s_fnames) * FMAX);
    if (!s_fnames) return;
    if (!sd_mount(msg, sizeof(msg))) { s_fn = 0; lv_label_set_text(s_fstat, msg); return; }
    s_fn = mfile_list(SD_DIR, s_fnames, FMAX);
    for (int i = 0; i < s_fn; i++) {
        char path[300], t[260];
        meas_meta_t m;
        snprintf(path, sizeof(path), "%s/%s.lzm", SD_DIR, s_fnames[i]);
        if (mfile_load(path, &m, NULL))
            snprintf(t, sizeof(t), "%s%s%s%s%s", m.name, m.speaker[0] ? "   -   " : "", m.speaker, m.notes[0] ? "   -   " : "", m.notes);
        else snprintf(t, sizeof(t), "%s   (can't be read)", s_fnames[i]);
        lv_obj_t *b = kit_button(s_flist, 0, i * 52, 600, 46, t, frow_cb, (void *)(intptr_t)i);
        lv_obj_set_user_data(b, (void *)(intptr_t)i);
        lv_obj_t *l = lv_obj_get_child(b, 0);
        lv_label_set_long_mode(l, LV_LABEL_LONG_DOT);
        lv_obj_set_width(l, 576);
        lv_obj_align(l, LV_ALIGN_LEFT_MID, 12, 0);
    }
    sd_unmount();
    if (s_fn) snprintf(msg, sizeof(msg), "%d saved on the card. Choose one, then Load.", s_fn);
    else snprintf(msg, sizeof(msg), "None saved yet: hold a curve's button, then Save.");
    lv_label_set_text(s_fstat, msg);
}
static void files_cb(lv_event_t *e)
{
    (void)e;
    s_fdel_sure = false;
    lv_label_set_text(lv_obj_get_child(s_fdel, 0), "Delete");
    lv_obj_remove_flag(s_fdlg, LV_OBJ_FLAG_HIDDEN);
    files_refresh();
}
static void fclose_cb(lv_event_t *e) { (void)e; lv_obj_add_flag(s_fdlg, LV_OBJ_FLAG_HIDDEN); }
static void fload_cb(lv_event_t *e)             /* into a free place, or the oldest curve's */
{
    (void)e;
    if (s_fsel < 0 || s_fsel >= s_fn) { lv_label_set_text(s_fstat, "Choose one first."); return; }
    int slot = -1;
    for (int i = 0; i < MCURVES && slot < 0; i++) if (!s_mused[i]) slot = i;
    if (slot < 0) { slot = 0; for (int i = 1; i < MCURVES; i++) if (s_mno[i] < s_mno[slot]) slot = i; }
    if (!s_m[slot]) { s_m[slot] = BIG_ALLOC(sizeof(meas_result_t)); s_msm[slot] = BIG_ALLOC(sizeof(meas_result_t)); }
    if (!s_m[slot] || !s_msm[slot]) return;
    char msg[96], path[300];
    if (!sd_mount(msg, sizeof(msg))) { lv_label_set_text(s_fstat, msg); return; }
    snprintf(path, sizeof(path), "%s/%s.lzm", SD_DIR, s_fnames[s_fsel]);
    meas_meta_t m;
    const bool ok = mfile_load(path, &m, s_m[slot]);
    sd_unmount();
    if (!ok) { s_mused[slot] = false; lv_label_set_text(s_fstat, "That one can't be read."); return; }
    *s_msm[slot] = *s_m[slot];
    s_mmeta[slot] = m;
    s_mused[slot] = s_mvis[slot] = true;
    s_mno[slot] = ++s_mcount;
    s_mout[slot] = m.out >= GEN_LEFT && m.out <= GEN_BOTH ? m.out : GEN_BOTH;
    s_mlev[slot] = m.level_db;
    s_msel = slot;
    s_mark = -1;
    apply_window(slot);
    meas_resmooth(slot);
    info_curve(slot);
    lv_obj_add_flag(s_fdlg, LV_OBJ_FLAG_HIDDEN);
    show_meas();
}
static void fdel_cb(lv_event_t *e)              /* Delete from the card: tap twice */
{
    (void)e;
    if (s_fsel < 0 || s_fsel >= s_fn) { lv_label_set_text(s_fstat, "Choose one first."); return; }
    if (!s_fdel_sure) {
        s_fdel_sure = true;
        lv_label_set_text(lv_obj_get_child(s_fdel, 0), "Sure?");
        char t[120];
        snprintf(t, sizeof(t), "Delete \"%s\" from the card? Tap Sure? to delete it.", s_fnames[s_fsel]);
        lv_label_set_text(s_fstat, t);
        return;
    }
    char msg[96];
    if (sd_mount(msg, sizeof(msg))) { mfile_remove(SD_DIR, s_fnames[s_fsel]); sd_unmount(); }
    s_fdel_sure = false;
    lv_label_set_text(lv_obj_get_child(s_fdel, 0), "Delete");
    files_refresh();
}
static void make_files_dialog(lv_obj_t *scr)
{
    lv_obj_t *p = dialog_panel(scr, &s_fdlg, 112, 40, 800, 520);
    kit_text(p, 24, 16, &lv_font_montserrat_22, C_TEXT, "Saved measurements");
    s_flist = kit_box(p, 24, 60, 620, 400, C_PANEL);
    lv_obj_add_flag(s_flist, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scroll_dir(s_flist, LV_DIR_VER);
    kit_button(p, 660, 60, 116, 46, "Load", fload_cb, NULL);
    s_fdel = kit_button(p, 660, 114, 116, 46, "Delete", fdel_cb, NULL);
    kit_button(p, 660, 414, 116, 46, "Close", fclose_cb, NULL);
    s_fstat = kit_text(p, 24, 478, &lv_font_montserrat_12, C_DIM, "");
    lv_obj_set_width(s_fstat, 752);
}

static void measure_tick(void)                  /* the measurement's progress and its result */
{
    int pct;
    char msg[96];
    const int st = measure_status(&pct, msg, sizeof(msg));
    static int last_st = -1, last_pct = -1;
    if (st != last_st || pct != last_pct) {
        char b[32];
        if (st == MEASURE_RECORDING) snprintf(b, sizeof(b), "Sweep %d%%", pct);
        else if (st == MEASURE_ANALYSING) snprintf(b, sizeof(b), "Working %d%%", pct);
        else snprintf(b, sizeof(b), "Measure");
        lv_label_set_text(lv_obj_get_child(s_mbtn, 0), b);
        lit(s_mbtn, st == MEASURE_RECORDING || st == MEASURE_ANALYSING);
        if (st == MEASURE_FAILED && st != last_st) info(msg);
        last_st = st; last_pct = pct;
    }
    if (st != MEASURE_DONE) return;
    int slot = -1;                              /* a free one, or the oldest */
    for (int i = 0; i < MCURVES && slot < 0; i++) if (!s_mused[i]) slot = i;
    if (slot < 0) { slot = 0; for (int i = 1; i < MCURVES; i++) if (s_mno[i] < s_mno[slot]) slot = i; }
    if (!s_m[slot]) { s_m[slot] = BIG_ALLOC(sizeof(meas_result_t)); s_msm[slot] = BIG_ALLOC(sizeof(meas_result_t)); }
    if (!s_m[slot] || !s_msm[slot] || !measure_result(s_m[slot])) return;   /* (nothing new) */
    *s_msm[slot] = *s_m[slot];
    s_mused[slot] = s_mvis[slot] = true;
    s_mno[slot] = ++s_mcount;
    s_mout[slot] = s_mout_v + 1;
    s_mlev[slot] = MLEVELS[s_mlev_v];
    {                                           /* its details: the speaker and microphone last used */
        meas_meta_t *mm = &s_mmeta[slot];
        memset(mm, 0, sizeof(*mm));
        mic_info_t mi;
        mic_info(&mi);
        kept_str("spkr", mm->speaker, sizeof(mm->speaker), "");
        kept_str("micn", mm->mic, sizeof(mm->mic), mi.name[0] ? mi.name : "");
        mm->level_db = s_mlev[slot];
        mm->out = s_mout[slot];
    }
    s_msel = slot;
    s_mark = -1;
    apply_window(slot);
    meas_resmooth(slot);
    info_curve(slot);
    if (msg[0]) { char w[200]; snprintf(w, sizeof(w), "%s  %s", lv_label_get_text(s_minfo), msg); info(w); }
    show_meas();
}

/* ------------------------------------------------------------ the start page */
static lv_obj_t *s_home, *s_dev, *s_prod_scr;
static void go_dev_cb(lv_event_t *e) { (void)e; keep("mode", 0); lv_screen_load(s_dev); }
static void go_prod_cb(lv_event_t *e) { (void)e; keep("mode", 1); prod_show(); }
static void go_settings_cb(lv_event_t *e) { (void)e; settings_show(); }
static void home_cb(lv_event_t *e) { (void)e; ui_home(); }
void ui_home(void) { lv_screen_load(s_home); }
static void go_vis_cb(lv_event_t *e) { (void)e; vis_show(); }
static lv_obj_t *big_choice(lv_obj_t *scr, int y, const char *title, const char *what, lv_event_cb_t cb)
{
    lv_obj_t *b = kit_button(scr, 162, y, 700, 116, "", cb, NULL);
    lv_obj_t *l = lv_obj_get_child(b, 0);
    lv_label_set_text(l, title);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_28, 0);
    lv_obj_align(l, LV_ALIGN_TOP_LEFT, 24, 16);
    lv_obj_t *d = lv_label_create(b);
    lv_label_set_text(d, what);
    lv_obj_set_style_text_font(d, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(d, lv_color_hex(C_DIM), 0);
    lv_obj_set_width(d, 640);
    lv_obj_align(d, LV_ALIGN_TOP_LEFT, 24, 56);
    return b;
}
static void make_home(void)
{
    s_home = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_home, lv_color_hex(C_BG), 0);
    lv_obj_remove_flag(s_home, LV_OBJ_FLAG_SCROLLABLE);
    kit_text(s_home, 162, 40, &lv_font_montserrat_28, C_ACCENT, "LIZA");
    kit_text(s_home, 162, 80, &lv_font_montserrat_16, C_DIM, "Audio analyser and speaker test");
    big_choice(s_home, 124, "Development testing",
               "The analyser, the signal generator, and measurements: response, distortion, impulse response "
               "and reverberation, saved to the card.", go_dev_cb);
    big_choice(s_home, 252, "Production testing",
               "Make a reference from your standards (known-good units), then test units against it: "
               "sensitivity and response, PASS or FAIL, logged to the card.", go_prod_cb);
    big_choice(s_home, 380, "Visualiser",
               "The sound as bars across the whole screen, quick to follow the music. No figures: "
               "tap LIZA to come back.", go_vis_cb);
    kit_button(s_home, 702, 40, 160, 56, "Settings", go_settings_cb, NULL);
    kit_text(s_home, 162, 520, &lv_font_montserrat_12, C_DIM, "Tap LIZA at the top left of any page to come back here.");
}

/* the splash: LIZA, the strapline and a spectrum's bars, faded in; then the start page (or at a tap) */
extern const lv_image_dsc_t liza_logo;
static lv_obj_t *s_splash;
static void splash_end(void)
{
    if (!s_splash) return;
    s_splash = NULL;                                    /* (once: the timer or a tap) */
    lv_screen_load_anim(s_home, LV_SCR_LOAD_ANIM_FADE_IN, 400, 0, true);   /* (the splash freed after) */
}
static void splash_timer_cb(lv_timer_t *t) { (void)t; splash_end(); }
static void splash_tap_cb(lv_event_t *e) { (void)e; splash_end(); }
static void fade_cb(void *o, int32_t v) { lv_obj_set_style_opa(o, (lv_opa_t)v, 0); }
static void show_splash(void)
{
    s_splash = lv_obj_create(NULL);
    lv_obj_t *sc = s_splash;
    lv_obj_set_style_bg_color(sc, lv_color_hex(C_BG), 0);
    lv_obj_remove_flag(sc, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(sc, splash_tap_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *c = lv_obj_create(sc);                    /* (everything in one box, faded in together) */
    lv_obj_remove_style_all(c);
    lv_obj_set_size(c, 1024, 600);
    lv_obj_remove_flag(c, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *logo = lv_image_create(c);
    lv_image_set_src(logo, &liza_logo);
    lv_obj_set_style_image_recolor(logo, lv_color_hex(C_ACCENT), 0);
    lv_obj_set_style_image_recolor_opa(logo, LV_OPA_COVER, 0);
    lv_obj_align(logo, LV_ALIGN_TOP_MID, 0, 120);
    lv_obj_t *t = kit_text(c, 0, 262, &lv_font_montserrat_28, C_TEXT, "Audio analysis at your fingertips");
    lv_obj_set_width(t, 1024);
    lv_obj_set_style_text_align(t, LV_TEXT_ALIGN_CENTER, 0);
    /* a spectrum's 31 bars, as on the analyser: a gentle pink-noise slope with a little life in it */
    static const int8_t hgt[31] = { 34, 46, 58, 66, 62, 70, 78, 72, 80, 86, 78, 70, 76, 84, 74, 66, 72, 80, 70,
                                    62, 68, 74, 64, 56, 60, 52, 44, 48, 38, 30, 22 };
    const int bw = 18, gap = 6, x0 = (1024 - (31 * (bw + gap) - gap)) / 2, base = 470;
    for (int i = 0; i < 31; i++) {
        lv_obj_t *b = kit_box(c, x0 + i * (bw + gap), base - hgt[i], bw, hgt[i], C_ACCENT);
        lv_obj_set_style_radius(b, 3, 0);
        lv_obj_set_style_bg_opa(b, (lv_opa_t)(90 + hgt[i]), 0);
        lv_obj_remove_flag(b, LV_OBJ_FLAG_CLICKABLE);
    }
    lv_obj_t *u = kit_text(c, 0, 540, &lv_font_montserrat_12, C_DIM, "Tap to start");
    lv_obj_set_width(u, 1024);
    lv_obj_set_style_text_align(u, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_opa(c, LV_OPA_TRANSP, 0);
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, c);
    lv_anim_set_values(&a, LV_OPA_TRANSP, LV_OPA_COVER);
    lv_anim_set_duration(&a, 600);
    lv_anim_set_exec_cb(&a, fade_cb);
    lv_anim_start(&a);
    lv_screen_load(sc);
    lv_timer_t *tm = lv_timer_create(splash_timer_cb, 3000, NULL);
    lv_timer_set_repeat_count(tm, 1);
}

static void tick_cb(lv_timer_t *t)
{
    (void)t;
    if (lv_screen_active() == s_prod_scr && s_prod_scr) { prod_tick(); return; }
    if (lv_screen_active() != s_dev) return;    /* (the start page: nothing to do) */
    mic_info_t mi;
    mic_info(&mi);
    char b[96];
    if (mi.connected) snprintf(b, sizeof(b), "%s, %d kHz %d-bit", mi.name[0] ? mi.name : "USB", mi.rate / 1000, mi.bits);
    else snprintf(b, sizeof(b), "No microphone: plug one into USB-A");
    if (strcmp(b, lv_label_get_text(s_mic))) lv_label_set_text(s_mic, b);
    if (!lv_obj_has_flag(s_dlg, LV_OBJ_FLAG_HIDDEN)) show_load();
    if (s_resp_v == RTA_AVG) resp_label();      /* (the average's time) */
    static int last_rate;
    if (g_rta_rate != last_rate) { last_rate = g_rta_rate; show_analysis(); draw_scale(); }   /* (the per-second figures) */
    measure_tick();
    if (s_frozen && s_view != 3) return;
    rta_view_t v;
    rta_view(&v);
    const bool live = mi.connected && g_rta_rate == mi.rate;
    if (live && v.seq == s_seen) return;
    s_seen = v.seq;
    if (s_view == 3) { /* (drawn when something changes) */ }
    else if (s_view == 1) { if (live) draw_spec(); }
    else if (s_view == 2) { s_have_line = live && s_ll; if (s_have_line) { rta_line(s_lr, s_lrp); line_smooth(); } draw_line(); }
    else if (s_bres_v > 0) { s_bn = live ? rta_fine(s_bfc, s_blv, s_bpk) : 0; draw_graph(s_bn ? s_blv : NULL, s_bn ? s_bpk : NULL); }
    else { s_bn = 0; draw_graph(live ? v.level : NULL, live ? v.peak : NULL); }
    static const char *const wn[3] = { "", "  (A)", "  (C)" };
    if (live) snprintf(b, sizeof(b), "%.1f dBFS%s", (double)v.total, wn[s_wt_v]);
    else snprintf(b, sizeof(b), "-- dBFS");
    lv_label_set_text(s_total, b);
}

void ui_start(void)
{
    s_resp_v = kept("resp2", -1);
    if (s_resp_v < 0) s_resp_v = kept("resp", 0) == 1 ? RTA_SLOW : RTA_FAST;   /* (from before: 0 Fast, 1 Slow) */
    s_wt_v = kept("weight", RTA_FLAT);
    s_range_v = kept("range", 1);
    s_bres_v = kept("bres", 0);
    s_lsm_v = kept("lsm", 0);
    s_peaks_on = kept("peaks", 1) != 0;
    s_n_v = kept("fftn", RTA_N_DEF);
    s_hop_v = kept("hop", RTA_HOP_DEF);
    if (!rta_size_ok(s_n_v, s_hop_v)) { s_n_v = RTA_N_DEF; s_hop_v = RTA_HOP_DEF; }
    rta_size(s_n_v, s_hop_v);
    s_view = kept("view", 0);
    if (s_view < 0 || s_view > 3) s_view = 0;
    s_mlev_v = kept("mlev2", -1);
    if (s_mlev_v < 0) s_mlev_v = kept("mlev", 1) + 2;   /* (from before -50 and -40 came: -30, -20, -12) */
    s_mout_v = kept("mout", 2);
    s_msm_v = kept("msm", 4);
    s_mdist = kept("mdist", 1) != 0;
    s_mir = kept("mir", 0) != 0;
    s_metc = kept("metc", 1) != 0;
    s_mz_v = kept("mzoom", 1);
    s_mw_v = kept("mwin2", -1);
    if (s_mw_v < 0) { s_mw_v = kept("mwin", 0); if (s_mw_v >= MW_CURSOR) s_mw_v++; }   /* (before Cursor came) */
    if (s_mw_v < 0 || s_mw_v >= MW_N) s_mw_v = 0;
    s_mcut = (float)kept("mcut", 500) / 100;
    if (s_mcut < 0.3f || s_mcut > 500) s_mcut = 5;
    if (s_mz_v < 0 || s_mz_v > 3) s_mz_v = 1;
    if (s_mlev_v < 0 || s_mlev_v >= NMLEV) s_mlev_v = 3;
    if (s_mout_v < 0 || s_mout_v > 2) s_mout_v = 2;
    if (s_msm_v < 0 || s_msm_v > 5) s_msm_v = 4;
    if (s_resp_v < 0 || s_resp_v >= RTA_RESPONSES) s_resp_v = RTA_FAST;
    if (s_wt_v < 0 || s_wt_v > 2) s_wt_v = RTA_FLAT;
    if (s_range_v < 0 || s_range_v > 2) s_range_v = 1;
    if (s_bres_v < 0 || s_bres_v > 2) s_bres_v = 0;
    if (s_lsm_v < 0 || s_lsm_v > 3) s_lsm_v = 0;

    s_dev = lv_obj_create(NULL);
    lv_obj_t *scr = s_dev;
    lv_obj_set_style_bg_color(scr, lv_color_hex(C_BG), 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    {
        lv_obj_t *lz = kit_text(scr, 16, 16, &lv_font_montserrat_28, C_ACCENT, "LIZA");   /* (tap: the start page) */
        lv_obj_add_flag(lz, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_ext_click_area(lz, 12);
        lv_obj_add_event_cb(lz, home_cb, LV_EVENT_CLICKED, NULL);
    }
    s_mic = kit_text(scr, 120, 26, &lv_font_montserrat_16, C_DIM, "");
    lv_obj_set_width(s_mic, 400 - 120 - 6);
    lv_label_set_long_mode(s_mic, LV_LABEL_LONG_DOT);
    lv_obj_set_height(s_mic, 20);                       /* (one line) */
    s_total = kit_text(scr, 800, 18, &lv_font_montserrat_28, C_TEXT, "");
    lv_obj_set_width(s_total, 1008 - 800);
    lv_obj_set_style_text_align(s_total, LV_TEXT_ALIGN_RIGHT, 0);
    static const char *const tn[4] = { "Bars", "Line", "Spectrogram", "Measure" };
    static const int tx[4] = { 404, 484, 558, 690 }, tw[4] = { 76, 70, 128, 100 }, tv[4] = { 0, 2, 1, 3 };
    for (int i = 0; i < 4; i++) {
        s_tab[i] = kit_button(scr, tx[i], 14, tw[i], 46, tn[i], view_cb, (void *)(intptr_t)tv[i]);
        lv_obj_set_user_data(s_tab[i], (void *)(intptr_t)tv[i]);
    }
    s_ll = BIG_ALLOC(sizeof(float) * RTA_LINE_PTS * 4);  /* the line's levels and peaks, shown and as they came (15 KB) */
    s_lp = s_ll ? s_ll + RTA_LINE_PTS : NULL;
    s_lr = s_ll ? s_lp + RTA_LINE_PTS : NULL;
    s_lrp = s_ll ? s_lr + RTA_LINE_PTS : NULL;

    s_px = BIG_ALLOC(sizeof(uint16_t) * GW * GH);       /* the graph (737 KB) */
    s_graph = lv_canvas_create(scr);
    lv_obj_set_pos(s_graph, GX, GY);
    if (s_px) lv_canvas_set_buffer(s_graph, s_px, GW, GH, LV_COLOR_FORMAT_RGB565);
    lv_obj_add_flag(s_graph, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_graph, graph_cb, LV_EVENT_ALL, NULL);
    for (int i = 0; i < 13; i++) {
        s_db[i] = kit_text(scr, 12, GY, &lv_font_montserrat_12, C_DIM, "");
        lv_obj_set_width(s_db[i], GX - 20);
        lv_obj_set_style_text_align(s_db[i], LV_TEXT_ALIGN_RIGHT, 0);
    }
    const float slot = (float)GW / RTA_BANDS;
    int nl = 0;
    for (int i = 0; i < RTA_BANDS; i++) {
        if (nl < 12 && (i == 0 || (i - 2) % 3 == 0)) {   /* 20, 31.5, 63, 125 ... 16k */
            char b[16];
            const float f = RTA_FC[i];
            if (f >= 1000) snprintf(b, sizeof(b), "%gk", (double)f / 1000);
            else snprintf(b, sizeof(b), "%g", (double)f);
            lv_obj_t *l = kit_text(scr, GX + (int)(i * slot) - 10, GY + GH + 6, &lv_font_montserrat_12, C_DIM, b);
            lv_obj_set_width(l, (int)slot + 20);
            lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
            s_band_lbl[nl++] = l;
        }
    }
    s_hz = kit_text(scr, GX + GW - 30, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "Hz");
    {                                                   /* the line's frequencies along the bottom */
        static const float fl[10] = { 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000 };
        for (int i = 0; i < 10; i++) {
            char b[16];
            if (fl[i] >= 1000) snprintf(b, sizeof(b), "%gk", (double)fl[i] / 1000); else snprintf(b, sizeof(b), "%g", (double)fl[i]);
            lv_obj_t *l = kit_text(scr, GX + line_x(fl[i]) - 30, GY + GH + 6, &lv_font_montserrat_12, C_DIM, b);
            lv_obj_set_width(l, 60);
            lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
            s_line_lbl[i] = l;
        }
        lv_obj_set_x(s_line_lbl[0], GX - 2);           /* (the ends kept inside the graph's width) */
        lv_obj_set_style_text_align(s_line_lbl[0], LV_TEXT_ALIGN_LEFT, 0);
        lv_obj_set_x(s_line_lbl[9], GX + GW - 60);
        lv_obj_set_style_text_align(s_line_lbl[9], LV_TEXT_ALIGN_RIGHT, 0);
        s_read = kit_text(scr, GX + 10, GY + 10, &lv_font_montserrat_22, C_TEXT, "");
        lv_obj_set_style_bg_color(s_read, lv_color_hex(C_BG), 0);
        lv_obj_set_style_bg_opa(s_read, LV_OPA_80, 0);
        lv_obj_set_style_pad_hor(s_read, 10, 0);
        lv_obj_set_style_pad_ver(s_read, 6, 0);
        lv_obj_set_style_radius(s_read, 6, 0);
        lv_obj_remove_flag(s_read, LV_OBJ_FLAG_CLICKABLE);
        s_hint = kit_text(scr, GX + GW - 310, GY + GH - 22, &lv_font_montserrat_12, C_DIM, "Tap the graph for a readout");
        lv_obj_set_width(s_hint, 300);
        lv_obj_set_style_text_align(s_hint, LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_remove_flag(s_hint, LV_OBJ_FLAG_CLICKABLE);
        s_minfo = kit_text(scr, GX + 10, GY + 10, &lv_font_montserrat_16, C_TEXT,
                           "Measure plays a sweep (2.7 s) and listens. Put the microphone where you sit, or a metre in front of the speaker.");
        lv_obj_set_width(s_minfo, GW - 240);
        lv_obj_set_style_bg_color(s_minfo, lv_color_hex(C_BG), 0);
        lv_obj_set_style_bg_opa(s_minfo, LV_OPA_80, 0);
        lv_obj_set_style_pad_all(s_minfo, 6, 0);
        lv_obj_set_style_radius(s_minfo, 6, 0);
        lv_obj_remove_flag(s_minfo, LV_OBJ_FLAG_CLICKABLE);
        s_lh2 = kit_text(scr, GX + GW - 190, GY + 30, &lv_font_montserrat_16, C_H2, "H2");
        s_lh3 = kit_text(scr, GX + GW - 150, GY + 30, &lv_font_montserrat_16, C_H3, "H3");
        s_lnz = kit_text(scr, GX + GW - 110, GY + 30, &lv_font_montserrat_16, C_NOISE, "noise");
    }
    {                                                   /* the spectrogram's time along the bottom (set in draw_scale), and its colour key */
        s_time[0] = kit_text(scr, GX, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "");
        s_time[1] = kit_text(scr, GX + GW / 2 - 14, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "");
        s_time[2] = kit_text(scr, GX + GW - 28, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "now");
        for (int i = 0; i < 5; i++) {
            s_tl[i] = kit_text(scr, GX, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "");
            lv_obj_set_width(s_tl[i], 60);
            lv_obj_set_style_text_align(s_tl[i], LV_TEXT_ALIGN_CENTER, 0);
            lv_obj_add_flag(s_tl[i], LV_OBJ_FLAG_HIDDEN);
        }
        s_key_lo = kit_text(scr, 630, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "");
        for (int k = 0; k < 12; k++) s_key[k] = kit_box(scr, 668 + k * 14, GY + GH + 8, 14, 12, C_BG);
        s_key_hi = kit_text(scr, 668 + 12 * 14 + 6, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "0 dB");
    }

    /* the controls, each group's name above it: the analyser's, and the measurement's (one or the other) */
    const int h = 46, y = 18, ly = 0;
    s_row_rta = kit_box(scr, 0, 522, 1024, 78, C_BG);
    lv_obj_set_style_bg_opa(s_row_rta, LV_OPA_TRANSP, 0);
    s_row_meas = kit_box(scr, 0, 522, 1024, 78, C_BG);
    lv_obj_set_style_bg_opa(s_row_meas, LV_OPA_TRANSP, 0);
    {
        lv_obj_t *m = s_row_meas;
        kit_text(m, 16, ly, &lv_font_montserrat_12, C_DIM, "Sweep");
        s_mbtn = kit_button(m, 16, y, 104, h, "Measure", mbtn_cb, NULL);
        s_mfiles = kit_button(m, 124, y, 60, h, "Files", files_cb, NULL);
        kit_text(m, 196, ly, &lv_font_montserrat_12, C_DIM, "Level");
        s_mlvb = kit_button(m, 196, y, 64, h, "", mlev_cb, NULL);
        kit_text(m, 272, ly, &lv_font_montserrat_12, C_DIM, "Output");
        static const char *const on[3] = { "L", "R", "Both" };
        static const int ox[3] = { 272, 314, 356 }, ow[3] = { 38, 38, 52 };
        for (int i = 0; i < 3; i++) s_mob[i] = kit_button(m, ox[i], y, ow[i], h, on[i], mout_cb, (void *)(intptr_t)i);
        kit_text(m, 422, ly, &lv_font_montserrat_12, C_DIM, "Show");
        s_mshow[0] = kit_button(m, 422, y, 60, h, "Resp.", mshow_cb, NULL);
        s_mshow[1] = kit_button(m, 486, y, 44, h, "IR", mshow_cb, (void *)1);
        kit_text(m, 544, ly, &lv_font_montserrat_12, C_DIM, "Window");
        s_mwb = kit_button(m, 544, y, 76, h, "", mwin_cb, NULL);
        s_mctx[0] = kit_text(m, 634, ly, &lv_font_montserrat_12, C_DIM, "Smoothing");
        s_msmb = kit_button(m, 634, y, 76, h, "", msm_cb, NULL);
        s_mzb = kit_button(m, 634, y, 76, h, "", mzoom_cb, NULL);
        s_mctx[1] = kit_text(m, 716, ly, &lv_font_montserrat_12, C_DIM, "Harm.");
        s_mdb = kit_button(m, 716, y, 62, h, "H2 H3", mdist_cb, NULL);
        s_mscb = kit_button(m, 716, y, 62, h, "", mscale_cb, NULL);
        kit_text(m, 792, ly, &lv_font_montserrat_12, C_DIM, "Curves (hold: details, save)");
        for (int i = 0; i < MCURVES; i++) {
            s_mcb[i] = kit_button(m, 792 + i * 54, y, 50, h, "-", NULL, NULL);
            lv_obj_add_event_cb(s_mcb[i], mchip_cb, LV_EVENT_SHORT_CLICKED, (void *)(intptr_t)i);
            lv_obj_add_event_cb(s_mcb[i], mchip_cb, LV_EVENT_LONG_PRESSED, (void *)(intptr_t)i);
        }
    }
    lv_obj_t *scr_main = scr;
    scr = s_row_rta;                                    /* (the analyser's controls go in their row) */
    kit_text(scr, 16, ly, &lv_font_montserrat_12, C_DIM, "Response");
    s_resp = kit_button(scr, 16, y, 132, h, "Fast", respb_cb, NULL);
    kit_text(scr, 164, ly, &lv_font_montserrat_12, C_DIM, "Weighting");
    static const char *const wn[3] = { "Flat", "A", "C" };
    static const int wx[3] = { 164, 226, 276 }, ww[3] = { 58, 46, 46 };
    for (int i = 0; i < 3; i++) s_wt[i] = kit_button(scr, wx[i], y, ww[i], h, wn[i], wt_cb, (void *)(intptr_t)i);
    kit_text(scr, 338, ly, &lv_font_montserrat_12, C_DIM, "Hold");
    s_peaks = kit_button(scr, 338, y, 76, h, "Peaks", peaks_cb, NULL);
    s_clear = kit_button(scr, 418, y, 66, h, "Clear", clear_cb, NULL);
    s_freeze = kit_button(scr, 500, y, 82, h, "Freeze", freeze_cb, NULL);
    kit_text(scr, 598, ly, &lv_font_montserrat_12, C_DIM, "Range");
    s_rangeb = kit_button(scr, 598, y, 74, h, "", range_cb, NULL);
    s_ctxl = kit_text(scr, 680, ly, &lv_font_montserrat_12, C_DIM, "Bands");
    s_ctxb = kit_button(scr, 680, y, 92, h, "", ctx_cb, NULL);
    kit_text(scr, 780, ly, &lv_font_montserrat_12, C_DIM, "Analysis");
    s_an = kit_button(scr, 780, y, 112, h, "", an_cb, NULL);
    kit_text(scr, 900, ly, &lv_font_montserrat_12, C_DIM, "Signal");
    s_sig = kit_button(scr, 900, y, 108, h, "Off", sig_cb, NULL);
    scr = scr_main;
    make_dialog(scr);
    make_gen_dialog(scr);
    make_resp_dialog(scr);
    make_curve_dialog(scr);
    make_files_dialog(scr);
    show_settings();
    show_analysis();
    show_gen();
    show_meas();
    if (s_view == 1) clear_spec(); else if (s_view != 2) draw_graph(NULL, NULL);
    lv_timer_create(tick_cb, 30, NULL);
    settings_build();
    prod_build();
    s_prod_scr = prod_screen();
    make_home();
    show_splash();
}
