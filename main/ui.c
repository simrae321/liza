/* Liza's screen: the bars, the line, or the spectrogram.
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
static lv_obj_t *s_resp, *s_rdlg, *s_rb[RTA_RESPONSES], *s_wt[3], *s_peaks, *s_clear, *s_freeze, *s_range[3];
static lv_obj_t *s_tab[3], *s_line_lbl[10], *s_read, *s_hint, *s_band_lbl[12], *s_hz, *s_time[3], *s_key[12], *s_key_lo, *s_key_hi;
static int s_view;                      /* 0 the bars, 1 the spectrogram, 2 the line (as kept in NVS) */
static float *s_ll, *s_lp;              /* the line's latest levels and peaks (RTA_LINE_PTS each, PSRAM) */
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

/* the graph: the background, the dB lines, a bar and a peak mark for each band */
static void draw_graph(const float *level, const float *peak)
{
    if (!s_px) return;
    const int r = RANGES[s_range_v], step = r > 90 ? 20 : 10;
    const uint16_t bg = px(C_PANEL), line = px(C_LINE), bar = px(C_ACCENT), hot = px(C_HOT), pk = px(C_TEXT);
    rect(0, 0, GW, GH, bg);
    for (int db = 0; db >= -r; db -= step) { const int y = y_of((float)db); rect(0, y, GW, y + 1, line); }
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

static int line_x(float hz) { return (int)lroundf((GW - 1) * log10f(hz / 20.0f) / 3.0f); }

static void note_of(float hz, char *b, size_t n)    /* the nearest note (A4 = 440 Hz, C4 middle C) */
{
    static const char *const nm[12] = { "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B" };
    const float m = 69 + 12 * log2f(hz / 440.0f);
    const int k = (int)lroundf(m);
    snprintf(b, n, "%s%d %+d cents", nm[k % 12], k / 12 - 1, (int)lroundf((m - (float)k) * 100));
}

static void show_readout(void)
{
    if (s_view != 2 || s_mark < 0) {
        lv_obj_add_flag(s_read, LV_OBJ_FLAG_HIDDEN);
        if (s_view == 2) lv_obj_remove_flag(s_hint, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(s_hint, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    lv_obj_add_flag(s_hint, LV_OBJ_FLAG_HIDDEN);
    const float hz = RTA_LINE_HZ(s_mark);
    char f[24], lv[24], nt[32], b[96];
    if (hz >= 999.5f) snprintf(f, sizeof(f), "%.2f kHz", (double)hz / 1000);
    else if (hz >= 99.95f) snprintf(f, sizeof(f), "%.0f Hz", (double)hz);
    else snprintf(f, sizeof(f), "%.1f Hz", (double)hz);
    if (s_have_line && s_ll[s_mark] > -(float)RANGES[s_range_v]) snprintf(lv, sizeof(lv), "%.1f dB", (double)s_ll[s_mark]);
    else snprintf(lv, sizeof(lv), "-- dB");
    note_of(hz, nt, sizeof(nt));
    snprintf(b, sizeof(b), "%s   %s   %s", f, lv, nt);
    if (strcmp(b, lv_label_get_text(s_read))) lv_label_set_text(s_read, b);
    lv_obj_remove_flag(s_read, LV_OBJ_FLAG_HIDDEN);
    lv_obj_update_layout(s_read);
    const int w = lv_obj_get_width(s_read);
    lv_obj_set_x(s_read, s_mark > GW / 2 ? GX + 10 : GX + GW - 10 - w);   /* (away from the marker) */
}

/* the line: the background with its grid, the shading under the curve, the peak line, the curve, the marker */
static void draw_line(void)
{
    if (!s_px) return;
    static int16_t yl[GW], yp[GW];
    static uint8_t vl[GW];                      /* the frequency lines: 1 at 2 and 5, 2 at each decade */
    static int vl_done;
    if (!vl_done) {
        vl_done = 1;
        for (float d = 10; d <= 10000; d *= 10) {
            const float m[3] = { 2, 5, 10 };
            for (int i = 0; i < 3; i++) { const int x = line_x(d * m[i]); if (x > 0 && x < GW) vl[x] = i == 2 ? 2 : 1; }
        }
    }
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

static void graph_cb(lv_event_t *e)             /* a tap or a drag on the line */
{
    if (s_view != 2) return;
    const lv_event_code_t c = lv_event_get_code(e);
    lv_point_t p;
    lv_indev_get_point(lv_indev_active(), &p);
    lv_area_t a;
    lv_obj_get_coords(s_graph, &a);
    int x = p.x - a.x1;
    x = x < 0 ? 0 : x >= GW ? GW - 1 : x;
    if (c == LV_EVENT_PRESSED) {
        if (s_mark >= 0 && abs(x - s_mark) <= 12) { s_mark = -1; s_drag = false; }
        else { s_mark = x; s_drag = true; }
    } else if (c == LV_EVENT_PRESSING) {
        if (!s_drag || x == s_mark) return;
        s_mark = x;
    } else if (c == LV_EVENT_RELEASED) {
        if (!s_drag) return;
        s_drag = false;
        if (s_have_line) {                      /* to the top of a tone near it */
            int best = s_mark;
            for (int i = s_mark - 8; i <= s_mark + 8; i++) if (i >= 0 && i < GW && s_ll[i] > s_ll[best]) best = i;
            if (s_ll[best] > s_ll[s_mark] + 3) s_mark = best;
        }
    } else return;
    draw_line();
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
    const bool sp = s_view == 1, ln = s_view == 2;
    for (int i = 0; i < 10; i++) { if (ln) lv_obj_remove_flag(s_line_lbl[i], LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(s_line_lbl[i], LV_OBJ_FLAG_HIDDEN); }
    for (int i = 0; i < 12; i++) if (s_band_lbl[i]) { if (sp || ln) lv_obj_add_flag(s_band_lbl[i], LV_OBJ_FLAG_HIDDEN); else lv_obj_remove_flag(s_band_lbl[i], LV_OBJ_FLAG_HIDDEN); }
    if (sp || ln) lv_obj_add_flag(s_hz, LV_OBJ_FLAG_HIDDEN); else lv_obj_remove_flag(s_hz, LV_OBJ_FLAG_HIDDEN);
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
    for (int i = 0; i < 3; i++) lit(s_tab[i], (int)(intptr_t)lv_obj_get_user_data(s_tab[i]) == s_view);
    const lv_opa_t bars_only = s_view == 1 ? LV_OPA_40 : LV_OPA_COVER;   /* (no meaning on the spectrogram) */
    lv_obj_set_style_opa(s_resp, bars_only, 0);
    lv_obj_set_style_opa(s_peaks, bars_only, 0);
    lv_obj_set_style_opa(s_clear, bars_only, 0);
    make_palette();
    for (int i = 0; i < RTA_RESPONSES; i++) lit(s_rb[i], i == s_resp_v);
    lit(s_resp, s_resp_v == RTA_AVG);
    resp_label();
    for (int i = 0; i < 3; i++) lit(s_wt[i], i == s_wt_v);
    for (int i = 0; i < 3; i++) lit(s_range[i], i == s_range_v);
    lit(s_peaks, s_peaks_on);
    lit(s_freeze, s_frozen);
    rta_settings(s_resp_v, s_wt_v);
    draw_scale();
    s_seen = 0;                         /* (drawn again at the next set) */
    if (s_view == 2) draw_line();       /* (now, in case it's frozen) */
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
static void range_cb(lv_event_t *e) { s_range_v = (int)(intptr_t)lv_event_get_user_data(e); keep("range", s_range_v); show_settings(); }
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

static void tick_cb(lv_timer_t *t)
{
    (void)t;
    mic_info_t mi;
    mic_info(&mi);
    char b[96];
    if (mi.connected) snprintf(b, sizeof(b), "Mic: %s, %d kHz %d-bit", mi.name[0] ? mi.name : "USB", mi.rate / 1000, mi.bits);
    else snprintf(b, sizeof(b), "No microphone: plug one into USB-A");
    if (strcmp(b, lv_label_get_text(s_mic))) lv_label_set_text(s_mic, b);
    if (!lv_obj_has_flag(s_dlg, LV_OBJ_FLAG_HIDDEN)) show_load();
    if (s_resp_v == RTA_AVG) resp_label();      /* (the average's time) */
    static int last_rate;
    if (g_rta_rate != last_rate) { last_rate = g_rta_rate; show_analysis(); draw_scale(); }   /* (the per-second figures) */
    if (s_frozen) return;
    rta_view_t v;
    rta_view(&v);
    const bool live = mi.connected && g_rta_rate == mi.rate;
    if (live && v.seq == s_seen) return;
    s_seen = v.seq;
    if (s_view == 1) { if (live) draw_spec(); }
    else if (s_view == 2) { s_have_line = live && s_ll; if (s_have_line) rta_line(s_ll, s_lp); draw_line(); }
    else draw_graph(live ? v.level : NULL, live ? v.peak : NULL);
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
    s_peaks_on = kept("peaks", 1) != 0;
    s_n_v = kept("fftn", RTA_N_DEF);
    s_hop_v = kept("hop", RTA_HOP_DEF);
    if (!rta_size_ok(s_n_v, s_hop_v)) { s_n_v = RTA_N_DEF; s_hop_v = RTA_HOP_DEF; }
    rta_size(s_n_v, s_hop_v);
    s_view = kept("view", 0);
    if (s_view < 0 || s_view > 2) s_view = 0;
    if (s_resp_v < 0 || s_resp_v >= RTA_RESPONSES) s_resp_v = RTA_FAST;
    if (s_wt_v < 0 || s_wt_v > 2) s_wt_v = RTA_FLAT;
    if (s_range_v < 0 || s_range_v > 2) s_range_v = 1;

    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(C_BG), 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    kit_text(scr, 16, 16, &lv_font_montserrat_28, C_ACCENT, "LIZA");
    s_mic = kit_text(scr, 120, 26, &lv_font_montserrat_16, C_DIM, "");
    lv_obj_set_width(s_mic, 470 - 120 - 10);
    lv_label_set_long_mode(s_mic, LV_LABEL_LONG_DOT);
    lv_obj_set_height(s_mic, 20);                       /* (one line) */
    s_total = kit_text(scr, 776, 18, &lv_font_montserrat_28, C_TEXT, "");
    lv_obj_set_width(s_total, 1008 - 776);
    lv_obj_set_style_text_align(s_total, LV_TEXT_ALIGN_RIGHT, 0);
    s_tab[0] = kit_button(scr, 470, 14, 80, 46, "Bars", view_cb, (void *)(intptr_t)0);
    s_tab[1] = kit_button(scr, 554, 14, 80, 46, "Line", view_cb, (void *)(intptr_t)2);
    s_tab[2] = kit_button(scr, 638, 14, 130, 46, "Spectrogram", view_cb, (void *)(intptr_t)1);
    lv_obj_set_user_data(s_tab[0], (void *)(intptr_t)0);
    lv_obj_set_user_data(s_tab[1], (void *)(intptr_t)2);
    lv_obj_set_user_data(s_tab[2], (void *)(intptr_t)1);
    s_ll = BIG_ALLOC(sizeof(float) * RTA_LINE_PTS * 2);  /* the line's levels and peaks (7.5 KB) */
    s_lp = s_ll ? s_ll + RTA_LINE_PTS : NULL;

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
        s_hint = kit_text(scr, GX + GW - 210, GY + 8, &lv_font_montserrat_12, C_DIM, "Tap the graph for a readout");
        lv_obj_set_width(s_hint, 200);
        lv_obj_set_style_text_align(s_hint, LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_remove_flag(s_hint, LV_OBJ_FLAG_CLICKABLE);
    }
    {                                                   /* the spectrogram's time along the bottom (set in draw_scale), and its colour key */
        s_time[0] = kit_text(scr, GX, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "");
        s_time[1] = kit_text(scr, GX + GW / 2 - 14, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "");
        s_time[2] = kit_text(scr, GX + GW - 28, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "now");
        s_key_lo = kit_text(scr, 630, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "");
        for (int k = 0; k < 12; k++) s_key[k] = kit_box(scr, 668 + k * 14, GY + GH + 8, 14, 12, C_BG);
        s_key_hi = kit_text(scr, 668 + 12 * 14 + 6, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "0 dB");
    }

    const int y = 540, h = 46, ly = y - 18;              /* the controls, each group's name above it */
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
    kit_text(scr, 598, ly, &lv_font_montserrat_12, C_DIM, "Range (dB)");
    for (int i = 0; i < 3; i++) {
        char b[16];
        snprintf(b, sizeof(b), "%d", RANGES[i]);
        s_range[i] = kit_button(scr, 598 + i * 56, y, 52, h, b, range_cb, (void *)(intptr_t)i);
    }
    kit_text(scr, 780, ly, &lv_font_montserrat_12, C_DIM, "Analysis");
    s_an = kit_button(scr, 780, y, 112, h, "", an_cb, NULL);
    kit_text(scr, 900, ly, &lv_font_montserrat_12, C_DIM, "Signal");
    s_sig = kit_button(scr, 900, y, 108, h, "Off", sig_cb, NULL);
    make_dialog(scr);
    make_gen_dialog(scr);
    make_resp_dialog(scr);
    show_settings();
    show_analysis();
    show_gen();
    if (s_view == 1) clear_spec(); else if (s_view != 2) draw_graph(NULL, NULL);
    lv_timer_create(tick_cb, 30, NULL);
}
