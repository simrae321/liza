/* Liza's screen: the bars, the line, or the spectrogram.
 *
 *   LIZA   Mic: USB MICROPHONE, 48 kHz 16-bit   [Bars][Line][Spectrogram]   -32.4 dBFS  (A)
 *    0 |  .  .                                                                      |
 *  -10 |  |  |  .  :                        ___                                     |
 *      |  31 bars, one a third of an octave, 20 Hz to 20 kHz, with a peak mark each  |
 *  -90 |__|__|__|__|___________________________________________________________________|
 *        20 31.5   63  125  250  500   1k   2k   4k   8k  16k
 *   Response [Fast][Slow]  Weighting [Flat][A][C]  [Peaks][Clear]  [Freeze]  Range [60][90][120]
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
static lv_obj_t *s_resp[2], *s_wt[3], *s_peaks, *s_clear, *s_freeze, *s_range[3];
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

static void show_settings(void)
{
    for (int i = 0; i < 3; i++) lit(s_tab[i], (int)(intptr_t)lv_obj_get_user_data(s_tab[i]) == s_view);
    const lv_opa_t bars_only = s_view == 1 ? LV_OPA_40 : LV_OPA_COVER;   /* (no meaning on the spectrogram) */
    lv_obj_set_style_opa(s_resp[0], bars_only, 0);
    lv_obj_set_style_opa(s_resp[1], bars_only, 0);
    lv_obj_set_style_opa(s_peaks, bars_only, 0);
    lv_obj_set_style_opa(s_clear, bars_only, 0);
    make_palette();
    for (int i = 0; i < 2; i++) lit(s_resp[i], i == s_resp_v);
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

static void resp_cb(lv_event_t *e) { s_resp_v = (int)(intptr_t)lv_event_get_user_data(e); keep("resp", s_resp_v); show_settings(); }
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

static void tick_cb(lv_timer_t *t)
{
    (void)t;
    mic_info_t mi;
    mic_info(&mi);
    char b[96];
    if (mi.connected) snprintf(b, sizeof(b), "Mic: %s, %d kHz %d-bit", mi.name[0] ? mi.name : "USB", mi.rate / 1000, mi.bits);
    else snprintf(b, sizeof(b), "No microphone: plug one into USB-A");
    if (strcmp(b, lv_label_get_text(s_mic))) lv_label_set_text(s_mic, b);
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
    s_resp_v = kept("resp", RTA_FAST);
    s_wt_v = kept("weight", RTA_FLAT);
    s_range_v = kept("range", 1);
    s_peaks_on = kept("peaks", 1) != 0;
    s_view = kept("view", 0);
    if (s_view < 0 || s_view > 2) s_view = 0;
    if (s_resp_v < 0 || s_resp_v > 1) s_resp_v = RTA_FAST;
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
    {                                                   /* the spectrogram's time along the bottom, and its colour key */
        const float span = (GW / 2) * (float)RTA_HOP / 48000.0f;   /* (seconds across, at 48 kHz) */
        char b[16];
        snprintf(b, sizeof(b), "-%.0f s", (double)span);
        s_time[0] = kit_text(scr, GX, GY + GH + 6, &lv_font_montserrat_12, C_DIM, b);
        snprintf(b, sizeof(b), "-%.0f s", (double)span / 2);
        s_time[1] = kit_text(scr, GX + GW / 2 - 14, GY + GH + 6, &lv_font_montserrat_12, C_DIM, b);
        s_time[2] = kit_text(scr, GX + GW - 28, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "now");
        s_key_lo = kit_text(scr, 630, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "");
        for (int k = 0; k < 12; k++) s_key[k] = kit_box(scr, 668 + k * 14, GY + GH + 8, 14, 12, C_BG);
        s_key_hi = kit_text(scr, 668 + 12 * 14 + 6, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "0 dB");
    }

    const int y = 526, h = 56;                           /* the controls */
    kit_text(scr, 16, y + 18, &lv_font_montserrat_16, C_DIM, "Response");
    s_resp[0] = kit_button(scr, 106, y, 70, h, "Fast", resp_cb, (void *)(intptr_t)RTA_FAST);
    s_resp[1] = kit_button(scr, 180, y, 70, h, "Slow", resp_cb, (void *)(intptr_t)RTA_SLOW);
    kit_text(scr, 268, y + 18, &lv_font_montserrat_16, C_DIM, "Weighting");
    static const char *const wn[3] = { "Flat", "A", "C" };
    for (int i = 0; i < 3; i++) s_wt[i] = kit_button(scr, 362 + i * 66, y, 62, h, wn[i], wt_cb, (void *)(intptr_t)i);
    s_peaks = kit_button(scr, 572, y, 80, h, "Peaks", peaks_cb, NULL);
    s_clear = kit_button(scr, 656, y, 72, h, "Clear", clear_cb, NULL);
    s_freeze = kit_button(scr, 740, y, 90, h, "Freeze", freeze_cb, NULL);
    kit_text(scr, 842, y - 2, &lv_font_montserrat_12, C_DIM, "Range (dB)");
    for (int i = 0; i < 3; i++) {
        char b[16];
        snprintf(b, sizeof(b), "%d", RANGES[i]);
        s_range[i] = kit_button(scr, 842 + i * 56, y + 14, 52, h - 14, b, range_cb, (void *)(intptr_t)i);
    }
    show_settings();
    if (s_view == 1) clear_spec(); else if (s_view != 2) draw_graph(NULL, NULL);
    lv_timer_create(tick_cb, 30, NULL);
}
