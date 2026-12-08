/* Liza's screen: the bars.
 *
 *   LIZA   Microphone: USB MICROPHONE, 48 kHz 16-bit                         -32.4 dBFS  (A)
 *    0 |  .  .                                                                      |
 *  -10 |  |  |  .  :                        ___                                     |
 *      |  31 bars, one a third of an octave, 20 Hz to 20 kHz, with a peak mark each  |
 *  -90 |__|__|__|__|___________________________________________________________________|
 *        20 31.5   63  125  250  500   1k   2k   4k   8k  16k
 *   Response [Fast][Slow]  Weighting [Flat][A][C]  [Peaks][Clear]  [Freeze]  Range [60][90][120]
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
#include <stdio.h>
#include <string.h>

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
static lv_obj_t *s_resp[2], *s_wt[3], *s_peaks, *s_freeze, *s_range[3];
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

static void lit(lv_obj_t *b, bool on)
{
    lv_obj_set_style_bg_color(b, lv_color_hex(on ? C_ACCENT : C_KEY), 0);
    lv_obj_set_style_text_color(lv_obj_get_child(b, 0), lv_color_hex(on ? C_BG : C_TEXT), 0);
}

static void draw_scale(void)            /* the dB lines and their labels for the range shown */
{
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
    for (int i = 0; i < 2; i++) lit(s_resp[i], i == s_resp_v);
    for (int i = 0; i < 3; i++) lit(s_wt[i], i == s_wt_v);
    for (int i = 0; i < 3; i++) lit(s_range[i], i == s_range_v);
    lit(s_peaks, s_peaks_on);
    lit(s_freeze, s_frozen);
    rta_settings(s_resp_v, s_wt_v);
    draw_scale();
    s_seen = 0;                         /* (drawn again at the next set) */
}

static void resp_cb(lv_event_t *e) { s_resp_v = (int)(intptr_t)lv_event_get_user_data(e); keep("resp", s_resp_v); show_settings(); }
static void wt_cb(lv_event_t *e) { s_wt_v = (int)(intptr_t)lv_event_get_user_data(e); keep("weight", s_wt_v); show_settings(); }
static void range_cb(lv_event_t *e) { s_range_v = (int)(intptr_t)lv_event_get_user_data(e); keep("range", s_range_v); show_settings(); }
static void peaks_cb(lv_event_t *e) { (void)e; s_peaks_on = !s_peaks_on; keep("peaks", s_peaks_on); show_settings(); }
static void clear_cb(lv_event_t *e) { (void)e; rta_hold_clear(); }
static void freeze_cb(lv_event_t *e) { (void)e; s_frozen = !s_frozen; show_settings(); }

static void tick_cb(lv_timer_t *t)
{
    (void)t;
    mic_info_t mi;
    mic_info(&mi);
    char b[96];
    if (mi.connected) snprintf(b, sizeof(b), "Microphone: %s, %d kHz %d-bit", mi.name[0] ? mi.name : "USB", mi.rate / 1000, mi.bits);
    else snprintf(b, sizeof(b), "No microphone: plug a USB microphone into the USB-A port");
    if (strcmp(b, lv_label_get_text(s_mic))) lv_label_set_text(s_mic, b);
    if (s_frozen) return;
    rta_view_t v;
    rta_view(&v);
    const bool live = mi.connected && g_rta_rate == mi.rate;
    if (live && v.seq == s_seen) return;
    s_seen = v.seq;
    draw_graph(live ? v.level : NULL, live ? v.peak : NULL);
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
    if (s_resp_v < 0 || s_resp_v > 1) s_resp_v = RTA_FAST;
    if (s_wt_v < 0 || s_wt_v > 2) s_wt_v = RTA_FLAT;
    if (s_range_v < 0 || s_range_v > 2) s_range_v = 1;

    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(C_BG), 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    kit_text(scr, 16, 16, &lv_font_montserrat_28, C_ACCENT, "LIZA");
    s_mic = kit_text(scr, 120, 26, &lv_font_montserrat_16, C_DIM, "");
    s_total = kit_text(scr, 760, 18, &lv_font_montserrat_28, C_TEXT, "");
    lv_obj_set_width(s_total, 1008 - 760);
    lv_obj_set_style_text_align(s_total, LV_TEXT_ALIGN_RIGHT, 0);

    s_px = BIG_ALLOC(sizeof(uint16_t) * GW * GH);       /* the graph (737 KB) */
    s_graph = lv_canvas_create(scr);
    lv_obj_set_pos(s_graph, GX, GY);
    if (s_px) lv_canvas_set_buffer(s_graph, s_px, GW, GH, LV_COLOR_FORMAT_RGB565);
    for (int i = 0; i < 13; i++) {
        s_db[i] = kit_text(scr, 12, GY, &lv_font_montserrat_12, C_DIM, "");
        lv_obj_set_width(s_db[i], GX - 20);
        lv_obj_set_style_text_align(s_db[i], LV_TEXT_ALIGN_RIGHT, 0);
    }
    const float slot = (float)GW / RTA_BANDS;
    for (int i = 0; i < RTA_BANDS; i++) {
        if (i == 0 || (i - 2) % 3 == 0) {                /* 20, 31.5, 63, 125 ... 16k */
            char b[16];
            const float f = RTA_FC[i];
            if (f >= 1000) snprintf(b, sizeof(b), "%gk", (double)f / 1000);
            else snprintf(b, sizeof(b), "%g", (double)f);
            lv_obj_t *l = kit_text(scr, GX + (int)(i * slot) - 10, GY + GH + 6, &lv_font_montserrat_12, C_DIM, b);
            lv_obj_set_width(l, (int)slot + 20);
            lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
        }
    }
    kit_text(scr, GX + GW - 30, GY + GH + 6, &lv_font_montserrat_12, C_DIM, "Hz");

    const int y = 526, h = 56;                           /* the controls */
    kit_text(scr, 16, y + 18, &lv_font_montserrat_16, C_DIM, "Response");
    s_resp[0] = kit_button(scr, 106, y, 70, h, "Fast", resp_cb, (void *)(intptr_t)RTA_FAST);
    s_resp[1] = kit_button(scr, 180, y, 70, h, "Slow", resp_cb, (void *)(intptr_t)RTA_SLOW);
    kit_text(scr, 268, y + 18, &lv_font_montserrat_16, C_DIM, "Weighting");
    static const char *const wn[3] = { "Flat", "A", "C" };
    for (int i = 0; i < 3; i++) s_wt[i] = kit_button(scr, 362 + i * 66, y, 62, h, wn[i], wt_cb, (void *)(intptr_t)i);
    s_peaks = kit_button(scr, 572, y, 80, h, "Peaks", peaks_cb, NULL);
    kit_button(scr, 656, y, 72, h, "Clear", clear_cb, NULL);
    s_freeze = kit_button(scr, 740, y, 90, h, "Freeze", freeze_cb, NULL);
    kit_text(scr, 842, y - 2, &lv_font_montserrat_12, C_DIM, "Range (dB)");
    for (int i = 0; i < 3; i++) {
        char b[16];
        snprintf(b, sizeof(b), "%d", RANGES[i]);
        s_range[i] = kit_button(scr, 842 + i * 56, y + 14, 52, h - 14, b, range_cb, (void *)(intptr_t)i);
    }
    show_settings();
    draw_graph(NULL, NULL);
    lv_timer_create(tick_cb, 30, NULL);
}
