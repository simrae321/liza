/* The visualiser: the microphone's sound as 128 bars filling the screen, with no figures, quick to
 * follow the music; only LIZA at the top left (back to the start page).
 *
 * Speed: the analyser runs at 4096 points every 512 samples while it's showing (an 85 ms window, a new
 * set every 10.7 ms, about a quarter of a core) instead of the development screen's 16384 (341 ms), and
 * works out only these bars. Each bar jumps up at once and falls 50 dB a second; its cap holds 0.4 s.
 * The screen is one canvas (1024 x 600, RGB565, 1.2 MB of PSRAM, made the first time): each frame
 * repaints only the rows of each bar that changed, and asks LVGL to redraw only the rows that did.
 * The scale follows the music: the top sits just above the loudest cap, falling 4 dB a second. */
#include "ui.h"
#include "ui_kit.h"
#include "rta.h"
#include <math.h>
#include <string.h>
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#include "esp_log.h"
#define BIG_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)
#else
#include <stdlib.h>
#define BIG_ALLOC(n) malloc(n)
#endif

#define VW 1024
#define VH 600
#define VNB 128                         /* bars: 8 px each (6 and a 2 px gap) */
#define VRANGE 54.0f                    /* dB from the top to the bottom */
#define CAP 3                           /* the caps' height (px) */

static lv_obj_t *s_scr, *s_cv;
static uint16_t *s_px;                  /* the canvas */
static uint16_t s_row[VH], s_bg, s_cap; /* each row's bar colour (by height), the background, the caps */
static int s_yt[VNB], s_yc[VNB];        /* each bar's top and cap as drawn (VH: none; -1: no cap) */
static float s_lv[VNB], s_pk[VNB];
static float s_top = -20;               /* the scale's top (dBFS) */
static int s_prev_n, s_prev_hop;        /* the analyser's size before */
static unsigned s_count, s_last_ms, s_new_ms;
static bool s_empty = true;            /* (nothing drawn: no need to empty it again) */

static inline uint16_t c565(uint32_t c) { return lv_color_to_u16(lv_color_hex(c)); }
static uint32_t rainbow(float f)                       /* 0: dark blue; then blue, cyan, green, yellow, orange; 1: bright red */
{
    const float h = 240.0f * (1.0f - f) / 60.0f;        /* hue in sixths: 4 blue, 3 cyan, 2 green, 1 yellow, 0 red */
    const float v = f < 0.15f ? 0.45f + 0.55f * f / 0.15f : 1.0f;   /* (darker at the foot) */
    const int i = (int)h;
    const float t = h - (float)i;
    float r, g, b;
    switch (i) {
    case 0:  r = 1;     g = t;     b = 0; break;    /* red to yellow */
    case 1:  r = 1 - t; g = 1;     b = 0; break;    /* yellow to green */
    case 2:  r = 0;     g = 1;     b = t; break;    /* green to cyan */
    case 3:  r = 0;     g = 1 - t; b = 1; break;    /* cyan to blue */
    default: r = 0;     g = 0;     b = 1; break;
    }
    return (uint32_t)((int)(r * v * 255) << 16 | (int)(g * v * 255) << 8 | (int)(b * v * 255));
}

static void rows(int x, int y0, int y1, bool bar)       /* bar x's rows y0..y1-1: the bar or the background */
{
    if (y0 < 0) y0 = 0;
    if (y1 > VH) y1 = VH;
    for (int y = y0; y < y1; y++) {
        uint16_t *p = s_px + y * VW + x;
        const uint16_t c = bar ? s_row[y] : s_bg;
        for (int i = 0; i < 6; i++) p[i] = c;
    }
}

static void clear_all(void)
{
    for (int i = 0; i < VW * VH; i++) s_px[i] = s_bg;
    for (int b = 0; b < VNB; b++) { s_yt[b] = VH; s_yc[b] = -1; }
    lv_obj_invalidate(s_cv);
}

static int y_of(float db)
{
    const float f = (s_top - db) / VRANGE;
    return f <= 0 ? 0 : f >= 1 ? VH : (int)(f * VH);
}

static void draw(float dt)
{
    float m = -200;                                     /* the scale: just above the loudest cap */
    for (int b = 0; b < VNB; b++) if (s_pk[b] > m) m = s_pk[b];
    if (m + 2 > s_top) s_top = m + 2;
    else s_top -= 4 * dt;
    if (s_top < -55) s_top = -55;
    if (s_top > 0) s_top = 0;
    int ymin = VH, ymax = -1;
    for (int b = 0; b < VNB; b++) {
        const int x = b * 8 + 1, yt = y_of(s_lv[b]);
        const int yc = s_pk[b] > s_top - VRANGE ? (y_of(s_pk[b]) > VH - CAP ? VH - CAP : y_of(s_pk[b])) : -1;
        const int ot = s_yt[b], oc = s_yc[b];
        if (yt == ot && yc == oc) continue;
        if (yt < ot) rows(x, yt, ot, true);             /* the bar: up, or down */
        else if (yt > ot) rows(x, ot, yt, false);
        if (oc >= 0)                                    /* the old cap: what's beneath it now */
            for (int y = oc; y < oc + CAP; y++) rows(x, y, y + 1, y >= yt);
        if (yc >= 0) {                                  /* the new cap */
            for (int y = yc; y < yc + CAP; y++) { uint16_t *p = s_px + y * VW + x; for (int i = 0; i < 6; i++) p[i] = s_cap; }
        }
        int lo = yt < ot ? yt : ot, hi = yt < ot ? ot : yt;
        if (oc >= 0) { if (oc < lo) lo = oc; if (oc + CAP > hi) hi = oc + CAP; }
        if (yc >= 0) { if (yc < lo) lo = yc; if (yc + CAP > hi) hi = yc + CAP; }
        if (lo < ymin) ymin = lo;
        if (hi > ymax) ymax = hi;
        s_yt[b] = yt; s_yc[b] = yc;
    }
    if (ymax >= ymin) {                                 /* LVGL: only the rows that changed */
        lv_area_t a = { 0, ymin, VW - 1, ymax > VH ? VH - 1 : ymax };
        lv_obj_invalidate_area(s_cv, &a);
    }
}

static void timer_cb(lv_timer_t *t)
{
    (void)t;
    if (!s_scr || lv_screen_active() != s_scr || !s_px) return;
    const unsigned now = lv_tick_get();
    const float dt = (float)(now - s_last_ms) / 1000.0f;
    unsigned c = 0;
    const int nb = rta_vis_get(s_lv, s_pk, &c);
    if (nb == VNB && c != s_count) {                   /* a new set: draw it */
        s_count = c;
        s_new_ms = now;
        s_last_ms = now;
        s_empty = false;
        draw(dt > 0.2f ? 0.2f : dt);
#ifdef ESP_PLATFORM
        static unsigned frames, since, c0;              /* in the log every 10 s: how fast it's going */
        frames++;
        if (!since) { since = now; c0 = c; }
        if (now - since >= 10000) {
            ESP_LOGI("vis", "%.1f frames a second drawn, %.1f sets a second analysed", frames * 1000.0 / (now - since),
                     (c - c0) * 1000.0 / (now - since));
            frames = 0; since = now; c0 = c;
        }
#endif
    } else if (now - s_new_ms > 500 && !s_empty) {   /* nothing new (no microphone): empty */
        for (int b = 0; b < VNB; b++) s_lv[b] = s_pk[b] = -200;
        draw(0);
        s_last_ms = now;
        s_empty = true;
    }
}

static void back_cb(lv_event_t *e)
{
    (void)e;
    rta_vis(0);
    rta_size(s_prev_n, s_prev_hop);                     /* (the development screen's size again) */
    ui_home();
}

static void build(void)
{
    s_scr = lv_obj_create(NULL);
    s_bg = c565(0x07080C);
    s_cap = c565(0xF4ECFF);
    lv_obj_set_style_bg_color(s_scr, lv_color_hex(0x07080C), 0);
    lv_obj_remove_flag(s_scr, LV_OBJ_FLAG_SCROLLABLE);
    for (int y = 0; y < VH; y++) {                      /* the bars' colours: a rainbow by height, dark blue at the foot to bright red */
        const float f = 1.0f - (float)y / (VH - 1);
        s_row[y] = c565(rainbow(f));
    }
    s_px = BIG_ALLOC(sizeof(uint16_t) * VW * VH);
    s_cv = lv_canvas_create(s_scr);
    lv_obj_set_pos(s_cv, 0, 0);
    if (s_px) lv_canvas_set_buffer(s_cv, s_px, VW, VH, LV_COLOR_FORMAT_RGB565);
    lv_obj_t *b = kit_button(s_scr, 12, 10, 96, 46, "LIZA", back_cb, NULL);
    lv_obj_set_style_bg_opa(b, LV_OPA_30, 0);
    lv_obj_t *l = lv_obj_get_child(b, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(C_ACCENT), 0);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_28, 0);
    lv_timer_create(timer_cb, 5, NULL);
}

void vis_show(void)
{
    if (!s_scr) build();
    if (s_px) clear_all();
    s_empty = true;
    s_top = -20;
    s_prev_n = rta_n();
    s_prev_hop = rta_hop();
    rta_size(4096, 512);
    rta_vis(VNB);
    s_count = 0;
    s_last_ms = s_new_ms = lv_tick_get();
    lv_screen_load(s_scr);
}
