/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* Settings (from the start page):
 *
 *   Microphone calibration: the files in liza/cal on the card (UMIK-1 style text), Use or None. The one
 *   in use is kept in NVS (its points on the grid, and its name), so it's there from the start without
 *   the card; core/cal.c takes it off every level Liza reads.
 *
 *   Production testing: the sweep's level and the channel (Left or Right: speakers are tested one at a
 *   time), the same for every production test. */
#include "ui.h"
#include "ui_kit.h"
#include "cal.h"
#include "meas.h"
#include "mfile.h"
#include "sd.h"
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

#define CDIR SD_DIR "/cal"
static const int PLEVELS[5] = { -50, -40, -30, -20, -12 };

static lv_obj_t *s_scr, *s_active, *s_list, *s_stat, *s_lvl, *s_ch[2];
static char (*s_names)[MFILE_TEXT];
static int s_n, s_sel = -1;
static int s_plevel = -30, s_pchan = 1;          /* dBFS; 1 left, 2 right */
static char s_calname[MFILE_TEXT];
static float *s_pts;

/* ------------------------------------------------------------ kept in NVS */
static void nv_int(const char *k, int v)
{
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    if (nvs_open("liza", NVS_READWRITE, &h) == ESP_OK) { nvs_set_i32(h, k, v); nvs_commit(h); nvs_close(h); }
#else
    (void)k; (void)v;
#endif
}
static int nv_get_int(const char *k, int d)
{
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    int32_t v = d;
    if (nvs_open("liza", NVS_READONLY, &h) == ESP_OK) { nvs_get_i32(h, k, &v); nvs_close(h); }
    return (int)v;
#else
    (void)k;
    return d;
#endif
}
static void nv_cal_save(void)                    /* the calibration: its points and its name (or none) */
{
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    if (nvs_open("liza", NVS_READWRITE, &h) != ESP_OK) return;
    if (cal_get()) { nvs_set_blob(h, "cal", cal_get(), sizeof(float) * MEAS_PTS); nvs_set_str(h, "caln", s_calname); }
    else { nvs_erase_key(h, "cal"); nvs_erase_key(h, "caln"); }
    nvs_commit(h);
    nvs_close(h);
#endif
}
static void nv_cal_load(void)
{
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    if (nvs_open("liza", NVS_READONLY, &h) != ESP_OK) return;
    size_t n = sizeof(float) * MEAS_PTS, m = sizeof(s_calname);
    if (s_pts && nvs_get_blob(h, "cal", s_pts, &n) == ESP_OK && n == sizeof(float) * MEAS_PTS) {
        if (nvs_get_str(h, "caln", s_calname, &m) != ESP_OK) snprintf(s_calname, sizeof(s_calname), "calibration");
        cal_set(s_pts);
    }
    nvs_close(h);
#endif
}

int settings_plevel(void) { return s_plevel; }
int settings_pchan(void) { return s_pchan; }

/* ------------------------------------------------------------ showing */
static void lit(lv_obj_t *b, bool on)
{
    lv_obj_set_style_bg_color(b, lv_color_hex(on ? C_ACCENT : C_KEY), 0);
    lv_obj_set_style_text_color(lv_obj_get_child(b, 0), lv_color_hex(on ? C_BG : C_TEXT), 0);
}
static void show(void)
{
    char b[160];
    if (cal_get()) {
        float lo = 100, hi = -100;
        for (int i = 0; i < MEAS_PTS; i++) { const float v = cal_get()[i]; if (v < lo) lo = v; if (v > hi) hi = v; }
        snprintf(b, sizeof(b), "In use: %s (%+.1f to %+.1f dB, taken off every level Liza reads)", s_calname, (double)lo, (double)hi);
    } else snprintf(b, sizeof(b), "In use: none (levels as the microphone gives them)");
    lv_label_set_text(s_active, b);
    snprintf(b, sizeof(b), "%d dBFS", s_plevel);
    lv_label_set_text(lv_obj_get_child(s_lvl, 0), b);
    lit(s_ch[0], s_pchan == 1);
    lit(s_ch[1], s_pchan == 2);
}
static void row_cb(lv_event_t *e)
{
    s_sel = (int)(intptr_t)lv_event_get_user_data(e);
    for (uint32_t k = 0; k < lv_obj_get_child_count(s_list); k++) {
        lv_obj_t *b = lv_obj_get_child(s_list, (int32_t)k);
        lit(b, (int)(intptr_t)lv_obj_get_user_data(b) == s_sel);
    }
}
static void refresh(void)                        /* the files on the card */
{
    lv_obj_clean(s_list);
    s_sel = -1;
    char msg[120];
    if (!s_names) s_names = BIG_ALLOC(sizeof(*s_names) * 32);
    if (!s_names) return;
    if (!sd_mount(msg, sizeof(msg))) { s_n = 0; lv_label_set_text(s_stat, msg); return; }
    s_n = mfile_list_ext(CDIR, ".txt", s_names, 32);
    sd_unmount();
    for (int i = 0; i < s_n; i++) {
        lv_obj_t *b = kit_button(s_list, 0, i * 52, 560, 46, s_names[i], row_cb, (void *)(intptr_t)i);
        lv_obj_set_user_data(b, (void *)(intptr_t)i);
        lv_obj_align(lv_obj_get_child(b, 0), LV_ALIGN_LEFT_MID, 12, 0);
    }
    lv_label_set_text(s_stat, s_n ? "Choose the microphone's file, then Use."
                                   : "No calibration files: put the microphone's (a .txt) in liza/cal on the card.");
}
static void use_cb(lv_event_t *e)
{
    (void)e;
    if (s_sel < 0 || s_sel >= s_n) { lv_label_set_text(s_stat, "Choose one first."); return; }
    char msg[200], path[300], info[96];
    if (!sd_mount(msg, sizeof(msg))) { lv_label_set_text(s_stat, msg); return; }
    snprintf(path, sizeof(path), "%s/%s.txt", CDIR, s_names[s_sel]);
    const bool ok = s_pts && cal_parse(path, s_pts, info, sizeof(info));
    sd_unmount();
    if (!ok) { lv_label_set_text(s_stat, "That file isn't a calibration (a frequency and a level a line)."); return; }
    snprintf(s_calname, sizeof(s_calname), "%s", s_names[s_sel]);
    cal_set(s_pts);
    nv_cal_save();
    snprintf(msg, sizeof(msg), "Using it: %s. Measurements from now on have it taken off.", info);
    lv_label_set_text(s_stat, msg);
    show();
}
static void none_cb(lv_event_t *e)
{
    (void)e;
    cal_set(NULL);
    s_calname[0] = 0;
    nv_cal_save();
    lv_label_set_text(s_stat, "No calibration: levels as the microphone gives them.");
    show();
}
static void lvl_cb(lv_event_t *e)
{
    (void)e;
    int i = 0;
    for (int k = 0; k < 5; k++) if (PLEVELS[k] == s_plevel) i = k;
    s_plevel = PLEVELS[(i + 1) % 5];
    nv_int("plevel", s_plevel);
    show();
}
static void ch_cb(lv_event_t *e) { s_pchan = (int)(intptr_t)lv_event_get_user_data(e); nv_int("pchan", s_pchan); show(); }
static void home_cb(lv_event_t *e) { (void)e; ui_home(); }

lv_obj_t *settings_screen(void) { return s_scr; }
void settings_show(void) { lv_screen_load(s_scr); show(); refresh(); }

void settings_build(void)
{
    s_pts = BIG_ALLOC(sizeof(float) * MEAS_PTS);
    s_plevel = nv_get_int("plevel", -30);
    s_pchan = nv_get_int("pchan", 1);
    if (s_pchan != 1 && s_pchan != 2) s_pchan = 1;
    bool ok = false;
    for (int k = 0; k < 5; k++) if (PLEVELS[k] == s_plevel) ok = true;
    if (!ok) s_plevel = -30;
    nv_cal_load();

    s_scr = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr, lv_color_hex(C_BG), 0);
    lv_obj_remove_flag(s_scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *lz = kit_text(s_scr, 16, 16, &lv_font_montserrat_28, C_ACCENT, "LIZA");
    lv_obj_add_flag(lz, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_ext_click_area(lz, 12);
    lv_obj_add_event_cb(lz, home_cb, LV_EVENT_CLICKED, NULL);
    kit_text(s_scr, 120, 22, &lv_font_montserrat_22, C_TEXT, "Settings");

    kit_text(s_scr, 16, 76, &lv_font_montserrat_16, C_TEXT, "Microphone calibration");
    s_active = kit_text(s_scr, 16, 100, &lv_font_montserrat_12, C_DIM, "");
    lv_obj_set_width(s_active, 990);
    s_list = kit_box(s_scr, 16, 124, 580, 236, C_PANEL);
    lv_obj_add_flag(s_list, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scroll_dir(s_list, LV_DIR_VER);
    kit_button(s_scr, 612, 124, 140, 46, "Use", use_cb, NULL);
    kit_button(s_scr, 612, 178, 140, 46, "None", none_cb, NULL);
    s_stat = kit_text(s_scr, 612, 236, &lv_font_montserrat_12, C_DIM, "");
    lv_obj_set_width(s_stat, 396);
    lv_obj_t *n = kit_text(s_scr, 16, 368, &lv_font_montserrat_12, C_DIM,
                           "A measurement microphone's file (UMIK-1 style: a frequency and a level a line; comment lines and "
                           "\"Sens Factor\" are skipped) goes in liza/cal on the card. It's kept here once chosen.");
    lv_obj_set_width(n, 990);

    kit_text(s_scr, 16, 424, &lv_font_montserrat_16, C_TEXT, "Production testing");
    kit_text(s_scr, 16, 452, &lv_font_montserrat_12, C_DIM, "Sweep level");
    s_lvl = kit_button(s_scr, 16, 470, 120, 50, "", lvl_cb, NULL);
    kit_text(s_scr, 160, 452, &lv_font_montserrat_12, C_DIM, "Channel");
    s_ch[0] = kit_button(s_scr, 160, 470, 100, 50, "Left", ch_cb, (void *)(intptr_t)1);
    s_ch[1] = kit_button(s_scr, 266, 470, 100, 50, "Right", ch_cb, (void *)(intptr_t)2);
    lv_obj_t *n2 = kit_text(s_scr, 16, 534, &lv_font_montserrat_12, C_DIM,
                            "Every production test uses these: speakers are tested one at a time, on one channel.");
    lv_obj_set_width(n2, 990);
}
