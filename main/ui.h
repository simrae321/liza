/* Liza's screens: a start page (Development or Production testing, or the Visualiser), the development screen (the
 * analyser, the generator and the measurements: ui.c) and production testing (ui_prod.c). */
#pragma once
#include "lvgl.h"

void ui_start(void);                    /* with the screen's lock held by the caller */
void ui_home(void);                     /* back to the start page (from either) */

/* settings (ui_settings.c): the microphone's calibration; production's sweep level and channel */
void settings_build(void);              /* (and the calibration kept, put in use) */
lv_obj_t *settings_screen(void);
void settings_show(void);
int settings_plevel(void);              /* dBFS */
int settings_pchan(void);               /* 1 left, 2 right */

/* the visualiser (ui_vis.c): the sound as bars filling the screen */
void vis_show(void);

/* production testing (ui_prod.c) */
void prod_build(void);
lv_obj_t *prod_screen(void);
void prod_show(void);
void prod_tick(void);                   /* every 30 ms while its screen is showing */
