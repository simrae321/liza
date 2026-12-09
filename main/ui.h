/* Liza's screens: a start page (Development or Production testing), the development screen (the
 * analyser, the generator and the measurements: ui.c) and production testing (ui_prod.c). */
#pragma once

void ui_start(void);                    /* with the screen's lock held by the caller */
void ui_home(void);                     /* back to the start page (from either) */

/* production testing (ui_prod.c) */
#include "lvgl.h"
void prod_build(void);
lv_obj_t *prod_screen(void);
void prod_show(void);
void prod_tick(void);                   /* every 30 ms while its screen is showing */
