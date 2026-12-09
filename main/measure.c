/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* A measurement on the board: see measure.h. */
#include "measure.h"
#include "gen.h"
#include "mic.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "measure";

#define REC_MAX (MEAS_REC_N + MEAS_RATE)        /* (room for a late start) */

static volatile int s_state = MEASURE_IDLE, s_pct;
static char s_msg[96];
static float *s_sweep, *s_rec;
static volatile int s_rec_n;
static volatile bool s_capturing;
static meas_result_t *s_res;
static volatile bool s_new;
static float s_level;
static int s_out;

void measure_feed(const float *x, int n, int rate)
{
    if (!s_capturing || rate != MEAS_RATE) return;
    int w = s_rec_n;
    const int k = n < REC_MAX - w ? n : REC_MAX - w;
    if (k > 0) { memcpy(s_rec + w, x, sizeof(float) * (size_t)k); s_rec_n = w + k; }
}

static void yield(void)                     /* between FFT stages: a pause now and then (the screen's task is
                                             * higher and takes its turns anyway; this lets the idle task run) */
{
    static int64_t last;
    static int calls;
    const int64_t now = esp_timer_get_time();
    if (now - last > 200000) { vTaskDelay(1); last = esp_timer_get_time(); }
    if (++calls % 3 == 0 && s_pct < 98) s_pct++;
}

static void finish(int st, const char *m)
{
    s_capturing = false;
    gen_play_stop();
    vTaskDelay(pdMS_TO_TICKS(20));                       /* (the microphone's task and the sound's let go of them) */
    heap_caps_free(s_sweep); s_sweep = NULL;
    heap_caps_free(s_rec); s_rec = NULL;
    strlcpy(s_msg, m, sizeof(s_msg));
    s_pct = 100;
    s_state = st;
    if (st == MEASURE_FAILED) ESP_LOGW(TAG, "%s", m);
}

static void measure_task(void *arg)
{
    (void)arg;
    mic_info_t mi;
    mic_info(&mi);
    if (!mi.connected || mi.rate != MEAS_RATE) { finish(MEASURE_FAILED, "It needs the microphone, at 48 kHz."); vTaskDelete(NULL); }
    s_sweep = heap_caps_malloc(sizeof(float) * MEAS_SWEEP_N, MALLOC_CAP_SPIRAM);
    s_rec = heap_caps_malloc(sizeof(float) * REC_MAX, MALLOC_CAP_SPIRAM);
    if (!s_res) s_res = heap_caps_malloc(sizeof(meas_result_t), MALLOC_CAP_SPIRAM);
    if (!s_sweep || !s_rec || !s_res) { finish(MEASURE_FAILED, "Not enough memory to measure."); vTaskDelete(NULL); }
    meas_make_sweep(s_sweep, powf(10, s_level / 20));
    s_rec_n = 0;
    s_capturing = true;                                  /* listen first: 0.3 s before the sweep */
    for (int t = 0; s_rec_n < MEAS_PRE; t++) {
        if (t > 3000) { finish(MEASURE_FAILED, "Nothing came from the microphone."); vTaskDelete(NULL); }
        vTaskDelay(1);
    }
    const int start = s_rec_n;                           /* where the sweep starts, in the recording */
    gen_play(s_sweep, MEAS_SWEEP_N, s_out);
    const int end = start + MEAS_SWEEP_N + MEAS_TAIL;
    for (int t = 0; s_rec_n < end; t++) {
        s_pct = (int)(60.0f * (float)s_rec_n / (float)end);
        if (t > 10000) { finish(MEASURE_FAILED, "The microphone stopped during the sweep."); vTaskDelete(NULL); }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    s_capturing = false;
    gen_play_stop();
    s_pct = 60;
    s_state = MEASURE_ANALYSING;
    const int64_t t0 = esp_log_timestamp();
    const int ret = meas_analyse(s_sweep, s_rec + (start - MEAS_PRE), end - (start - MEAS_PRE), s_res, yield);
    ESP_LOGI(TAG, "analysed in %d ms: arrival %.2f ms, peak to noise %.0f dB, the microphone's peak %.3f (result %d)",
             (int)(esp_log_timestamp() - t0), (double)s_res->delay_ms, (double)s_res->snr_db, (double)s_res->rec_peak, ret);
    if (ret == MEAS_NOMEM) finish(MEASURE_FAILED, "Not enough memory to analyse.");
    else if (ret == MEAS_QUIET) {
        char b[96];
        snprintf(b, sizeof(b), "Too quiet: the sweep was only %.0f dB above the noise. Turn it up?", (double)s_res->snr_db);
        finish(MEASURE_FAILED, b);
    } else {
        s_new = true;
        finish(MEASURE_DONE, s_res->rec_peak >= 0.99f ? "The microphone clipped: measure quieter." : "");
    }
    vTaskDelete(NULL);
}

bool measure_start(float level_db, int out)
{
    if (s_state == MEASURE_RECORDING || s_state == MEASURE_ANALYSING) return false;
    s_level = level_db; s_out = out;
    s_pct = 0; s_msg[0] = 0;
    s_state = MEASURE_RECORDING;
    if (xTaskCreatePinnedToCore(measure_task, "measure", 6144, NULL, 2, NULL, 0) != pdPASS) {
        s_state = MEASURE_FAILED;
        strlcpy(s_msg, "Couldn't start the measurement.", sizeof(s_msg));
        return false;
    }
    return true;
}

int measure_status(int *pct, char *msg, int n)
{
    if (pct) *pct = s_pct;
    if (msg && n > 0) strlcpy(msg, s_msg, (size_t)n);
    return s_state;
}

bool measure_result(meas_result_t *r)
{
    if (!s_new || !s_res) return false;
    *r = *s_res;
    s_new = false;
    return true;
}
