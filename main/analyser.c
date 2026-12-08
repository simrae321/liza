/* The analysis task: see analyser.h. */
#include "analyser.h"
#include "rta.h"
#include "mic.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "analyser";
volatile float g_rta_load;

static void analyser_task(void *arg)
{
    (void)arg;
    for (;;) {
        mic_info_t mi;
        mic_info(&mi);
        if (!mi.connected) g_rta_rate = 0;
        else if (mi.rate != g_rta_rate) {               /* a microphone (again): the analyser for its rate */
            g_rta_rate = 0;
            vTaskDelay(pdMS_TO_TICKS(5));               /* (the feeding stops first) */
            if (rta_init(mi.rate)) {
                g_rta_rate = mi.rate;
                ESP_LOGI(TAG, "analysing at %d Hz: %d-point FFT, a new set every %d samples", mi.rate, rta_n(), rta_hop());
            } else ESP_LOGE(TAG, "not enough memory for the analyser");
        }
        int64_t t0 = esp_timer_get_time();
        int sets = 0;
        while (rta_step()) sets++;
        static int64_t spent, since, spent2, since2;    /* the time it takes: every 2 s for the screen, once a minute in the log */
        const int64_t d = esp_timer_get_time() - t0;
        spent += d; spent2 += d;
        if (!since) since = since2 = t0;
        if (t0 - since2 > 2000000) {
            g_rta_load = (float)spent2 / (float)(t0 - since2);
            spent2 = 0; since2 = t0;
        }
        if (t0 - since > 60000000) {
            ESP_LOGI(TAG, "analysis: %.1f%% of a core (%d-point FFT every %d samples)", 100.0 * (double)spent / (double)(t0 - since),
                     rta_n(), rta_hop());
            spent = 0; since = t0;
        }
        (void)sets;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void analyser_start(void)
{
    xTaskCreatePinnedToCore(analyser_task, "analyser", 4096, NULL, 5, NULL, 1);
}
