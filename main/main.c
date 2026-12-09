/*
 * Liza: an audio spectrum analyser on the ESP32-P4 7" board (Waveshare ESP32-P4-WIFI6-Touch-LCD-7B).
 *
 *   the USB microphone (mic.c) ──> the analyser (core/rta.c, on core 1) ──> the screen (ui.c)
 *   the signal generator (core/gen.c) ──> the sound output (audio_out.c): the 7B's speaker connector
 *                                         and a DAC on the P3 header
 *
 * The screen's set-up, the USB host, the microphone driver and the screen's building blocks come
 * from Humble (and before it Sienna 16).
 */
#include "esp_log.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "board.h"
#include "mic.h"
#include "analyser.h"
#include "audio_out.h"
#include "ui.h"

static const char *TAG = "liza";

static void ram_note(const char *when)
{
    ESP_LOGI(TAG, "internal RAM %s: %u KB free, largest DMA block %u KB; PSRAM %u KB free", when,
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
}

void app_main(void)
{
    ESP_LOGI(TAG, "Liza %s", esp_app_get_description()->version);
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    ram_note("at start");
    lv_display_t *disp = board_display_start();
    if (!disp) ESP_LOGE(TAG, "the screen didn't start");
    if (disp && ui_lock(-1)) {
        ui_start();
        ui_unlock();
        board_brightness(100);
    }
    analyser_start();
    if (!audio_out_start()) ESP_LOGE(TAG, "no sound output: the generator is silent");
    mic_start();                                        /* the USB port: a microphone, whenever one is plugged in */
    ram_note("all started");
}
