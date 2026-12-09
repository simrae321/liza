/* The USB microphone: see mic.h.
 *
 * The driver's own task tells us of a microphone (its driver callback) and of its sound (its device
 * callback); both only post to a queue. Our task, mic_task, opens it, chooses its format (48 kHz if
 * it has it; 16-bit, else 24), starts it, and reads its sound whenever the driver has 10 ms or more,
 * as mono float straight to the analyser (rta.c), once it's set up for the microphone's rate. Every
 * format the microphone offers goes to the log the first time. (From Humble.) */
#include "mic.h"
#include "pcm.h"
#include "rta.h"
#include "measure.h"
#include "usb_core.h"
#include <inttypes.h>
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "usb/uac_host.h"

static const char *TAG = "mic";

typedef struct {
    bool device;                         /* a device event (else the driver's: one found) */
    uint8_t addr, iface;
    uac_host_driver_event_t devt;
    uac_host_device_handle_t h;
    uac_host_device_event_t ev;
} mev_t;

static QueueHandle_t s_q;
static uac_host_device_handle_t s_mic;
static mic_info_t s_info;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t s_buf[2048];              /* (the mic task's; not on its stack) */
static float s_fbuf[1024];
static int s_sb = 2, s_ch = 1;           /* the stream: bytes a sample, channels */
volatile int g_rta_rate;                 /* the rate the analyser is set up for (its task sets it) */

static void driver_cb(uint8_t addr, uint8_t iface, const uac_host_driver_event_t event, void *arg)
{
    (void)arg;
    mev_t m = { .device = false, .addr = addr, .iface = iface, .devt = event };
    xQueueSend(s_q, &m, 0);
}

static void device_cb(uac_host_device_handle_t h, const uac_host_device_event_t event, void *arg)
{
    (void)arg;
    if (event == UAC_HOST_DEVICE_EVENT_RX_DONE) {        /* (one waiting is enough: the reader takes all there is) */
        if (uxQueueMessagesWaiting(s_q) > 4) return;
    }
    mev_t m = { .device = true, .h = h, .ev = event };
    xQueueSend(s_q, &m, 0);
}

static bool rate_ok(const uac_host_dev_alt_param_t *p, uint32_t want)
{
    if (p->sample_freq_type == 0) return p->sample_freq_lower <= want && want <= p->sample_freq_upper;
    for (int i = 0; i < p->sample_freq_type && i < UAC_FREQ_NUM_MAX; i++) if (p->sample_freq[i] == want) return true;
    return false;
}

/* the rate to ask for: 48 kHz, else 44.1, 32 or 16; else the highest it has up to 48 kHz */
static uint32_t best_rate(const uac_host_dev_alt_param_t *p)
{
    static const uint32_t pref[] = { 48000, 44100, 32000, 16000 };
    for (int i = 0; i < 4; i++) if (rate_ok(p, pref[i])) return pref[i];
    if (p->sample_freq_type == 0) return p->sample_freq_upper < 48000 ? p->sample_freq_upper : 48000;
    uint32_t r = 0;
    for (int i = 0; i < p->sample_freq_type && i < UAC_FREQ_NUM_MAX; i++)
        if (p->sample_freq[i] <= 48000 && p->sample_freq[i] > r) r = p->sample_freq[i];
    return r ? r : p->sample_freq[0];
}

static void open_mic(uint8_t addr, uint8_t iface)
{
    if (s_mic) { ESP_LOGW(TAG, "a second microphone: left alone"); return; }
    const uac_host_device_config_t cfg = {
        .addr = addr,
        .iface_num = iface,
        .buffer_size = 19200,            /* 100 ms of 48 kHz stereo 16-bit */
        .buffer_threshold = 1920,        /* told when there's 10 ms or more */
        .callback = device_cb,
        .callback_arg = NULL,
    };
    uac_host_device_handle_t h = NULL;
    if (uac_host_device_open(&cfg, &h) != ESP_OK) { ESP_LOGE(TAG, "couldn't open the microphone"); return; }
    uac_host_dev_info_t info;
    uac_host_get_device_info(h, &info);
    char name[40] = "";
    for (int i = 0; i < (int)sizeof(name) - 1 && info.iProduct[i]; i++) name[i] = info.iProduct[i] < 128 ? (char)info.iProduct[i] : '?';
    ESP_LOGI(TAG, "microphone \"%s\" (%04X:%04X), interface %d, %d format(s):", name, info.VID, info.PID, iface, info.iface_alt_num);
    int best = -1, best_score = -1;
    uac_host_dev_alt_param_t bp = { 0 };
    for (int alt = 1; alt <= info.iface_alt_num; alt++) {
        uac_host_dev_alt_param_t p;
        if (uac_host_get_device_alt_param(h, alt, &p) != ESP_OK) continue;
        if (p.sample_freq_type == 0) ESP_LOGI(TAG, "  %d: PCM %d-bit in %d bytes, %d channel(s), %" PRIu32 "-%" PRIu32 " Hz", alt,
                                             p.bit_resolution, p.subframe_size, p.channels, p.sample_freq_lower, p.sample_freq_upper);
        else {
            char rates[96] = "";
            for (int i = 0; i < p.sample_freq_type && i < UAC_FREQ_NUM_MAX; i++) {
                const size_t l = strlen(rates);
                snprintf(rates + l, sizeof(rates) - l, "%s%" PRIu32, i ? ", " : "", p.sample_freq[i]);
            }
            ESP_LOGI(TAG, "  %d: PCM %d-bit in %d bytes, %d channel(s), %s Hz", alt, p.bit_resolution, p.subframe_size, p.channels, rates);
        }
        if (p.format != 1 || p.channels < 1 || p.channels > 2 || (p.bit_resolution != 16 && p.bit_resolution != 24)) continue;
        const uint32_t br = best_rate(&p);
        const int score = (br >= 44100 ? 8 : br >= 16000 ? 4 : 0) + (p.bit_resolution == 16 ? 2 : 0) + (p.channels == 1 ? 1 : 0);
        if (score > best_score) { best_score = score; best = alt; bp = p; }
    }
    if (best < 0) { ESP_LOGE(TAG, "no format it can use"); uac_host_device_close(h); return; }
    const uint32_t rate = best_rate(&bp);
    const uac_host_stream_config_t sc = { .channels = bp.channels, .bit_resolution = bp.bit_resolution, .sample_freq = rate, .flags = 0 };
    s_sb = bp.subframe_size ? bp.subframe_size : (bp.bit_resolution + 7) / 8;
    s_ch = bp.channels;
    if (uac_host_device_start(h, &sc) != ESP_OK) { ESP_LOGE(TAG, "the microphone wouldn't start"); uac_host_device_close(h); return; }
    ESP_LOGI(TAG, "listening: %" PRIu32 " Hz, %d-bit, %d channel(s)", rate, bp.bit_resolution, bp.channels);
    taskENTER_CRITICAL(&s_mux);
    s_mic = h;
    s_info.connected = true;
    memcpy(s_info.name, name, sizeof(name));
    s_info.rate = (int)rate;
    s_info.bits = bp.bit_resolution;
    s_info.channels = bp.channels;
    taskEXIT_CRITICAL(&s_mux);
}

static void mic_task(void *arg)
{
    (void)arg;
    if (usb_core_start() != ESP_OK) { ESP_LOGE(TAG, "no USB host"); vTaskDelete(NULL); }
    const uac_host_driver_config_t dc = {
        .create_background_task = true,
        .task_priority = 5,
        .stack_size = 4096,
        .core_id = 0,
        .callback = driver_cb,
        .callback_arg = NULL,
    };
    if (uac_host_install(&dc) != ESP_OK) { ESP_LOGE(TAG, "the USB audio driver didn't start"); vTaskDelete(NULL); }
    ESP_LOGI(TAG, "waiting for a USB microphone");
    for (;;) {
        mev_t m;
        if (xQueueReceive(s_q, &m, portMAX_DELAY) != pdTRUE) continue;
        if (!m.device) {
            if (m.devt == UAC_HOST_DRIVER_EVENT_RX_CONNECTED) open_mic(m.addr, m.iface);
            continue;
        }
        if (m.h != s_mic) continue;
        if (m.ev == UAC_HOST_DEVICE_EVENT_RX_DONE) {
            uint32_t n = 0;
            do {
                n = 0;
                if (uac_host_device_read(s_mic, s_buf, sizeof(s_buf), &n, 0) != ESP_OK) break;
                if (n && g_rta_rate == s_info.rate) {
                    const int m = pcm_to_float(s_buf, (int)n, s_sb, s_ch, s_fbuf, 1024);
                    rta_feed(s_fbuf, m);
                    measure_feed(s_fbuf, m, s_info.rate);   /* (only while a measurement records) */
                }
            } while (n == sizeof(s_buf));
        } else if (m.ev == UAC_HOST_DRIVER_EVENT_DISCONNECTED) {
            ESP_LOGI(TAG, "the microphone was unplugged");
            taskENTER_CRITICAL(&s_mux);
            s_mic = NULL;
            s_info.connected = false;
            taskEXIT_CRITICAL(&s_mux);
            uac_host_device_close(m.h);
        } else if (m.ev == UAC_HOST_DEVICE_EVENT_TRANSFER_ERROR) {
            ESP_LOGW(TAG, "a transfer error from the microphone");
        }
    }
}

void mic_start(void)
{
    s_q = xQueueCreate(16, sizeof(mev_t));
    /* (core 0, above the screen's work but below the sound's task on core 1) */
    xTaskCreatePinnedToCore(mic_task, "mic", 4096, NULL, 6, NULL, 0);
}

void mic_info(mic_info_t *out)
{
    taskENTER_CRITICAL(&s_mux);
    *out = s_info;
    taskEXIT_CRITICAL(&s_mux);
}
