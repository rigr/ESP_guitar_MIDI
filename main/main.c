/*
 * AX100-style guitar-to-MIDI converter for ESP32-S3.
 * Six strings -> ADC1 -> pitch tracker (components/axon_core) -> MIDI, channel n = string n.
 */
#include "sdkconfig.h"
#include "adc_capture.h"
#include "midi_out.h"
#include "axon_core.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ax100";
static axon_t s_ax;
static volatile uint8_t s_active;          /* bit n set while string n has a note on */

static void led_update(void)
{
#if CONFIG_AX_PIN_LED >= 0
    gpio_set_level(CONFIG_AX_PIN_LED, s_active ? 1 : 0);
#endif
}

/* called from the capture task for every event; must not block */
static void on_event(void *ctx, int str, axon_evt_t type, int value, int vel)
{
    (void)ctx;
    switch (type) {
    case AXON_NOTE_ON:  midi_note_on(str, value, vel); s_active |= (uint8_t)(1u << str); break;
    case AXON_NOTE_OFF: midi_note_off(str, value);     s_active &= (uint8_t)~(1u << str); break;
    case AXON_BEND:     midi_pitch_bend(str, value);   break;
    }
    led_update();
}

#if CONFIG_AX_STATS_LOG
static void stats_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        adc_stats_t st;
        adc_capture_stats_take(&st);
        ESP_LOGI(TAG, "%u conversions/2s, ADC overflows total %u", (unsigned)st.conversions, (unsigned)st.overflows);
        for (int i = 0; i < AX_NSTR; i++) {
            const axon_string_t *s = &s_ax.s[i];
            ESP_LOGI(TAG, "  string %d: raw %4d..%4d (p-p %4d)  env %.3f  fc %.0f Hz  %s",
                     i + 1, st.raw_min[i], st.raw_max[i], st.raw_max[i] - st.raw_min[i],
                     (double)s->env, (double)s->fc_cur, s->on ? "NOTE ON" : "-");
        }
    }
}
#endif

void app_main(void)
{
    ESP_LOGI(TAG, "AX100-style guitar-to-MIDI, ESP32-S3");

#if CONFIG_AX_PIN_LED >= 0
    gpio_config_t io = { .pin_bit_mask = 1ULL << CONFIG_AX_PIN_LED, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&io);
    led_update();
#endif

    midi_init();
    midi_all_notes_off(0, AX_NSTR);
    midi_setup_channels(0, AX_NSTR, CONFIG_AX_BEND_RANGE_SEMITONES);

    axon_init(&s_ax, 8000.0f, on_event, NULL);
    s_ax.bend_range_semi = (float)CONFIG_AX_BEND_RANGE_SEMITONES;
    s_ax.tuning_cents    = (float)CONFIG_AX_TUNING_CENTS;
    s_ax.on_thresh       = (float)CONFIG_AX_ON_THRESH_MILLI / 1000.0f;
#ifdef CONFIG_AX_EARLY_DETECT
    s_ax.early_detect = true;
#else
    s_ax.early_detect = false;
#endif

    ESP_ERROR_CHECK(adc_capture_start(&s_ax));
    ESP_LOGI(TAG, "running: MIDI channel n = string n (1 = low E), early detect %s",
             s_ax.early_detect ? "on" : "off");

#if CONFIG_AX_STATS_LOG
    xTaskCreate(stats_task, "ax_stats", 4096, NULL, 2, NULL);
#endif
}
