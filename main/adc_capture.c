/*
 * ADC1 continuous capture for six strings.
 *
 * The ADC scans a fixed pattern of 8 slots (e B G D e B A E) at 64 kS/s in total, so
 *   strings E, A, D, G are sampled at  64000/8     =  8 kHz,
 *   strings B, e       are sampled at 2*64000/8    = 16 kHz, evenly spaced (4 slots apart).
 * Results carry their channel number, so each conversion is routed to the right
 * string independent of the slot order; the string rate follows from how often its
 * channel occurs in the pattern.
 *
 * If the driver rejects repeated channels in one pattern, a 6-slot fallback pattern
 * (each channel once, 8 kHz per string) is used.
 */
#include "adc_capture.h"
#include "sdkconfig.h"
#include "esp_adc/adc_continuous.h"
#include "soc/soc_caps.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "adc";

static const int k_pin[AX_NSTR] = {
    CONFIG_AX_PIN_STR0, CONFIG_AX_PIN_STR1, CONFIG_AX_PIN_STR2,
    CONFIG_AX_PIN_STR3, CONFIG_AX_PIN_STR4, CONFIG_AX_PIN_STR5,
};

typedef struct { const uint8_t *slots; int n; uint32_t fs_total; const char *name; } pattern_t;
static const uint8_t SLOTS_A[8] = {5, 4, 3, 2, 5, 4, 1, 0};   /* e B G D e B A E  (string index, 0 = low E) */
static const uint8_t SLOTS_B[6] = {5, 4, 3, 2, 1, 0};         /* fallback: each string once                 */
static const pattern_t PATTERNS[] = {
    { SLOTS_A, 8, 64000, "8 slots, high strings twice, 64 kS/s" },
    { SLOTS_B, 6, 48000, "6 slots fallback, 48 kS/s"            },
};

#define FRAME_BYTES   512                 /* 128 conversions = 2 ms at 64 kS/s */
#define READ_BYTES    2048

static adc_continuous_handle_t s_handle;
static axon_t *s_ax;
static int8_t  s_ch_to_str[16];           /* ADC1 channel -> string index or -1 */
static int     s_str_ch[AX_NSTR];
static adc_stats_t s_stats;

static bool IRAM_ATTR on_pool_ovf(adc_continuous_handle_t h, const adc_continuous_evt_data_t *e, void *u)
{
    (void)h; (void)e; (void)u;
    s_stats.overflows++;
    return false;
}

static esp_err_t resolve_channels(void)
{
    memset(s_ch_to_str, -1, sizeof s_ch_to_str);
    for (int i = 0; i < AX_NSTR; i++) {
        adc_unit_t unit; adc_channel_t ch;
        esp_err_t e = adc_continuous_io_to_channel(k_pin[i], &unit, &ch);
        if (e != ESP_OK || unit != ADC_UNIT_1) {
            ESP_LOGE(TAG, "GPIO%d is not an ADC1 pin", k_pin[i]);
            return ESP_ERR_INVALID_ARG;
        }
        s_str_ch[i] = (int)ch;
        s_ch_to_str[ch & 15] = (int8_t)i;
        ESP_LOGI(TAG, "string %d: GPIO%d = ADC1_CH%d", i + 1, k_pin[i], (int)ch);
    }
    return ESP_OK;
}

static esp_err_t try_pattern(const pattern_t *p)
{
    adc_continuous_handle_cfg_t hc = { .max_store_buf_size = 8192, .conv_frame_size = FRAME_BYTES };
    esp_err_t e = adc_continuous_new_handle(&hc, &s_handle);
    if (e != ESP_OK) return e;

    adc_digi_pattern_config_t pat[SOC_ADC_PATT_LEN_MAX];
    memset(pat, 0, sizeof pat);
    int cnt[AX_NSTR] = {0};
    for (int i = 0; i < p->n; i++) {
        int str = p->slots[i];
        pat[i].atten     = ADC_ATTEN_DB_12;
        pat[i].channel   = s_str_ch[str];
        pat[i].unit      = ADC_UNIT_1;
        pat[i].bit_width = ADC_BITWIDTH_12;
        cnt[str]++;
    }
    adc_continuous_config_t dc = {
        .pattern_num    = p->n,
        .adc_pattern    = pat,
        .sample_freq_hz = p->fs_total,
        .conv_mode      = ADC_CONV_SINGLE_UNIT_1,
        .format         = ADC_DIGI_OUTPUT_FORMAT_TYPE2,
    };
    e = adc_continuous_config(s_handle, &dc);
    if (e != ESP_OK) {
        adc_continuous_deinit(s_handle);
        s_handle = NULL;
        return e;
    }
    for (int i = 0; i < AX_NSTR; i++) {
        float fs = (float)p->fs_total / (float)p->n * (float)cnt[i];
        axon_set_rate(s_ax, i, fs);
        ESP_LOGI(TAG, "string %d sample rate %.0f Hz", i + 1, fs);
    }
    return ESP_OK;
}

static void capture_task(void *arg)
{
    (void)arg;
    static uint8_t buf[READ_BYTES];
    const float scale = 1.0f / 2048.0f;
    for (;;) {
        uint32_t len = 0;
        esp_err_t r = adc_continuous_read(s_handle, buf, sizeof buf, &len, 1000);
        if (r == ESP_ERR_TIMEOUT) { ESP_LOGW(TAG, "no ADC data for 1 s"); continue; }
        if (r != ESP_OK && len == 0) { ESP_LOGW(TAG, "adc read: %s", esp_err_to_name(r)); continue; }
        for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= len; i += SOC_ADC_DIGI_RESULT_BYTES) {
            const adc_digi_output_data_t *p = (const adc_digi_output_data_t *)&buf[i];
            unsigned ch = p->type2.channel, raw = p->type2.data;
            int str = s_ch_to_str[ch & 15];
            if (str < 0 || p->type2.unit != 0) continue;           /* not one of ours */
            if ((int16_t)raw < s_stats.raw_min[str]) s_stats.raw_min[str] = (int16_t)raw;
            if ((int16_t)raw > s_stats.raw_max[str]) s_stats.raw_max[str] = (int16_t)raw;
            axon_push(s_ax, str, ((float)raw - 2048.0f) * scale);
            s_stats.conversions++;
        }
    }
}

void adc_capture_stats_take(adc_stats_t *out)
{
    *out = s_stats;
    s_stats.conversions = 0;
    for (int i = 0; i < AX_NSTR; i++) { s_stats.raw_min[i] = 4095; s_stats.raw_max[i] = 0; }
}

esp_err_t adc_capture_start(axon_t *ax)
{
    s_ax = ax;
    for (int i = 0; i < AX_NSTR; i++) { s_stats.raw_min[i] = 4095; s_stats.raw_max[i] = 0; }
    esp_err_t e = resolve_channels();
    if (e != ESP_OK) return e;

    e = ESP_FAIL;
    for (size_t k = 0; k < sizeof PATTERNS / sizeof PATTERNS[0]; k++) {
        e = try_pattern(&PATTERNS[k]);
        if (e == ESP_OK) { ESP_LOGI(TAG, "pattern: %s", PATTERNS[k].name); break; }
        ESP_LOGW(TAG, "pattern '%s' rejected: %s", PATTERNS[k].name, esp_err_to_name(e));
    }
    if (e != ESP_OK) return e;

    adc_continuous_evt_cbs_t cbs = { .on_pool_ovf = on_pool_ovf };
    ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(s_handle, &cbs, NULL));
    ESP_ERROR_CHECK(adc_continuous_start(s_handle));
    xTaskCreatePinnedToCore(capture_task, "ax_adc", 6144, NULL, configMAX_PRIORITIES - 2, NULL, 1);
    return ESP_OK;
}
