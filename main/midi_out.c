#include "midi_out.h"
#include "sdkconfig.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"

#define MIDI_UART   UART_NUM_1
static const char *TAG = "midi";

typedef struct { uint8_t b[3]; uint8_t n; } midi_msg_t;
static QueueHandle_t s_q;

static void tx_task(void *arg)
{
    (void)arg;
    midi_msg_t m;
    for (;;) {
        if (xQueueReceive(s_q, &m, portMAX_DELAY) == pdTRUE)
            uart_write_bytes(MIDI_UART, (const char *)m.b, m.n);
    }
}

static void post(uint8_t s, uint8_t d1, uint8_t d2, uint8_t n)
{
    midi_msg_t m = { {s, d1, d2}, n };
    /* never block the audio task; drop the message if the queue is full */
    if (xQueueSend(s_q, &m, 0) != pdTRUE) ESP_EARLY_LOGW(TAG, "MIDI queue full, message dropped");
}

void midi_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = 31250,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(MIDI_UART, 256, 1024, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(MIDI_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(MIDI_UART, CONFIG_AX_PIN_MIDI_TX, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    s_q = xQueueCreate(256, sizeof(midi_msg_t));
    configASSERT(s_q);
    xTaskCreate(tx_task, "midi_tx", 3072, NULL, 5, NULL);
}

void midi_note_on(int ch, int note, int vel)  { post(0x90 | (ch & 15), note & 127, vel & 127, 3); }
void midi_note_off(int ch, int note)          { post(0x80 | (ch & 15), note & 127, 0, 3); }
void midi_pitch_bend(int ch, int v)
{
    if (v < 0) v = 0;
    if (v > 16383) v = 16383;
    post(0xE0 | (ch & 15), v & 127, (v >> 7) & 127, 3);
}

void midi_all_notes_off(int first_ch, int count)
{
    for (int c = first_ch; c < first_ch + count; c++) post(0xB0 | (c & 15), 123, 0, 3);
}

/* RPN 0 = pitch bend sensitivity, so a synth follows our bend range */
void midi_setup_channels(int first_ch, int count, int bend_range_semitones)
{
    for (int c = first_ch; c < first_ch + count; c++) {
        uint8_t st = 0xB0 | (c & 15);
        post(st, 101, 0, 3);  post(st, 100, 0, 3);
        post(st, 6, bend_range_semitones & 127, 3); post(st, 38, 0, 3);
        post(st, 101, 127, 3); post(st, 100, 127, 3);
        post(0xE0 | (c & 15), 0, 64, 3);                 /* bend centre */
    }
}
