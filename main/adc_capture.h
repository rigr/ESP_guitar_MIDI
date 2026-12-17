#pragma once
#include <stdint.h>
#include "esp_err.h"
#include "axon_core.h"

#define AX_NSTR 6

typedef struct {
    volatile uint32_t conversions;          /* conversions since last stats read          */
    volatile uint32_t overflows;            /* ADC DMA pool overflows (data lost)         */
    volatile int16_t  raw_min[AX_NSTR];     /* min / max raw value (0..4095) per string   */
    volatile int16_t  raw_max[AX_NSTR];
} adc_stats_t;

/* Configure ADC1 continuous mode, set the per-string sample rates in 'ax' and start
 * the capture task (core 1).  Samples are fed to axon_push().                          */
esp_err_t adc_capture_start(axon_t *ax);

/* Copy statistics and reset them (for the bring-up log). */
void adc_capture_stats_take(adc_stats_t *out);
