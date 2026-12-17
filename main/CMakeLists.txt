idf_component_register(SRCS "main.c" "adc_capture.c" "midi_out.c"
                       INCLUDE_DIRS "."
                       REQUIRES axon_core driver esp_adc esp_timer)
