#pragma once
#include <stdint.h>
/* DIN MIDI on UART1.  Channel numbers are 0..15 (MIDI channel 1..16). */
void midi_init(void);
void midi_setup_channels(int first_ch, int count, int bend_range_semitones);
void midi_note_on(int ch, int note, int vel);
void midi_note_off(int ch, int note);
void midi_pitch_bend(int ch, int value14);   /* 0..16383, 8192 = centre */
void midi_all_notes_off(int first_ch, int count);
