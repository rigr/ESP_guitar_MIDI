/*
 * axon_core.h  --  Guitar pitch tracker, 6 strings, one MIDI channel per string.
 *
 * Re-implementation of the signal chain found in the AX100 MkII firmware V7.28
 * (see AX100_Analyse document), written from scratch for the ESP32-S3.
 * No hardware dependencies: feed it samples, it calls back with MIDI events.
 *
 * Two detection paths:
 *   1. Zero-crossing + adaptive resonator (original-style, continuous pitch bend)
 *   2. Candidate-lag correlator (primary for note-on: ~10 ms mean latency, high accuracy)
 *
 * Signal chain per string (all at that string's own sample rate):
 *   x -> DC blocker -> | peak envelope (decaying)                      -> note on/off, velocity
 *                      | circular buffer + candidate correlator        -> fast note-on
 *                      | 2-pole resonant low-pass (string specific)     -> d
 *   d -> zero-crossing detector with linear interpolation (1/256 sample)
 *     -> slope qualification -> period -> pitch (1/256 semitone)
 *     -> note state machine (note-on, note change, pitch bend, note-off)
 */
#ifndef AXON_CORE_H
#define AXON_CORE_H
#include <stdint.h>
#include <stdbool.h>

#define AXON_NSTR      6
#define AX_CAND_BUFSZ  256   /* ring buffer samples (covers lowest E period + window) */
#define AX_CAND_NFRET  25    /* frets 0..24 */

typedef enum { AXON_NOTE_OFF = 0, AXON_NOTE_ON = 1, AXON_BEND = 2 } axon_evt_t;

/* value: NOTE_ON/OFF -> note number (0..127), BEND -> 14 bit value (0..16383, centre 8192)
 * vel  : NOTE_ON velocity (1..127), else 0                                                */
typedef void (*axon_event_cb)(void *ctx, int string, axon_evt_t type, int value, int vel);

/* decaying slope maxima of a zero-crossing detector (both polarities) */
typedef struct { float r1, r2, f1, f2; } axon_slope_t;

/* candidate-lag correlator state (one per string) */
typedef struct {
    float   buf[AX_CAND_BUFSZ];
    int     wi;                          /* next write index */
    int     filled;                      /* samples written (capped at BUFSZ) */
    float   lag[AX_CAND_NFRET];          /* period in samples for frets 0..24 */
    int     last_k;                      /* last winning fret, or -1 */
    int     conf_cnt;                    /* consecutive confirmations of last_k */
    uint32_t last_eval_n;                /* sample index of last evaluation */
    uint32_t onset_n;                    /* sample index when envelope crossed gate */
    bool    armed;                       /* true after onset, until note-on or timeout */
} axon_cand_t;

typedef struct {
    float   fs;              /* sample rate of this string's stream in Hz               */
    /* --- filters --- */
    float   hp_x1, hp_y1, hp_r;
    float   a1, a2, g;       /* resonator: d = g*x + a1*d1 + a2*d2                      */
    float   d1, d2;
    float   env, env_decay;  /* fast peak envelope                                      */
    float   env_lp;          /* slow reference of envelope (for re-trigger detection)   */
    float   env_lp_k;
    float   pk, pk_decay;    /* recent peak (for note off)                              */
    /* --- zero crossing --- */
    uint32_t n;              /* sample counter                                          */
    float   d_prev;
    axon_slope_t sk;                             /* slope qualification, fundamental path */
    uint32_t t_r_prev, t_f_prev;                 /* last accepted crossing, 1/256 smp   */
    bool    have_r, have_f;
    int32_t p_hist_r, p_hist_f;                  /* last pitch estimate per polarity    */
    bool    ph_r_ok, ph_f_ok;
    uint32_t last_xing_n;
    /* --- harmonic (early) path: wide band-pass, short periods -> crossings arrive sooner --- */
    float    h_b0, h_a1, h_a2;                   /* band-pass biquad coefficients           */
    float    h_x1, h_x2, h_y1, h_y2, h_prev;
    axon_slope_t hk;
    uint32_t ht_r, ht_f; bool hhave_r, hhave_f;  /* last accepted harmonic crossing         */
    int32_t  hper_r, hper_f;                     /* last harmonic period per polarity       */
    int32_t  ph_est; uint32_t ph_est_n;          /* validated harmonic period (1/256 smp)   */
    int32_t  early_p[2]; int early_i, early_cnt; /* harmonic-confirmed pitch estimates      */
    /* --- pitch --- */
    int32_t pitch;           /* latest validated pitch, 1/256 semitone                  */
    uint32_t pitch_n;        /* sample index when 'pitch' was produced                  */
    int     stable_cnt;
    int32_t ph[4]; int ph_i, ph_cnt;             /* last pitch estimates                   */
    /* --- note state --- */
    bool    on;
    int     note;
    int     cand_note, cand_cnt;
    int     last_bend; float bend_p; int32_t last_stable; bool last_stable_ok; uint32_t last_valid_n;
    uint32_t last_bend_n;
    uint32_t on_n;
    float   vel_peak;
    float   fmin, fmax;      /* accepted fundamental range                              */
    /* adaptive resonator (extension, not in the original) */
    float   fc_cur, fc_target, fc_def, q_def;
    float   fc_ref; bool fc_moving;
    /* candidate correlator */
    axon_cand_t cand;
} axon_string_t;

typedef struct {
    axon_string_t s[AXON_NSTR];
    axon_event_cb cb;
    void *ctx;
    /* tunable parameters */
    float on_thresh;         /* envelope needed for note-on (full scale = 1.0)          */
    float off_ratio;         /* note-off when env < off_ratio * recent peak             */
    float off_abs;           /* ... or below this absolute level                        */
    float bend_range_semi;   /* semitones for +/- full pitch bend                       */
    float tuning_cents;      /* global tuning offset                                    */
    float vel_floor_db, vel_ceil_db;
    float retrig_ratio;      /* re-pluck: env > ratio * slow envelope (default 1.6)       */
    int   bend_deadband;     /* min change in pitch-bend steps before a message is sent    */
    bool  early_detect;      /* harmonic confirmation / early note start (default on)    */
    int   early_snap;        /* early start only if within +-snap/256 semitone of a note centre (64 = 25 cent) */
    float harm_ratio;        /* harmonic band centre = harm_ratio * f0 (default 2.0)     */
    float harm_q;            /* Q of the harmonic band-pass (default 1.5)                */
    bool  adaptive;          /* resonator follows the detected pitch (default on)        */
    float adapt_ratio;       /* resonator centre = adapt_ratio * detected f0             */
    float adapt_q;           /* resonator Q while adapting                               */
    /* candidate correlator parameters */
    bool  use_cand;          /* primary note-on via candidate-lag correlator (default on) */
    float cand_wf;           /* window length as fraction of period (default 1.0)        */
    float cand_thr;          /* normalised correlation threshold (default 0.90)          */
    int   cand_confirm;      /* consecutive matching evaluations required (default 2)    */
    float cand_step_ms;      /* evaluation interval in ms (default 1.0)                   */
    float cand_gate;         /* envelope gate to arm the correlator (default 0.03)       */
} axon_t;

/* fs_low : scan rate of strings 0..3 (E A D G); strings 4,5 (B e) run at 2*fs_low
 * (as in the original).  Pass different rates via axon_set_rate() if desired.         */
void axon_init(axon_t *a, float fs_low, axon_event_cb cb, void *ctx);
void axon_set_rate(axon_t *a, int string, float fs);
/* feed one sample of string 'str', normalised to -1..+1 */
void axon_push(axon_t *a, int str, float x);
/* helper: pitch (1/256 semitone) for a frequency */
int32_t axon_freq_to_pitch(float hz, float tuning_cents);

#endif
