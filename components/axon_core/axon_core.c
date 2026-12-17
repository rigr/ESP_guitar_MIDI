/*
 * axon_core.c -- see axon_core.h.  Plain C99, float math (ESP32-S3 has an FPU).
 *
 * Constants marked [FW] were read from the original firmware (AX100II V7.28):
 *   - resonator coefficients (Q31 pairs at ROM 0x8013FFD0..0x8013FFFF)
 *   - envelope decay factors (Q31 at ROM 0x8013FFB8..0x8013FFCC)
 *   - slope tracker decays 11/16 and 1/2 (code at 0x80107FF0..0x80108550)
 *   - pitch consistency thresholds 140 and 190 (1/256 semitone)
 * Constants marked [ASSUME] are my choices because the data was not in the dump.
 */
#include "axon_core.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

/* [FW] Q31 resonator coefficients  d[n] = 4*(mulhi(d[n-1],K1) - mulhi(d[n-2],K2)) - x[n]
 *      => a1 = 2*K1/2^31, a2 = -2*K2/2^31                                                */
static const uint32_t FW_K1[6] = {0x78000000u,0x76000000u,0x70000000u,0x6c000000u,0x751172efu,0x71b37c99u};
static const uint32_t FW_K2[6] = {0x39000000u,0x38000000u,0x34000000u,0x32000000u,0x373d8e00u,0x3506e5cdu};
/* [FW] envelope decay per sample (Q31) */
static const uint32_t FW_ENVDEC[6] = {0x7fa80000u,0x7f900000u,0x7f780000u,0x7f500000u,0x7f940000u,0x7f800000u};
/* [ASSUME] original scan rate (strings 0-3) and 2x for strings 4,5; derived from the
 * resonator centre frequencies, uncertainty about +-10 %                                  */
#define FW_FS_LOW_ASSUMED 4400.0f
/* [FW] a crossing must be at least 1/SLOPE_OPP as steep as the last opposite-polarity one.
 * The original uses 2. A value of 3 lets more falling flanks pass on the asymmetric low-E wave
 * (low E 67 -> 57 ms, A 42.5 -> 44.9 ms, mean 33.6 -> 31.7 ms in the synthetic test).        */
#ifndef SLOPE_OPP
#define SLOPE_OPP 2.0f
#endif
#ifndef ADAPT_STEP
#define ADAPT_STEP 8u      /* filter update interval, samples (power of 2) */
#endif
#ifndef ADAPT_GAIN
#define ADAPT_GAIN 0.35f   /* easing per update */
#endif
#ifndef MOVE_WIN
#define MOVE_WIN 32u       /* movement detector window, samples (power of 2) */
#endif
#ifndef MOVE_THR
#define MOVE_THR 0.025f
#endif

/* open string fundamentals, standard tuning E A D G B E, used for the accepted range */
static const float OPEN_HZ[6] = {82.41f,110.00f,146.83f,196.00f,246.94f,329.63f};

static void harm_design(const axon_t *a, axon_string_t *s, float fc);

int32_t axon_freq_to_pitch(float hz, float tuning_cents)
{
    float midi = 69.0f + 12.0f * log2f(hz / 440.0f) + tuning_cents / 100.0f;
    return (int32_t)lrintf(midi * 256.0f);
}

void axon_set_rate(axon_t *a, int i, float fs)
{
    axon_string_t *s = &a->s[i];
    float fs_orig = FW_FS_LOW_ASSUMED * (i >= 4 ? 2.0f : 1.0f);
    float k = fs_orig / fs;                       /* time scale factor original -> new */
    float a1o = 2.0f * (float)FW_K1[i] / 2147483648.0f;
    float a2o = -2.0f * (float)FW_K2[i] / 2147483648.0f;
    float r_o = sqrtf(-a2o);
    float th_o = acosf(a1o / (2.0f * r_o));
    float r = powf(r_o, k);
    float th = th_o * k;
    s->fs = fs;
    s->a1 = 2.0f * r * cosf(th);
    s->a2 = -r * r;
    s->g  = 1.0f - s->a1 - s->a2;                  /* unity DC gain */
    float c = (float)FW_ENVDEC[i] / 2147483648.0f;
    s->env_decay = powf(c, k);
    s->env_lp_k  = 1.0f - expf(-1.0f / (fs * 0.020f));   /* 20 ms  [ASSUME] */
    s->pk_decay  = expf(-1.0f / (fs * 0.080f));          /* 80 ms [ASSUME] */
    s->hp_r      = expf(-2.0f * 3.14159265f * 25.0f / fs);
    s->fc_def = th_o * k / (2.0f * 3.14159265f) * fs;    /* default centre in Hz  */
    s->fc_cur = s->fc_target = s->fc_def;
    harm_design(a, s, s->fc_def);
    s->fmin = OPEN_HZ[i] * 0.80f;                        /* ~ down to a whole tone below  */
    s->fmax = OPEN_HZ[i] * 4.20f;                        /* 24 frets + margin             */
    /* candidate lags: period in samples for frets 0..24 */
    for (int k = 0; k < AX_CAND_NFRET; k++) {
        float f = OPEN_HZ[i] * exp2f((float)k / 12.0f);
        s->cand.lag[k] = fs / f;
    }
    s->cand.wi = 0; s->cand.filled = 0; s->cand.last_k = -1;
    s->cand.conf_cnt = 0; s->cand.last_eval_n = 0; s->cand.onset_n = 0; s->cand.armed = false;
}

void axon_init(axon_t *a, float fs_low, axon_event_cb cb, void *ctx)
{
    memset(a, 0, sizeof *a);
    a->cb = cb; a->ctx = ctx;
    a->on_thresh = 0.015f;        /* -36 dBFS  [ASSUME] */
    a->off_ratio = 0.12f;
    a->off_abs   = 0.006f;
    a->bend_range_semi = 2.0f;
    a->tuning_cents = 0.0f;
    a->retrig_ratio = 1.35f; a->bend_deadband = 96;
    a->early_detect = true; a->early_snap = 64; a->harm_ratio = 2.0f; a->harm_q = 1.5f;
    a->adaptive = true; a->adapt_ratio = 1.0f; a->adapt_q = 1.5f;
    a->vel_floor_db = -42.0f;
    a->vel_ceil_db  = -8.0f;
    /* candidate correlator defaults (match Python prototype Wf=1.0 thr=0.9 conf=2) */
    a->use_cand = true;
    a->cand_wf = 1.0f;
    a->cand_thr = 0.90f;
    a->cand_confirm = 2;
    a->cand_step_ms = 1.0f;
    a->cand_gate = 0.05f;   /* above typical 50 Hz hum residual after HP */
    for (int i = 0; i < AXON_NSTR; i++) axon_set_rate(a, i, fs_low * (i >= 4 ? 2.0f : 1.0f));
}

static int vel_from_peak(const axon_t *a, float pk)
{
    float db = 20.0f * log10f(pk > 1e-6f ? pk : 1e-6f);
    float v = 1.0f + 126.0f * (db - a->vel_floor_db) / (a->vel_ceil_db - a->vel_floor_db);
    if (v < 1.f) { v = 1.f; }
    if (v > 127.f) { v = 127.f; }
    return (int)(v + 0.5f);
}

static int bend_value(const axon_t *a, int32_t dev256)
{
    float v = 8192.0f + (float)dev256 / (a->bend_range_semi * 256.0f) * 8192.0f;
    if (v < 0.f) { v = 0.f; }
    if (v > 16383.f) { v = 16383.f; }
    return (int)(v + 0.5f);
}

/* ---- slope qualification [FW]: a crossing counts only if its slope beats two decaying maxima
 *      of its own polarity and is at least half as steep as the last opposite-polarity one ---- */
static bool slope_accept(axon_slope_t *k, bool rising, float slope)
{
    float *m1 = rising ? &k->r1 : &k->f1;
    float *m2 = rising ? &k->r2 : &k->f2;
    float opp2 = rising ? k->f2 : k->r2;
    *m1 *= 0.6875f;                                   /* 11/16 per crossing */
    if (slope > *m1) {
        *m1 = slope; *m2 *= 0.5f;                     /* 1/2 per accepted crossing */
        if (slope > *m2 && SLOPE_OPP * slope > opp2) { *m2 = slope; return true; }
    }
    return false;
}

/* ---- harmonic band-pass: centre = harm_ratio * current fundamental estimate ---- */
static void harm_design(const axon_t *a, axon_string_t *s, float fc)
{
    float fh = fc * a->harm_ratio;
    if (fh > 0.40f * s->fs) fh = 0.40f * s->fs;
    float w0 = 2.0f * 3.14159265f * fh / s->fs;
    float alpha = sinf(w0) / (2.0f * a->harm_q);
    float a0 = 1.0f + alpha;
    s->h_b0 = alpha / a0;
    s->h_a1 = -2.0f * cosf(w0) / a0;
    s->h_a2 = (1.0f - alpha) / a0;
}

/* a harmonic zero crossing: two consecutive same-polarity periods that agree within 4 %
 * give a validated harmonic period ph_est                                                 */
static void harm_crossing(axon_string_t *s, bool rising, uint32_t t)
{
    bool *have = rising ? &s->hhave_r : &s->hhave_f;
    uint32_t *tp = rising ? &s->ht_r : &s->ht_f;
    int32_t *hp = rising ? &s->hper_r : &s->hper_f;
    if (*have) {
        int32_t P = (int32_t)(t - *tp);
        if (P > 0) {
            if (*hp > 0 && abs(P - *hp) * 25 < P) { s->ph_est = (P + *hp) / 2; s->ph_est_n = s->n; }
            *hp = P;
        }
    }
    *tp = t; *have = true;
}

/* is the fundamental period P0 an integer multiple (1..8) of the fresh harmonic period? */
static bool harmonic_confirm(const axon_string_t *s, int32_t P0)
{
    if (s->ph_est <= 0) return false;
    if ((s->n - s->ph_est_n) > (uint32_t)(0.020f * s->fs) + (uint32_t)(P0 >> 8)) return false;
    int k = (int)((float)P0 / (float)s->ph_est + 0.5f);
    if (k < 1 || k > 8) return false;
    return abs(P0 - k * s->ph_est) * 25 < P0;         /* within 4 % */
}

/* distance of a pitch (1/256 semitone) from the nearest semitone centre is <= tol */
static bool near_semitone(int32_t pitch, int32_t tol)
{
    int32_t frac = pitch & 255;                       /* 0..255, 0 = exactly on a semitone */
    if (frac > 128) frac = 256 - frac;
    return frac <= tol;
}

static void note_start(axon_t *a, int i, int32_t pitch)
{
    axon_string_t *s = &a->s[i];
    int note = (int)((pitch + 128) >> 8);
    if (note < 0 || note > 127) return;
    s->on = true; s->note = note; s->on_n = s->n;
    s->cand_cnt = 0; s->last_bend = 8192; s->last_bend_n = s->n; s->bend_p = (float)pitch; s->last_valid_n = s->n;
    s->pk = s->env;
    a->cb(a->ctx, i, AXON_NOTE_ON, note, vel_from_peak(a, s->vel_peak));
    /* send initial bend if the first note is off-centre */
    int b = bend_value(a, pitch - note * 256);
    if (abs(b - 8192) > 24) { s->last_bend = b; a->cb(a->ctx, i, AXON_BEND, b, 0); }
}

static void note_stop(axon_t *a, int i)
{
    axon_string_t *s = &a->s[i];
    if (!s->on) return;
    s->on = false;
    a->cb(a->ctx, i, AXON_NOTE_OFF, s->note, 0);
    if (s->last_bend != 8192) { s->last_bend = 8192; a->cb(a->ctx, i, AXON_BEND, 8192, 0); }
    s->stable_cnt = 0; s->vel_peak = 0; s->early_cnt = 0; s->ph_est = 0;
    s->cand.armed = false; s->cand.conf_cnt = 0; s->cand.last_k = -1;
}

/* mean of the last 3 estimates if they agree within 'tol' (1/256 semitone) */
static bool last3_stable(const axon_string_t *s, int32_t tol, int32_t *mean)
{
    if (s->ph_cnt < 3) return false;
    int32_t a = s->ph[(s->ph_i + 3) & 3], b = s->ph[(s->ph_i + 2) & 3], c = s->ph[(s->ph_i + 1) & 3];
    int32_t mn = a < b ? a : b; if (c < mn) mn = c;
    int32_t mx = a > b ? a : b; if (c > mx) mx = c;
    if (mx - mn > tol) return false;
    *mean = (a + b + c) / 3;
    return true;
}

/* called for every plausibility-checked pitch value */
static void on_pitch(axon_t *a, int i, int32_t pitch, bool hconf)
{
    axon_string_t *s = &a->s[i];
    s->pitch = pitch; s->pitch_n = s->n; s->last_valid_n = s->n;
    s->fc_target = 440.0f * exp2f(((float)pitch / 256.0f - 69.0f) / 12.0f) * a->adapt_ratio;
    s->ph[s->ph_i & 3] = pitch; s->ph_i = (s->ph_i + 1) & 3; if (s->ph_cnt < 4) s->ph_cnt++;

    /* early start: two harmonic-confirmed estimates that agree within 35 cent */
    if (hconf) { s->early_p[s->early_i & 1] = pitch; s->early_i++; if (s->early_cnt < 2) s->early_cnt++; }
    if (!a->use_cand && a->early_detect && !s->on && s->early_cnt >= 2 && s->env > a->on_thresh &&
        !(a->adaptive && s->fc_moving) &&                 /* a sweeping filter shifts the crossings */
        abs(s->early_p[0] - s->early_p[1]) < 90 &&
        near_semitone(s->early_p[0], a->early_snap) && near_semitone(s->early_p[1], a->early_snap)) {
        int32_t em = (s->early_p[0] + s->early_p[1]) / 2;
        s->last_stable = em; s->last_stable_ok = true;
        note_start(a, i, em);
        return;
    }
    int32_t m3 = pitch;
    if (!last3_stable(s, 60, &m3)) return;               /* wait for three agreeing estimates */
    bool settled = !a->adaptive || (!s->fc_moving && fabsf(s->fc_cur / s->fc_target - 1.0f) < 0.06f);

    if (!s->on) {
        if (!a->use_cand && settled && s->env > a->on_thresh) { s->last_stable = m3; s->last_stable_ok = true; note_start(a, i, m3); }
        return;
    }
    int32_t dev = m3 - s->note * 256;
    float lim = a->bend_range_semi * 256.0f;
    bool jump = s->last_stable_ok && abs(m3 - s->last_stable) > 190;   /* [FW] 190 = 0.74 semitone */
    bool early = (s->n - s->on_n) < (uint32_t)(0.12f * s->fs);
    if (settled && (jump || fabsf((float)dev) > lim || (early && abs(dev) > 166))) {
        int cn = (int)((m3 + 128) >> 8);
        if (cn != s->note) {                               /* hammer-on / pull-off / bend limit */
            a->cb(a->ctx, i, AXON_NOTE_OFF, s->note, 0);
            s->vel_peak = s->env; s->on = false;
            if (s->last_bend != 8192) { s->last_bend = 8192; a->cb(a->ctx, i, AXON_BEND, 8192, 0); }
            s->last_stable = m3;
            note_start(a, i, m3);
            return;
        }
    }
    s->last_stable = m3; s->last_stable_ok = true;
    /* pitch bend: smoothed, with dead band and rate limit */
    s->bend_p += 0.35f * ((float)m3 - s->bend_p);
    int b = bend_value(a, (int32_t)s->bend_p - s->note * 256);
    uint32_t dt = s->n - s->last_bend_n;
    if (abs(b - s->last_bend) >= a->bend_deadband && dt > (uint32_t)(0.005f * s->fs)) {
        s->last_bend = b; s->last_bend_n = s->n;
        a->cb(a->ctx, i, AXON_BEND, b, 0);
    }
}

static void accept_crossing(axon_t *a, int i, bool rising, uint32_t t, float slope)
{
    axon_string_t *s = &a->s[i];
    (void)slope;
    bool *have = rising ? &s->have_r : &s->have_f;
    uint32_t *tp = rising ? &s->t_r_prev : &s->t_f_prev;
    if (*have) {
        int32_t P = (int32_t)(t - *tp);                   /* period in 1/256 samples */
        if (P > 0) {
            float f = s->fs * 256.0f / (float)P;
            if (f >= s->fmin && f <= s->fmax) {
                int32_t cur = axon_freq_to_pitch(f, a->tuning_cents);
                int32_t *hist = rising ? &s->p_hist_r : &s->p_hist_f;
                bool *hok = rising ? &s->ph_r_ok : &s->ph_f_ok;
                /* consistency against the last estimate of either polarity   [FW: |dp|<140] */
                int32_t ref_same  = *hist;
                int32_t ref_other = rising ? s->p_hist_f : s->p_hist_r;
                bool ok_other = rising ? s->ph_f_ok : s->ph_r_ok;
                bool hconf = a->early_detect && harmonic_confirm(s, P);
                bool valid = false; int32_t out = cur;
                if (*hok && abs(cur - ref_same) < 140)      { valid = true; out = (cur + ref_same) / 2; }
                else if (ok_other && abs(cur - ref_other) < 140) { valid = true; out = (cur + ref_other) / 2; }
                else if (hconf) { valid = true; out = cur; }
                *hist = cur; *hok = true;
                if (valid) on_pitch(a, i, out, hconf);
            } else {
                if (rising) s->ph_r_ok = false; else s->ph_f_ok = false;
            }
        }
    }
    *tp = t; *have = true;
    s->last_xing_n = s->n;
}


/* ---- candidate-lag correlator ----
 * Normalised correlation between the newest window of length W and the window
 * lag samples earlier: r = 2*sum(a*b) / sum(a^2+b^2).  Evaluates frets from
 * highest to lowest; first lag that exceeds threshold wins.  Confirmed several
 * times in succession before note-on.  Uses the full waveform (all harmonics),
 * so octave errors are rare.  Measured mean latency ~10 ms on synthetic data.
 */
static float cand_sample(const axon_cand_t *c, float pos)
{
    /* linear interpolation at fractional index (relative to write index) */
    int lo = (int)pos;
    float fr = pos - (float)lo;
    int i0 = (c->wi - 1 - lo + AX_CAND_BUFSZ * 4) % AX_CAND_BUFSZ;
    int i1 = (i0 - 1 + AX_CAND_BUFSZ) % AX_CAND_BUFSZ;   /* older sample */
    return c->buf[i0] * (1.0f - fr) + c->buf[i1] * fr;
}

/* evaluate all candidate frets; return best fret (0..24) or -1 */
static int cand_eval(const axon_t *a, const axon_string_t *s)
{
    const axon_cand_t *c = &s->cand;
    if (c->filled < 20) return -1;
    /* minimum energy per sample to reject noise/hum correlations */
    const float min_e = 0.0010f;   /* reject hum/noise correlations */
    for (int k = AX_CAND_NFRET - 1; k >= 0; k--) {   /* shortest lag first */
        float L = c->lag[k];
        int W = (int)(a->cand_wf * L);
        if (W < 10) W = 10;
        int need = W + (int)(L + 1.0f);
        if (c->filled < need) continue;
        /* both windows must lie after onset (plus a small margin) */
        float age_oldest = (float)(W - 1) + L;
        if ((float)(s->n - c->onset_n) < age_oldest) continue;
        float sum_ab = 0.f, sum_aa = 0.f, sum_bb = 0.f;
        for (int i = 0; i < W; i++) {
            float a_v = cand_sample(c, (float)i);           /* newest = i=0 */
            float b_v = cand_sample(c, (float)i + L);
            sum_ab += a_v * b_v;
            sum_aa += a_v * a_v;
            sum_bb += b_v * b_v;
        }
        float den = sum_aa + sum_bb;
        if (den < (float)W * min_e * 2.0f) continue;   /* both windows too quiet */
        if (sum_aa < (float)W * min_e || sum_bb < (float)W * min_e) continue;
        float r = 2.0f * sum_ab / den;
        if (r > a->cand_thr) return k;
    }
    return -1;
}

static void cand_push(axon_t *a, int i, float y)
{
    axon_string_t *s = &a->s[i];
    axon_cand_t *c = &s->cand;
    c->buf[c->wi] = y;
    c->wi = (c->wi + 1) % AX_CAND_BUFSZ;
    if (c->filled < AX_CAND_BUFSZ) c->filled++;

    /* arm on sustained envelope (not a single noise spike) */
    if (!s->on && !c->armed && s->env > a->cand_gate && s->env > 3.5f * s->env_lp) {
        c->armed = true;
        c->onset_n = s->n;
        c->last_k = -1;
        c->conf_cnt = 0;
        c->last_eval_n = s->n;
    }
    /* disarm if envelope collapsed back to noise before a decision */
    if (c->armed && !s->on && s->env < a->cand_gate * 0.4f) {
        c->armed = false; c->conf_cnt = 0; c->last_k = -1;
        return;
    }
    if (!c->armed || s->on) return;

    /* evaluate every cand_step_ms; require enough post-onset history for at least
     * one period of the *highest* candidate (shortest lag) so noise can't win early */
    uint32_t step = (uint32_t)(a->cand_step_ms * 1e-3f * s->fs);
    if (step < 1) step = 1;
    float min_wait = c->lag[AX_CAND_NFRET - 1] * (a->cand_wf + 1.0f);  /* one short period + window */
    if (min_wait < 0.003f * s->fs) min_wait = 0.003f * s->fs;
    if ((float)(s->n - c->onset_n) < min_wait) return;
    if (s->n - c->last_eval_n < step) return;
    c->last_eval_n = s->n;

    int k = cand_eval(a, s);
    if (k >= 0 && k == c->last_k) {
        c->conf_cnt++;
    } else if (k >= 0) {
        c->last_k = k;
        c->conf_cnt = 1;
    } else {
        c->last_k = -1;
        c->conf_cnt = 0;
    }
    if (c->conf_cnt >= a->cand_confirm) {
        /* fire note-on from candidate */
        float f = OPEN_HZ[i] * exp2f((float)k / 12.0f);
        int32_t pitch = axon_freq_to_pitch(f, a->tuning_cents);
        note_start(a, i, pitch);
        c->armed = false;
        c->conf_cnt = 0;
        /* seed the zero-crossing path so bend tracking starts cleanly */
        s->pitch = pitch;
        s->pitch_n = s->n;
        s->last_valid_n = s->n;
        s->stable_cnt = 3;
        s->ph_cnt = 3;
        s->ph[0] = s->ph[1] = s->ph[2] = pitch;
        s->last_stable = pitch;
        s->last_stable_ok = true;
        s->fc_target = f * a->adapt_ratio;
        s->fc_cur = s->fc_target;
    }
    /* disarm if we waited too long without a decision */
    if (c->armed && (s->n - c->onset_n) > (uint32_t)(0.120f * s->fs)) {
        c->armed = false;
        c->conf_cnt = 0;
        c->last_k = -1;
    }
}

void axon_push(axon_t *a, int i, float x)
{
    axon_string_t *s = &a->s[i];
    s->n++;
    /* DC blocker */
    float y = x - s->hp_x1 + s->hp_r * s->hp_y1;
    s->hp_x1 = x; s->hp_y1 = y;
    /* envelope: [FW] peak hold with exponential decay */
    float ay = fabsf(y);
    s->env = (ay > s->env) ? ay : s->env * s->env_decay;
    s->env_lp += (s->env - s->env_lp) * s->env_lp_k;
    s->pk = (s->env > s->pk) ? s->env : s->pk * s->pk_decay;
    /* candidate-lag correlator (primary note-on path) */
    if (a->use_cand) cand_push(a, i, y);
    /* resonator [FW structure] */
    float d = s->g * y + s->a1 * s->d1 + s->a2 * s->d2;
    s->d2 = s->d1; s->d1 = d;

    /* adaptive resonator: ease centre frequency towards the detected pitch every 16 samples */
    if (a->adaptive && ((s->n & (ADAPT_STEP - 1u)) == 0)) {
        float tgt = s->fc_target;
        if (s->pitch_n == 0) tgt = s->fc_def;                         /* silent: back to default */
        if (tgt < s->fc_def * 0.7f) tgt = s->fc_def * 0.7f;
        s->fc_cur += ADAPT_GAIN * (tgt - s->fc_cur);
        float th = 2.0f * 3.14159265f * s->fc_cur / s->fs;
        if (th > 2.2f) th = 2.2f;
        if ((s->n & (MOVE_WIN - 1u)) == 0) {                                      /* movement detector, ~64 smp */
            s->fc_moving = fabsf(s->fc_cur / (s->fc_ref > 1.f ? s->fc_ref : 1.f) - 1.0f) > MOVE_THR;
            s->fc_ref = s->fc_cur;
        }
        float r = expf(-th / (2.0f * a->adapt_q));
        s->a1 = 2.0f * r * cosf(th); s->a2 = -r * r; s->g = 1.0f - s->a1 - s->a2;
        harm_design(a, s, s->fc_cur);
    }

    /* ---- zero crossing detector with interpolation, slope qualification [FW] ---- */
    float dp = s->d_prev; s->d_prev = d;
    bool rising  = (dp < 0.f && d >= 0.f);
    bool falling = (dp > 0.f && d <= 0.f);
    if (rising || falling) {
        float slope = fabsf(d - dp);
        float frac  = fabsf(dp) / slope;                  /* 0..1 after previous sample */
        uint32_t t  = (s->n - 1u) * 256u + (uint32_t)(frac * 256.0f);
        if (slope_accept(&s->sk, rising, slope)) accept_crossing(a, i, rising, t, slope);
    }
    /* ---- harmonic path: band-pass on the DC-blocked signal, same detector, shorter periods ---- */
    if (a->early_detect) {
        float hy = s->h_b0 * (y - s->h_x2) - s->h_a1 * s->h_y1 - s->h_a2 * s->h_y2;
        s->h_x2 = s->h_x1; s->h_x1 = y; s->h_y2 = s->h_y1; s->h_y1 = hy;
        float hp = s->h_prev; s->h_prev = hy;
        bool hr = (hp < 0.f && hy >= 0.f), hf = (hp > 0.f && hy <= 0.f);
        if (hr || hf) {
            float sl = fabsf(hy - hp);
            float fr = fabsf(hp) / sl;
            uint32_t ht = (s->n - 1u) * 256u + (uint32_t)(fr * 256.0f);
            if (slope_accept(&s->hk, hr, sl)) harm_crossing(s, hr, ht);
        }
    }
    /* forget pitch history if no crossing for a long time (string silent) */
    if (s->n - s->last_xing_n > (uint32_t)(0.060f * s->fs)) {
        s->have_r = s->have_f = false; s->ph_r_ok = s->ph_f_ok = false;
        memset(&s->sk, 0, sizeof s->sk); memset(&s->hk, 0, sizeof s->hk);
        s->hhave_r = s->hhave_f = false; s->hper_r = s->hper_f = 0; s->ph_est = 0; s->early_cnt = 0;
        s->last_xing_n = s->n; s->stable_cnt = 0; s->pitch_n = 0; s->ph_cnt = 0;
    }

    /* ---- onset arming / velocity ---- */
    if (!s->on) {
        if (s->env > a->on_thresh) { if (s->vel_peak < s->env) s->vel_peak = s->env; }
        else if (s->env < a->on_thresh * 0.5f) s->vel_peak = 0.f;
    } else {
        uint32_t held = s->n - s->on_n;
        float per = s->fs / (s->fc_cur > 20.f ? s->fc_cur : 20.f);           /* ~ one period, samples */
        uint32_t lost = (uint32_t)fmaxf(0.030f * s->fs, 3.0f * per);
        /* note off: fast level collapse vs. recent peak, absolute floor, or pitch lost */
        if (held > (uint32_t)(0.008f * s->fs) &&
            (s->env < a->off_abs || s->env < a->off_ratio * s->pk || (s->n - s->last_valid_n) > lost)) {
            note_stop(a, i);
        }
        /* re-pluck of a sounding string: sharp rise vs. slow reference */
        else if (held > (uint32_t)(0.040f * s->fs) && s->env > a->retrig_ratio * s->env_lp && s->env > 3.f * a->on_thresh) {
            int n_old = s->note;
            a->cb(a->ctx, i, AXON_NOTE_OFF, n_old, 0);
            s->on = false; s->vel_peak = s->env; s->stable_cnt = 0; s->ph_cnt = 0; s->last_stable_ok = false; s->early_cnt = 0;
            if (s->last_bend != 8192) { s->last_bend = 8192; a->cb(a->ctx, i, AXON_BEND, 8192, 0); }
            s->env_lp = s->env;
        }
    }
}
