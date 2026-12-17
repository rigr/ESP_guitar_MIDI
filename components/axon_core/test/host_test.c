/* host_test.c : synthetic guitar signals -> axon core; reports detection quality */
#include "axon_core.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#define FS_LOW 8000.0f
static const float OPEN[6] = {82.4069f,110.0f,146.8324f,195.9977f,246.9417f,329.6276f};
static const int OPEN_MIDI[6] = {40,45,50,55,59,64};

static double g_std;
typedef struct { int n_on, n_off, n_bend; int note; int vel; double t_on; int bend; int first_note; double first_t; int notes_seen; } Rec;
static Rec R[6]; static double now_s[6];
static double st_sum, st_sq; static int st_n;
static void cb(void *ctx, int st, axon_evt_t t, int v, int vel)
{
    (void)ctx; Rec *r = &R[st];
    if (t == AXON_NOTE_ON) { r->n_on++; r->note = v; r->vel = vel; r->t_on = now_s[st]; if (r->n_on == 1) { r->first_note = v; r->first_t = now_s[st]; } }
    else if (t == AXON_NOTE_OFF) r->n_off++;
    else { r->n_bend++; r->bend = v; }
}
static uint32_t rng = 12345;
static float frand(void) { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) & 0xffff) / 32768.0f - 1.0f; }

/* guitar-like tone: harmonics 1..10, 2nd harmonic often stronger than fundamental on low strings */
static float tone(double t, double f, double ph[10], float amp, float tau, int str, float fs)
{
    float y = 0; (void)ph;
    for (int k = 1; k <= 10; k++) {
        if (f * k > 0.42f * fs) break;          /* analog anti-alias filter */
        float a = 1.0f / powf((float)k, 1.1f);
        if (str < 3 && k == 2) a *= 1.5f;          /* low strings: weak fundamental */
        if (str < 3 && k == 1) a *= 0.6f;
        float dec = expf(-(float)t / (tau / sqrtf((float)k)));
        y += a * dec * sinf((float)(6.2831853 * f * k * t + 0.7 * k));
    }
    return amp * y * 0.45f;
}

static int run_note(int st, float f, float amp, double dur, int verbose, double *lat_ms, double *cents_err, int *note_out, int *vel_out)
{
    axon_t A; axon_init(&A, FS_LOW, cb, NULL); if (getenv("AX_NOEARLY")) A.early_detect = false; if (getenv("AX_HR")) A.harm_ratio = atof(getenv("AX_HR")); if (getenv("AX_HQ")) A.harm_q = atof(getenv("AX_HQ")); if (getenv("AX_SNAP")) A.early_snap = atoi(getenv("AX_SNAP"));
    memset(R, 0, sizeof R); st_sum = st_sq = 0; st_n = 0;
    float fs = FS_LOW * (st >= 4 ? 2.f : 1.f);
    int N = (int)(dur * fs);
    double ph[10] = {0};
    float hum = 0.0f;
    for (int i = 0; i < N; i++) {
        double t = i / fs - 0.020;               /* silence for first 20 ms */
        float x = 0;
        if (t >= 0) {
            float pick = (t < 0.004) ? 0.35f * frand() * (float)(1.0 - t / 0.004) : 0.f;   /* pick noise */
            x = tone(t, f, ph, amp, 1.8f, st, fs) * (1.f - expf(-(float)t / 0.0015f)) + pick * amp;
        }
        x += 0.004f * frand();                    /* noise floor about -48 dBFS rms-ish */
        hum = 0.01f * sinf((float)(6.2831853 * 50.0 * i / fs));
        x += hum;
        x += 0.03f;                               /* residual DC offset */
        x = floorf(x * 2048.0f + 0.5f) / 2048.0f; /* 12 bit quantisation */
        now_s[st] = i / fs;
        uint32_t pn = A.s[st].pitch_n; int32_t pv = A.s[st].pitch;
        axon_push(&A, st, x);
        if (A.s[st].pitch_n != pn && A.s[st].pitch_n != 0 && R[st].n_on && t > 0.06) {
            double e = (pv == A.s[st].pitch ? 0 : 0) + (A.s[st].pitch / 256.0 - (69.0 + 12.0 * log2(f / 440.0))) * 100.0;
            st_sum += e; st_sq += e * e; st_n++;
        }
    }
    Rec *r = &R[st];
    *lat_ms = r->n_on ? (r->first_t - 0.020) * 1000.0 : -1;
    *note_out = r->first_note; *vel_out = r->vel;
    /* pitch error: compare final measured pitch with true */
    double true_midi = 69.0 + 12.0 * log2(f / 440.0);
    (void)true_midi; *cents_err = st_n ? st_sum / st_n : 0.0; g_std = st_n ? sqrt(st_sq / st_n - (st_sum/st_n)*(st_sum/st_n)) : 0.0;
    if (verbose) printf("   on=%d off=%d bend=%d\n", r->n_on, r->n_off, r->n_bend);
    return r->n_on;
}

int main(void)
{
    int bad_note = 0, miss = 0, total = 0; double worst_lat = 0, sum_lat = 0, worst_c = 0;
    printf("string fret  f[Hz]  note(exp/got) lat[ms] err[cent] vel  #on\n");
    for (int st = 0; st < 6; st++) {
        for (int fret = 0; fret <= 24; fret += (fret < 12 ? 1 : 3)) {
            float f = OPEN[st] * powf(2.f, fret / 12.f);
            double lat, ce; int note, vel;
            int non = run_note(st, f, 0.5f, 0.35, 0, &lat, &ce, &note, &vel);
            int exp = OPEN_MIDI[st] + fret; total++;
            int ok = (non >= 1 && note == exp);
            if (!non) miss++; else if (note != exp) bad_note++;
            if (non) { sum_lat += lat; if (lat > worst_lat) worst_lat = lat; }
            if (non && fabs(ce) > worst_c) worst_c = fabs(ce);
            printf("%d   %2d  %8.2f   %3d/%3d     %6.1f   mean%+6.1f sd%5.1f  vel%3d  on=%d %s\n", st, fret, f, exp, note, lat, ce, g_std, vel, non, ok ? "" : "  <<<<");
        }
    }
    printf("\nTOTAL %d  missed=%d wrong_note=%d  mean latency=%.1f ms  worst=%.1f ms  worst |err|=%.1f cent\n",
           total, miss, bad_note, sum_lat / (total - miss), worst_lat, worst_c);
    /* CI: no misses; without early detection no wrong first note, with it at most 6 of 102 */
    return (miss > 0 || bad_note > (getenv("AX_NOEARLY") ? 0 : 6)) ? 1 : 0;
}
