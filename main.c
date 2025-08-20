#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include <stdbool.h>
#include "dsp.h"
#include "ringbuf.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static inline float clampf(float x, float lo, float hi){ return x<lo?lo:(x>hi?hi:x); }

/* helper: process one frame pulled from the ring (updates consumer phases & projections) */
static void process_frame_blocking(fir_q15_t* fir,
                                   frame_t* in,
                                   float w1, float w2,
                                   float* ang1c, float* ang2c,
                                   double* c1_post, double* s1_post,
                                   double* c2_post, double* s2_post)
{
    for (int n = 0; n < RB_FRAME_SAMPLES; ++n) {
        int16_t y_q15 = fir_q15_put(fir, in->samples[n]);
        float   y_f   = (float)y_q15 / 32768.0f;

        float c1 = cosf(*ang1c), s1 = sinf(*ang1c);
        float c2 = cosf(*ang2c), s2 = sinf(*ang2c);
        *c1_post += y_f * c1;  *s1_post += y_f * s1;
        *c2_post += y_f * c2;  *s2_post += y_f * s2;

        *ang1c += w1; if (*ang1c >= 2.0f * (float)M_PI) *ang1c -= 2.0f * (float)M_PI;
        *ang2c += w2; if (*ang2c >= 2.0f * (float)M_PI) *ang2c -= 2.0f * (float)M_PI;
    }
}

int main(void) {
    // ---------- Config ----------
    const float  fs      = 48000.0f;
    const int    FRAME   = RB_FRAME_SAMPLES;   // 256
    const int    N_FR    = 188;                // ~1 s total
    const float  f1      = 1000.0f;  // keep
    const float  f2      = 10000.0f; // attenuate
    const float  a1      = 0.6f, a2 = 0.4f;
    const float  noise_a = 0.02f;
    const float  PI      = 3.14159265358979323846f;

    // Prefill tuner knobs
    const float  target_latency_ms = 20.0f;                // aim for ~20 ms
    const int    window_frames     = 10;                   // tune every 10 frames
    int          prefill           = 3;                    // start cushion (frames) [1..RB_CAP-1]
    const int    PREFILL_MIN       = 1;
    const int    PREFILL_MAX       = RB_CAP - 1;

    // Dynamic tuner knobs (occupancy target)
    const int    target_occ        = RB_CAP / 2;           // aim for half-full
    const int    occ_low_margin    = 1;                    // below -> throttle next slice
    const int    occ_high_margin   = 2;                    // above -> pop one extra now

    // ---------- FIR LPF: fc ~ 5 kHz ----------
    const size_t TAPS = 63;
    float   h_f[TAPS];
    int16_t h_q15[TAPS], state_q15[TAPS];
    design_lpf_hamming(5000.0f / fs, TAPS, h_f);
    normalize_taps(h_f, TAPS);
    quantize_q15(h_f, TAPS, h_q15);
    fir_q15_t fir;
    fir_q15_init(&fir, h_q15, TAPS, state_q15);

    // ---------- Ring buffer ----------
    ringbuf_t rb;
    rb_init(&rb);

    // ---------- Projections for amplitudes ----------
    double c1_pre=0, s1_pre=0, c2_pre=0, s2_pre=0;
    double c1_post=0, s1_post=0, c2_post=0, s2_post=0;

    // ---------- Phases ----------
    const float w1 = 2.0f * PI * f1 / fs;
    const float w2 = 2.0f * PI * f2 / fs;
    float ang1 = 0.0f, ang2 = 0.0f;
    static float ang1c = 0.0f, ang2c = 0.0f;  // consumer-side estimate (approx)

    // ---------- Stats ----------
    unsigned underruns = 0;
    double occ_sum = 0.0, occ_sum_win = 0.0;
    unsigned frames_in_win = 0;
    unsigned long long prev_pushes = 0, prev_pops = 0, prev_drops = 0;
    unsigned prev_underruns = 0;

    bool started = false; // haven’t started consuming yet

    // dynamic tuner action counters
    unsigned long extra_pops = 0;      // how many times we processed an extra frame
    unsigned long throttles  = 0;      // how many times we skipped consumption next slice
    int throttle_next = 0;             // flag: skip consumer on next slice

    srand((unsigned)time(NULL));

    // ---------- Simulation loop ----------
    uint32_t seq = 0;
    for (int fr = 0; fr < N_FR; ++fr) {
        // --- PRODUCER: sometimes burst two frames ---
        int produce_count = 1;
        if ((rand() % 10) == 0) produce_count = 2;  // ~10% burst

        for (int p = 0; p < produce_count; ++p) {
            frame_t f = (frame_t){0};
            f.seq = seq++;
            for (int n = 0; n < FRAME; ++n) {
                float noise = noise_a * ( (float)rand() / (float)RAND_MAX - 0.5f ) * 2.0f;
                float x_f = a1 * sinf(ang1) + a2 * sinf(ang2) + noise;
                int16_t x_q15 = float_to_q15(x_f);
                f.samples[n] = x_q15;

                // pre projections
                float c1 = cosf(ang1), s1 = sinf(ang1);
                float c2 = cosf(ang2), s2 = sinf(ang2);
                c1_pre  += x_f * c1;  s1_pre  += x_f * s1;
                c2_pre  += x_f * c2;  s2_pre  += x_f * s2;

                ang1 += w1; if (ang1 >= 2.0f * PI) ang1 -= 2.0f * PI;
                ang2 += w2; if (ang2 >= 2.0f * PI) ang2 -= 2.0f * PI;
            }
            (void)rb_push(&rb, &f); // overflow tracked inside
        }

        // --- Decide if consumer is allowed to start (prefill) ---
        int occ_now = rb_count(&rb);
        if (!started) {
            if (occ_now >= prefill) {
                started = true;
                // reset consumer phase to producer phase approx (cosmetic for amplitude)
                ang1c = ang1; ang2c = ang2;
            } else {
                // not started yet; accumulate occupancy stats and move to tuning
                occ_sum += occ_now;
                occ_sum_win += occ_now;
                frames_in_win++;
                // tuner window check below still runs so K can change before starting
                goto tuner_window_check;
            }
        }

        // --- CONSUMER: one frame per slice; variable CPU burn (jitter) ---
        int slow = ((rand() % 5) == 0);            // ~20% slow slices
        volatile int burn = slow ? 40000 : 8000;   // waste some cycles
        while (burn--) { __asm__ __volatile__("" ::: "memory"); }

        bool consumed_this_slice = false;

        if (!throttle_next) {
            frame_t in;
            if (rb_pop(&rb, &in)) {
                process_frame_blocking(&fir, &in, w1, w2, &ang1c, &ang2c,
                                       &c1_post, &s1_post, &c2_post, &s2_post);
                consumed_this_slice = true;
            } else {
                underruns++; // empty queue
            }
        } else {
            // skip consumption this slice to allow buffer to refill
            throttles++;
            throttle_next = 0;
        }

        // --- Dynamic occupancy control (rate tuner) ---
        occ_now = rb_count(&rb);

        if (occ_now > target_occ + occ_high_margin) {
            // too full -> process an extra frame right now to reduce latency
            frame_t in2;
            if (rb_pop(&rb, &in2)) {
                process_frame_blocking(&fir, &in2, w1, w2, &ang1c, &ang2c,
                                       &c1_post, &s1_post, &c2_post, &s2_post);
                extra_pops++;
            }
        } else if (occ_now < target_occ - occ_low_margin) {
            // too empty -> schedule consumer throttle for next slice
            throttle_next = 1;
        }

        // occupancy stats
        occ_now = rb_count(&rb);
        occ_sum += occ_now;
        occ_sum_win += occ_now;
        frames_in_win++;

tuner_window_check:
        // --- Prefill TUNER (window-based): every window_frames, adjust prefill ---
        if (frames_in_win >= (unsigned)window_frames) {
            unsigned long long d_push = rb.pushes - prev_pushes;
            unsigned long long d_pop  = rb.pops   - prev_pops;
            unsigned long long d_drop = rb.drops  - prev_drops;
            unsigned d_und = underruns - prev_underruns;

            double frame_ms = (double)FRAME / fs * 1000.0;
            double avg_occ_win = occ_sum_win / (double)frames_in_win;
            double target_occ_lat  = clampf(target_latency_ms / frame_ms, 1.0f, (float)(RB_CAP - 1));

            int old_prefill = prefill;

            if (d_und > 0 || rb.min_count == 0) {
                // empty events -> need more cushion
                if (prefill < PREFILL_MAX) prefill++;
            } else if (d_drop > 0 || rb.max_count >= RB_CAP) {
                // overflow or pinned high -> start earlier
                if (prefill > PREFILL_MIN) prefill--;
            } else {
                // gravitate toward latency target
                if (avg_occ_win > target_occ_lat + 1.0 && prefill > PREFILL_MIN) prefill--;
                else if (avg_occ_win < target_occ_lat - 1.0 && prefill < PREFILL_MAX) prefill++;
            }

            if (prefill != old_prefill) {
                printf("[tuner] window: d_push=%llu d_pop=%llu d_drop=%llu d_und=%u  "
                       "avg_occ=%.2f target_occ(lat)=%.1f  prefill %d -> %d\n",
                       d_push, d_pop, d_drop, d_und, avg_occ_win, target_occ_lat, old_prefill, prefill);
            }

            // reset window stats & watermarks
            prev_pushes = rb.pushes; prev_pops = rb.pops; prev_drops = rb.drops; prev_underruns = underruns;
            rb.min_count = RB_CAP; rb.max_count = 0;
            occ_sum_win = 0.0; frames_in_win = 0;
        }
    }

    // ---------- Amplitude estimates ----------
    const int N = FRAME * N_FR;
    const double scale = 2.0 / (double)N;
    double A1_pre  = scale * sqrt(c1_pre*c1_pre + s1_pre*s1_pre);
    double A2_pre  = scale * sqrt(c2_pre*c2_pre + s2_pre*s2_pre);
    double A1_post = scale * sqrt(c1_post*c1_post + s1_post*s1_post);
    double A2_post = scale * sqrt(c2_post*c2_post + s2_post*s2_post);

    double pass1_db = 20.0 * log10(A1_post / A1_pre + 1e-12);
    double att2_db  = 20.0 * log10(A2_post / A2_pre + 1e-12);

    // ---------- Queue/latency stats ----------
    double avg_occ = occ_sum / (double)N_FR;
    double frame_ms = (double)FRAME / fs * 1000.0;
    double avg_latency_ms = avg_occ * frame_ms;
    double max_latency_ms = rb.max_count * frame_ms;

    printf("\nProducer/Consumer + Prefill Tuner + Dynamic Rate (FRAME=%d, CAP=%d)\n", FRAME, RB_CAP);
    printf("  pushes=%llu pops=%llu drops=%llu underruns=%u  final prefill=%d\n",
           (unsigned long long)rb.pushes, (unsigned long long)rb.pops,
           (unsigned long long)rb.drops, underruns, prefill);
    printf("  occ: min=%d avg=%.2f max=%d  -> latency: avg=%.2f ms, max=%.2f ms\n",
           rb.min_count, avg_occ, rb.max_count, avg_latency_ms, max_latency_ms);
    printf("  dynamic actions: extra_pops=%lu throttles=%lu (target_occ=%d)\n",
           extra_pops, throttles, target_occ);

    printf("  1 kHz amplitude: pre=%.4f  post=%.4f   (Δ=%+6.2f dB)\n", A1_pre, A1_post, pass1_db);
    printf(" 10 kHz amplitude: pre=%.4f  post=%.4f   (Δ=%+6.2f dB)\n", A2_pre, A2_post, att2_db);

    return 0;
}
