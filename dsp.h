#pragma once
#include <stdint.h>
#include <stddef.h>

/* Q15 FIR filter state */
typedef struct {
    int16_t *taps_q15;   // coefficients (length = taps)
    int16_t *state_q15;  // circular buffer (length = taps)
    size_t   taps;       // number of taps
    size_t   idx;        // write index
} fir_q15_t;

/* Quantize float -> Q15 with rounding & clamp */
int16_t float_to_q15(float x);

/* Initialize FIR with external buffers you provide */
void fir_q15_init(fir_q15_t *f, int16_t *taps_q15, size_t taps, int16_t *state_q15);

/* Push one Q15 sample, get one filtered Q15 sample back */
int16_t fir_q15_put(fir_q15_t *f, int16_t x);

/* Design a Hamming-windowed low-pass (float taps), fc_norm in (0,0.5) */
void design_lpf_hamming(float fc_norm, size_t M, float *h_out);

/* Normalize taps to unity DC gain (sum = 1.0f) */
void normalize_taps(float *h, size_t M);

/* Quantize float taps -> Q15 taps */
void quantize_q15(const float *hf, size_t M, int16_t *hq15);
