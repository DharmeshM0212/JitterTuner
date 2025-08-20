#include "dsp.h"
#include <stdio.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


static inline int16_t clamp_q15(int x) {
    if (x > 32767) return 32767;
    if (x < -32768) return -32768;
    return (int16_t)x;
}

int16_t float_to_q15(float x) {
    int v = (int)lroundf(x * 32768.0f);
    return clamp_q15(v);
}

void fir_q15_init(fir_q15_t *f, int16_t *taps_q15, size_t taps, int16_t *state_q15) {
    f->taps = taps;
    f->taps_q15 = taps_q15;
    f->state_q15 = state_q15;
    f->idx = 0;
    for (size_t i = 0; i < taps; i++) {
        f->state_q15[i] = 0;
    }
}

int16_t fir_q15_put(fir_q15_t *f, int16_t x) {
    f->state_q15[f->idx] = x;
    int acc = 0;
    size_t idx = f->idx;
    for (size_t k = 0; k < f->taps; k++) {
        acc += f->taps_q15[k] * f->state_q15[idx];
        if (idx == 0) idx = f->taps - 1; else idx--;
    }
    if (++f->idx >= f->taps) f->idx = 0;
    return clamp_q15(acc >> 15); 
}

void design_lpf_hamming(float fc_norm, size_t M, float *h_out) {
    for (size_t n = 0; n < M; n++) {
        int m = (int)n - (int)(M/2);
        float sinc = (m == 0) ? 2.0f * fc_norm : sinf(2.0f * M_PI * fc_norm * m) / (M_PI * m);
        float w = 0.54f - 0.46f * cosf(2.0f * M_PI * n / (M - 1));
        h_out[n] = sinc * w;
    }
}

void normalize_taps(float *h, size_t M) {
    float sum = 0.0f;
    for (size_t i = 0; i < M; i++) sum += h[i];
    for (size_t i = 0; i < M; i++) h[i] /= sum;
}

void quantize_q15(const float *hf, size_t M, int16_t *hq15) {
    for (size_t i = 0; i < M; i++) {
        hq15[i] = float_to_q15(hf[i]);
    }
}
