// src/main_freertos.c
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "ringbuf.h"
#include "dsp.h"

#ifdef _WIN32
#include <windows.h>
static double qpf = 0.0;
static inline double now_us(void) {
    LARGE_INTEGER t;
    if (qpf == 0.0) { LARGE_INTEGER f; QueryPerformanceFrequency(&f); qpf = (double)f.QuadPart; }
    QueryPerformanceCounter(&t);
    return 1e6 * (double)t.QuadPart / qpf;
}
#else
#include <time.h>
static inline double now_us(void) {
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e6 + (double)ts.tv_nsec / 1e3;
}
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


#define FS_HZ              48000.0f
#define FRAME_MS           5       
#define WINDOW_FRAMES      10      
#define RUN_WINDOWS        40      

#define A1                 0.6f    
#define A2                 0.4f    
#define F1_HZ              1000.0f
#define F2_HZ              10000.0f
#define NOISE_A            0.02f


#define PREFILL_MIN        1
#define PREFILL_MAX        (RB_CAP - 1)
#define TARGET_LAT_MS      20.0f   

#define TARGET_OCC         (RB_CAP/2)  
#define OCC_LOW_MARGIN     1
#define OCC_HIGH_MARGIN    2


static ringbuf_t g_rb;
static SemaphoreHandle_t g_rb_mtx;  

static int   g_started   = 0;       
static int   g_prefill   = 3;       

static unsigned g_underruns = 0;
static unsigned long g_extra_pops = 0, g_throttles = 0;
static int g_throttle_next = 0;


static double g_occ_sum = 0.0, g_occ_sum_win = 0.0;
static unsigned g_frames_in_win = 0;
static unsigned long long g_prev_pushes = 0, g_prev_pops = 0, g_prev_drops = 0;
static unsigned g_prev_underruns = 0;


static double g_c1_pre=0, g_s1_pre=0, g_c2_pre=0, g_s2_pre=0;
static double g_c1_post=0, g_s1_post=0, g_c2_post=0, g_s2_post=0;
static unsigned long g_total_samples = 0;


static fir_q15_t g_fir;
static int16_t   g_state_q15[63];
static int16_t   g_h_q15[63];


static float g_ang1_prod=0.0f, g_ang2_prod=0.0f;
static float g_ang1_cons=0.0f, g_ang2_cons=0.0f;


static unsigned long g_occ_hist[RB_CAP + 1] = {0};
static double g_occ_p50 = 0, g_occ_p95 = 0, g_occ_p99 = 0;


static unsigned long g_deadline_over_hist[32] = {0};  
static uint32_t g_deadline_over_max_ms = 0;
static unsigned long g_deadline_over_count = 0;


static double g_cpu_used_us_sum = 0.0, g_cpu_used_us_max = 0.0;
static unsigned long g_cpu_samples = 0;



static inline float clampf(float x, float lo, float hi){ return x<lo?lo:(x>hi?hi:x); }


static void process_frame_blocking(frame_t* in, float w1, float w2)
{
    for (int n = 0; n < RB_FRAME_SAMPLES; ++n) {
        int16_t y_q15 = fir_q15_put(&g_fir, in->samples[n]);
        float   y_f   = (float)y_q15 / 32768.0f;

        float c1 = cosf(g_ang1_cons), s1 = sinf(g_ang1_cons);
        float c2 = cosf(g_ang2_cons), s2 = sinf(g_ang2_cons);
        g_c1_post += y_f * c1;  g_s1_post += y_f * s1;
        g_c2_post += y_f * c2;  g_s2_post += y_f * s2;

        g_ang1_cons += w1; if (g_ang1_cons >= 2.0f*(float)M_PI) g_ang1_cons -= 2.0f*(float)M_PI;
        g_ang2_cons += w2; if (g_ang2_cons >= 2.0f*(float)M_PI) g_ang2_cons -= 2.0f*(float)M_PI;
    }
    g_total_samples += RB_FRAME_SAMPLES;
}


static void vProducerTask(void *arg) {
    (void)arg;
    const float w1 = 2.0f * (float)M_PI * (F1_HZ / FS_HZ);
    const float w2 = 2.0f * (float)M_PI * (F2_HZ / FS_HZ);
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        int produce_count = 1;
        if ((rand() % 10) == 0) produce_count = 2;  /* ~10% burst */

        xSemaphoreTake(g_rb_mtx, portMAX_DELAY);
        for (int p = 0; p < produce_count; ++p) {
            frame_t f = (frame_t){0};
            for (int n = 0; n < RB_FRAME_SAMPLES; ++n) {
                float noise = NOISE_A * ( (float)rand() / (float)RAND_MAX - 0.5f ) * 2.0f;
                float x_f = A1 * sinf(g_ang1_prod) + A2 * sinf(g_ang2_prod) + noise;
                int16_t x_q15 = float_to_q15(x_f);
                f.samples[n] = x_q15;

                float c1 = cosf(g_ang1_prod), s1 = sinf(g_ang1_prod);
                float c2 = cosf(g_ang2_prod), s2 = sinf(g_ang2_prod);
                g_c1_pre  += x_f * c1;  g_s1_pre  += x_f * s1;
                g_c2_pre  += x_f * c2;  g_s2_pre  += x_f * s2;

                g_ang1_prod += w1; if (g_ang1_prod >= 2.0f*(float)M_PI) g_ang1_prod -= 2.0f*(float)M_PI;
                g_ang2_prod += w2; if (g_ang2_prod >= 2.0f*(float)M_PI) g_ang2_prod -= 2.0f*(float)M_PI;
            }
            (void)rb_push(&g_rb, &f); 
        }

        
        if (!g_started && rb_count(&g_rb) >= g_prefill) {
            g_started = 1;
            g_ang1_cons = g_ang1_prod; g_ang2_cons = g_ang2_prod; 
        }
        xSemaphoreGive(g_rb_mtx);

        vTaskDelayUntil(&last, pdMS_TO_TICKS(FRAME_MS));
    }
}


static void vDspTask(void *arg) {
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    const float w1 = 2.0f * (float)M_PI * (F1_HZ / FS_HZ);
    const float w2 = 2.0f * (float)M_PI * (F2_HZ / FS_HZ);

    for (;;) {
        /* simulate CPU jitter */
        double u0 = now_us();

        int slow = ((rand() % 5) == 0);
        volatile int burn = slow ? 40000 : 8000;
        while (burn--) { __asm__ __volatile__("" ::: "memory"); }

        xSemaphoreTake(g_rb_mtx, portMAX_DELAY);

        if (g_throttle_next) {
            g_throttles++;
            g_throttle_next = 0;
            
            int occ_now = rb_count(&g_rb);
            g_occ_sum += occ_now; g_occ_sum_win += occ_now; g_frames_in_win++;
            xSemaphoreGive(g_rb_mtx);
            vTaskDelayUntil(&last, pdMS_TO_TICKS(FRAME_MS));
            continue;
        }

        if (g_started) {
            frame_t in;
            if (rb_pop(&g_rb, &in)) {
                process_frame_blocking(&in, w1, w2);
            } else {
                g_underruns++;
            }
        }

        
        int occ_now = rb_count(&g_rb);
        if (occ_now > TARGET_OCC + OCC_HIGH_MARGIN) {
            frame_t in2;
            if (rb_pop(&g_rb, &in2)) {
                process_frame_blocking(&in2, w1, w2);
                g_extra_pops++;
                occ_now = rb_count(&g_rb);
            }
        } else if (occ_now < TARGET_OCC - OCC_LOW_MARGIN) {
            g_throttle_next = 1; 
        }

        
        g_occ_sum += occ_now; g_occ_sum_win += occ_now; g_frames_in_win++;
        if (occ_now >= 0 && occ_now <= RB_CAP) g_occ_hist[occ_now]++;

        
        double u1 = now_us();
        double used_us = u1 - u0;
        g_cpu_used_us_sum += used_us;
        if (used_us > g_cpu_used_us_max) g_cpu_used_us_max = used_us;
        g_cpu_samples++;

        
        const double frame_budget_us = (double)RB_FRAME_SAMPLES / (double)FS_HZ * 1e6;  /* ~5333us at 48k/256 */
        int over_ms = (int)((used_us - frame_budget_us) / 1000.0);
        if (over_ms > 0) {
            if (over_ms > 31) over_ms = 31;
            g_deadline_over_hist[over_ms]++;
            g_deadline_over_count++;
            if ((uint32_t)over_ms > g_deadline_over_max_ms) g_deadline_over_max_ms = (uint32_t)over_ms;
        }


        xSemaphoreGive(g_rb_mtx);

        vTaskDelayUntil(&last, pdMS_TO_TICKS(FRAME_MS));
    }
}


static void vTunerTask(void *arg) {
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    const double frame_ms = (double)RB_FRAME_SAMPLES / (double)FS_HZ * 1000.0;

    unsigned windows = 0;

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(FRAME_MS * WINDOW_FRAMES));
        windows++;

        xSemaphoreTake(g_rb_mtx, portMAX_DELAY);

        unsigned long long d_push = g_rb.pushes - g_prev_pushes;
        unsigned long long d_pop  = g_rb.pops   - g_prev_pops;
        unsigned long long d_drop = g_rb.drops  - g_prev_drops;
        unsigned d_und = g_underruns - g_prev_underruns;

        double avg_occ_win = (g_frames_in_win ? (g_occ_sum_win / (double)g_frames_in_win) : 0.0);
        double target_occ_lat  = clampf(TARGET_LAT_MS / frame_ms, 1.0f, (float)(RB_CAP - 1));

        int old_prefill = g_prefill;
        if (d_und > 0 || g_rb.min_count == 0) {
            if (g_prefill < PREFILL_MAX) g_prefill++;
        } else if (d_drop > 0 || g_rb.max_count >= RB_CAP) {
            if (g_prefill > PREFILL_MIN) g_prefill--;
        } else {
            if (avg_occ_win > target_occ_lat + 1.0 && g_prefill > PREFILL_MIN) g_prefill--;
            else if (avg_occ_win < target_occ_lat - 1.0 && g_prefill < PREFILL_MAX) g_prefill++;
        }

        if (g_prefill != old_prefill) {
            printf("[tuner] win=%u  d_push=%llu d_pop=%llu d_drop=%llu d_und=%u  "
                   "avg_occ=%.2f target_occ(lat)=%.1f  prefill %d -> %d\n",
                   windows, d_push, d_pop, d_drop, d_und, avg_occ_win, target_occ_lat,
                   old_prefill, g_prefill);
        }

        
        g_prev_pushes = g_rb.pushes; g_prev_pops = g_rb.pops; g_prev_drops = g_rb.drops; g_prev_underruns = g_underruns;
        g_rb.min_count = RB_CAP; g_rb.max_count = 0;
        g_occ_sum_win = 0.0; g_frames_in_win = 0;

        
        if (windows >= RUN_WINDOWS) {
            
            const double N = (double)g_total_samples;
            const double scale = (N > 0.0) ? (2.0 / N) : 0.0;
            double A1_pre  = scale * sqrt(g_c1_pre*g_c1_pre + g_s1_pre*g_s1_pre);
            double A2_pre  = scale * sqrt(g_c2_pre*g_c2_pre + g_s2_pre*g_s2_pre);
            double A1_post = scale * sqrt(g_c1_post*g_c1_post + g_s1_post*g_s1_post);
            double A2_post = scale * sqrt(g_c2_post*g_c2_post + g_s2_post*g_s2_post);

            double pass1_db = 20.0 * log10((A1_pre>0)? (A1_post / A1_pre) : 1e-12);
            double att2_db  = 20.0 * log10((A2_pre>0)? (A2_post / A2_pre) : 1e-12);

            double avg_occ = (windows*WINDOW_FRAMES ? g_occ_sum / (double)(windows*WINDOW_FRAMES) : 0.0);
            double avg_latency_ms = avg_occ * frame_ms;
            double max_latency_ms = g_rb.max_count * frame_ms;

            
            unsigned long total_frames_hist = 0;
            for (int i = 0; i <= RB_CAP; i++) total_frames_hist += g_occ_hist[i];

            double cum = 0.0;
            g_occ_p50 = g_occ_p95 = g_occ_p99 = 0.0;
            for (int i = 0; i <= RB_CAP; i++) {
                double p = total_frames_hist ? (100.0 * (double)g_occ_hist[i] / (double)total_frames_hist) : 0.0;
                cum += p;
                if (g_occ_p50 == 0.0 && cum >= 50.0) g_occ_p50 = (double)i;
                if (g_occ_p95 == 0.0 && cum >= 95.0) g_occ_p95 = (double)i;
                if (g_occ_p99 == 0.0 && cum >= 99.0) g_occ_p99 = (double)i;
            }

            
            const double frame_budget_us = (double)RB_FRAME_SAMPLES / (double)FS_HZ * 1e6;
            double cpu_avg_us = g_cpu_samples ? (g_cpu_used_us_sum / (double)g_cpu_samples) : 0.0;
            double cpu_avg_pct = frame_budget_us > 0.0 ? (100.0 * cpu_avg_us / frame_budget_us) : 0.0;
            double cpu_max_pct = frame_budget_us > 0.0 ? (100.0 * g_cpu_used_us_max / frame_budget_us) : 0.0;
            

            printf("\n[RTOS] Summary (FRAME=%d, CAP=%d, runtime≈%.0f ms)\n",
                   RB_FRAME_SAMPLES, RB_CAP, windows * WINDOW_FRAMES * FRAME_MS);
            printf("  pushes=%llu pops=%llu drops=%llu underruns=%u  final prefill=%d\n",
                   (unsigned long long)g_rb.pushes, (unsigned long long)g_rb.pops,
                   (unsigned long long)g_rb.drops, g_underruns, g_prefill);
            printf("  occ: min=%d avg=%.2f max=%d  -> latency: avg=%.2f ms, max=%.2f ms\n",
                   g_rb.min_count, avg_occ, g_rb.max_count, avg_latency_ms, max_latency_ms);
            printf("  dynamic actions: extra_pops=%lu throttles=%lu (target_occ=%d)\n",
                   g_extra_pops, g_throttles, TARGET_OCC);
            printf("  1 kHz amplitude: pre=%.4f post=%.4f (Δ=%+6.2f dB)\n",
                   A1_pre, A1_post, pass1_db);
            printf(" 10 kHz amplitude: pre=%.4f post=%.4f (Δ=%+6.2f dB)\n",
                   A2_pre, A2_post, att2_db);

            printf("  occupancy percentiles: P50=%.0f  P95=%.0f  P99=%.0f frames\n",
            g_occ_p50, g_occ_p95, g_occ_p99);

            printf("  CPU per-frame: avg=%.0f us (%.1f%% of budget)  max=%.0f us (%.1f%%)\n",
                cpu_avg_us, cpu_avg_pct, g_cpu_used_us_max, cpu_max_pct);

            printf("  deadline overruns: count=%lu  max=%u ms\n",
                g_deadline_over_count, g_deadline_over_max_ms);

            
            if (g_deadline_over_count) {
                printf("  overrun histogram (ms>budget): ");
                for (int b = 1; b <= 10; ++b) {  /* first 10 ms buckets for brevity */
                    unsigned long c = g_deadline_over_hist[b];
                    if (c) printf("%dms:%lu ", b, c);
                }
                printf("\n");
            }


                        
            xSemaphoreGive(g_rb_mtx);
            fflush(stdout);
            exit(0);

        }

        xSemaphoreGive(g_rb_mtx);
    }
}


static void vBlinkTask(void *arg) {
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    unsigned count = 0;
    for (;;) {
        printf("[Blink] alive %u\n", count++);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(500));
    }
}


int main(void) {
    srand((unsigned)time(NULL));

    
    float h_f[63];
    design_lpf_hamming(5000.0f / FS_HZ, 63, h_f);
    normalize_taps(h_f, 63);
    quantize_q15(h_f, 63, g_h_q15);
    fir_q15_init(&g_fir, g_h_q15, 63, g_state_q15);

    
    rb_init(&g_rb);
    g_rb_mtx = xSemaphoreCreateMutex();
    if (!g_rb_mtx) { printf("Mutex create failed\n"); return 1; }

    
    xTaskCreate(vProducerTask, "prod",  1024, NULL, tskIDLE_PRIORITY + 2, NULL);
    xTaskCreate(vDspTask,      "dsp",   2048, NULL, tskIDLE_PRIORITY + 3, NULL);
    xTaskCreate(vTunerTask,    "tune",  1024, NULL, tskIDLE_PRIORITY + 1, NULL);
    xTaskCreate(vBlinkTask,    "blink",  512, NULL, tskIDLE_PRIORITY + 0, NULL);

    printf("Starting FreeRTOS scheduler...\n");
    vTaskStartScheduler();

    
    return 0;
}
