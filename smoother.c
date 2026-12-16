/**
 * smoother.c - "Signal Smoother" real-time DSP pipeline.
 *
 * Generates a noisy tone, low-pass filters it with an FIR, and measures
 * the output level. One frame must finish within SM_PERIOD_MS.
 *
 * Inherited code. It works and the numbers are correct. It is also the
 * thing you are being asked to make fast enough. Measure first.
 */
#include "smoother.h"
#include "micros.h"
#include "stm32f4xx.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "arm_math.h"

// #define PI 3.14159265358979323846f using pi from arm_math.h

/* Working buffers. */
static float in_buf[SM_BLOCK];
static float out_buf[SM_BLOCK];
static float coeffs[SM_TAPS];
//static float history[SM_TAPS];     /* tail of the previous block        */
static uint32_t sample_index;       /* running sample position for the tone */

volatile SmootherStats g_sm;
uint32_t g_deadline_us;

static arm_fir_instance_f32 fir_inst;
static float fir_state[SM_TAPS + SM_BLOCK - 1U];

/* ------------------------------------------------------------------ */
/* Stage helpers                                                       */
/* ------------------------------------------------------------------ */

/* Design a windowed-sinc low-pass filter into coeffs[]. */
static void design_lowpass(void)
{
    float fc = (float)SM_CUTOFF_HZ / (float)SM_FS_HZ;   /* normalized cutoff  */
    float mid = (float)(SM_TAPS - 1) / 2.0f;
    uint32_t k;

    for (k = 0; k < SM_TAPS; k++) {
        float m = (float)k - (float)mid;
        float h;
        if (m == 0.0f) {
            h = 2.0f * (float)fc;
        } else {
            h = sinf(2.0f * PI * fc * m) / (PI * m);
        }
        /* Hamming window */
        float w = 0.54f - 0.46f * cosf(2.0f * PI * (float)k / (float)(SM_TAPS - 1U));
        coeffs[k] = h * w;
    }
}

/* Fill in_buf[] with a clean tone plus uniform noise. */
static void gen_signal(void)
{
    uint32_t i;
    for (i = 0; i < SM_BLOCK; i++) {
        float t     = (float)(sample_index + i) / (float)SM_FS_HZ;
        float tone  = 0.8f * sinf(2.0f * PI * (float)SM_TONE_HZ * t);
        float noise = ((float)rand() / (float)RAND_MAX - 0.5f) * 0.5f;
        in_buf[i] = tone + noise;
    }
    sample_index += SM_BLOCK;
}

/* Convolve in_buf[] with coeffs[] into out_buf[], carrying history across
 * frames so the filter output is continuous. */
static void fir_filter(void)
{
    arm_fir_f32(&fir_inst, in_buf, out_buf, SM_BLOCK);
}

/* Root-mean-square level of out_buf[]. */
static float compute_level(void)
{
    float acc = 0.0f;
    uint32_t i;
    for (i = 0; i < SM_BLOCK; i++) {
        acc += out_buf[i] * out_buf[i];
    }
    return sqrtf(acc / (float)SM_BLOCK);
}

/* ------------------------------------------------------------------ */
/* Public interface                                                    */
/* ------------------------------------------------------------------ */
void Smoother_Init(void)
{
    memset((void *)&g_sm, 0, sizeof(g_sm));
		g_sm.us_min = 0xFFFFFFFFU; //first fram = minimum
    //memset(history, 0, sizeof(history));
		design_lowpass(); // moved here to not calculate every frame
		arm_fir_init_f32(&fir_inst, SM_TAPS, coeffs, fir_state, SM_BLOCK);
    sample_index = 0;
    srand(1);
    g_deadline_us = SM_PERIOD_MS * 1000U;   /* 10 ms -> 10000 us */
}

void Smoother_RunFrame(void)
{
    uint32_t t0 = Micros_Now();
    uint32_t t;

    /* Stage 1: generate */
    t = Micros_Now();
    gen_signal();
    g_sm.us_generate = Micros_Since(t);

    /* Stage 2: filter */
    t = Micros_Now();
    // design_lowpass(); moving out of frame calcs
    fir_filter();
    g_sm.us_filter = Micros_Since(t);

    /* Stage 3: level */
    t = Micros_Now();
    g_sm.level = (float)compute_level();
    g_sm.us_level = Micros_Since(t);

    /* Bookkeeping */
    g_sm.us_total = Micros_Since(t0);
		if (g_sm.us_total < g_sm.us_min) {
				g_sm.us_min = g_sm.us_total;
		}
    if (g_sm.us_total > g_sm.us_worst) {
        g_sm.us_worst = g_sm.us_total;
    }
    g_sm.frames++;
		g_sm.us_sum += g_sm.us_total;
		g_sm.us_mean = g_sm.us_sum / g_sm.frames;
		
		uint32_t bin = g_sm.us_total / SM_HIST_WIDTH; // create the bins
		if (bin >= SM_HIST_BINS) {
				bin = SM_HIST_BINS - 1U;
		}
		g_sm.hist[bin]++;
    if (g_sm.us_total > g_deadline_us) {
        g_sm.misses++;
    }
}
