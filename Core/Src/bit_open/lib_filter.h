/*
 * @Project: Infantry Code
 *
 * @Author: GDDG08
 * @Date: 2021-12-31 17:37:14
 * @LastEditors: Please set LastEditors
 * @LastEditTime: 2024-02-25 12:55:09
 */

#ifndef ALG_FILTER_H
#define ALG_FILTER_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <time.h>
#include <stdint.h>

#define MAX_LENGTH 30

// Max order for the N-stage IIR low-pass implementation.
// Higher order gives steeper roll-off but uses more state memory.
#define FILTER_IIR_MAX_ORDER 8

    typedef struct
    {
        float cut_off_frq;
        float filt_para;
        float last_tick;
        float calc_frq;

        float filted_val;
        float filted_last_val;
    } Filter_Lowpass_TypeDef;

    typedef struct
    {
        uint8_t length;
        float val[MAX_LENGTH];
        float sum;
    } Filter_Window_TypeDef;

    typedef struct
    {
        double ybuf[4];
        double xbuf[4];
        float filted_val;
    } Filter_Bessel_TypeDef;

    typedef struct
    {
        float x;
        float v;
        float alpha;
        float beta;
        float last_tick;
    } Filter_AlphaBeta_TypeDef;

    // Nth-order IIR low-pass filter implemented as a cascade of 1st-order sections.
    // The per-stage cutoff is adjusted such that the overall magnitude is about -3dB at cut_off_frq.
    typedef struct
    {
        uint8_t order;               // 1..FILTER_IIR_MAX_ORDER
        float cut_off_frq_hz;        // Overall cutoff frequency (Hz)
        float last_tick;             // Internal timekeeping (ms)
        float calc_frq;              // Estimated update rate (Hz)
        float state[FILTER_IIR_MAX_ORDER]; // Per-stage output state
    } Filter_IIRLowpassN_TypeDef;

    void Filter_Lowpass_Init(float param, Filter_Lowpass_TypeDef *lpf);
    float Filter_Lowpass(float val, Filter_Lowpass_TypeDef *lpf);
    void Filter_Aver_Init(Filter_Window_TypeDef *filt, uint8_t length);
    float Filter_Aver(float val, Filter_Window_TypeDef *filt);
    float Filter_Bessel(float val, Filter_Bessel_TypeDef *filt);
    void Filter_AlphaBeta_Init(Filter_AlphaBeta_TypeDef *filt, float x0, float v0, float alpha, float beta);
    void Filter_AlphaBeta_Update(Filter_AlphaBeta_TypeDef *filt, float z, float *x, float *v);

    void Filter_IIRLowpassN_Init(float cut_off_frq_hz, uint8_t order, Filter_IIRLowpassN_TypeDef *filt);
    float Filter_IIRLowpassN(float val, Filter_IIRLowpassN_TypeDef *filt);

#ifdef __cplusplus
}
#endif

#endif
