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

/* N 级 IIR 低通允许的最大阶数；阶数越高滚降越陡、状态内存越多。 */
#define FILTER_IIR_MAX_ORDER 8

    /* 一阶低通滤波器：记录截止参数、时间戳、估算采样率和递推输出。 */
    typedef struct
    {
        float cut_off_frq;
        float filt_para;
        float last_tick;
        float calc_frq;

        float filted_val;
        float filted_last_val;
    } Filter_Lowpass_TypeDef;

    /* 固定容量滑动平均窗口；配置长度不得超过 MAX_LENGTH。 */
    typedef struct
    {
        uint8_t length;
        float val[MAX_LENGTH];
        float sum;
    } Filter_Window_TypeDef;

    /* 三阶 Bessel IIR 递推所需的最近四个输入和输出历史。 */
    typedef struct
    {
        double ybuf[4];
        double xbuf[4];
        float filted_val;
    } Filter_Bessel_TypeDef;

    /* alpha-beta 跟踪滤波器：x 为量值估计，v 为其变化率估计。 */
    typedef struct
    {
        float x;
        float v;
        float alpha;
        float beta;
        float last_tick;
    } Filter_AlphaBeta_TypeDef;

    /* N 个一阶低通串联构成的 IIR；单级截止频率经过换算，使总响应的 -3 dB 点
     * 约等于 cut_off_frq_hz。
     */
    typedef struct
    {
        uint8_t order;               // 串联级数，范围 1..FILTER_IIR_MAX_ORDER。
        float cut_off_frq_hz;        // 整体截止频率，单位 Hz。
        float last_tick;             // 上次更新时间，单位 ms。
        float calc_frq;              // 根据时间戳估算的更新频率，单位 Hz。
        float state[FILTER_IIR_MAX_ORDER]; // 各级上次输出状态。
    } Filter_IIRLowpassN_TypeDef;

/* param 按当前移植实现的 cutoff*0.001 公式设置；时钟差用于统计更新频率。 */
    void Filter_Lowpass_Init(float param, Filter_Lowpass_TypeDef *lpf);
    float Filter_Lowpass(float val, Filter_Lowpass_TypeDef *lpf);
    void Filter_Aver_Init(Filter_Window_TypeDef *filt, uint8_t length);
    float Filter_Aver(float val, Filter_Window_TypeDef *filt);
    float Filter_Bessel(float val, Filter_Bessel_TypeDef *filt);
    void Filter_AlphaBeta_Init(Filter_AlphaBeta_TypeDef *filt, float x0, float v0, float alpha, float beta);
    /* 用观测 z 修正量值和变化率；NaN 或无效时间间隔时输出旧估计。 */
    void Filter_AlphaBeta_Update(Filter_AlphaBeta_TypeDef *filt, float z, float *x, float *v);

    void Filter_IIRLowpassN_Init(float cut_off_frq_hz, uint8_t order, Filter_IIRLowpassN_TypeDef *filt);
    /* N 个一阶低通串联；首次采样将每级状态设为输入以避免启动跳变。 */
    float Filter_IIRLowpassN(float val, Filter_IIRLowpassN_TypeDef *filt);

#ifdef __cplusplus
}
#endif

#endif
