/*
 * @Project: Infantry Code
 *
 * @Author: GDDG08
 * @Date: 2021-12-31 17:37:14
 * @LastEditors: Please set LastEditors
 * @LastEditTime: 2024-02-25 13:05:08
 */

#include "lib_filter.h"
#include "lib_math.h"
#include "lib_time.h"

/* 初始化一阶低通滤波器的截止参数和时间基准。 */
void Filter_Lowpass_Init(float cut_off_frq, Filter_Lowpass_TypeDef *lpf)
{
	/* 初始化滤波参数和时钟基准；历史输出由调用方或静态初始化提供。 */
    lpf->cut_off_frq = cut_off_frq;
    /* 沿用移植库的双精度中间量及固定步长。 */
    const double scaled = (double)lpf->cut_off_frq * 0.001;
    lpf->filt_para = (float)(scaled / (scaled + 1.0));
    lpf->last_tick = 0;
}

/* 兼容旧接口的 NaN 诊断占位函数；当前实现不输出诊断信息。 */
int if_NAN(void)
{
    return 0;
}

float Filter_Lowpass(float val, Filter_Lowpass_TypeDef *lpf)
{
	/* 一阶递推 y[k]=alpha·x[k]+(1-alpha)·y[k-1]；alpha 沿用 cutoff*0.001 参数化。 */
    // 非数值输入不进入递推，避免污染滤波器保存的历史状态。
    if(isnan(val)){
        if_NAN();
        return 0;
    }
    float now = get_time_ms();
    float period = now - lpf->last_tick;
    lpf->last_tick = now;

    if(period <= 0.0f) period = 1.0f;

    /* alpha 按当前移植库的参数定义计算，并记录实际更新频率供观察。 */
    lpf->filt_para = (lpf->cut_off_frq * 0.001f) / (lpf->cut_off_frq * 0.001f + 1.0f);
    if ((lpf->filt_para > 0) && (lpf->filt_para <= 1.0f))
    {
        lpf->filted_val = lpf->filt_para * val + (1.0f - lpf->filt_para) * lpf->filted_last_val;
        lpf->filted_last_val = lpf->filted_val;
        lpf->calc_frq = 1000.0f / (float)period;
        return lpf->filted_val;
    }
    else
    {
        return val;
    }
}

/* 设置滑动平均窗口长度，并清空当前累计和。 */
void Filter_Aver_Init(Filter_Window_TypeDef *lpf, uint8_t length)
{
    lpf->length = length;
    lpf->sum = 0;
}

/* 将新样本放入窗口并返回窗口内样本的算术平均值。 */
float Filter_Aver(float val, Filter_Window_TypeDef *lpf)
{
	/* 窗口左移，写入新样本，再求当前窗口的算术平均。 */
    if(lpf->length == 0) return val;
    lpf->sum = 0;
    for (int i = 0; i < lpf->length - 1; i++)
    {
        lpf->val[i] = lpf->val[i + 1];
    }
    lpf->val[lpf->length - 1] = val;
    for (int i = 0; i < lpf->length; i++)
    {
        lpf->sum += lpf->val[i];
    }
    return lpf->sum / lpf->length;
}

/* 使用固定差分方程更新三阶 Bessel IIR，并返回本次滤波输出。 */
float Filter_Bessel(float val, Filter_Bessel_TypeDef *lpf)
{
	/* 三阶 Bessel IIR：先移动历史，再按固定差分方程计算新输出。 */
    for (int i = 3; i > 0; i--)
    {
        lpf->xbuf[i] = lpf->xbuf[i - 1];
        lpf->ybuf[i] = lpf->ybuf[i - 1];
    }
    lpf->xbuf[0] = val;
    lpf->ybuf[0] = 0.0001507 * lpf->xbuf[1] + 0.0005675 * lpf->xbuf[2] + 0.0001336 * lpf->xbuf[3] + 2.765 * lpf->ybuf[1] - 2.552 * lpf->ybuf[2] + 0.7866 * lpf->ybuf[3];
    lpf->filted_val = lpf->ybuf[0];
    return lpf->filted_val;
}

/* 设置 alpha-beta 跟踪器的初始量值、变化率和观测修正系数。 */
void Filter_AlphaBeta_Init(Filter_AlphaBeta_TypeDef *filt, float x0, float v0, float alpha, float beta)
{
    filt->x = x0;
    filt->v = v0;
    filt->alpha = alpha;
    filt->beta = beta;
    filt->last_tick = 0.0f;
}

/* 以当前时间间隔预测量值和变化率，再按观测残差修正；输出指针可为空。 */
void Filter_AlphaBeta_Update(Filter_AlphaBeta_TypeDef *filt, float z, float *x, float *v)
{
	/* 先按速度预测位置，再按观测残差修正位置与速度两个状态。 */
    if (isnan(z))
    {
        if (x)
        {
            *x = filt->x;
        }
        if (v)
        {
            *v = filt->v;
        }
        return;
    }

    float now_tick = get_time_ms();
    if (filt->last_tick <= 0.0f)
    {
        filt->last_tick = now_tick;
        if (x)
        {
            *x = filt->x;
        }
        if (v)
        {
            *v = filt->v;
        }
        return;
    }

    float dt = (now_tick - filt->last_tick) * 0.001f;
    filt->last_tick = now_tick;

    if (dt <= 0.0f)
    {
        if (x)
        {
            *x = filt->x;
        }
        if (v)
        {
            *v = filt->v;
        }
        return;
    }

    float xp = filt->x + filt->v * dt;
    float r = z - xp;

    filt->x = xp + filt->alpha * r;
    filt->v = filt->v + filt->beta * r / dt;

    if (x)
    {
        *x = filt->x;
    }
    if (v)
    {
        *v = filt->v;
    }
}

void Filter_IIRLowpassN_Init(float cut_off_frq_hz, uint8_t order, Filter_IIRLowpassN_TypeDef *filt)
{
	/* 阶数裁剪到静态状态数组容量；真正的级联截止系数在每次更新中计算。 */
    if (filt == NULL)
    {
        return;
    }

    if (order < 1)
    {
        order = 1;
    }
    if (order > FILTER_IIR_MAX_ORDER)
    {
        order = FILTER_IIR_MAX_ORDER;
    }

    filt->order = order;
    filt->cut_off_frq_hz = cut_off_frq_hz;
    filt->last_tick = 0.0f;
    filt->calc_frq = 0.0f;

    for (uint8_t i = 0; i < FILTER_IIR_MAX_ORDER; i++)
    {
        filt->state[i] = 0.0f;
    }
}

float Filter_IIRLowpassN(float val, Filter_IIRLowpassN_TypeDef *filt)
{
	/* 按实测 dt 更新 N 级一阶滤波器；总截止频率按级联响应换算单级截止频率。 */
    if (filt == NULL)
    {
        return val;
    }

    if (filt->order < 1)
    {
        return val;
    }

    if (isnan(val))
    {
        return filt->state[filt->order - 1];
    }

    float now = get_time_ms();
    if (filt->last_tick <= 0.0f)
    {
        filt->last_tick = now;
        for (uint8_t i = 0; i < filt->order; i++)
        {
            filt->state[i] = val;
        }
        return val;
    }

    float period_ms = now - filt->last_tick;
    filt->last_tick = now;
    if (period_ms <= 0.0f)
    {
        period_ms = 1.0f;
    }
    filt->calc_frq = 1000.0f / period_ms;

    if (filt->cut_off_frq_hz <= 0.0f)
    {
        return val;
    }

    /* 调整每级截止频率，使 N 级串联后的总体 -3 dB 点接近配置频率。 */
    // N 个相同一阶低通串联时，总幅频响应为：
    // |H(f)| = (1 / sqrt(1 + (f/fc_stage)^2))^N。
    // 令总响应在配置截止频率 fc 处降至 1/sqrt(2)，可得
    // fc_stage = fc / sqrt(2^(1/N) - 1)，用于换算每一级的截止频率。
    float n_inv = 1.0f / (float)filt->order;
    float denom = powf(2.0f, n_inv) - 1.0f;
    float fc_stage = filt->cut_off_frq_hz;
    if (denom > 0.0f)
    {
        fc_stage = filt->cut_off_frq_hz / sqrtf(denom);
    }

    float dt = period_ms * 0.001f;
    float wc = 2.0f * PI * fc_stage;
    float alpha = (wc * dt) / (1.0f + wc * dt);
    if (alpha < 0.0f)
    {
        alpha = 0.0f;
    }
    else if (alpha > 1.0f)
    {
        alpha = 1.0f;
    }

    /* 每一级以前一级输出为输入，并把本级结果保存为下一次递推状态。 */
    float stage_in = val;
    for (uint8_t i = 0; i < filt->order; i++)
    {
        float y = alpha * stage_in + (1.0f - alpha) * filt->state[i];
        filt->state[i] = y;
        stage_in = y;
    }

    return stage_in;
}
