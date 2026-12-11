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

/**
 * @brief      low_pass_filter_init
 * @param      param :Low pass filter param
 * @param      Filter_LowpassParamTypeDef: low pass filter param stuct
 * @retval     filtering result
 */
void Filter_Lowpass_Init(float cut_off_frq, Filter_Lowpass_TypeDef *lpf)
{
    lpf->cut_off_frq = cut_off_frq;
	lpf->filt_para = (lpf->cut_off_frq * 0.001) / (lpf->cut_off_frq * 0.001 + 1);
    lpf->last_tick = 0;
}

/**
 * @brief      low_pass_filter
 * @param      val: inital value
 * @param      lpf: low pass filter sturct
 * @retval     filtering result
 */
int if_NAN(void)
{
    return 0;
}

float Filter_Lowpass(float val, Filter_Lowpass_TypeDef *lpf)
{
    // calculate cut off frequence
    if(isnan(val)){
        if_NAN();
        return 0;
    }
    float now = get_time_ms();
    float period = now - lpf->last_tick;
    lpf->last_tick = now;

    if(period <= 0.0f) period = 1.0f;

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

/**
 * @brief      average_filter_init
 * @param      lpf :average_filter sturct
 * @param      length  :buff len
 * @retval     filtering result
 */
void Filter_Aver_Init(Filter_Window_TypeDef *lpf, uint8_t length)
{
    lpf->length = length;
    lpf->sum = 0;
}

/**
 * @brief      average_filter
 * @param      val  :inital value
 * @param      lpf :average_filter sturct
 * @retval     filtering result
 */
float Filter_Aver(float val, Filter_Window_TypeDef *lpf)
{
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

/**
 * @brief      bessel_filter
 * @param      val  :inital value
 * @param      lpf :bessel_filter sturct
 * @retval     filtering result
 */
float Filter_Bessel(float val, Filter_Bessel_TypeDef *lpf)
{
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

/**
 * @brief      alpha_beta_filter_init
 * @param      filt :alpha_beta_filter struct
 * @param      x0   :initial position state
 * @param      v0   :initial velocity state
 * @param      alpha:position gain
 * @param      beta :velocity gain
 */
void Filter_AlphaBeta_Init(Filter_AlphaBeta_TypeDef *filt, float x0, float v0, float alpha, float beta)
{
    filt->x = x0;
    filt->v = v0;
    filt->alpha = alpha;
    filt->beta = beta;
    filt->last_tick = 0.0f;
}

/**
 * @brief      alpha_beta_filter_update
 * @param      filt :alpha_beta_filter struct
 * @param      z    :measurement
 * @param      x    :position output
 * @param      v    :velocity output
 */
void Filter_AlphaBeta_Update(Filter_AlphaBeta_TypeDef *filt, float z, float *x, float *v)
{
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

    // Adjust per-stage cutoff so that the cascade has ~ -3dB at cut_off_frq_hz.
    // For N cascaded 1st-order low-pass sections:
    // |H(f)| = (1 / sqrt(1 + (f/fc_stage)^2))^N
    // Want |H(fc)| = 1/sqrt(2) => fc_stage = fc / sqrt(2^(1/N) - 1)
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

    float stage_in = val;
    for (uint8_t i = 0; i < filt->order; i++)
    {
        float y = alpha * stage_in + (1.0f - alpha) * filt->state[i];
        filt->state[i] = y;
        stage_in = y;
    }

    return stage_in;
}
