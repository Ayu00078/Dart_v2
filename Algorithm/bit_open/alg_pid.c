/*
 * @Project: Infantry Code
 *
 * @Author: GDDG08
 * @Date: 2021-12-31 17:37:14
 * @LastEditors: Hatrix
 * @LastEditTime: 2024-07-22 19:49:53
 */

#include "alg_pid.h"
#include <float.h>

/* 初始化时尚无控制间隔，首步由调用方从采集起点计时。 */
void PID_Init(PID_TypeDef* pid, float kp, float ki, float kd, float kf,
              float sum_max, float output_max, float kd_cutoff_frq, float kf_cutoff_frq)
{
    pid->pid_mode = PID_POSITION;
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->dt = 0.0f;
    pid->kf = kf;
    pid->sum_max = sum_max;
    pid->output_max = output_max;
    Filter_Lowpass_Init(kd_cutoff_frq, &(pid->d_filter));
    Filter_Lowpass_Init(kf_cutoff_frq, &(pid->kf_filter));
}

void PID_Clear(PID_TypeDef* pid)
{
    pid->sum = 0;
    pid->output_fdf = 0;
    pid->output = 0;
}

float PID_Calc(PID_TypeDef* pid, float dt_s)
{
    if (!(dt_s > 0.0f && dt_s <= FLT_MAX)) return 0.0f;
    pid->dt = dt_s;
    /* ref 是期望值，fdb 是测量值；误差始终按“期望减测量”定义。 */
    if(pid->pid_mode == PID_POSITION)
    {
        float dError = 0.0f, Error = 0.0f, ref_dError = 0.0f;
        Error = pid->ref - pid->fdb;
        pid->err[2] = pid->err[1];
        pid->err[1] = pid->err[0];
        pid->err[0] = Error;
        dError = Math_Differential(pid->err, 1);
        pid->err_fdf[2] = pid->err_fdf[1];
        pid->err_fdf[1] = pid->err_fdf[0];
        pid->err_fdf[0] = pid->ref;
        ref_dError = Math_Differential(pid->err_fdf, 1);

        /* 梯形积分用当前/上次误差的均值，之后先限制积分状态。 */
        pid->sum = (float)((double)pid->sum + (double)pid->ki * 0.5 * (double)(pid->err[0] + pid->err[1]) * (double)pid->dt);
        LimitMax(pid->sum, pid->sum_max);
        /* 保留原前馈的目标差分定义。 */
        pid->output_fdf = Filter_Lowpass(pid->kf * ref_dError, &pid->kf_filter, pid->dt);
        pid->output = pid->kp * Error + pid->sum + pid->kd * Filter_Lowpass(dError / pid->dt, &pid->d_filter, pid->dt);
        pid->output += pid->output_fdf;
        LimitMax(pid->output, pid->output_max);
    }

    else if(pid->pid_mode == PID_DELTA)
    {
        float dError = 0.0f, ddError = 0.0f, Error = 0.0f, ref_dError = 0.0f;
        Error = pid->ref - pid->fdb;
        pid->err[2] = pid->err[1];
        pid->err[1] = pid->err[0];
        pid->err[0] = Error;
        dError = Math_Differential(pid->err, 1);
        ddError = Math_Differential(pid->err, 2);
        pid->err_fdf[2] = pid->err_fdf[1];
        pid->err_fdf[1] = pid->err_fdf[0];
        pid->err_fdf[0] = pid->ref;
        ref_dError = Math_Differential(pid->err_fdf, 1);

        /* 增量式将 err_lim 回灌到等效积分状态，以抵消上次输出饱和量。 */
        if(pid->kp == 0)
        {
            pid->sum = Error;
        }
        else
        {
            pid->sum = Error + pid->err_lim / pid->kp;
        }
        LimitMax(pid->sum, pid->sum_max);
        pid->output_fdf = Filter_Lowpass(pid->kf * ref_dError, &pid->kf_filter, pid->dt);
        pid->output = pid->kp * dError + pid->ki * pid->sum + pid->kd * Filter_Lowpass(ddError, &pid->d_filter, pid->dt);
        pid->output += pid->output_fdf;
        float temp_limit = pid->output;
        LimitMax(pid->output, pid->output_max);
        pid->err_lim = pid->output - temp_limit;
    }
    return pid->output;
}

void PID_SetRef(PID_TypeDef* pid, float ref)
{
    pid->ref = ref;
}

void PID_SetFdb(PID_TypeDef* pid, float fdb)
{
    pid->fdb = fdb;
}

static const uint8_t Kp_RuleList[7][7] =
{
    /* 行为误差等级、列为误差变化等级；单元格索引对应七级系数数组。 */
    {PB, PB, PM, PM, PM, ZO, ZO},
    {PB, PM, PM, PM, PS, ZO, NS},
    {PM, PM, PS, PS, ZO, NS, NS},
    {PM, PS, PS, ZO, NS, NS, NM},
    {PS, PS, ZO, NS, NS, NM, NM},
    {PS, ZO, NS, NM, NM, NM, NB},
    {ZO, ZO, NM, NM, NM, NB, NB}
};

static const uint8_t Ki_RuleList[7][7] =
{
    {NB, NB, NM, NM, NS, ZO, ZO},
    {NB, NM, NM, NS, NS, ZO, ZO},
    {NB, NM, NS, NS, ZO, PS, PS},
    {NM, NM, NS, ZO, PS, PM, PM},
    {NM, NS, ZO, PS, PS, PM, PB},
    {ZO, ZO, PS, PS, PM, PM, PB},
    {ZO, ZO, PS, PM, PM, PB, PB}
};

static const uint8_t Kd_RuleList[7][7] =
{
    {PB, NS, NB, NB, NB, NM, PS},
    {PS, PM, NB, NM, NM, NS, ZO},
    {ZO, NS, PS, NM, NS, NS, ZO},
    {ZO, NS, NS, ZO, NS, NS, ZO},
    {ZO, ZO, ZO, ZO, NS, ZO, ZO},
    {PB, NS, PS, PS, PS, NM, PB},
    {PB, PM, PM, PM, PS, PS, NB}
};

void FuzzyPID_Init(FuzzyPID_TypeDef* fuzzy_pid,
                   float kp_set[7], float ki_set[7], float kd_set[7],
                   Interval* error_range, Interval* error_change_range,
                   float kf, float sum_max, float output_max, float d_cutoff_frq, float kf_cutoff_frq)
{
    fuzzy_pid->kp_rule = Kp_RuleList;
    fuzzy_pid->ki_rule = Ki_RuleList;
    fuzzy_pid->kd_rule = Kd_RuleList;
    fuzzy_pid->kp_set = kp_set;
    fuzzy_pid->ki_set = ki_set;
    fuzzy_pid->kd_set = kd_set;
    fuzzy_pid->error_range = *error_range;
    fuzzy_pid->error_change_range = *error_change_range;

    fuzzy_pid->dt = 0.0f;
    fuzzy_pid->kf = kf;
    fuzzy_pid->sum_max = sum_max;
    fuzzy_pid->output_max = output_max;
    Filter_Lowpass_Init(d_cutoff_frq, &(fuzzy_pid->d_filter));
    Filter_Lowpass_Init(kf_cutoff_frq, &(fuzzy_pid->kf_filter));
}

void FuzzyPID_Clear(FuzzyPID_TypeDef* fuzzy_pid)
{
    fuzzy_pid->sum = 0;
    fuzzy_pid->output_fdf = 0;
    fuzzy_pid->output = 0;
}

float FuzzyPID_Calc(FuzzyPID_TypeDef* fuzzy_pid, float dt_s)
{
    /* 先按误差和误差差分刷新三个 PID 系数，再执行带限幅的位置式 PID。 */
    float Error = 0.0f;
    if (!(dt_s > 0.0f && dt_s <= FLT_MAX)) return 0.0f;
    fuzzy_pid->dt = dt_s;
    Error = fuzzy_pid->ref - fuzzy_pid->fdb;
    fuzzy_pid->err[1] = fuzzy_pid->err[0];
    fuzzy_pid->err[0] = Error;
    fuzzy_pid->derror = Math_Differential(fuzzy_pid->err, 1);

    fuzzy_pid->err_fdf[1] = fuzzy_pid->err_fdf[0];
    fuzzy_pid->err_fdf[0] = fuzzy_pid->ref;
    fuzzy_pid->ref_derror = Math_Differential(fuzzy_pid->err_fdf, 1);

    fuzzy_pid->kp = DeFuzzy(fuzzy_pid->kp_rule, fuzzy_pid->kp_set, &(fuzzy_pid->error_range), &(fuzzy_pid->error_change_range), Error, fuzzy_pid->derror);
    fuzzy_pid->ki = DeFuzzy(fuzzy_pid->ki_rule, fuzzy_pid->ki_set, &(fuzzy_pid->error_range), &(fuzzy_pid->error_change_range), Error, fuzzy_pid->derror);
    fuzzy_pid->kd = DeFuzzy(fuzzy_pid->kd_rule, fuzzy_pid->kd_set, &(fuzzy_pid->error_range), &(fuzzy_pid->error_change_range), Error, fuzzy_pid->derror);

    fuzzy_pid->sum = (float)((double)fuzzy_pid->sum + (double)fuzzy_pid->ki * 0.5 *
                            (double)(fuzzy_pid->err[0] + fuzzy_pid->err[1]) * (double)fuzzy_pid->dt);
    LimitMax(fuzzy_pid->sum, fuzzy_pid->sum_max);
    fuzzy_pid->output_fdf = Filter_Lowpass(fuzzy_pid->kf * fuzzy_pid->ref_derror, &fuzzy_pid->kf_filter, dt_s);
    fuzzy_pid->output = fuzzy_pid->kp * Error + fuzzy_pid->sum + fuzzy_pid->kd *
                        Filter_Lowpass(fuzzy_pid->derror / fuzzy_pid->dt, &fuzzy_pid->d_filter, dt_s);
    fuzzy_pid->output += fuzzy_pid->output_fdf;
    LimitMax(fuzzy_pid->output, fuzzy_pid->output_max);
    return fuzzy_pid->output;
}

void FuzzyPID_SetRef(FuzzyPID_TypeDef* fuzzy_pid, float ref)
{
    fuzzy_pid->ref = ref;
}

void FuzzyPID_SetFdb(FuzzyPID_TypeDef* fuzzy_pid, float fdb)
{
    fuzzy_pid->fdb = fdb;
}

float P, Pc;
float DeFuzzy(const uint8_t (*rule)[7], float* set, Interval* eRange, Interval* ecRange, float e, float ec)
{
    /* 把实际输入范围线性映射到 [-3,3]，每个轴最多落在相邻两级之间。 */
    float mappedE = 3 * (2 * e - eRange->right - eRange->left) / (eRange->right - eRange->left);
    // 注意：当前移植实现用误差 e 计算 mappedEC，而不是用误差变化量 ec；
    // 这会影响二维模糊规则的第二个输入，后续调整参数前应结合原工程核验。
    float mappedEC = 3 * (2 * e - ecRange->right - ecRange->left) / (ecRange->right - ecRange->left);
    // float mappedEC = 3 * (2 * ec - ecRange->right - ecRange->left) / (ecRange->right - ecRange->left);
    P = mappedE;
    Pc = mappedEC;
    uint8_t eIndex1 = 0, eIndex2 = 0;
    uint8_t ecIndex1 = 0, ecIndex2 = 0;
    float eWeight = 0.0f;
    float ecWeight = 0.0f;
    if(mappedE < -3)
    {
        eIndex1 = NB;
        eIndex2 = NB;
        eWeight = 0;
    }
    else if(mappedE < -2)
    {
        eIndex1 = NB;
        eIndex2 = NM;
        eWeight = mappedE + 3;
    }
    else if(mappedE < -1)
    {
        eIndex1 = NM;
        eIndex2 = NS;
        eWeight = mappedE + 2;
    }
    else if(mappedE < 0)
    {
        eIndex1 = NS;
        eIndex2 = ZO;
        eWeight = mappedE + 1;
    }
    else if(mappedE < 1)
    {
        eIndex1 = ZO;
        eIndex2 = PS;
        eWeight = mappedE;
    }
    else if(mappedE < 2)
    {
        eIndex1 = PS;
        eIndex2 = PM;
        eWeight = mappedE - 1;
    }
    else if(mappedE < 3)
    {
        eIndex1 = PM;
        eIndex2 = PB;
        eWeight = mappedE - 2;
    }
    else
    {
        eIndex1 = PB;
        eIndex2 = PB;
        eWeight = 0;
    }

    if(mappedEC < -3)
    {
        ecIndex1 = NB;
        ecIndex2 = NB;
        ecWeight = 0;
    }
    else if(mappedEC < -2)
    {
        ecIndex1 = NB;
        ecIndex2 = NM;
        ecWeight = mappedEC + 3;
    }
    else if(mappedEC < -1)
    {
        ecIndex1 = NM;
        ecIndex2 = NS;
        ecWeight = mappedEC + 2;
    }
    else if(mappedEC < 0)
    {
        ecIndex1 = NS;
        ecIndex2 = ZO;
        ecWeight = mappedEC + 1;
    }
    else if(mappedEC < 1)
    {
        ecIndex1 = ZO;
        ecIndex2 = PS;
        ecWeight = mappedEC;
    }
    else if(mappedEC < 2)
    {
        ecIndex1 = PS;
        ecIndex2 = PM;
        ecWeight = mappedEC - 1;
    }
    else if(mappedEC < 3)
    {
        ecIndex1 = PM;
        ecIndex2 = PB;
        ecWeight = mappedEC - 2;
    }
    else
    {
        ecIndex1 = PB;
        ecIndex2 = PB;
        ecWeight = 0;
    }
    /* 根据两轴权重对四个角点系数做双线性插值。 */
    return set[rule[eIndex1][ecIndex1]] * (1 - eWeight) * (1 - ecWeight) + set[rule[eIndex1][ecIndex2]] * (1 - eWeight) * ecWeight + set[rule[eIndex2][ecIndex1]] * eWeight * (1 - ecWeight) + set[rule[eIndex2][ecIndex2]] * eWeight * ecWeight;
}

void FuzzyEPID_Init(FuzzyPID_TypeDef* fuzzy_pid,
                   float kp_set[7], float ki_set[7], float kd_set[7],
                   Interval* error_range,
                   float kf, float sum_max, float output_max, float d_cutoff_frq, float kf_cutoff_frq)
{
    fuzzy_pid->kp_set = kp_set;
    fuzzy_pid->ki_set = ki_set;
    fuzzy_pid->kd_set = kd_set;
    fuzzy_pid->error_range = *error_range;

    fuzzy_pid->dt = 0.0f;
    fuzzy_pid->kf = kf;
    fuzzy_pid->sum_max = sum_max;
    fuzzy_pid->output_max = output_max;
    Filter_Lowpass_Init(d_cutoff_frq, &(fuzzy_pid->d_filter));
    Filter_Lowpass_Init(kf_cutoff_frq, &(fuzzy_pid->kf_filter));
}

void FuzzyEPID_Clear(FuzzyPID_TypeDef* fuzzy_pid)
{
    fuzzy_pid->sum = 0;
    fuzzy_pid->output_fdf = 0;
    fuzzy_pid->output = 0;
}

float FuzzyEPID_Calc(FuzzyPID_TypeDef* fuzzy_pid, float dt_s)
{
    /* 一维版本只根据误差调整 kp/ki/kd，其余积分、微分和前馈结构沿用 PID。 */
    float Error = 0.0f;
    if (!(dt_s > 0.0f && dt_s <= FLT_MAX)) return 0.0f;
    fuzzy_pid->dt = dt_s;
    Error = fuzzy_pid->ref - fuzzy_pid->fdb;
    fuzzy_pid->err[1] = fuzzy_pid->err[0];
    fuzzy_pid->err[0] = Error;
    fuzzy_pid->derror = Math_Differential(fuzzy_pid->err, 1);

    fuzzy_pid->err_fdf[1] = fuzzy_pid->err_fdf[0];
    fuzzy_pid->err_fdf[0] = fuzzy_pid->ref;
    fuzzy_pid->ref_derror = Math_Differential(fuzzy_pid->err_fdf, 1);

    fuzzy_pid->kp = DeFuzzyE(fuzzy_pid->kp_set, &(fuzzy_pid->error_range), Error);
    fuzzy_pid->ki = DeFuzzyE(fuzzy_pid->ki_set, &(fuzzy_pid->error_range), Error);
    fuzzy_pid->kd = DeFuzzyE(fuzzy_pid->kd_set, &(fuzzy_pid->error_range), Error);

    fuzzy_pid->sum = (float)((double)fuzzy_pid->sum + (double)fuzzy_pid->ki * 0.5 *
                            (double)(fuzzy_pid->err[0] + fuzzy_pid->err[1]) * (double)fuzzy_pid->dt);
    LimitMax(fuzzy_pid->sum, fuzzy_pid->sum_max);
    fuzzy_pid->output_fdf = Filter_Lowpass(fuzzy_pid->kf * fuzzy_pid->ref_derror, &fuzzy_pid->kf_filter, dt_s);
    fuzzy_pid->output = fuzzy_pid->kp * Error + fuzzy_pid->sum + fuzzy_pid->kd *
                        Filter_Lowpass(fuzzy_pid->derror / fuzzy_pid->dt, &fuzzy_pid->d_filter, dt_s);
    fuzzy_pid->output += fuzzy_pid->output_fdf;
    LimitMax(fuzzy_pid->output, fuzzy_pid->output_max);
    return fuzzy_pid->output;
}

void FuzzyEPID_SetRef(FuzzyPID_TypeDef* fuzzy_pid, float ref)
{
    fuzzy_pid->ref = ref;
}

void FuzzyEPID_SetFdb(FuzzyPID_TypeDef* fuzzy_pid, float fdb)
{
    fuzzy_pid->fdb = fdb;
}

float P_E;
float DeFuzzyE(float* set, Interval* eRange, float e)
{
    /* 输入映射到七级语言区间，在边界饱和，内部对相邻系数线性插值。 */
    float mappedE = 3 * (2 * e - eRange->right - eRange->left) / (eRange->right - eRange->left);
    P_E = mappedE;
    uint8_t eIndex1 = 0, eIndex2 = 0;
    float eWeight = 0.0f;
    if(mappedE < -3)
    {
        eIndex1 = NB;
        eIndex2 = NB;
        eWeight = 0;
    }
    else if(mappedE < -2)
    {
        eIndex1 = NB;
        eIndex2 = NM;
        eWeight = mappedE + 3;
    }
    else if(mappedE < -1)
    {
        eIndex1 = NM;
        eIndex2 = NS;
        eWeight = mappedE + 2;
    }
    else if(mappedE < 0)
    {
        eIndex1 = NS;
        eIndex2 = ZO;
        eWeight = mappedE + 1;
    }
    else if(mappedE < 1)
    {
        eIndex1 = ZO;
        eIndex2 = PS;
        eWeight = mappedE;
    }
    else if(mappedE < 2)
    {
        eIndex1 = PS;
        eIndex2 = PM;
        eWeight = mappedE - 1;
    }
    else if(mappedE < 3)
    {
        eIndex1 = PM;
        eIndex2 = PB;
        eWeight = mappedE - 2;
    }
    else
    {
        eIndex1 = PB;
        eIndex2 = PB;
        eWeight = 0;
    }

    return set[eIndex1] * (1 - eWeight) + set[eIndex2] * eWeight;
}
