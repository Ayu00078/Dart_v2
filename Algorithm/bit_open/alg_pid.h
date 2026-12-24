/*
 * @Project: Infantry Code
 *
 * @Author: GDDG08
 * @Date: 2021-12-31 17:37:14
 * @LastEditors: Please set LastEditors
 * @LastEditTime: 2024-04-19 23:25:35
 */

#ifndef ALG_PID_H
#define ALG_PID_H

#ifdef __cplusplus
extern "C"
{
#endif

#include "lib_math.h"
#include "lib_filter.h"

    /* 普通 PID 的离散实现方式：绝对位置式或增量式。 */
    typedef enum
    {
        PID_POSITION = 0u,
        PID_DELTA = 1u
    } PID_ModeEnum;

    /*
     * 普通 PID 状态。ref/fdb 使用调用方定义的同一单位，dt 以秒计。
     * sum 保存积分相关状态，err 保存最近三次误差，err_fdf 保存最近目标值，
     * 后者用于目标变化率前馈；微分项和前馈项各自带低通滤波器。
     */
    typedef struct
    {
        PID_ModeEnum pid_mode;
        float kp;
        float ki;
        float kd;
		float dt;
        float kf;
        float sum_max;
        float output_max;
        Filter_Lowpass_TypeDef d_filter;
        Filter_Lowpass_TypeDef kf_filter;

        float ref;
        float fdb;
        float sum;
        float output;

        float err[3];
        float err_fdf[3]; // 最近参考值，用于计算参考变化率前馈。
        float err_lim;    // 增量式输出限幅产生的积分抗饱和回灌量。
        float output_fdf; // 已滤波的前馈输出。
    } PID_TypeDef;

    /* 模糊规则表中误差等级从负大 NB 到正大 PB，共七级。 */
    typedef enum
    {
        NB = 0,
        NM = 1,
        NS = 2,
        ZO = 3,
        PS = 4,
        PM = 5,
        PB = 6,
    } FuzzyPID_TableEnum;

    /* 模糊化输入允许映射的左右端点；越界值会饱和到边缘等级。 */
    typedef struct
    {
        float left;
        float right;
    } Interval;

    /*
     * 模糊 PID 运行状态。二维版本根据误差和误差变化量选 kp/ki/kd；
     * 三个 set 数组分别提供七级实际系数，rule 表提供 7×7 等级索引。
     * FuzzyEPID 复用此结构，但只根据误差一维调整系数。
     */
    typedef struct
    {
        float kp;
        float ki;
        float kd;
		float kf;
		float dt;
        float sum_max;
        float output_max;

        const uint8_t (*kp_rule)[7];
        const uint8_t (*ki_rule)[7];
        const uint8_t (*kd_rule)[7];
        float *kp_set;
        float *ki_set;
        float *kd_set;

        Interval error_range;
        Interval error_change_range;
        Filter_Lowpass_TypeDef d_filter;
        Filter_Lowpass_TypeDef kf_filter;

        float ref;
        float fdb;
        float sum;
        float output;

		float derror;
		float ref_derror;
		float err[2];
        float err_fdf[2]; // 最近参考值，用于计算参考变化率前馈。
        float output_fdf; // 已滤波的前馈输出。

    } FuzzyPID_TypeDef;

	/* 设置 PID 系数、积分/输出上限以及微分和目标前馈滤波参数。 */
	void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd, float kf,
	          float sum_max, float output_max, float kd_cutoff_frq, float kf_cutoff_frq);
    void PID_Clear(PID_TypeDef *pid);
    /* 各 Calc 接口的 dt_s 是本次控制更新间隔（秒），与 IMU 样本周期独立。 */
    float PID_Calc(PID_TypeDef *pid, float dt_s);
    void PID_SetRef(PID_TypeDef *pid, float ref);
    void PID_SetFdb(PID_TypeDef *pid, float fdb);

	/* 初始化二维模糊 PID；输入范围和各级系数数组由调用方持有。 */
	void FuzzyPID_Init(FuzzyPID_TypeDef *fuzzy_pid,
                   float kp_set[7], float ki_set[7], float kd_set[7],
                   Interval *error_range, Interval *error_change_range,
				   float kf, float sum_max, float output_max, float d_cutoff_frq, float kf_cutoff_frq);
	void FuzzyPID_Clear(FuzzyPID_TypeDef *fuzzy_pid);
    float FuzzyPID_Calc(FuzzyPID_TypeDef *fuzzy_pid, float dt_s);
    void FuzzyPID_SetRef(FuzzyPID_TypeDef *fuzzy_pid, float ref);
    void FuzzyPID_SetFdb(FuzzyPID_TypeDef *fuzzy_pid, float fdb);
    /* 二维推理按规则表取四个相邻等级系数并双线性插值。 */
    float DeFuzzy(const uint8_t (*rule)[7], float *set, Interval *eRange, Interval *ecRange, float e, float ec);
    void FuzzyEPID_Init(FuzzyPID_TypeDef *fuzzy_epid,
                   float kp_set[7], float ki_set[7], float kd_set[7],
                   Interval *error_range,
                   float kf, float sum_max, float output_max, float d_cutoff_frq, float kf_cutoff_frq);
    void FuzzyEPID_Clear(FuzzyPID_TypeDef *fuzzy_epid);
    float FuzzyEPID_Calc(FuzzyPID_TypeDef *fuzzy_epid, float dt_s);
    void FuzzyEPID_SetRef(FuzzyPID_TypeDef *fuzzy_epid, float ref);
    void FuzzyEPID_SetFdb(FuzzyPID_TypeDef *fuzzy_epid, float fdb);
    /* 一维推理在误差对应的两个相邻等级系数之间线性插值。 */
    float DeFuzzyE(float *set, Interval *eRange, float e);

#ifdef __cplusplus
}
#endif

#endif
