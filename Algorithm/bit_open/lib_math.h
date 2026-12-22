/*
 * @Project: Infantry Code
 *
 * @Author: GDDG08
 * @Date: 2021-12-31 17:37:14
 * @LastEditors: Hatrix
 * @LastEditTime: 2024-07-21 18:11:33
 */

#ifndef ALG_MATH_H
#define ALG_MATH_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <math.h>
#include "stdlib.h"
#include <stdint.h>

#define PI 3.14159265359f

/* 把变量原地夹到 [-max, max]；宏参数应为可赋值的数值变量。 */
#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }

/* 把变量原地夹到 [min, max]。 */
#define LimitMaxMin(input, max, min) \
    {                                \
        if (input > max)             \
        {                            \
            input = max;             \
        }                            \
        else if (input < min)        \
        {                            \
            input = min;             \
        }                            \
    }

/* 仅在 input 越过当前边界时，用 input 更新 max 或 min。 */
#define GetMaxandMinRange(input, max, min) \
    {                                      \
        if (input >= max)                  \
        {                                  \
            max = input;                   \
        }                                  \
        else if (input <= min)             \
        {                                  \
            min = input;                   \
        }                                  \
    }

    /* 参考值斜坡限制参数：每次更新允许上升 acc、下降 dec。 */
    typedef struct
    {
        float acc;
        float dec;
    } Math_SlopeParamTypeDef;

    float Math_RadToAngle(float rad);
    float Math_AngleToRad(float angle);
    /* fal 非线性函数：零点附近线性，外侧按误差幂函数变化。 */
    float Math_Fal(float e, float alpha, float zeta);
    int16_t Math_Fsg(float x, float d);
    int16_t Math_Sign(float Input);
    /* 快速近似 1/sqrt(x)，用于方向向量或四元数归一化。 */
    float Math_InvSqrt(float x);
    void Math_InitSlopeParam(Math_SlopeParamTypeDef *pparam, float acc, float dec);
    float Math_CalcSlopeRef(float rawref, float targetref, Math_SlopeParamTypeDef *pparam);
    float Math_CalcAbsSlopeRef(float rawref, float targetref, Math_SlopeParamTypeDef *pparam);
    /* 最近误差序列的一阶/二阶差分；此函数不按 dt 归一化。 */
    float Math_Differential(float arr[], uint8_t order);

#ifdef __cplusplus
}
#endif

#endif
