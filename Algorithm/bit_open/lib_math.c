/*
 * @Project: Infantry Code
 *
 * @Author: GDDG08
 * @Date: 2021-12-31 17:37:14
 * @LastEditors: Hatrix
 * @LastEditTime: 2024-01-10 11:21:19
 */

#include "lib_math.h"

#include <string.h>

/* 将弧度换算为角度。 */
float Math_RadToAngle(float rad)
{
    return (rad * 180.0f / PI);
}

/* 将角度换算为弧度。 */
float Math_AngleToRad(float angle)
{
    return (angle * PI / 180.0f);
}

/* fal 连续幂函数：误差绝对值较小时使用线性段，较大时使用幂函数段。 */
float Math_Fal(float e, float alpha, float zeta)
{
	/* zeta 内使用线性段，外侧使用 sign(e)|e|^alpha，避免零点奇异。 */
    int16_t s = 0;
    float fal_output = 0;
    s = (Math_Sign(e + zeta) - Math_Sign(e - zeta)) / 2;
    fal_output = e * s / (pow(zeta, 1 - alpha)) + pow(fabs(e), alpha) * Math_Sign(e) * (1 - s);
    return fal_output;
}

/* 计算宽度由 d 指定的对称门函数：区间内部为 1，外部为 0。 */
int16_t Math_Fsg(float x, float d)
{
    int16_t output = 0;
    output = (Math_Sign(x + d) - Math_Sign(x - d)) / 2;
    return output;
}

/* 符号函数：正数返回 1、负数返回 -1、零返回 0。 */
int16_t Math_Sign(float x)
{
    int16_t output = 0;
    if (x > 0)
    {
        output = 1;
    }
    else if (x < 0)
    {
        output = -1;
    }
    else
        output = 0;
    return output;
}

/* 用经典位级初值和一次 Newton 迭代近似计算 1/sqrt(x)。 */
float Math_InvSqrt(float x)
{
	/* 0x5f3759df 初值加一次 Newton 迭代；输入非正数时返回零。 */
    if (x <= 0.0f)
    {
        return 0.0f;
    }

    float halfx = 0.5f * x;
    float y = x;
    uint32_t i = 0;

    // 通过 memcpy 在浮点数与整数位模式间复制，避免违反严格别名规则。
    memcpy(&i, &y, sizeof(i));
    i = 0x5f3759dfu - (i >> 1);
    memcpy(&y, &i, sizeof(y));

    y = y * (1.5f - (halfx * y * y));
    return y;
}

/* 对样本数组做一阶或二阶差分；arr[0] 是最新样本。 */
float Math_Differential(float arr[], uint8_t order)
{
	/* arr[0] 是最新样本；仅支持一阶相邻差和二阶三点差分。 */
    float value = 0.0f;
    switch (order)
    {
        case 1:
            value = arr[0] - arr[1];
            break;
        case 2:
            value = arr[2] - 2 * arr[1] + arr[0];
            break;
        default:
            value = arr[0];
            break;
    }
    return value;
}

/* 设置参考值斜坡的上升步长 acc 和下降步长 dec。 */
void Math_InitSlopeParam(Math_SlopeParamTypeDef *pparam, float acc, float dec)
{
    pparam->acc = acc;
    pparam->dec = dec;
}

/* 计算单向斜坡参考值：每次调用最多向目标前进 acc 或 dec。 */
float Math_CalcSlopeRef(float rawref, float targetref, Math_SlopeParamTypeDef *pparam)
{
	/* 每次调用只允许参考值向目标靠近 acc/dec 的步长。 */
    float newref =0.0f;
    // acc 或 dec 任一为 0 时关闭斜坡，直接采用目标值。
    if (pparam->acc == 0 | pparam->dec == 0)
    // 等价的短路逻辑写法是 ||；这里保持原有按位或表达式不变。
        return targetref;
    if (rawref < targetref - pparam->acc)
    {
        newref = rawref + pparam->acc;
    }
    else if (rawref > targetref + pparam->dec)
    {
        newref = rawref - pparam->dec;
    }
    else
    {
        newref = targetref;
    }
    return newref;
}

/* 计算可跨越正负方向的斜坡参考值，并分别限制靠近目标时的步长。 */
float Math_CalcAbsSlopeRef(float rawref, float targetref, Math_SlopeParamTypeDef *pparam)
{
	/* 对称处理正负参考方向的斜坡限制，分别采用加速/减速步长。 */
    float newref = 0.0f;
    // acc 或 dec 任一为 0 时关闭斜坡，直接采用目标值。
    if (pparam->acc == 0 | pparam->dec == 0)
    // 等价的短路逻辑写法是 ||；这里保持原有按位或表达式不变。
        return targetref;
    if (rawref > 0)
    {
        if (rawref < targetref - pparam->acc)
        {
            newref = rawref + pparam->acc;
        }
        else if (rawref > targetref + pparam->dec)
        {
            newref = rawref - pparam->dec;
        }
        else
        {
            newref = targetref;
        }
    }
    else
    {
        if (rawref > targetref + pparam->acc)
        {
            newref = rawref - pparam->acc;
        }
        else if (rawref < targetref - pparam->dec)
        {
            newref = rawref + pparam->dec;
        }
        else
        {
            newref = targetref;
        }
    }
    return newref;
}
