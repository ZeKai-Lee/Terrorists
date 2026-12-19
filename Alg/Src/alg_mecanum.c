#include "alg_mecanum.h"

static float absf(float v)
{
    if (v < 0.0f) {
        return -v;
    }
    return v;
}

/**
 * @brief 麦轮逆运动学解算，把车身三轴速度分配到四个轮子，超限时等比例缩放保方向
 * @param vx,vy,vw        前后、左右、旋转速度命令
 * @param max_wheel_speed 单轮转速上限
 * @param out             输出四轮目标转速
 */
void Mecanum_Calculate(float vx, float vy, float vw, float max_wheel_speed, Mecanum_Wheel_Speed_t *out)
{
    float lf = vx - vy + vw;
    float lb = vx + vy + vw;
    float rb = vx - vy - vw;
    float rf = vx + vy - vw;
    float maxVal = absf(lf);

    if (absf(lb) > maxVal)
    {
        maxVal = absf(lb);
    }
    if (absf(rb) > maxVal)
    {
        maxVal = absf(rb);
    }
    if (absf(rf) > maxVal)
    {
        maxVal = absf(rf);
    }

    if (maxVal > max_wheel_speed && maxVal > 0.0f)
    {
        float scale = max_wheel_speed / maxVal;
        lf *= scale;
        lb *= scale;
        rb *= scale;
        rf *= scale;
    }

    out->lf = lf;
    out->lb = lb;
    out->rb = rb;
    out->rf = rf;
}
