#include "alg_mecanum.h"

/**
 * @brief 计算输出速度的绝对值函数
 * @param val
 */
static float mecanum_abs(float val)
{
    return (val >= 0.0f) ? val : -val;
}

/**
 *
 * @param vx x轴速度
 * @param vy y轴速度
 * @param vw 旋转量
 * @param max_wheel_speed 经过麦轮解算，计算出的最大轮速
 * @param out 计算出给四个轮子独立的轮速
 */
void Mecanum_Calculate(float vx, float vy, float vw, float max_wheel_speed, Mecanum_Wheel_Speed_t *out)
{
    float lf = vx - vy + vw;
    float lb = vx + vy + vw;
    float rb = vx - vy - vw;
    float rf = vx + vy - vw;

    float max_val = mecanum_abs(lf);
    if (mecanum_abs(lb) > max_val) max_val = mecanum_abs(lb);
    if (mecanum_abs(rb) > max_val) max_val = mecanum_abs(rb);
    if (mecanum_abs(rf) > max_val) max_val = mecanum_abs(rf);

    // 等比例归一化限幅：防止叠加超速导致底盘走歪
    if (max_val > max_wheel_speed && max_val > 0.0f) {
        float scale = max_wheel_speed / max_val;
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