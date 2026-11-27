#include "alg_mecanum.h"

//计算所需的绝对值函数
static float mecanum_abs(float val)
{
    return (val >= 0.0f) ? val : -val;
}

/**
 * @brief  麦克纳姆轮运动学逆解（俯视 O 型布局，右手坐标系）
 * @param  vx              前后平移速度（向前为正）
 * @param  vy              左右平移速度（向左为正）
 * @param  vw              原地旋转速度（逆时针/左转为正）
 * @param  max_wheel_speed 单轮允许的最大目标速度（单位与底层一致，如 200.0f）
 * @param  out             输出四个轮子的目标速度结构体
 */
void Mecanum_Calculate(float vx, float vy, float vw, float max_wheel_speed, Mecanum_Wheel_Speed_t *out)
{
    // 运动学逆解：把整车三轴指令拆分成 4 个轮子的目标速度
    float lf = vx - vy - vw;
    float lb = vx + vy - vw;
    float rb = vx - vy + vw;
    float rf = vx + vy + vw;

    // 找出四个轮子中速度绝对值的最大值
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

    // 将最终结果写入输出结构体
    out->lf = lf;
    out->lb = lb;
    out->rb = rb;
    out->rf = rf;
}