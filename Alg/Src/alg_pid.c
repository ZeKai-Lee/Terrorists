#include "alg_pid.h"

/** @brief 初始化位置式 PID 参数与限幅并清零状态 */
void PID_Init(PID_Typedef *pid, float max_out, float max_iout, float kp, float ki, float kd)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    PID_Reset(pid);
}

/** @brief 位置式 PID 单拍计算，带积分限幅与总输出限幅 */
float PID_Calc(PID_Typedef *pid, float fdb, float set)
{
    pid->set = set;
    pid->fdb = fdb;
    pid->error[1] = pid->error[0];
    pid->error[0] = pid->set - pid->fdb;

    /* 算比例、积分和微分三项 */
    pid->Pout = pid->Kp * pid->error[0];
    pid->Iout += pid->Ki * pid->error[0];
    pid->Dout = pid->Kd * (pid->error[0] - pid->error[1]);

    /* 积分限幅，防止饱和 */
    if (pid->Iout > pid->max_iout) {
        pid->Iout = pid->max_iout;
    } else if (pid->Iout < -pid->max_iout) {
        pid->Iout = -pid->max_iout;
    }

    /* 总输出限幅 */
    pid->out = pid->Pout + pid->Iout + pid->Dout;
    if (pid->out > pid->max_out) {
        pid->out = pid->max_out;
    } else if (pid->out < -pid->max_out) {
        pid->out = -pid->max_out;
    }
    return pid->out;
}

/** @brief 清空 PID 积分和历史误差 */
void PID_Reset(PID_Typedef *pid)
{
    pid->out = 0.0f;
    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->error[0] = 0.0f;
    pid->error[1] = 0.0f;
}
