#include "alg_pid.h"

/**
 * @brief 初始化四轮pid
 * @param max_out 输出的pid最大值
 * @param max_iout 输出的积分项最大值
 * @param kp 比例系数
 * @param ki 积分系数
 * @param kd 微分系数
 */
void PID_Init(PID_Typedef *pid,float max_out,float max_iout,float kp,float ki,float kd)
{
    pid->Kp=kp;
    pid->Ki=ki;
    pid->Kd=kd;
    pid->max_out=max_out;
    pid->max_iout=max_iout;
    PID_Reset(pid);
}

/**
 * @param fdb 实时速度反馈值
 * @param set 目标速度
 */
float PID_Calc(PID_Typedef *pid,float fdb,float set)
{
    pid->set = set;
    pid->fdb = fdb;

    pid->error[1] = pid->error[0];
    pid->error[0] = pid->set - pid->fdb;

    pid->Pout = pid->Kp * pid->error[0];
    pid->Iout += pid->Ki * pid->error[0];
    pid->Dout = pid->Kd * (pid->error[0] - pid->error[1]);

    //防止积分过大，积分限幅
    if (pid->Iout > pid->max_iout)
    {
        pid->Iout = pid->max_iout;
    }
    else if (pid->Iout < -pid->max_iout)
    {
        pid->Iout = -pid->max_iout;
    }

    pid->out = pid->Pout +  pid->Iout + pid->Dout;

    //保护硬件，防止总输出过大
    if (pid->out > pid->max_out)
    {
        pid->out = pid->max_out;
    }
    else if (pid->out < -pid->max_out)
    {
        pid->out = -pid->max_out;
    }

    return pid->out;
}

/**
 * @brief 紧急清除pid
 */
void PID_Reset(PID_Typedef *pid)
{
    pid->out = 0.0f;
    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->error[0] = 0.0f;
    pid->error[1] = 0.0f;
}