#include "drv_motor.h"
#include "main.h"
// 实例化4个闭环电机对象
Motor_Device_t s_motors[Motor_NUM];

/**
 * @brief 初始化四路电机硬件及各自的速度环PID参数
 */
void Drv_Motor_Init(void)
{
    Bsp_Motor_Init();

    for (uint8_t i = 0; i < Motor_NUM; i++) {
        s_motors[i].id = (Motor_ID_e)i;
        s_motors[i].target_speed = 0.0f;
        s_motors[i].current_speed = 0.0f;
        // 沿用你单电机测试通过的PID参数，后续可根据整车负载微调
        PID_Init(&s_motors[i].pid, BSP_MAX_PWM, 4000.0f, 10.0f, 1.0f, 0.0f);
    }
}

/**
 *  @brief 单独设定某一个轮子的目标转速（调试极性时有用）
 */
void Drv_Motor_Set_Target_Speed(Motor_ID_e id, float speed)
{
    if (id >= Motor_NUM) return;
    s_motors[id].target_speed = speed;
}

/**
 * @brief 一次性设定四个轮子的目标转速
 */
void Drv_Motor_Set_All_Speed(float lf, float lb, float rb, float rf)
{
    s_motors[Motor_LF].target_speed = lf;
    s_motors[Motor_LB].target_speed = lb;
    s_motors[Motor_RB].target_speed = rb;
    s_motors[Motor_RF].target_speed = rf;
}

/**
 * @brief 获取指定轮子的当前实际转速（方便调参）
 */
float Drv_Motor_Get_Current_Speed(Motor_ID_e id)
{
    if (id >= Motor_NUM) return 0.0f;
    return s_motors[id].current_speed;
}

/**
 *  @brief 紧急停车：清空所有目标速度、积分误差并制动
 */
void Drv_Motor_Stop_All(void)
{
    for (uint8_t i = 0; i < Motor_NUM; i++)
    {
        s_motors[i].target_speed = 0.0f;
        PID_Reset(&s_motors[i].pid);
        Bsp_Motor_Set_PWM((Motor_ID_e)i, 0.0f);
    }
}

/**
 * @brief 四电机同步闭环控制周期函数（放入TIM6定时器中断中调用）
 */
void Drv_Motor_Loop(void)
{
    // 1. 集中采样：同一时刻冻结四个轮子的速度快照
    for (uint8_t i = 0; i < Motor_NUM; i++)
    {
        s_motors[i].current_speed = Bsp_Motor_Read_Speed((Motor_ID_e)i);
    }

    // 2. 独立PID计算+集中输出PWM
    for (uint8_t i = 0; i < Motor_NUM; i++)
    {
        float out_pwm = PID_Calc(&s_motors[i].pid,s_motors[i].current_speed, s_motors[i].target_speed);
        Bsp_Motor_Set_PWM((Motor_ID_e)i, out_pwm);
    }
}