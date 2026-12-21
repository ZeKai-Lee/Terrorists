#include "drv_motor.h"

/* 1U=左前轮编码器损坏时启用软替代 */
#define MOTOR_LF_USE_ESTIMATED_SPEED    1U
#define LF_FALLBACK_PWM_PER_CNT         25.0f   /* 无可用参考轮时的开环估算比例 */
#define LF_REF_MIN_TARGET_SPEED         2.0f    /* 参考轮参与按比例换算的最小目标速度 */
#define LF_PWM_RATIO_LIMIT              1.5f    /* 跟随参考轮 PWM 时的最大缩放倍数 */

typedef struct {
    float kp;
    float ki;
    float kd;
    float max_integral_out;
} Motor_PidConfig_t;

/* 四轮速度环PID参数：LF, LB, RB, RF */
static const Motor_PidConfig_t motor_pid_table[Motor_NUM] = {
    [Motor_LF] = {40.0f, 0.8f, 0.0f, 3500.0f},
    [Motor_LB] = {25.0f, 0.9f, 0.0f, 3500.0f},
    [Motor_RB] = {28.0f, 0.9f, 0.0f, 3500.0f},
    [Motor_RF] = {30.0f, 0.8f, 0.0f, 3500.0f}
};

static Motor_Device_t motor_list[Motor_NUM];
static float previous_target_speed[Motor_NUM];

/** @brief 把单轮目标速度限制在最大转速内 */
static float clamp_wheel_speed(float speed)
{
    if (speed < -WHEEL_SPEED_LIMIT) {
        return -WHEEL_SPEED_LIMIT;
    }
    if (speed > WHEEL_SPEED_LIMIT) {
        return WHEEL_SPEED_LIMIT;
    }
    return speed;
}

#if (MOTOR_LF_USE_ESTIMATED_SPEED != 0U)
/** @brief 左前轮丢码时，按目标转速比例借用正常轮子的 PWM */
static float estimate_lf_pwm(float lf_target)
{
    static const Motor_ID_e healthy_motors[3] = {Motor_LB, Motor_RB, Motor_RF};
    float lf_pwm = lf_target * LF_FALLBACK_PWM_PER_CNT;

    /* 优先找同侧正常轮子借 PWM，并限制缩放倍数 */
    for (uint8_t index = 0U; index < 3U; index++) {
        Motor_ID_e ref_motor = healthy_motors[index];
        float ref_target = motor_list[ref_motor].target_speed;
        float abs_ref_target = ref_target;

        if (abs_ref_target < 0.0f) {
            abs_ref_target = -abs_ref_target;
        }
        if (abs_ref_target >= LF_REF_MIN_TARGET_SPEED) {
            float speed_ratio = lf_target / ref_target;
            if (speed_ratio > LF_PWM_RATIO_LIMIT) {
                speed_ratio = LF_PWM_RATIO_LIMIT;
            } else if (speed_ratio < -LF_PWM_RATIO_LIMIT) {
                speed_ratio = -LF_PWM_RATIO_LIMIT;
            }
            lf_pwm = motor_list[ref_motor].pid.out * speed_ratio;
            break;
        }
    }

    /* 禁止输出与目标方向相反的 PWM */
    if ((lf_target * lf_pwm) < 0.0f) {
        lf_pwm = 0.0f;
    }
    return lf_pwm;
}
#endif

/** @brief 单个电机 10ms 速度环 PID 计算和保护 */
static void run_single_motor_pid(Motor_ID_e motor_id)
{
    float target_speed = motor_list[motor_id].target_speed;
    float output_pwm;

    motor_list[motor_id].current_speed = Bsp_Motor_Read_Speed(motor_id);

    /* 目标速度为 0 时直接电磁刹车，防止滑行 */
    if (target_speed == 0.0f) {
        PID_Reset(&motor_list[motor_id].pid);
        Bsp_Motor_Brake(motor_id);
        previous_target_speed[motor_id] = 0.0f;
        return;
    }

    /* 换向瞬间清零历史积分，避免反方向过冲 */
    if ((target_speed * previous_target_speed[motor_id]) < 0.0f) {
        PID_Reset(&motor_list[motor_id].pid);
    }

    output_pwm = PID_Calc(&motor_list[motor_id].pid, motor_list[motor_id].current_speed, target_speed);

    /* 减速时禁止输出反向扭矩，依靠滑行平稳降速 */
    if (target_speed > 0.0f) {
        if (motor_list[motor_id].pid.Iout < 0.0f) {
            motor_list[motor_id].pid.Iout = 0.0f;
        }
        if (output_pwm < 0.0f) {
            output_pwm = 0.0f;
        }
    } else {
        if (motor_list[motor_id].pid.Iout > 0.0f) {
            motor_list[motor_id].pid.Iout = 0.0f;
        }
        if (output_pwm > 0.0f) {
            output_pwm = 0.0f;
        }
    }

    motor_list[motor_id].pid.out = output_pwm;
    Bsp_Motor_Set_PWM(motor_id, output_pwm);
    previous_target_speed[motor_id] = target_speed;
}

/** @brief 初始化电机底层和四轮 PID 参数 */
void Drv_Motor_Init(void)
{
    Bsp_Motor_Init();

    for (uint8_t index = 0U; index < (uint8_t)Motor_NUM; index++) {
        motor_list[index].id = (Motor_ID_e)index;
        motor_list[index].target_speed = 0.0f;
        motor_list[index].current_speed = 0.0f;
        previous_target_speed[index] = 0.0f;
        PID_Init(&motor_list[index].pid,
                 BSP_MAX_PWM,
                 motor_pid_table[index].max_integral_out,
                 motor_pid_table[index].kp,
                 motor_pid_table[index].ki,
                 motor_pid_table[index].kd);
    }
}

/** @brief 设置四个轮子的目标转速 */
void Drv_Motor_Set_All_Speed(float left_front, float left_back, float right_back, float right_front)
{
    motor_list[Motor_LF].target_speed = clamp_wheel_speed(left_front);
    motor_list[Motor_LB].target_speed = clamp_wheel_speed(left_back);
    motor_list[Motor_RB].target_speed = clamp_wheel_speed(right_back);
    motor_list[Motor_RF].target_speed = clamp_wheel_speed(right_front);
}

/** @brief 读取指定轮子的当前速度 */
float Drv_Motor_Get_Current_Speed(Motor_ID_e motor_id)
{
    return motor_list[motor_id].current_speed;
}

/** @brief 10ms 四轮速度闭环，左前轮丢码时用另外三轮估算 */
void Drv_Motor_Loop(void)
{
    /* 先执行 3 个健康轮闭环，便于 LF 软替代直接引用本拍结果 */
    run_single_motor_pid(Motor_LB);
    run_single_motor_pid(Motor_RB);
    run_single_motor_pid(Motor_RF);

#if (MOTOR_LF_USE_ESTIMATED_SPEED != 0U)
    /* 用麦轮运动学约束反推左前轮速度：LF = LB + RB - RF */
    (void)Bsp_Motor_Read_Speed(Motor_LF);
    motor_list[Motor_LF].current_speed = motor_list[Motor_LB].current_speed
                                       + motor_list[Motor_RB].current_speed
                                       - motor_list[Motor_RF].current_speed;

    if (motor_list[Motor_LF].target_speed == 0.0f) {
        PID_Reset(&motor_list[Motor_LF].pid);
        Bsp_Motor_Brake(Motor_LF);
    } else {
        float lf_pwm = estimate_lf_pwm(motor_list[Motor_LF].target_speed);
        motor_list[Motor_LF].pid.out = lf_pwm;
        Bsp_Motor_Set_PWM(Motor_LF, lf_pwm);
    }
#else
    run_single_motor_pid(Motor_LF);
#endif
}
