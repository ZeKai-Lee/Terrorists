#include "drv_motor.h"
#include "main.h"

static float s_prev_target[Motor_NUM] = {0.0f};         /* 上一周期目标速度，用于过零清积分 */

/* M0/M2 高速丢码软接管，丢码时跟随健康轮 M1/M3 输出 */
#define M_FB_ENTER_TGT_MIN          11.0f
#define M_FB_HARD_CUR_MAX            3.0f
#define M_FB_HARD_EST_MIN            8.0f
#define M_FB_SOFT_EST_MIN           14.0f
#define M_FB_SOFT_CUR_RATIO          0.35f
#define M_FB_COLLAPSE_PREV_MIN      15.0f
#define M_FB_COLLAPSE_CUR_RATIO      0.40f
#define M_FB_ENTER_TICKS             2U
/* 软接管平滑退出判据阈值 */
#define M_FB_EXIT_LOW_TGT           10.0f
#define M_FB_EXIT_LOW_EST           12.0f
#define M_FB_EXIT_LOW_TICKS          3U
#define M_FB_EXIT_HIGH_CUR_MIN       6.0f
#define M_FB_EXIT_HIGH_RATIO         0.70f
#define M_FB_EXIT_HIGH_TICKS         5U
/* 健康参考轮筛选与 PWM 跟随限幅阈值 */
#define M_FB_PEER_TGT_MIN            4.0f
#define M_FB_PEER_LOW_TGT_MIN        0.1f
#define M_FB_PEER_MATCH_TOL          0.5f
#define M_FB_PEER_RATIO_MIN          0.5f
#define M_FB_PEER_RATIO_MAX          1.5f
#define M_FB_PEER_OUT_SANITY_MAX  1200.0f
#define M_FB_OUT_CAP_MAX          1200.0f

volatile uint8_t g_m0_fallback_active = 0U;             /* 软接管位掩码: bit0=M0, bit2=M2 */
volatile float g_m0_est_speed = 0.0f;                   /* M0 运动学估算速度，单位 脉冲/10ms */

static uint8_t s_fb_drop_cnt[Motor_NUM] = {0};
static uint8_t s_fb_recover_cnt[Motor_NUM] = {0};
static float s_fb_last_valid_out[Motor_NUM] = {0.0f};
static float s_fb_prev_good_spd[Motor_NUM] = {0.0f};    /* 最近有效反馈速度，用于坍塌检测 */

/**
 * @brief  浮点绝对值
 * @param  x  输入值
 * @return |x|
 */
static float motor_absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

/**
 * @brief  浮点限幅
 * @param  x   输入值
 * @param  lo  下限
 * @param  hi  上限
 * @return 限幅后的值
 */
static float motor_clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/**
 * @brief  判断该轮是否参与丢码软接管（只有 M1/M3 参与）
 * @param  id  电机编号
 * @return 1=参与，0=不参与
 */
static uint8_t motor_fb_is_watched(Motor_ID_e id)
{
    return (id == Motor_LF || id == Motor_RB) ? 1U : 0U;
}

/**
 * @brief  查询该轮当前是否处于软接管态
 * @param  id  电机编号
 * @return 1=接管中，0=正常闭环
 * @note   关键变量：g_m0_fallback_active（按电机编号的位掩码）
 */
static uint8_t motor_fb_is_active(Motor_ID_e id)
{
    return ((g_m0_fallback_active & (uint8_t)(1U << (uint8_t)id)) != 0U) ? 1U : 0U;
}

/**
 * @brief  置位或清除某轮的软接管标志
 * @param  id  电机编号
 * @param  en  非 0=进入接管，0=退出
 * @note   关键变量：g_m0_fallback_active
 */
static void motor_fb_set_active(Motor_ID_e id, uint8_t en)
{
    uint8_t bit = (uint8_t)(1U << (uint8_t)id);
    if (en != 0U)
    {
        g_m0_fallback_active |= bit;
    }
    else
    {
        g_m0_fallback_active &= (uint8_t)(~bit);
    }
}

/**
 * @brief  复位单轮接管状态：清标志、丢码计数、恢复计数、记忆输出与记忆速度
 * @param  id  电机编号
 * @note   关键变量：g_m0_fallback_active、s_fb_drop_cnt、s_fb_recover_cnt、s_fb_last_valid_out、s_fb_prev_good_spd
 */
static void motor_fb_reset_one(Motor_ID_e id)
{
    motor_fb_set_active(id, 0U);
    s_fb_drop_cnt[id] = 0U;
    s_fb_recover_cnt[id] = 0U;
    s_fb_last_valid_out[id] = 0.0f;
    s_fb_prev_good_spd[id] = 0.0f;
}

/**
 * @brief  复位全部四轮的接管状态与计数
 * @note   关键变量：g_m0_fallback_active 及四个 s_fb_* 数组
 */
static void motor_m0_fallback_reset(void)
{
    g_m0_fallback_active = 0U;
    for (uint8_t i = 0U; i < (uint8_t)Motor_NUM; i++)
    {
        s_fb_drop_cnt[i] = 0U;
        s_fb_recover_cnt[i] = 0U;
        s_fb_last_valid_out[i] = 0.0f;
        s_fb_prev_good_spd[i] = 0.0f;
    }
}

typedef struct {
    float kp;
    float ki;
    float kd;
    float max_iout;
} Motor_Pid_Cfg_t;

/* 四轮 PID 初始参数: M1左前 M2左后 M3右后 M4右前 */
static const Motor_Pid_Cfg_t s_motor_pid_cfg[Motor_NUM] = {
    [Motor_LF] = {20.0f, 1.0f, 0.0f, 2000.0f},  // M1 左前
    [Motor_LB] = {20.0f, 1.0f, 0.0f, 2000.0f},  // M2 左后
    [Motor_RB] = {20.0f, 1.0f, 0.0f, 2000.0f},  // M3 右后
    [Motor_RF] = {20.0f, 1.0f, 0.0f, 2000.0f}   // M4 右前
};

Motor_Device_t s_motors[Motor_NUM];

/**
 * @brief  速度限幅到 ±WHEEL_SPEED_LIMIT
 * @param  speed  目标速度，单位脉冲/10ms
 * @return 限幅后的速度
 */
static float Motor_Clamp_Speed(float speed)
{
    if (speed > WHEEL_SPEED_LIMIT)
    {
        return WHEEL_SPEED_LIMIT;
    }
    if (speed < -WHEEL_SPEED_LIMIT)
    {
        return -WHEEL_SPEED_LIMIT;
    }
    return speed;
}

/**
 * @brief  初始化 BSP 电机层、复位接管状态、按参数表初始化四轮 PID
 * @note   关键变量：s_motors、s_motor_pid_cfg、g_m0_est_speed
 * @note   PID 输出上限取 BSP_MAX_PWM，积分上限取各轮 max_iout
 */
void Drv_Motor_Init(void)
{
    Bsp_Motor_Init();
    motor_m0_fallback_reset();
    g_m0_est_speed = 0.0f;

    for (uint8_t i = 0; i < Motor_NUM; i++)
    {
        s_motors[i].target_speed  = 0.0f;
        s_motors[i].current_speed = 0.0f;

        PID_Init(&s_motors[i].pid,
                 BSP_MAX_PWM,
                 s_motor_pid_cfg[i].max_iout,
                 s_motor_pid_cfg[i].kp,
                 s_motor_pid_cfg[i].ki,
                 s_motor_pid_cfg[i].kd);
    }
}

/**
 * @brief  设置单轮目标速度（限幅后写入）
 * @param  id     电机编号
 * @param  speed  目标速度，单位脉冲/10ms
 * @note   关键变量：s_motors[id].target_speed
 */
void Drv_Motor_Set_Target_Speed(Motor_ID_e id, float speed)
{
    if (id >= Motor_NUM) return;
    s_motors[id].target_speed = Motor_Clamp_Speed(speed);
}

/**
 * @brief  一次设置四轮目标速度，每路都先限幅
 * @param  lf  左前目标速度
 * @param  lb  左后目标速度
 * @param  rb  右后目标速度
 * @param  rf  右前目标速度
 * @note   关键变量：s_motors
 */
void Drv_Motor_Set_All_Speed(float lf, float lb, float rb, float rf)
{
    s_motors[Motor_LF].target_speed = Motor_Clamp_Speed(lf);
    s_motors[Motor_LB].target_speed = Motor_Clamp_Speed(lb);
    s_motors[Motor_RB].target_speed = Motor_Clamp_Speed(rb);
    s_motors[Motor_RF].target_speed = Motor_Clamp_Speed(rf);
}

/**
 * @brief  读某轮反馈速度，接管态下改用其余三轮推算
 * @param  id  电机编号
 * @return 速度，单位脉冲/10ms
 * @note   关键变量：g_m0_fallback_active、s_motors；单轮接管时用另三轮线性组合反推
 */
float Drv_Motor_Get_Current_Speed(Motor_ID_e id)
{
    if (id >= Motor_NUM) return 0.0f;
    if (motor_fb_is_active(id) != 0U)
    {
        if (id == Motor_LF && motor_fb_is_active(Motor_RB) == 0U)
        {
            return s_motors[Motor_LB].current_speed
                 + s_motors[Motor_RB].current_speed
                 - s_motors[Motor_RF].current_speed;
        }
        if (id == Motor_RB && motor_fb_is_active(Motor_LF) == 0U)
        {
            return s_motors[Motor_LF].current_speed
                 + s_motors[Motor_RF].current_speed
                 - s_motors[Motor_LB].current_speed;
        }
        /* M0 与 M2 同时接管时按健康对平均幅值估算速度 */
        float dir = (s_motors[id].target_speed >= 0.0f) ? 1.0f : -1.0f;
        float avg_healthy = 0.5f * (motor_absf(s_motors[Motor_LB].current_speed)
                                  + motor_absf(s_motors[Motor_RF].current_speed));
        return dir * avg_healthy;
    }
    return s_motors[id].current_speed;
}

/**
 * @brief  查询 M1 是否处于软接管
 * @return 1=接管中，0=正常
 * @note   关键变量：g_m0_fallback_active
 */
uint8_t Drv_Motor_Is_M0_Fallback(void)
{
    return motor_fb_is_active(Motor_LF);
}

/**
 * @brief  全停：复位接管状态、清目标与积分、四轮短接制动
 * @note   关键变量：g_m0_fallback_active、s_motors、s_prev_target、g_m0_est_speed
 */
void Drv_Motor_Stop_All(void)
{
    motor_m0_fallback_reset();
    g_m0_est_speed = 0.0f;

    for (uint8_t i = 0; i < Motor_NUM; i++)
    {
        s_motors[i].target_speed = 0.0f;
        s_prev_target[i] = 0.0f;
        PID_Reset(&s_motors[i].pid);
        Bsp_Motor_Brake((Motor_ID_e)i);
    }
}

/* 丢码接管态跟随健康轮输出，依次取同向平均、M1/M3 反向幅值、短时保持 */
/**
 * @brief  接管态下按健康轮输出推算本拍的 PWM 与积分输出
 * @param  id             处于接管的电机编号
 * @param  target         该轮目标速度
 * @param  wheel_out      本拍已算出的各轮 PWM 输出
 * @param  peer_iout_out  输出：推算出的积分项，可传 NULL
 * @return 推算出的 PWM 输出，方向与 target 一致且限幅在 M_FB_OUT_CAP_MAX
 * @note   关键变量：s_motors、s_fb_last_valid_out、M_FB_PEER_* / M_FB_OUT_CAP_MAX 阈值
 * @note   依次尝试同向平均、M1/M3 反向幅值、短时保持，都失败时返回 0
 */
static float motor_fb_follow_peer_pwm(Motor_ID_e id,
                                      float target,
                                      const float wheel_out[Motor_NUM],
                                      float *peer_iout_out)
{
    static const Motor_ID_e primary_peers[2] = {Motor_LB, Motor_RF};
    float abs_tgt = motor_absf(target);
    float dir = (target >= 0.0f) ? 1.0f : -1.0f;

    float same_out_sum = 0.0f;
    float same_iout_sum = 0.0f;
    uint8_t same_cnt = 0U;

    Motor_ID_e candidates[3];
    candidates[0] = Motor_LB;
    candidates[1] = Motor_RF;
    candidates[2] = (id == Motor_LF) ? Motor_RB : Motor_LF;

    for (uint8_t k = 0U; k < 3U; k++)
    {
        Motor_ID_e p = candidates[k];
        if (motor_fb_is_active(p) != 0U)
        {
            continue;
        }
        /* 运算顺序为 LB, RF, RB, LF，故 M2 仅能参考 LB/RF */
        if (id == Motor_RB && p == Motor_LF)
        {
            continue;
        }

        float pt = s_motors[p].target_speed;
        if ((pt * target > 0.0f) &&
            (motor_absf(wheel_out[p]) <= M_FB_PEER_OUT_SANITY_MAX) &&
            (motor_absf(pt) >= M_FB_PEER_LOW_TGT_MIN) &&
            ((motor_absf(pt) >= M_FB_PEER_TGT_MIN) ||
             (motor_absf(pt - target) <= M_FB_PEER_MATCH_TOL)))
        {
            float ratio = motor_clampf(target / pt, M_FB_PEER_RATIO_MIN, M_FB_PEER_RATIO_MAX);
            same_out_sum += wheel_out[p] * ratio;
            same_iout_sum += s_motors[p].pid.Iout * ratio;
            same_cnt++;
        }
    }

    float out_pwm = 0.0f;
    float peer_iout = 0.0f;

    if (same_cnt > 0U)
    {
        out_pwm = same_out_sum / (float)same_cnt;
        peer_iout = same_iout_sum / (float)same_cnt;
    }
    else
    {
        /* 无同向参考轮时取 M1/M3 平均幅值缩放 */
        float mag_out_sum = 0.0f;
        float mag_iout_sum = 0.0f;
        uint8_t mag_cnt = 0U;

        for (uint8_t k = 0U; k < 2U; k++)
        {
            Motor_ID_e p = primary_peers[k];
            float abs_pt = motor_absf(s_motors[p].target_speed);
            if ((motor_absf(wheel_out[p]) <= M_FB_PEER_OUT_SANITY_MAX) &&
                (abs_pt >= M_FB_PEER_LOW_TGT_MIN) &&
                ((abs_pt >= M_FB_PEER_TGT_MIN) ||
                 (motor_absf(abs_pt - abs_tgt) <= M_FB_PEER_MATCH_TOL)))
            {
                float ratio = motor_clampf(abs_tgt / abs_pt, M_FB_PEER_RATIO_MIN, M_FB_PEER_RATIO_MAX);
                mag_out_sum += motor_absf(wheel_out[p]) * ratio;
                mag_iout_sum += motor_absf(s_motors[p].pid.Iout) * ratio;
                mag_cnt++;
            }
        }

        if (mag_cnt > 0U)
        {
            out_pwm = dir * (mag_out_sum / (float)mag_cnt);
            peer_iout = dir * (mag_iout_sum / (float)mag_cnt);
        }
        else if (abs_tgt >= M_FB_EXIT_LOW_TGT)
        {
            /* 纯斜行无参考轮时短时保持上一拍输出 */
            out_pwm = s_fb_last_valid_out[id];
            peer_iout = s_motors[id].pid.Iout;
        }
    }

    if (target > 0.0f)
    {
        out_pwm = motor_clampf(out_pwm, 0.0f, M_FB_OUT_CAP_MAX);
        peer_iout = motor_clampf(peer_iout, 0.0f, M_FB_OUT_CAP_MAX);
    }
    else
    {
        out_pwm = motor_clampf(out_pwm, -M_FB_OUT_CAP_MAX, 0.0f);
        peer_iout = motor_clampf(peer_iout, -M_FB_OUT_CAP_MAX, 0.0f);
    }

    if (peer_iout_out != NULL)
    {
        *peer_iout_out = peer_iout;
    }
    return out_pwm;
}

/**
 * @brief  10ms 速度环：读四轮反馈、判丢码进出、逐轮 PID 或接管跟随、下发 PWM
 * @note   关键变量：s_motors、s_prev_target、g_m0_fallback_active、g_m0_est_speed
 * @note   计算顺序固定 LB→RF→RB→LF，保证接管轮能读到同拍的健康轮输出
 * @note   目标为 0 时清积分并短接制动；目标过零换向时先清积分，避免反向冲击
 */
void Drv_Motor_Loop(void)
{
    /* 先算健康对 M1/M3，再算 M2、M0，保证同拍读取健康轮输出 */
    static const Motor_ID_e eval_order[Motor_NUM] = {
        Motor_LB, Motor_RF, Motor_RB, Motor_LF
    };
    float wheel_out[Motor_NUM] = {0.0f};

    for (uint8_t i = 0; i < Motor_NUM; i++)
    {
        s_motors[i].current_speed = Bsp_Motor_Read_Speed((Motor_ID_e)i);
    }

    float healthy_pair_spd = 0.5f * (motor_absf(s_motors[Motor_LB].current_speed)
                                   + motor_absf(s_motors[Motor_RF].current_speed));

    g_m0_est_speed = s_motors[Motor_LB].current_speed
                   + s_motors[Motor_RB].current_speed
                   - s_motors[Motor_RF].current_speed;

    for (uint8_t idx = 0; idx < Motor_NUM; idx++)
    {
        Motor_ID_e i = eval_order[idx];
        float target = s_motors[i].target_speed;

        if (target == 0.0f)
        {
            if (motor_fb_is_watched(i) != 0U)
            {
                motor_fb_reset_one(i);
            }
            PID_Reset(&s_motors[i].pid);
            Bsp_Motor_Brake(i);
            wheel_out[i] = 0.0f;
        }
        else
        {
            /* 过零换向清积分 */
            if ((target > 0.0f && s_prev_target[i] < 0.0f) ||
                (target < 0.0f && s_prev_target[i] > 0.0f))
            {
                if (motor_fb_is_watched(i) != 0U)
                {
                    motor_fb_reset_one(i);
                }
                PID_Reset(&s_motors[i].pid);
            }

            /* M0/M2 高速丢码检测与退出 */
            if (motor_fb_is_watched(i) != 0U)
            {
                Motor_ID_e sibling = (i == Motor_LF) ? Motor_RB : Motor_LF;
                uint8_t sib_fb = motor_fb_is_active(sibling);
                float dir = (target > 0.0f) ? 1.0f : -1.0f;
                float abs_tgt = motor_absf(target);
                float cur_dir = s_motors[i].current_speed * dir;

                float est_dir;
                if (sib_fb == 0U)
                {
                    float est_raw = (i == Motor_LF)
                                        ? (s_motors[Motor_LB].current_speed + s_motors[Motor_RB].current_speed - s_motors[Motor_RF].current_speed)
                                        : (s_motors[Motor_LF].current_speed + s_motors[Motor_RF].current_speed - s_motors[Motor_LB].current_speed);
                    est_dir = est_raw * dir;
                }
                else
                {
                    est_dir = healthy_pair_spd;
                }

                /* 目标降速时同步下调记忆速度，防止主动减速误判 */
                float prev_dir = s_fb_prev_good_spd[i] * dir;
                if (prev_dir > abs_tgt)
                {
                    prev_dir = abs_tgt;
                    s_fb_prev_good_spd[i] = dir * prev_dir;
                }

                if (motor_fb_is_active(i) == 0U)
                {
                    uint8_t hard_drop = (abs_tgt >= M_FB_ENTER_TGT_MIN &&
                                         (est_dir >= M_FB_HARD_EST_MIN || prev_dir >= M_FB_COLLAPSE_PREV_MIN) &&
                                         motor_absf(s_motors[i].current_speed) <= M_FB_HARD_CUR_MAX) ? 1U : 0U;
                    uint8_t soft_drop = (abs_tgt >= M_FB_ENTER_TGT_MIN &&
                                         est_dir >= M_FB_SOFT_EST_MIN &&
                                         cur_dir < M_FB_SOFT_CUR_RATIO * est_dir) ? 1U : 0U;
                    uint8_t collapse_drop = (abs_tgt >= M_FB_COLLAPSE_PREV_MIN &&
                                             prev_dir >= M_FB_COLLAPSE_PREV_MIN &&
                                             cur_dir < M_FB_COLLAPSE_CUR_RATIO * prev_dir) ? 1U : 0U;

                    if (hard_drop != 0U || soft_drop != 0U || collapse_drop != 0U)
                    {
                        if (s_fb_drop_cnt[i] < M_FB_ENTER_TICKS)
                        {
                            s_fb_drop_cnt[i]++;
                        }
                        if (s_fb_drop_cnt[i] >= M_FB_ENTER_TICKS)
                        {
                            motor_fb_set_active(i, 1U);
                            s_fb_recover_cnt[i] = 0U;
                        }
                    }
                    else
                    {
                        s_fb_drop_cnt[i] = 0U;
                        if (cur_dir >= 4.0f)
                        {
                            s_fb_prev_good_spd[i] = s_motors[i].current_speed;
                        }
                    }
                }
                else
                {
                    float ref_spd = (est_dir >= 6.0f) ? est_dir : abs_tgt;
                    uint8_t low_spd_ok = (abs_tgt < M_FB_EXIT_LOW_TGT &&
                                          est_dir < M_FB_EXIT_LOW_EST &&
                                          (cur_dir >= 3.0f || abs_tgt < 8.0f)) ? 1U : 0U;
                    uint8_t high_spd_ok = (cur_dir >= M_FB_EXIT_HIGH_CUR_MIN &&
                                           cur_dir >= M_FB_EXIT_HIGH_RATIO * ref_spd) ? 1U : 0U;

                    if (low_spd_ok != 0U)
                    {
                        s_fb_recover_cnt[i]++;
                        if (s_fb_recover_cnt[i] >= M_FB_EXIT_LOW_TICKS)
                        {
                            motor_fb_set_active(i, 0U);
                            s_fb_drop_cnt[i] = 0U;
                            s_fb_recover_cnt[i] = 0U;
                            s_fb_prev_good_spd[i] = s_motors[i].current_speed;
                        }
                    }
                    else if (high_spd_ok != 0U)
                    {
                        s_fb_recover_cnt[i]++;
                        if (s_fb_recover_cnt[i] >= M_FB_EXIT_HIGH_TICKS)
                        {
                            motor_fb_set_active(i, 0U);
                            s_fb_drop_cnt[i] = 0U;
                            s_fb_recover_cnt[i] = 0U;
                            s_fb_prev_good_spd[i] = s_motors[i].current_speed;
                        }
                    }
                    else
                    {
                        s_fb_recover_cnt[i] = 0U;
                    }
                }
            }

            if (motor_fb_is_active(i) != 0U)
            {
                /* 丢码接管态同步跟随健康轮 PWM */
                float peer_iout = 0.0f;
                float out_pwm = motor_fb_follow_peer_pwm(i, target, wheel_out, &peer_iout);

                s_motors[i].pid.set = target;
                s_motors[i].pid.fdb = Drv_Motor_Get_Current_Speed(i);
                s_motors[i].pid.Pout = 0.0f;
                s_motors[i].pid.Iout = peer_iout;
                s_motors[i].pid.Dout = 0.0f;
                s_motors[i].pid.error[1] = 0.0f;
                s_motors[i].pid.error[0] = 0.0f;
                s_motors[i].pid.out = out_pwm;

                s_fb_last_valid_out[i] = out_pwm;
                wheel_out[i] = out_pwm;
                Bsp_Motor_Set_PWM(i, out_pwm);
            }
            else
            {
                float out_pwm = PID_Calc(&s_motors[i].pid, s_motors[i].current_speed, target);

                /* 减速过渡仅滑行，禁止反向驱动 */
                if (target > 0.0f)
                {
                    if (s_motors[i].pid.Iout < 0.0f)
                    {
                        s_motors[i].pid.Iout = 0.0f;
                    }
                    if (out_pwm < 0.0f)
                    {
                        out_pwm = 0.0f;
                    }
                }
                else if (target < 0.0f)
                {
                    if (s_motors[i].pid.Iout > 0.0f)
                    {
                        s_motors[i].pid.Iout = 0.0f;
                    }
                    if (out_pwm > 0.0f)
                    {
                        out_pwm = 0.0f;
                    }
                }

                s_motors[i].pid.out = out_pwm;
                wheel_out[i] = out_pwm;
                if (motor_fb_is_watched(i) != 0U)
                {
                    s_fb_last_valid_out[i] = out_pwm;
                }
                Bsp_Motor_Set_PWM(i, out_pwm);
            }
        }

        s_prev_target[i] = target;
    }
}

/**
 * @brief  在线修改单轮 PID 参数
 * @param  id  电机编号
 * @param  kp  比例系数
 * @param  ki  积分系数
 * @param  kd  微分系数
 * @note   关键变量：s_motors[id].pid
 */
void Drv_Motor_Set_PID(Motor_ID_e id, float kp, float ki, float kd)
{
    if (id >= Motor_NUM)
    {
        return;
    }

    s_motors[id].pid.Kp = kp;
    s_motors[id].pid.Ki = ki;
    s_motors[id].pid.Kd = kd;
}
