#include "drv_motor.h"
#include "main.h"
#include <string.h>

#define FB_OUT_CAP  1200.0f

static Motor_Device_t motors[Motor_NUM];
static uint8_t fb_mask = 0U;        /* 丢码软接管位图: bit0=LF, bit2=RB */
static float prev_target[Motor_NUM];
static uint8_t drop_cnt[Motor_NUM];
static uint8_t rec_cnt[Motor_NUM];
static float last_out[Motor_NUM];
static float good_spd[Motor_NUM];

static const struct {
    float kp;
    float ki;
    float kd;
    float max_iout;
} pid_cfg[Motor_NUM] = {
    [Motor_LF] = {15.0f, 0.7f, 0.0f, 2500.0f},
    [Motor_LB] = {20.0f, 1.0f, 0.0f, 2500.0f},
    [Motor_RB] = {18.0f, 0.6f, 0.0f, 2500.0f},
    [Motor_RF] = {20.0f, 1.0f, 0.0f, 2500.0f}
};

static float absf(float x)
{
    if (x < 0.0f) {
        return -x;
    }
    return x;
}

static float clampf(float x, float lo, float hi)
{
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static uint8_t fb_watched(Motor_ID_e id)
{
    return id == Motor_LF || id == Motor_RB;
}

static uint8_t fb_on(Motor_ID_e id)
{
    return (fb_mask & (1U << id)) != 0U;
}

static void fb_reset_one(Motor_ID_e id)
{
    fb_mask &= (uint8_t)(~(1U << id));
    drop_cnt[id] = 0U;
    rec_cnt[id] = 0U;
    last_out[id] = 0.0f;
    good_spd[id] = 0.0f;
}

static uint8_t peer_ok(float peer_out, float abs_pt, float abs_tgt)
{
    if (absf(peer_out) > FB_OUT_CAP || abs_pt < 0.1f) {
        return 0U;
    }
    if (abs_pt >= 4.0f || absf(abs_pt - abs_tgt) <= 0.5f) {
        return 1U;
    }
    return 0U;
}

/** @brief 编码器丢码接管输出：借用健康轮 PWM 与积分按转速比例估算，防止单轮飞车 */
static float fb_follow_peer(Motor_ID_e id, float target, const float wheel_out[Motor_NUM], float *iout_out)
{
    static const Motor_ID_e peers[3] = {Motor_LB, Motor_RF, Motor_RB};
    float abs_tgt = absf(target);
    float dir = -1.0f;
    float sum_out = 0.0f;
    float sum_i = 0.0f;
    float out_pwm = 0.0f;
    float peer_i = 0.0f;
    float lo = -FB_OUT_CAP;
    float hi = 0.0f;
    uint8_t cnt = 0U;

    if (target >= 0.0f) {
        dir = 1.0f;
    }

    for (uint8_t k = 0U; k < 3U; k++) {
        Motor_ID_e peer = peers[k];
        float pt;

        if (k == 2U && id == Motor_RB) {
            peer = Motor_LF;
        }
        if (fb_on(peer)) {
            continue;
        }
        if (id == Motor_RB && peer == Motor_LF) {
            continue;
        }
        pt = motors[peer].target_speed;
        if (pt * target > 0.0f && peer_ok(wheel_out[peer], absf(pt), abs_tgt)) {
            float ratio = clampf(target / pt, 0.5f, 1.5f);
            sum_out += wheel_out[peer] * ratio;
            sum_i += motors[peer].pid.Iout * ratio;
            cnt++;
        }
    }

    if (cnt > 0U) {
        out_pwm = sum_out / (float)cnt;
        peer_i = sum_i / (float)cnt;
    } else {
        for (uint8_t k = 0U; k < 2U; k++) {
            Motor_ID_e peer = peers[k];
            float abs_pt = absf(motors[peer].target_speed);
            if (peer_ok(wheel_out[peer], abs_pt, abs_tgt)) {
                float ratio = clampf(abs_tgt / abs_pt, 0.5f, 1.5f);
                sum_out += absf(wheel_out[peer]) * ratio;
                sum_i += absf(motors[peer].pid.Iout) * ratio;
                cnt++;
            }
        }
        if (cnt > 0U) {
            out_pwm = dir * (sum_out / (float)cnt);
            peer_i = dir * (sum_i / (float)cnt);
        } else if (abs_tgt >= 10.0f) {
            out_pwm = last_out[id];
            peer_i = motors[id].pid.Iout;
        }
    }

    if (target > 0.0f) {
        lo = 0.0f;
        hi = FB_OUT_CAP;
    }
    *iout_out = clampf(peer_i, lo, hi);
    return clampf(out_pwm, lo, hi);
}

/** @brief 检测 LF/RB 轮编码器是否丢码并自动切入或退出软接管 */
static void fb_update(Motor_ID_e id, float target, float healthy_spd)
{
    Motor_ID_e sib = Motor_LF;
    float dir = -1.0f;
    float abs_tgt = absf(target);
    float est_dir = healthy_spd;
    float cur_dir;
    float prev_dir;
    float ref;
    uint8_t need = 0U;

    if (id == Motor_LF) {
        sib = Motor_RB;
    }
    if (target > 0.0f) {
        dir = 1.0f;
    }

    cur_dir = motors[id].current_speed * dir;
    if (!fb_on(sib)) {
        float est;
        if (id == Motor_LF) {
            est = motors[Motor_LB].current_speed + motors[Motor_RB].current_speed - motors[Motor_RF].current_speed;
        } else {
            est = motors[Motor_LF].current_speed + motors[Motor_RF].current_speed - motors[Motor_LB].current_speed;
        }
        est_dir = est * dir;
    }

    prev_dir = good_spd[id] * dir;
    if (prev_dir > abs_tgt) {
        prev_dir = abs_tgt;
        good_spd[id] = dir * prev_dir;
    }

    if (!fb_on(id)) {
        uint8_t dropped = 0U;
        if (abs_tgt >= 11.0f && absf(motors[id].current_speed) <= 3.0f) {
            if (est_dir >= 8.0f || prev_dir >= 15.0f) {
                dropped = 1U;
            }
        }
        if (abs_tgt >= 11.0f && est_dir >= 14.0f) {
            if (cur_dir < 0.35f * est_dir) {
                dropped = 1U;
            }
        }
        if (abs_tgt >= 15.0f && prev_dir >= 15.0f) {
            if (cur_dir < 0.40f * prev_dir) {
                dropped = 1U;
            }
        }

        if (dropped) {
            drop_cnt[id]++;
            if (drop_cnt[id] >= 2U) {
                fb_mask |= (uint8_t)(1U << id);
                rec_cnt[id] = 0U;
            }
        } else {
            drop_cnt[id] = 0U;
            if (cur_dir >= 4.0f) {
                good_spd[id] = motors[id].current_speed;
            }
        }
        return;
    }

    ref = abs_tgt;
    if (est_dir >= 6.0f) {
        ref = est_dir;
    }
    if (abs_tgt < 10.0f && est_dir < 12.0f) {
        if (cur_dir >= 3.0f || abs_tgt < 8.0f) {
            need = 3U;
        }
    } else if (cur_dir >= 6.0f && cur_dir >= 0.70f * ref) {
        need = 5U;
    }

    if (need > 0U) {
        rec_cnt[id]++;
        if (rec_cnt[id] >= need) {
            fb_mask &= (uint8_t)(~(1U << id));
            drop_cnt[id] = 0U;
            rec_cnt[id] = 0U;
            good_spd[id] = motors[id].current_speed;
        }
    } else {
        rec_cnt[id] = 0U;
    }
}

void Drv_Motor_Init(void)
{
    Bsp_Motor_Init();
    fb_mask = 0U;
    memset(drop_cnt, 0, sizeof(drop_cnt));
    memset(rec_cnt, 0, sizeof(rec_cnt));
    memset(last_out, 0, sizeof(last_out));
    memset(good_spd, 0, sizeof(good_spd));

    for (uint8_t i = 0U; i < Motor_NUM; i++) {
        motors[i].target_speed = 0.0f;
        motors[i].current_speed = 0.0f;
        PID_Init(&motors[i].pid, BSP_MAX_PWM, pid_cfg[i].max_iout,
                 pid_cfg[i].kp, pid_cfg[i].ki, pid_cfg[i].kd);
    }
}

void Drv_Motor_Set_All_Speed(float lf, float lb, float rb, float rf)
{
    motors[Motor_LF].target_speed = clampf(lf, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
    motors[Motor_LB].target_speed = clampf(lb, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
    motors[Motor_RB].target_speed = clampf(rb, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
    motors[Motor_RF].target_speed = clampf(rf, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
}

float Drv_Motor_Get_Current_Speed(Motor_ID_e id)
{
    float dir = -1.0f;

    if (id >= Motor_NUM) {
        return 0.0f;
    }
    if (!fb_on(id)) {
        return motors[id].current_speed;
    }
    if (id == Motor_LF && !fb_on(Motor_RB)) {
        return motors[Motor_LB].current_speed + motors[Motor_RB].current_speed - motors[Motor_RF].current_speed;
    }
    if (id == Motor_RB && !fb_on(Motor_LF)) {
        return motors[Motor_LF].current_speed + motors[Motor_RF].current_speed - motors[Motor_LB].current_speed;
    }
    if (motors[id].target_speed >= 0.0f) {
        dir = 1.0f;
    }
    return dir * 0.5f * (absf(motors[Motor_LB].current_speed) + absf(motors[Motor_RF].current_speed));
}

void Drv_Motor_Loop(void)
{
    static const Motor_ID_e order[Motor_NUM] = {Motor_LB, Motor_RF, Motor_RB, Motor_LF};
    float wheel_out[Motor_NUM] = {0.0f};
    float healthy_spd;

    for (uint8_t i = 0U; i < Motor_NUM; i++) {
        motors[i].current_speed = Bsp_Motor_Read_Speed((Motor_ID_e)i);
    }
    healthy_spd = 0.5f * (absf(motors[Motor_LB].current_speed) + absf(motors[Motor_RF].current_speed));

    for (uint8_t idx = 0U; idx < Motor_NUM; idx++) {
        Motor_ID_e i = order[idx];
        float target = motors[i].target_speed;
        float out_pwm;

        if (target == 0.0f) {
            if (fb_watched(i)) {
                fb_reset_one(i);
            }
            PID_Reset(&motors[i].pid);
            Bsp_Motor_Brake(i);
            prev_target[i] = 0.0f;
            continue;
        }
        if (target * prev_target[i] < 0.0f) {
            if (fb_watched(i)) {
                fb_reset_one(i);
            }
            PID_Reset(&motors[i].pid);
        }
        if (fb_watched(i)) {
            fb_update(i, target, healthy_spd);
        }

        if (fb_on(i)) {
            float peer_i = 0.0f;
            out_pwm = fb_follow_peer(i, target, wheel_out, &peer_i);
            PID_Reset(&motors[i].pid);
            motors[i].pid.set = target;
            motors[i].pid.fdb = Drv_Motor_Get_Current_Speed(i);
            motors[i].pid.Iout = peer_i;
            motors[i].pid.out = out_pwm;
        } else {
            out_pwm = PID_Calc(&motors[i].pid, motors[i].current_speed, target);
            if (target > 0.0f) {
                if (motors[i].pid.Iout < 0.0f) {
                    motors[i].pid.Iout = 0.0f;
                }
                if (out_pwm < 0.0f) {
                    out_pwm = 0.0f;
                }
            } else {
                if (motors[i].pid.Iout > 0.0f) {
                    motors[i].pid.Iout = 0.0f;
                }
                if (out_pwm > 0.0f) {
                    out_pwm = 0.0f;
                }
            }
            motors[i].pid.out = out_pwm;
        }

        wheel_out[i] = out_pwm;
        if (fb_watched(i)) {
            last_out[i] = out_pwm;
        }
        Bsp_Motor_Set_PWM(i, out_pwm);
        prev_target[i] = target;
    }
}
