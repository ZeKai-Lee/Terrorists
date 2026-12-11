#include "drv_motor.h"
#include "main.h"
#include <string.h>

#define FB_OUT_CAP  1200.0f

volatile uint8_t g_m0_fallback_active = 0U; /* bit0=M0, bit2=M2 */
volatile float g_m0_est_speed = 0.0f;
Motor_Device_t s_motors[Motor_NUM];

static float s_prev_target[Motor_NUM];
static uint8_t s_drop_cnt[Motor_NUM];
static uint8_t s_rec_cnt[Motor_NUM];
static float s_last_out[Motor_NUM];
static float s_good_spd[Motor_NUM];

static const struct {
    float kp, ki, kd, max_iout;
} s_pid_cfg[Motor_NUM] = {
    [Motor_LF] = {20.0f, 1.0f, 0.0f, 2000.0f},
    [Motor_LB] = {20.0f, 1.0f, 0.0f, 2000.0f},
    [Motor_RB] = {20.0f, 1.0f, 0.0f, 2000.0f},
    [Motor_RF] = {20.0f, 1.0f, 0.0f, 2000.0f}
};

static float absf(float x) { return (x < 0.0f) ? -x : x; }
static float clampf(float x, float lo, float hi) { return (x < lo) ? lo : ((x > hi) ? hi : x); }
static uint8_t fb_watched(Motor_ID_e id) { return id == Motor_LF || id == Motor_RB; }
static uint8_t fb_on(Motor_ID_e id) { return (g_m0_fallback_active & (1U << id)) != 0U; }

static void fb_reset_one(Motor_ID_e id) {
    g_m0_fallback_active &= (uint8_t)(~(1U << id));
    s_drop_cnt[id] = 0U;
    s_rec_cnt[id] = 0U;
    s_last_out[id] = 0.0f;
    s_good_spd[id] = 0.0f;
}

static uint8_t peer_ok(float p_out, float abs_pt, float abs_tgt) {
    return absf(p_out) <= FB_OUT_CAP && abs_pt >= 0.1f &&
           (abs_pt >= 4.0f || absf(abs_pt - abs_tgt) <= 0.5f);
}

/* 接管态跟随健康轮输出：优先同向平均，其次 M1/M3 幅值缩放，兜底保持上一拍 */
static float fb_follow_peer(Motor_ID_e id, float target, const float wheel_out[Motor_NUM], float *iout_out) {
    static const Motor_ID_e peers[3] = {Motor_LB, Motor_RF, Motor_RB};
    float abs_tgt = absf(target);
    float dir = (target >= 0.0f) ? 1.0f : -1.0f;
    float sum_out = 0.0f, sum_i = 0.0f;
    uint8_t cnt = 0U;

    for (uint8_t k = 0U; k < 3U; k++) {
        Motor_ID_e p = (k == 2U && id == Motor_RB) ? Motor_LF : peers[k];
        if (fb_on(p) || (id == Motor_RB && p == Motor_LF))
            continue;
        float pt = s_motors[p].target_speed;
        if (pt * target > 0.0f && peer_ok(wheel_out[p], absf(pt), abs_tgt)) {
            float r = clampf(target / pt, 0.5f, 1.5f);
            sum_out += wheel_out[p] * r;
            sum_i += s_motors[p].pid.Iout * r;
            cnt++;
        }
    }

    float out_pwm = 0.0f, peer_i = 0.0f;
    if (cnt > 0U) {
        out_pwm = sum_out / (float)cnt;
        peer_i = sum_i / (float)cnt;
    } else {
        for (uint8_t k = 0U; k < 2U; k++) {
            Motor_ID_e p = peers[k];
            float abs_pt = absf(s_motors[p].target_speed);
            if (peer_ok(wheel_out[p], abs_pt, abs_tgt)) {
                float r = clampf(abs_tgt / abs_pt, 0.5f, 1.5f);
                sum_out += absf(wheel_out[p]) * r;
                sum_i += absf(s_motors[p].pid.Iout) * r;
                cnt++;
            }
        }
        if (cnt > 0U) {
            out_pwm = dir * (sum_out / (float)cnt);
            peer_i = dir * (sum_i / (float)cnt);
        } else if (abs_tgt >= 10.0f) {
            out_pwm = s_last_out[id];
            peer_i = s_motors[id].pid.Iout;
        }
    }

    float lo = (target > 0.0f) ? 0.0f : -FB_OUT_CAP;
    float hi = (target > 0.0f) ? FB_OUT_CAP : 0.0f;
    *iout_out = clampf(peer_i, lo, hi);
    return clampf(out_pwm, lo, hi);
}

/* M0/M2 编码器丢码进入与恢复判据 */
static void fb_update(Motor_ID_e id, float target, float healthy_spd) {
    Motor_ID_e sib = (id == Motor_LF) ? Motor_RB : Motor_LF;
    float dir = (target > 0.0f) ? 1.0f : -1.0f;
    float abs_tgt = absf(target);
    float cur_dir = s_motors[id].current_speed * dir;
    float est_dir = healthy_spd;

    if (!fb_on(sib)) {
        float est = (id == Motor_LF)
                        ? (s_motors[Motor_LB].current_speed + s_motors[Motor_RB].current_speed - s_motors[Motor_RF].current_speed)
                        : (s_motors[Motor_LF].current_speed + s_motors[Motor_RF].current_speed - s_motors[Motor_LB].current_speed);
        est_dir = est * dir;
    }

    float prev_dir = s_good_spd[id] * dir;
    if (prev_dir > abs_tgt) {
        prev_dir = abs_tgt;
        s_good_spd[id] = dir * prev_dir;
    }

    if (!fb_on(id)) {
        uint8_t hard = abs_tgt >= 11.0f && (est_dir >= 8.0f || prev_dir >= 15.0f) && absf(s_motors[id].current_speed) <= 3.0f;
        uint8_t soft = abs_tgt >= 11.0f && est_dir >= 14.0f && cur_dir < 0.35f * est_dir;
        uint8_t collapse = abs_tgt >= 15.0f && prev_dir >= 15.0f && cur_dir < 0.40f * prev_dir;
        if (hard || soft || collapse) {
            if (++s_drop_cnt[id] >= 2U) {
                g_m0_fallback_active |= (uint8_t)(1U << id);
                s_rec_cnt[id] = 0U;
            }
        } else {
            s_drop_cnt[id] = 0U;
            if (cur_dir >= 4.0f)
                s_good_spd[id] = s_motors[id].current_speed;
        }
        return;
    }

    float ref = (est_dir >= 6.0f) ? est_dir : abs_tgt;
    uint8_t low_ok = abs_tgt < 10.0f && est_dir < 12.0f && (cur_dir >= 3.0f || abs_tgt < 8.0f);
    uint8_t high_ok = cur_dir >= 6.0f && cur_dir >= 0.70f * ref;
    uint8_t need = low_ok ? 3U : (high_ok ? 5U : 0U);
    if (need > 0U && ++s_rec_cnt[id] >= need) {
        g_m0_fallback_active &= (uint8_t)(~(1U << id));
        s_drop_cnt[id] = 0U;
        s_rec_cnt[id] = 0U;
        s_good_spd[id] = s_motors[id].current_speed;
    } else if (need == 0U) {
        s_rec_cnt[id] = 0U;
    }
}

void Drv_Motor_Init(void) {
    Bsp_Motor_Init();
    g_m0_fallback_active = 0U;
    g_m0_est_speed = 0.0f;
    memset(s_drop_cnt, 0, sizeof(s_drop_cnt));
    memset(s_rec_cnt, 0, sizeof(s_rec_cnt));
    memset(s_last_out, 0, sizeof(s_last_out));
    memset(s_good_spd, 0, sizeof(s_good_spd));

    for (uint8_t i = 0U; i < Motor_NUM; i++) {
        s_motors[i].target_speed = 0.0f;
        s_motors[i].current_speed = 0.0f;
        PID_Init(&s_motors[i].pid, BSP_MAX_PWM, s_pid_cfg[i].max_iout,
                 s_pid_cfg[i].kp, s_pid_cfg[i].ki, s_pid_cfg[i].kd);
    }
}

void Drv_Motor_Set_All_Speed(float lf, float lb, float rb, float rf) {
    s_motors[Motor_LF].target_speed = clampf(lf, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
    s_motors[Motor_LB].target_speed = clampf(lb, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
    s_motors[Motor_RB].target_speed = clampf(rb, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
    s_motors[Motor_RF].target_speed = clampf(rf, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
}

float Drv_Motor_Get_Current_Speed(Motor_ID_e id) {
    if (id >= Motor_NUM)
        return 0.0f;
    if (!fb_on(id))
        return s_motors[id].current_speed;
    if (id == Motor_LF && !fb_on(Motor_RB))
        return s_motors[Motor_LB].current_speed + s_motors[Motor_RB].current_speed - s_motors[Motor_RF].current_speed;
    if (id == Motor_RB && !fb_on(Motor_LF))
        return s_motors[Motor_LF].current_speed + s_motors[Motor_RF].current_speed - s_motors[Motor_LB].current_speed;
    float dir = (s_motors[id].target_speed >= 0.0f) ? 1.0f : -1.0f;
    return dir * 0.5f * (absf(s_motors[Motor_LB].current_speed) + absf(s_motors[Motor_RF].current_speed));
}

void Drv_Motor_Loop(void) {
    static const Motor_ID_e order[Motor_NUM] = {Motor_LB, Motor_RF, Motor_RB, Motor_LF};
    float wheel_out[Motor_NUM] = {0.0f};

    for (uint8_t i = 0U; i < Motor_NUM; i++)
        s_motors[i].current_speed = Bsp_Motor_Read_Speed((Motor_ID_e)i);

    float healthy_spd = 0.5f * (absf(s_motors[Motor_LB].current_speed) + absf(s_motors[Motor_RF].current_speed));
    g_m0_est_speed = s_motors[Motor_LB].current_speed + s_motors[Motor_RB].current_speed - s_motors[Motor_RF].current_speed;

    for (uint8_t idx = 0U; idx < Motor_NUM; idx++) {
        Motor_ID_e i = order[idx];
        float target = s_motors[i].target_speed;

        if (target == 0.0f) {
            if (fb_watched(i))
                fb_reset_one(i);
            PID_Reset(&s_motors[i].pid);
            Bsp_Motor_Brake(i);
            s_prev_target[i] = 0.0f;
            continue;
        }
        if (target * s_prev_target[i] < 0.0f) {
            if (fb_watched(i))
                fb_reset_one(i);
            PID_Reset(&s_motors[i].pid);
        }
        if (fb_watched(i))
            fb_update(i, target, healthy_spd);

        float out_pwm;
        if (fb_on(i)) {
            float peer_i = 0.0f;
            out_pwm = fb_follow_peer(i, target, wheel_out, &peer_i);
            PID_Reset(&s_motors[i].pid);
            s_motors[i].pid.set = target;
            s_motors[i].pid.fdb = Drv_Motor_Get_Current_Speed(i);
            s_motors[i].pid.Iout = peer_i;
            s_motors[i].pid.out = out_pwm;
        } else {
            out_pwm = PID_Calc(&s_motors[i].pid, s_motors[i].current_speed, target);
            if (target > 0.0f) {
                if (s_motors[i].pid.Iout < 0.0f)
                    s_motors[i].pid.Iout = 0.0f;
                if (out_pwm < 0.0f)
                    out_pwm = 0.0f;
            } else {
                if (s_motors[i].pid.Iout > 0.0f)
                    s_motors[i].pid.Iout = 0.0f;
                if (out_pwm > 0.0f)
                    out_pwm = 0.0f;
            }
            s_motors[i].pid.out = out_pwm;
        }

        wheel_out[i] = out_pwm;
        if (fb_watched(i))
            s_last_out[i] = out_pwm;
        Bsp_Motor_Set_PWM(i, out_pwm);
        s_prev_target[i] = target;
    }
}
