#include "alg_track.h"
#include "drv_grayscale.h"
#include "drv_motor.h"
#include <string.h>

#define TRACK_MAX_POS       430
#define TRACK_D_CLAMP       150
#define TRACK_LOSS_TICKS    3U
#define TRACK_VX_STEP       1.15f

static const int32_t probe_pos[GRAYSCALE_CH_NUM] = {-430, -150, 0, 150, 430};

static struct {
    Track_State_e state;
    int32_t prev_err;
    int32_t last_err;
    uint8_t has_prev;
    uint8_t post_ignore;
    uint8_t loss_cnt;
    uint8_t center_cnt;
    int8_t corner;
    int8_t spin;
    uint16_t corner_to;
    float phase_p;
    float last_vx;
    float adv_target;
    float blind_target;
} trk;

static float absf(float v)
{
    if (v < 0.0f) {
        return -v;
    }
    return v;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static uint8_t is_centered(uint8_t mask, int8_t spin)
{
    if ((mask & GRAYSCALE_BIT_M) != 0U) {
        return 1U;
    }
    if (spin > 0 && (mask & GRAYSCALE_BIT_R1) != 0U) {
        return 1U;
    }
    if (spin < 0 && (mask & GRAYSCALE_BIT_L1) != 0U) {
        return 1U;
    }
    return 0U;
}

/** @brief 按 5 路探头坐标算黑线中心偏差（0.1mm，正值表示线偏左） */
static void calc_err(uint8_t mask, int32_t *err_out, uint8_t *cnt_out)
{
    int32_t sum = 0;
    uint8_t cnt = 0U;

    for (uint8_t i = 0U; i < GRAYSCALE_CH_NUM; i++) {
        uint8_t bit = (uint8_t)(1U << (4U - i));
        if ((mask & bit) != 0U) {
            sum += probe_pos[i];
            cnt++;
        }
    }
    *cnt_out = cnt;
    *err_out = 0;
    if (cnt > 0U) {
        *err_out = -(sum / (int32_t)cnt);
    }
}

/** @brief 记录外侧双探头压线作为拐角预判，中间稳定或超时后清除 */
static void update_corner(uint8_t mask, const Track_Config_t *cfg)
{
    uint8_t left_pair = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1;
    uint8_t right_pair = GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1;
    uint8_t left_hit = ((mask & left_pair) == left_pair) && ((mask & GRAYSCALE_BIT_R2) == 0U);
    uint8_t right_hit = ((mask & right_pair) == right_pair) && ((mask & GRAYSCALE_BIT_L2) == 0U);
    uint8_t only_center;

    if (left_hit || right_hit) {
        trk.corner = 1;
        if (left_hit) {
            trk.corner = -1;
        }
        trk.corner_to = cfg->corner_flag_timeout;
        trk.center_cnt = 0U;
        return;
    }

    only_center = ((mask & GRAYSCALE_BIT_M) != 0U) && ((mask & (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_R2)) == 0U);
    if (only_center) {
        if (trk.center_cnt < cfg->corner_clear_ticks) {
            trk.center_cnt++;
        }
        if (trk.center_cnt >= cfg->corner_clear_ticks) {
            trk.corner = 0;
            trk.corner_to = 0U;
        }
    } else if (trk.corner_to > 0U) {
        trk.center_cnt = 0U;
        trk.corner_to--;
        if (trk.corner_to == 0U) {
            trk.corner = 0;
        }
    }
}

static void begin_turn(int8_t spin, float adv, float blind)
{
    trk.spin = -1;
    if (spin >= 0) {
        trk.spin = 1;
    }
    trk.phase_p = 0.0f;
    trk.corner = 0;
    trk.loss_cnt = 0U;
    trk.corner_to = 0U;
    trk.adv_target = adv;
    trk.blind_target = blind;
    trk.state = TRACK_STATE_SHARP_TURN;
    if (adv > 0.0f) {
        trk.state = TRACK_STATE_CORNER_ADVANCE;
    }
}

void Alg_Track_Get_Default_Config(Track_Config_t *cfg)
{
    *cfg = (Track_Config_t){
        .max_speed = WHEEL_RPM_TO_CNT(210.0f),
        .base_vx = WHEEL_RPM_TO_CNT(145.0f),
        .min_vx = WHEEL_RPM_TO_CNT(10.0f),
        .recover_vw = WHEEL_RPM_TO_CNT(95.0f),
        .kp_milli = 60,
        .kd_milli = 56,
        .corner_flag_timeout = 60U,
        .corner_clear_ticks = 30U,
        .corner_advance_pulses = 650.0f,
        .blind_turn_pulses = 1220.0f,
        .sharp_turn_en = 1U,
        .loss_recover_en = 1U
    };
}

void Alg_Track_Init(void)
{
    Alg_Track_Reset();
}

void Alg_Track_Reset(void)
{
    memset(&trk, 0, sizeof(trk));
}

void Alg_Track_Reset_Ramp(void)
{
    trk.last_vx = 0.0f;
}

void Alg_Track_Start_Turn(int8_t spin_dir, float adv_pulses, float blind_pulses)
{
    begin_turn(spin_dir, adv_pulses, blind_pulses);
}

uint8_t Alg_Track_Is_Busy(void)
{
    return trk.state != TRACK_STATE_FOLLOW;
}

void Alg_Track_Step(uint8_t mask, float fwd_delta, float turn_delta,
                    const Track_Config_t *cfg, Track_Output_t *out)
{
    int32_t err = 0;
    int32_t d_err = 0;
    uint8_t cnt = 0U;
    float vx = 0.0f;
    float vw = 0.0f;
    float cap = WHEEL_SPEED_LIMIT;
    float base_vx;
    float creep;

    if (cfg->max_speed > 0.0f && cfg->max_speed <= WHEEL_SPEED_LIMIT) {
        cap = cfg->max_speed;
    }
    base_vx = clampf(cfg->base_vx, 0.0f, cap);
    creep = clampf(base_vx * 0.5f, cfg->min_vx, cap);
    calc_err(mask, &err, &cnt);

    switch (trk.state) {
    case TRACK_STATE_CORNER_ADVANCE:
        trk.phase_p += fwd_delta;
        vx = creep;
        if (trk.phase_p >= trk.adv_target) {
            trk.state = TRACK_STATE_SHARP_TURN;
            trk.phase_p = 0.0f;
            vx = 0.0f;
            vw = (float)trk.spin * cfg->recover_vw;
        }
        break;

    case TRACK_STATE_SHARP_TURN:
        trk.phase_p += absf(turn_delta);
        vw = (float)trk.spin * cfg->recover_vw;
        if (trk.phase_p >= trk.blind_target) {
            vw *= 0.60f;
        }
        if (trk.phase_p >= trk.blind_target && is_centered(mask, trk.spin)) {
            trk.state = TRACK_STATE_FOLLOW;
            trk.post_ignore = 10U;
            trk.prev_err = err;
            trk.has_prev = 1U;
            vw = 0.0f;
        }
        break;

    case TRACK_STATE_LOST_RECOVER: {
        uint8_t found = (cnt > 0U);
        trk.phase_p += absf(turn_delta);
        if (cfg->sharp_turn_en) {
            found = is_centered(mask, trk.spin);
        }
        if (!found) {
            vw = (float)trk.spin * cfg->recover_vw;
            break;
        }
        trk.state = TRACK_STATE_FOLLOW;
        trk.prev_err = err;
        trk.has_prev = 1U;
        /* fall through */
    }

    default:
        if (cnt > 0U) {
            float rem;

            trk.loss_cnt = 0U;
            trk.last_err = err;
            if (trk.post_ignore > 0U) {
                trk.post_ignore--;
            } else {
                update_corner(mask, cfg);
            }
            if (trk.has_prev) {
                d_err = clamp_i32(err - trk.prev_err, -TRACK_D_CLAMP, TRACK_D_CLAMP);
            }
            trk.prev_err = err;
            trk.has_prev = 1U;
            vw = (float)(err * cfg->kp_milli + d_err * cfg->kd_milli) / 1000.0f;
            rem = 1.0f - absf((float)err) / (float)TRACK_MAX_POS;
            vx = clampf(cfg->min_vx + (base_vx - cfg->min_vx) * (rem * rem), 0.0f, cap);
            break;
        }
        if (!cfg->sharp_turn_en && !cfg->loss_recover_en) {
            vx = creep;
            break;
        }
        if (trk.loss_cnt < TRACK_LOSS_TICKS) {
            trk.loss_cnt++;
        }
        if (trk.loss_cnt < TRACK_LOSS_TICKS) {
            if (cfg->sharp_turn_en && trk.corner != 0) {
                vx = creep;
            } else if (cfg->loss_recover_en && trk.last_err != 0) {
                vx = creep;
                vw = -0.5f * cfg->recover_vw;
                if (trk.last_err > 0) {
                    vw = 0.5f * cfg->recover_vw;
                }
            }
        } else if (cfg->sharp_turn_en && trk.corner != 0) {
            int8_t dir = 1;
            if (trk.corner > 0) {
                dir = -1;
            }
            begin_turn(dir, cfg->corner_advance_pulses, cfg->blind_turn_pulses);
            if (trk.state == TRACK_STATE_CORNER_ADVANCE) {
                vx = creep;
            } else {
                vw = (float)trk.spin * cfg->recover_vw;
            }
        } else if (cfg->loss_recover_en && trk.last_err != 0) {
            trk.loss_cnt = 0U;
            trk.spin = -1;
            if (trk.last_err > 0) {
                trk.spin = 1;
            }
            trk.phase_p = 0.0f;
            trk.state = TRACK_STATE_LOST_RECOVER;
            vw = (float)trk.spin * cfg->recover_vw;
        } else if (cfg->loss_recover_en) {
            vx = creep;
        }
        break;
    }

    if (vx > 0.0f && vx > trk.last_vx + TRACK_VX_STEP) {
        vx = trk.last_vx + TRACK_VX_STEP;
    }
    trk.last_vx = vx;
    *out = (Track_Output_t){
        .vx = vx,
        .vw = vw,
        .err = err,
        .last_valid_err = trk.last_err,
        .corner_flag = trk.corner,
        .state = trk.state
    };
}
