#include "alg_track.h"
#include "drv_grayscale.h"
#include "drv_motor.h"
#include <string.h>

#define TRACK_MAX_POS       430
#define TRACK_D_CLAMP       150
#define TRACK_LOSS_TICKS    3U
#define TRACK_VX_STEP       1.15f

static const int32_t s_probe_pos[GRAYSCALE_CH_NUM] = {-430, -150, 0, 150, 430};
static float s_last_turn_p;

static struct {
    Track_State_e state;
    int32_t prev_err, last_err;
    uint8_t last_mask, has_prev, post_ignore, loss_cnt, center_cnt;
    int8_t corner, spin;
    uint16_t corner_to;
    float phase_p, last_vx, adv_target, blind_target;
} s;

static float absf(float v) { return (v >= 0.0f) ? v : -v; }
static float clampf(float v, float lo, float hi) { return (v < lo) ? lo : ((v > hi) ? hi : v); }
static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) { return (v < lo) ? lo : ((v > hi) ? hi : v); }

static uint8_t is_centered(uint8_t mask, int8_t spin) {
    return (mask & GRAYSCALE_BIT_M) || (spin > 0 && (mask & GRAYSCALE_BIT_R1)) ||
           (spin < 0 && (mask & GRAYSCALE_BIT_L1));
}

static void calc_err(uint8_t mask, int32_t *err_out, uint8_t *cnt_out) {
    int32_t sum = 0;
    uint8_t cnt = 0U;
    for (uint8_t i = 0U; i < GRAYSCALE_CH_NUM; i++) {
        if (mask & (1U << (4U - i))) {
            sum += s_probe_pos[i];
            cnt++;
        }
    }
    *cnt_out = cnt;
    *err_out = cnt ? -(sum / (int32_t)cnt) : 0;
}

static void update_corner(uint8_t mask, const Track_Config_t *cfg) {
    uint8_t l = (mask & (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1)) == (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1) && !(mask & GRAYSCALE_BIT_R2);
    uint8_t r = (mask & (GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1)) == (GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1) && !(mask & GRAYSCALE_BIT_L2);
    if (l || r) {
        s.corner = l ? -1 : 1;
        s.corner_to = cfg->corner_flag_timeout;
        s.center_cnt = 0U;
    } else if ((mask & GRAYSCALE_BIT_M) && !(mask & (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_R2))) {
        if (s.center_cnt < cfg->corner_clear_ticks && ++s.center_cnt >= cfg->corner_clear_ticks) {
            s.corner = 0;
            s.corner_to = 0U;
        }
    } else if (s.corner_to > 0U) {
        s.center_cnt = 0U;
        if (--s.corner_to == 0U)
            s.corner = 0;
    }
}

static void begin_turn(int8_t spin, float adv, float blind) {
    s.spin = (spin >= 0) ? 1 : -1;
    s.phase_p = 0.0f;
    s.corner = 0;
    s.loss_cnt = 0U;
    s.corner_to = 0U;
    s.adv_target = adv;
    s.blind_target = blind;
    s.state = (adv > 0.0f) ? TRACK_STATE_CORNER_ADVANCE : TRACK_STATE_SHARP_TURN;
}

void Alg_Track_Get_Default_Config(Track_Config_t *cfg) {
    *cfg = (Track_Config_t){
        .max_speed = WHEEL_RPM_TO_CNT(210.0f), .base_vx = WHEEL_RPM_TO_CNT(145.0f),
        .min_vx = WHEEL_RPM_TO_CNT(10.0f), .recover_vw = WHEEL_RPM_TO_CNT(95.0f),
        .kp_milli = 60, .kd_milli = 56, .corner_flag_timeout = 60U, .corner_clear_ticks = 30U,
        .corner_advance_pulses = 650.0f, .blind_turn_pulses = 1220.0f,
        .sharp_turn_en = 1U, .loss_recover_en = 1U
    };
}

void Alg_Track_Init(void) {
    Alg_Track_Reset();
    s_last_turn_p = 0.0f;
}

void Alg_Track_Reset(void) { memset(&s, 0, sizeof(s)); }
void Alg_Track_Start_Turn(int8_t spin_dir, float adv, float blind) { begin_turn(spin_dir, adv, blind); }
uint8_t Alg_Track_Is_Busy(void) { return s.state != TRACK_STATE_FOLLOW; }
float Alg_Track_Get_Last_Turn_Pulses(void) { return s_last_turn_p; }

void Alg_Track_Step(uint8_t mask, float fwd_delta, float turn_delta,
                    const Track_Config_t *cfg, Track_Output_t *out) {
    int32_t err = 0, d_err = 0;
    uint8_t cnt = 0U;
    float vx = 0.0f, vw = 0.0f;
    float cap = (cfg->max_speed > 0.0f && cfg->max_speed <= WHEEL_SPEED_LIMIT) ? cfg->max_speed : WHEEL_SPEED_LIMIT;
    float base_vx = clampf(cfg->base_vx, 0.0f, cap);
    float creep = clampf(base_vx * 0.5f, cfg->min_vx, cap);

    calc_err(mask, &err, &cnt);

    switch (s.state) {
    case TRACK_STATE_CORNER_ADVANCE:
        s.phase_p += fwd_delta;
        vx = creep;
        if (s.phase_p >= s.adv_target) {
            s.state = TRACK_STATE_SHARP_TURN;
            s.phase_p = 0.0f;
            vx = 0.0f;
            vw = s.spin * cfg->recover_vw;
        }
        break;

    case TRACK_STATE_SHARP_TURN:
        s.phase_p += absf(turn_delta);
        vw = s.spin * cfg->recover_vw * ((s.phase_p < s.blind_target) ? 1.0f : 0.60f);
        if (s.phase_p >= s.blind_target && is_centered(mask, s.spin)) {
            s_last_turn_p = s.phase_p;
            s.state = TRACK_STATE_FOLLOW;
            s.post_ignore = 10U;
            s.prev_err = err;
            s.has_prev = 1U;
            vw = 0.0f;
        }
        break;

    case TRACK_STATE_LOST_RECOVER:
        s.phase_p += absf(turn_delta);
        if (!(cfg->sharp_turn_en ? is_centered(mask, s.spin) : (cnt > 0U))) {
            vw = s.spin * cfg->recover_vw;
            break;
        }
        s_last_turn_p = s.phase_p;
        s.state = TRACK_STATE_FOLLOW;
        s.prev_err = err;
        s.has_prev = 1U;
        /* fall through */

    default:
        if (cnt > 0U) {
            s.loss_cnt = 0U;
            s.last_err = err;
            s.last_mask = mask;
            if (s.post_ignore > 0U)
                s.post_ignore--;
            else
                update_corner(mask, cfg);
            d_err = s.has_prev ? clamp_i32(err - s.prev_err, -TRACK_D_CLAMP, TRACK_D_CLAMP) : 0;
            s.prev_err = err;
            s.has_prev = 1U;
            vw = (float)(err * cfg->kp_milli + d_err * cfg->kd_milli) / 1000.0f;
            float rem = 1.0f - absf((float)err) / (float)TRACK_MAX_POS;
            vx = clampf(cfg->min_vx + (base_vx - cfg->min_vx) * (rem * rem), 0.0f, cap);
        } else if (!cfg->sharp_turn_en && !cfg->loss_recover_en) {
            vx = creep;
        } else if (s.loss_cnt < TRACK_LOSS_TICKS && ++s.loss_cnt < TRACK_LOSS_TICKS) {
            if (cfg->sharp_turn_en && s.corner)
                vx = creep;
            else if (cfg->loss_recover_en && s.last_err) {
                vx = creep;
                vw = (s.last_err > 0 ? 0.5f : -0.5f) * cfg->recover_vw;
            }
        } else if (cfg->sharp_turn_en && s.corner) {
            begin_turn(s.corner < 0 ? 1 : -1, cfg->corner_advance_pulses, cfg->blind_turn_pulses);
            vx = (s.state == TRACK_STATE_CORNER_ADVANCE) ? creep : 0.0f;
            vw = (s.state == TRACK_STATE_SHARP_TURN) ? s.spin * cfg->recover_vw : 0.0f;
        } else if (cfg->loss_recover_en && s.last_err) {
            s.loss_cnt = 0U;
            s.spin = (s.last_err > 0) ? 1 : -1;
            s.phase_p = 0.0f;
            s.state = TRACK_STATE_LOST_RECOVER;
            vw = s.spin * cfg->recover_vw;
        } else if (cfg->loss_recover_en) {
            vx = creep;
        }
        break;
    }

    if (vx > 0.0f && vx > s.last_vx + TRACK_VX_STEP)
        vx = s.last_vx + TRACK_VX_STEP;
    s.last_vx = vx;
    *out = (Track_Output_t){
        .vx = vx, .vw = vw, .err = err, .d_err = d_err,
        .last_valid_err = s.last_err, .last_valid_mask = s.last_mask,
        .corner_flag = s.corner, .state = s.state
    };
}
