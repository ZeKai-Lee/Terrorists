#include "alg_track.h"
#include "drv_grayscale.h"
#include "drv_motor.h"

/* 5 路探头物理坐标，单位 0.1mm: L2=-430, L1=-150, M=0, R1=150, R2=430 */
static const int32_t s_probe_pos_01mm[GRAYSCALE_CH_NUM] = {
    -430, -150, 0, 150, 430
};

#define TRACK_MAX_POS_01MM      430
#define TRACK_D_ERR_CLAMP       150
#define TRACK_LOSS_CONFIRM_TICKS 3U
#define TRACK_VX_ACCEL_STEP     0.65f   /* 起步与转弯恢复后 vx 斜坡步长 */

typedef struct {
    Track_State_e state;
    int32_t prev_err;
    int32_t last_valid_err;
    uint8_t last_valid_mask;
    uint8_t has_prev_err;
    int8_t corner_flag;             /* -1=L2 左拐, +1=R2 右拐, 0=无 */
    uint8_t post_turn_ignore_cnt;   /* 转弯后短时屏蔽拐角锁存，防惯性误触发 */
    uint8_t loss_confirm_cnt;       /* 全白丢线确认拍数，防 L1-L2 缝隙单拍误切急转 */
    uint16_t corner_timeout_cnt;
    uint8_t center_stable_cnt;
    int8_t spin_dir;                /* +1=左转, -1=右转 */
    float phase_pulses;
    float last_vx_cmd;
    float turn_advance_override;    /* 显式转弯前冲距离，<0 沿用 cfg */
    float turn_blind_override;      /* 显式转弯盲转距离，<0 沿用 cfg */
    float last_turn_pulses;
} Track_Internal_t;

static Track_Internal_t s_track;

static int32_t track_abs_i32(int32_t v)
{
    return (v >= 0) ? v : -v;
}

static float track_abs_f(float v)
{
    return (v >= 0.0f) ? v : -v;
}

/* 计算 5 路灰度加权偏差，单位 0.1mm，线偏左时 err>0 */
static void track_calc_weighted_err(uint8_t mask, int32_t *err_out, uint8_t *active_out)
{
    int32_t pos_sum = 0;
    uint8_t active_cnt = 0U;

    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++)
    {
        uint8_t bit_shift = (uint8_t)(((uint8_t)GRAYSCALE_CH_NUM - 1U) - i);
        if ((mask & (uint8_t)(1U << bit_shift)) != 0U)
        {
            pos_sum += s_probe_pos_01mm[i];
            active_cnt++;
        }
    }

    *active_out = active_cnt;
    if (active_cnt > 0U)
    {
        /* 线在左侧时 pos<0，取负得 err>0 对应左转 */
        *err_out = -(pos_sum / (int32_t)active_cnt);
    }
    else
    {
        *err_out = 0;
    }
}

static void track_update_corner_flag(uint8_t mask, const Track_Config_t *cfg)
{
    uint8_t l2_on = (uint8_t)((mask & GRAYSCALE_BIT_L2) != 0U);
    uint8_t l1_on = (uint8_t)((mask & GRAYSCALE_BIT_L1) != 0U);
    uint8_t r2_on = (uint8_t)((mask & GRAYSCALE_BIT_R2) != 0U);
    uint8_t r1_on = (uint8_t)((mask & GRAYSCALE_BIT_R1) != 0U);

    /* 外侧与相邻内侧探头同时压线才锁存拐角，避免单点跳变误判 */
    if (l2_on != 0U && l1_on != 0U && r2_on == 0U)
    {
        s_track.corner_flag = -1;
        s_track.corner_timeout_cnt = cfg->corner_flag_timeout;
        s_track.center_stable_cnt = 0U;
    }
    else if (r2_on != 0U && r1_on != 0U && l2_on == 0U)
    {
        s_track.corner_flag = 1;
        s_track.corner_timeout_cnt = cfg->corner_flag_timeout;
        s_track.center_stable_cnt = 0U;
    }
    else if ((mask & GRAYSCALE_BIT_M) != 0U && l2_on == 0U && r2_on == 0U)
    {
        /* 连续居中且外侧未压线时清标记 */
        if (s_track.center_stable_cnt < 255U)
        {
            s_track.center_stable_cnt++;
        }
        if (s_track.center_stable_cnt >= cfg->corner_clear_ticks)
        {
            s_track.corner_flag = 0;
            s_track.corner_timeout_cnt = 0U;
        }
    }
    else if (s_track.corner_timeout_cnt > 0U)
    {
        s_track.center_stable_cnt = 0U;
        s_track.corner_timeout_cnt--;
        if (s_track.corner_timeout_cnt == 0U)
        {
            s_track.corner_flag = 0;
        }
    }
}

/* M 或反向内侧探头压线即视为对中，防高速跨拍漏检 */
static uint8_t track_is_recentered(uint8_t mask, int8_t spin_dir)
{
    if ((mask & GRAYSCALE_BIT_M) != 0U)
    {
        return 1U;
    }
    if (spin_dir > 0 && (mask & GRAYSCALE_BIT_R1) != 0U)
    {
        return 1U;
    }
    if (spin_dir < 0 && (mask & GRAYSCALE_BIT_L1) != 0U)
    {
        return 1U;
    }
    return 0U;
}

static void track_begin_turn(int8_t spin_dir, float advance_pulses, float blind_pulses)
{
    s_track.spin_dir = (spin_dir >= 0) ? 1 : -1;
    s_track.phase_pulses = 0.0f;
    s_track.corner_flag = 0;
    s_track.loss_confirm_cnt = 0U;
    s_track.corner_timeout_cnt = 0U;
    s_track.turn_advance_override = advance_pulses;
    s_track.turn_blind_override = blind_pulses;

    if (advance_pulses > 0.0f)
    {
        s_track.state = TRACK_STATE_CORNER_ADVANCE;
    }
    else
    {
        s_track.state = TRACK_STATE_SHARP_TURN;
    }
}

void Alg_Track_Get_Default_Config(Track_Config_t *cfg)
{
    if (cfg == 0)
    {
        return;
    }

    float track_limit = WHEEL_RPM_TO_CNT(100.0f);   /* 循迹限速 100 RPM */
    if (track_limit > WHEEL_SPEED_LIMIT)
    {
        track_limit = WHEEL_SPEED_LIMIT;
    }

    cfg->max_speed = track_limit;
    cfg->base_vx = track_limit;                     /* 居中全速 100 RPM */
    cfg->min_vx = track_limit * 0.15f;              /* 拐角外侧大偏差保留约 15 RPM 前冲 */
    cfg->recover_vw = WHEEL_RPM_TO_CNT(50.0f);      /* 原地急转与回正角速度 50 RPM */
    if (cfg->recover_vw > track_limit)
    {
        cfg->recover_vw = track_limit;
    }
    cfg->kp_milli = 22;                             /* 提升 L1/R1 回中力度，防滑向 L2 */
    cfg->kd_milli = 40;
    cfg->corner_flag_timeout = 25U;                 /* 250ms 超时清拐角标记 */
    cfg->corner_clear_ticks = 5U;                   /* M 连续居中 50ms 清标记 */
    cfg->corner_advance_pulses = 720.0f;            /* 130mm 前伸对中前冲脉冲 */
    cfg->blind_turn_pulses = 350.0f;                /* 避开旧线盲转脉冲 */
    cfg->sharp_turn_en = 1U;
    cfg->loss_recover_en = 1U;
}

void Alg_Track_Init(void)
{
    Alg_Track_Reset();
    s_track.last_turn_pulses = 0.0f;
}

void Alg_Track_Reset(void)
{
    s_track.state = TRACK_STATE_FOLLOW;
    s_track.prev_err = 0;
    s_track.last_valid_err = 0;
    s_track.last_valid_mask = 0U;
    s_track.has_prev_err = 0U;
    s_track.corner_flag = 0;
    s_track.post_turn_ignore_cnt = 0U;
    s_track.loss_confirm_cnt = 0U;
    s_track.corner_timeout_cnt = 0U;
    s_track.center_stable_cnt = 0U;
    s_track.spin_dir = 0;
    s_track.phase_pulses = 0.0f;
    s_track.last_vx_cmd = 0.0f;
    s_track.turn_advance_override = -1.0f;
    s_track.turn_blind_override = -1.0f;
}

/* 触发一次前冲对中加两段式转弯，spin_dir: +1 左转 / -1 右转 */
void Alg_Track_Start_Turn(int8_t spin_dir, float advance_pulses, float blind_pulses)
{
    if (advance_pulses < 0.0f)
    {
        advance_pulses = 0.0f;
    }
    if (blind_pulses < 0.0f)
    {
        blind_pulses = 0.0f;
    }
    track_begin_turn(spin_dir, advance_pulses, blind_pulses);
}

uint8_t Alg_Track_Is_Busy(void)
{
    return (s_track.state != TRACK_STATE_FOLLOW) ? 1U : 0U;
}

float Alg_Track_Get_Last_Turn_Pulses(void)
{
    return s_track.last_turn_pulses;
}

void Alg_Track_Step(uint8_t mask,
                    float avg_forward_delta,
                    float avg_turn_delta,
                    const Track_Config_t *cfg,
                    Track_Output_t *out)
{
    if (cfg == 0 || out == 0)
    {
        return;
    }

    int32_t err = 0;
    int32_t d_err = 0;
    uint8_t active_cnt = 0U;
    float vx = 0.0f;
    float vw = 0.0f;
    float speed_cap = cfg->max_speed;
    float base_vx = cfg->base_vx;
    float creep_vx;
    float advance_target = (s_track.turn_advance_override >= 0.0f)
                               ? s_track.turn_advance_override
                               : cfg->corner_advance_pulses;
    float blind_target = (s_track.turn_blind_override >= 0.0f)
                             ? s_track.turn_blind_override
                             : cfg->blind_turn_pulses;

    if (speed_cap <= 0.0f || speed_cap > WHEEL_SPEED_LIMIT)
    {
        speed_cap = WHEEL_SPEED_LIMIT;
    }
    if (base_vx > speed_cap)
    {
        base_vx = speed_cap;
    }
    creep_vx = base_vx * 0.5f;
    if (creep_vx < cfg->min_vx)
    {
        creep_vx = cfg->min_vx;
    }
    if (creep_vx > speed_cap)
    {
        creep_vx = speed_cap;
    }

    track_calc_weighted_err(mask, &err, &active_cnt);

    switch (s_track.state)
    {
        case TRACK_STATE_CORNER_ADVANCE:
        {
            s_track.phase_pulses += avg_forward_delta;
            vx = creep_vx;
            vw = 0.0f;

            if (s_track.phase_pulses >= advance_target)
            {
                s_track.state = TRACK_STATE_SHARP_TURN;
                s_track.phase_pulses = 0.0f;
                vx = 0.0f;
                vw = (float)s_track.spin_dir * cfg->recover_vw;
            }
            break;
        }

        case TRACK_STATE_SHARP_TURN:
        {
            s_track.phase_pulses += track_abs_f(avg_turn_delta);
            vx = 0.0f;
            vw = (float)s_track.spin_dir * cfg->recover_vw;

            if (s_track.phase_pulses >= blind_target &&
                track_is_recentered(mask, s_track.spin_dir) != 0U)
            {
                s_track.last_turn_pulses = s_track.phase_pulses;
                s_track.state = TRACK_STATE_FOLLOW;
                s_track.corner_flag = 0;
                s_track.post_turn_ignore_cnt = 10U;
                s_track.loss_confirm_cnt = 0U;
                s_track.corner_timeout_cnt = 0U;
                s_track.turn_advance_override = -1.0f;
                s_track.turn_blind_override = -1.0f;
                s_track.prev_err = err;
                s_track.has_prev_err = 1U;
                vw = 0.0f;
            }
            break;
        }

        case TRACK_STATE_LOST_RECOVER:
        {
            s_track.phase_pulses += track_abs_f(avg_turn_delta);
            if (active_cnt > 0U && track_is_recentered(mask, s_track.spin_dir) != 0U)
            {
                s_track.last_turn_pulses = s_track.phase_pulses;
                s_track.state = TRACK_STATE_FOLLOW;
                s_track.prev_err = err;
                s_track.has_prev_err = 1U;
            }
            else if (active_cnt > 0U && s_track.spin_dir == 0)
            {
                s_track.state = TRACK_STATE_FOLLOW;
                s_track.prev_err = err;
                s_track.has_prev_err = 1U;
            }
            else
            {
                vx = 0.0f;
                vw = (float)s_track.spin_dir * cfg->recover_vw;
                break;
            }
        }
        /* fall through */

        case TRACK_STATE_FOLLOW:
        case TRACK_STATE_BLIND_STRAIGHT:
        default:
        {
            if (active_cnt > 0U)
            {
                s_track.loss_confirm_cnt = 0U;
                s_track.last_valid_err = err;
                s_track.last_valid_mask = mask;

                if (s_track.post_turn_ignore_cnt > 0U)
                {
                    s_track.post_turn_ignore_cnt--;
                    s_track.corner_flag = 0;
                    s_track.corner_timeout_cnt = 0U;
                }
                else
                {
                    track_update_corner_flag(mask, cfg);
                }

                if (s_track.has_prev_err != 0U)
                {
                    d_err = err - s_track.prev_err;
                    if (d_err > TRACK_D_ERR_CLAMP)
                    {
                        d_err = TRACK_D_ERR_CLAMP;
                    }
                    else if (d_err < -TRACK_D_ERR_CLAMP)
                    {
                        d_err = -TRACK_D_ERR_CLAMP;
                    }
                }
                s_track.prev_err = err;
                s_track.has_prev_err = 1U;

                int32_t vw_milli = err * cfg->kp_milli + d_err * cfg->kd_milli;
                vw = (float)vw_milli / 1000.0f;

                int32_t abs_err = track_abs_i32(err);
                if (abs_err > TRACK_MAX_POS_01MM)
                {
                    abs_err = TRACK_MAX_POS_01MM;
                }
                float remain = 1.0f - ((float)abs_err / (float)TRACK_MAX_POS_01MM);
                vx = cfg->min_vx + (base_vx - cfg->min_vx) * (remain * remain);
                if (vx > speed_cap)
                {
                    vx = speed_cap;
                }
            }
            else
            {
                if (cfg->sharp_turn_en == 0U && cfg->loss_recover_en == 0U)
                {
                    vx = creep_vx;
                    vw = 0.0f;
                }
                else
                {
                    if (s_track.loss_confirm_cnt < 255U)
                    {
                        s_track.loss_confirm_cnt++;
                    }

                    if (s_track.loss_confirm_cnt < TRACK_LOSS_CONFIRM_TICKS)
                    {
                        /* 小于 30ms 的短时全白先平滑纠偏，不立即切拐角旋转 */
                        if (cfg->sharp_turn_en != 0U && s_track.corner_flag != 0)
                        {
                            vx = creep_vx;
                            vw = 0.0f;
                        }
                        else if (cfg->loss_recover_en != 0U && s_track.last_valid_err != 0)
                        {
                            int8_t dir = (s_track.last_valid_err > 0) ? 1 : -1;
                            vx = creep_vx;
                            vw = (float)dir * (cfg->recover_vw * 0.5f);
                        }
                        else
                        {
                            vx = 0.0f;
                            vw = 0.0f;
                        }
                    }
                    else if (cfg->sharp_turn_en != 0U && s_track.corner_flag != 0)
                    {
                        int8_t dir = (s_track.corner_flag < 0) ? 1 : -1;
                        track_begin_turn(dir, cfg->corner_advance_pulses, cfg->blind_turn_pulses);
                        if (s_track.state == TRACK_STATE_CORNER_ADVANCE)
                        {
                            vx = creep_vx;
                            vw = 0.0f;
                        }
                        else
                        {
                            vx = 0.0f;
                            vw = (float)s_track.spin_dir * cfg->recover_vw;
                        }
                    }
                    else if (cfg->loss_recover_en != 0U && s_track.last_valid_err != 0)
                    {
                        s_track.loss_confirm_cnt = 0U;
                        s_track.spin_dir = (s_track.last_valid_err > 0) ? 1 : -1;
                        s_track.phase_pulses = 0.0f;
                        s_track.state = TRACK_STATE_LOST_RECOVER;
                        vx = 0.0f;
                        vw = (float)s_track.spin_dir * cfg->recover_vw;
                    }
                    else
                    {
                        vx = 0.0f;
                        vw = 0.0f;
                    }
                }
            }
            break;
        }
    }

    /* 起步及转弯恢复后平缓抬升 vx，防四轮静摩擦差异导致发车瞬间斜甩出去 */
    if (vx > 0.0f && vx > s_track.last_vx_cmd + TRACK_VX_ACCEL_STEP)
    {
        vx = s_track.last_vx_cmd + TRACK_VX_ACCEL_STEP;
    }
    s_track.last_vx_cmd = vx;

    out->vx = vx;
    out->vw = vw;
    out->err = err;
    out->d_err = d_err;
    out->last_valid_err = s_track.last_valid_err;
    out->last_valid_mask = s_track.last_valid_mask;
    out->corner_flag = s_track.corner_flag;
    out->state = s_track.state;
}

void Alg_Track_Dashed_Get_Default_Config(Track_Dashed_Cfg_t *cfg)
{
    if (cfg == 0)
    {
        return;
    }

    cfg->blind_vx = WHEEL_RPM_TO_CNT(50.0f);                        /* 盲走保持约 50 RPM */
    if (cfg->blind_vx > WHEEL_SPEED_LIMIT)
    {
        cfg->blind_vx = WHEEL_SPEED_LIMIT;
    }
    cfg->blank_confirm_ticks = 2U;                                  /* 连续 20ms 全白确认离开黑线 */
    cfg->line_confirm_ticks = 2U;                                   /* 连续 20ms 压线确认接上下段黑线 */
    cfg->t_bar_confirm_ticks = 2U;                                  /* 连续 20ms 横杠确认终点 */
    cfg->min_gap_pulses = 60.0f * TRACK_DEFAULT_PULSES_PER_MM;      /* >=60mm 计为有效虚线空白段 */
    cfg->max_blind_pulses = 320.0f * TRACK_DEFAULT_PULSES_PER_MM;   /* >320mm 未见黑线保护停车 */
    cfg->target_gaps = 2U;                                          /* 赛场建筑区有 2 处 150mm 空白 */
    cfg->stop_on_t_bar = 1U;
}

void Alg_Track_Dashed_Init(Track_Dashed_State_t *st)
{
    if (st == 0)
    {
        return;
    }

    st->in_blank = 0U;
    st->done = 0U;
    st->t_bar_seen = 0U;
    st->gap_cnt = 0U;
    st->blank_cnt = 0U;
    st->line_cnt = 0U;
    st->t_bar_cnt = 0U;
    st->current_gap_pulses = 0.0f;
    st->last_gap_pulses = 0.0f;
}

uint8_t Alg_Track_Is_T_Bar(uint8_t mask, uint8_t active_cnt)
{
    if (active_cnt >= 4U)
    {
        return 1U;
    }
    if ((mask & (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_R2)) == (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_R2))
    {
        return 1U;
    }
    return 0U;
}

/* 断续虚线盲走单步更新，返回 1U 表示已停车 */
uint8_t Alg_Track_Dashed_Step(Track_Dashed_State_t *st,
                              const Track_Dashed_Cfg_t *dcfg,
                              const Track_Config_t *tcfg,
                              uint8_t mask,
                              uint8_t active_cnt,
                              float avg_forward_delta,
                              float avg_turn_delta,
                              Track_Output_t *out)
{
    if (st == 0 || dcfg == 0 || tcfg == 0 || out == 0)
    {
        return 1U;
    }

    if (st->done != 0U)
    {
        out->vx = 0.0f;
        out->vw = 0.0f;
        out->state = TRACK_STATE_BLIND_STRAIGHT;
        return 1U;
    }

    /* 1. 跨过指定空白段数量后，检测终点 ⊥ 横杠并停车 */
    if (dcfg->stop_on_t_bar != 0U && st->gap_cnt >= dcfg->target_gaps)
    {
        if (Alg_Track_Is_T_Bar(mask, active_cnt) != 0U)
        {
            if (st->t_bar_cnt < 255U)
            {
                st->t_bar_cnt++;
            }
            if (st->t_bar_cnt >= dcfg->t_bar_confirm_ticks)
            {
                st->t_bar_seen = 1U;
                st->done = 1U;
                out->vx = 0.0f;
                out->vw = 0.0f;
                out->state = TRACK_STATE_FOLLOW;
                return 1U;
            }
        }
        else
        {
            st->t_bar_cnt = 0U;
        }
    }

    /* 2. 在黑线段 vs 空白区之间切换 */
    if (st->in_blank == 0U)
    {
        Track_Config_t seg_cfg = *tcfg;
        seg_cfg.sharp_turn_en = 0U;
        seg_cfg.loss_recover_en = 0U;

        Alg_Track_Step(mask, avg_forward_delta, avg_turn_delta, &seg_cfg, out);

        if (active_cnt == 0U)
        {
            if (st->blank_cnt < 255U)
            {
                st->blank_cnt++;
            }
            if (st->blank_cnt >= dcfg->blank_confirm_ticks)
            {
                st->in_blank = 1U;
                st->blank_cnt = 0U;
                st->line_cnt = 0U;
                st->current_gap_pulses = 0.0f;
                out->vx = dcfg->blind_vx;
                out->vw = 0.0f;
                out->state = TRACK_STATE_BLIND_STRAIGHT;
            }
        }
        else
        {
            st->blank_cnt = 0U;
        }
    }
    else
    {
        /* 150mm 空白盲走区保持直线等速 */
        st->current_gap_pulses += avg_forward_delta;
        out->vx = dcfg->blind_vx;
        out->vw = 0.0f;
        out->err = 0;
        out->d_err = 0;
        out->corner_flag = 0;
        out->state = TRACK_STATE_BLIND_STRAIGHT;

        if (st->current_gap_pulses >= dcfg->max_blind_pulses)
        {
            st->done = 1U;
            out->vx = 0.0f;
            out->vw = 0.0f;
            return 1U;
        }

        if (active_cnt > 0U)
        {
            if (st->line_cnt < 255U)
            {
                st->line_cnt++;
            }
            if (st->line_cnt >= dcfg->line_confirm_ticks)
            {
                if (st->current_gap_pulses >= dcfg->min_gap_pulses && st->gap_cnt < 255U)
                {
                    st->gap_cnt++;
                    st->last_gap_pulses = st->current_gap_pulses;
                }
                st->in_blank = 0U;
                st->line_cnt = 0U;
                st->blank_cnt = 0U;
                Alg_Track_Reset();
            }
        }
        else
        {
            st->line_cnt = 0U;
        }
    }

    return 0U;
}
