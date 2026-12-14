#include "app_auto_track.h"
#include "app_config.h"
#include "bsp_vision.h"
#include "drv_grayscale.h"
#include "drv_motor.h"
#include <stdlib.h>
#include <string.h>

/* 里程换算与实车标定赛道参数 */
#define MM(x)                   ((x) * TRACK_DEFAULT_PULSES_PER_MM)
#define FORK_MIN_MM             40.0f
#define FORK_SKIP_MM            60.0f
#define CIRC_APPROACH_JUNC_MM   70.0f
#define CIRC_APPROACH_MAX_MM    150.0f
#define CIRC_LEN_MM             503.0f
#define CIRC_INNER_GUARD_MM     20.0f
#define CIRC_EXIT_MIN_MM        (CIRC_LEN_MM * 1.35f)
#define CIRC_EXIT_MAX_MM        (CIRC_LEN_MM * 2.00f)
#define CIRC_EXIT_MIN_YAW       7100.0f
#define CIRC_EXIT_COMMIT_MM     90.0f
#define CIRC_FF_RAMP_MM         45.0f
#define TUNNEL_SHADOW_START_MM  320.0f
#define TUNNEL_DARK_START_MM    650.0f
#define TUNNEL_SHADOW_END_MM    1180.0f
#define TUNNEL_GAP_MM           450.0f
#define TUNNEL_LIGHT_MM         100.0f  /* 出圆转弯后直行 10cm 停在隧道口等绿灯 */
#define TUNNEL_MAX_MM           1650.0f
#define DARK_BLIND_TICKS        8U
#define DASHED_MIN_GAP_MM       60.0f
#define DASHED_MAX_BLIND_MM     320.0f
#define DASHED_BLIND_VX         WHEEL_RPM_TO_CNT(115.0f)

/* 终点 ⊥ 放块动作参数（10ms/拍，按实车标定） */
#define FIN_BACK_TICKS          40U
#define FIN_SPIN_TICKS          95U
#define FIN_FWD_TICKS           35U
#define FIN_BACK_VX             (-WHEEL_RPM_TO_CNT(80.0f))
#define FIN_SPIN_VW             WHEEL_RPM_TO_CNT(100.0f)
#define FIN_FWD_VX              WHEEL_RPM_TO_CNT(70.0f)

static const float route_min_mm[3] = {1520.0f, 1310.0f, 1300.0f};
static AutoTrack_Side_e cur_side = APP_AUTO_TRACK_DEFAULT_SIDE;
static AutoTrack_Route_e cur_route = APP_AUTO_TRACK_DEFAULT_ROUTE;
static Track_Config_t base_cfg;

static struct {
    AutoTrack_State_e state;
    float state_p;
    float circ_p;
    float circ_yaw;
    float since_turn_p;
    float curve_ff;
    float gap_p;
    int32_t ref_err;
    uint8_t fork_cnt;
    uint8_t junc_cnt;
    uint8_t exit_armed;
    uint8_t fork_seen;
    uint8_t turns;
    uint8_t prev_busy;
    uint8_t lost_cnt;
    uint8_t guard_on;
    uint8_t in_blank;
    uint8_t gap_cnt;
    uint8_t blank_cnt;
    uint8_t line_cnt;
    uint8_t t_bar_cnt;
    uint8_t light_st;           /* 0=未到隧道口, 1=停等绿灯, 2=已放行 */
    uint16_t tick;
} st;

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

/* 连续满足 cond 达到 need 拍返回 1，否则清零 */
static uint8_t debounce(uint8_t cond, uint8_t *cnt, uint8_t need)
{
    if (!cond) {
        *cnt = 0U;
        return 0U;
    }
    if (*cnt < need) {
        (*cnt)++;
    }
    return *cnt >= need;
}

static void reset_dashed(void)
{
    st.in_blank = 0U;
    st.gap_cnt = 0U;
    st.blank_cnt = 0U;
    st.line_cnt = 0U;
    st.t_bar_cnt = 0U;
    st.gap_p = 0.0f;
}

static void set_state(AutoTrack_State_e next)
{
    st.state = next;
    st.state_p = 0.0f;
    st.fork_cnt = 0U;
    st.junc_cnt = 0U;
    st.lost_cnt = 0U;
    st.curve_ff = 0.0f;
    st.ref_err = 0;
    st.tick = 0U;
    if (next == AUTO_STATE_DASHED_LINE) {
        reset_dashed();
    }
}

static void enter_tunnel(void)
{
    Alg_Track_Reset();
    st.turns = 0U;
    st.prev_busy = 0U;
    st.light_st = 0U;
    st.since_turn_p = MM(TUNNEL_GAP_MM);
    set_state(AUTO_STATE_TO_TUNNEL);
}

/** @brief S 弯多线滤波：把压线探头拆成连续几段，只留离上次偏差最近的那一段 */
static uint8_t pick_cluster(uint8_t mask, int32_t ref_err)
{
    static const int32_t pos[GRAYSCALE_CH_NUM] = {-430, -150, 0, 150, 430};
    uint8_t best = mask;
    uint8_t best_cnt = 0U;
    uint8_t has_best = 0U;
    uint8_t i = 0U;
    int32_t best_dist = 0;
    int32_t best_abs = 0;

    while (i < GRAYSCALE_CH_NUM) {
        uint8_t cur = 0U;
        uint8_t cnt = 0U;
        int32_t sum = 0;

        while (i < GRAYSCALE_CH_NUM) {
            uint8_t bit = (uint8_t)(1U << (4U - i));
            if ((mask & bit) == 0U) {
                break;
            }
            cur |= bit;
            sum += pos[i];
            cnt++;
            i++;
        }
        if (cnt == 0U) {
            i++;
            continue;
        }

        int32_t err = -(sum / (int32_t)cnt);
        int32_t dist = abs(err - ref_err);
        int32_t mag = abs(err);
        uint8_t better = 0U;

        if (!has_best || dist < best_dist) {
            better = 1U;
        } else if (dist == best_dist) {
            if (mag < best_abs) {
                better = 1U;
            } else if (mag == best_abs && cnt > best_cnt) {
                better = 1U;
            }
        }
        if (better) {
            best = cur;
            best_dist = dist;
            best_abs = mag;
            best_cnt = cnt;
            has_best = 1U;
        }
    }
    return best;
}

/* 内外两侧同时见线，或 5 路探头出现两段分离的黑线，说明踩到圆环分岔口 */
static uint8_t is_circ_junc(uint8_t mask, uint8_t inner, uint8_t outer)
{
    uint8_t segs = 0U;
    uint8_t prev = 0U;

    if ((mask & inner) != 0U && (mask & outer) != 0U) {
        return 1U;
    }
    for (uint8_t i = 0U; i < GRAYSCALE_CH_NUM; i++) {
        uint8_t on = (mask >> i) & 1U;
        if (on != 0U && prev == 0U) {
            segs++;
        }
        prev = on;
    }
    return segs >= 2U;
}

/** @brief 圆环分岔滤波：绕圈时只留内侧圆弧，准备出圆时只留外侧切线 */
static uint8_t filter_circ(uint8_t mask, uint8_t keep_inner, uint8_t inner, uint8_t outer)
{
    uint8_t has_inner = (mask & inner) != 0U;
    uint8_t has_outer = (mask & outer) != 0U;

    if (keep_inner) {
        if (!has_inner || !is_circ_junc(mask, inner, outer)) {
            return mask;
        }
        if ((mask & GRAYSCALE_BIT_M) == 0U) {
            return (uint8_t)(mask & inner);
        }
        return (uint8_t)(mask & (uint8_t)(~outer));
    }

    uint8_t tangent = (uint8_t)(mask & (GRAYSCALE_BIT_M | outer));
    if (!has_inner || tangent == 0U) {
        return mask;
    }
    if (has_outer || is_circ_junc(mask, inner, outer)) {
        return tangent;
    }
    return mask;
}

static void set_circ_cfg(Track_Config_t *scfg, float base_rpm, float min_rpm, int32_t kp, int32_t kd)
{
    scfg->base_vx = clampf(WHEEL_RPM_TO_CNT(base_rpm), 0.0f, scfg->max_speed);
    scfg->min_vx = clampf(WHEEL_RPM_TO_CNT(min_rpm), 0.0f, scfg->base_vx);
    scfg->kp_milli = kp;
    scfg->kd_milli = kd;
    scfg->sharp_turn_en = 0U;
    scfg->loss_recover_en = 0U;
}

/** @brief 虚线段单拍控制：有线按 PD 走，全白直线盲走计数，过两段空白遇 ⊥ 停车 */
static uint8_t step_dashed(uint8_t mask, uint8_t active_cnt, float fwd_delta, float turn_delta,
                           Track_Config_t *scfg, Track_Output_t *out)
{
    uint8_t ends = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_R2;
    uint8_t is_bar = (active_cnt >= 4U || (mask & ends) == ends);

    if (debounce(st.gap_cnt >= 2U && is_bar, &st.t_bar_cnt, 2U)) {
        *out = (Track_Output_t){ .state = TRACK_STATE_FOLLOW };
        return 1U;
    }
    if (!st.in_blank) {
        scfg->sharp_turn_en = 0U;
        scfg->loss_recover_en = 0U;
        Alg_Track_Step(mask, fwd_delta, turn_delta, scfg, out);
        if (debounce(active_cnt == 0U, &st.blank_cnt, 2U)) {
            st.in_blank = 1U;
            st.blank_cnt = 0U;
            st.gap_p = 0.0f;
            *out = (Track_Output_t){ .vx = DASHED_BLIND_VX, .state = TRACK_STATE_BLIND_STRAIGHT };
        }
        return 0U;
    }

    st.gap_p += fwd_delta;
    *out = (Track_Output_t){ .vx = DASHED_BLIND_VX, .state = TRACK_STATE_BLIND_STRAIGHT };
    if (st.gap_p >= MM(DASHED_MAX_BLIND_MM)) {
        out->vx = 0.0f;
        return 1U;
    }
    if (debounce(active_cnt > 0U, &st.line_cnt, 2U)) {
        if (st.gap_p >= MM(DASHED_MIN_GAP_MM)) {
            st.gap_cnt++;
        }
        st.in_blank = 0U;
        st.line_cnt = 0U;
        Alg_Track_Reset();
    }
    return 0U;
}

void App_AutoTrack_Init(AutoTrack_Side_e side, AutoTrack_Route_e route)
{
    Alg_Track_Get_Default_Config(&base_cfg);
    App_AutoTrack_Reset();
    cur_side = APP_AUTO_TRACK_DEFAULT_SIDE;
    cur_route = APP_AUTO_TRACK_DEFAULT_ROUTE;
    App_AutoTrack_Set_Side(side);
    App_AutoTrack_Set_Route(route);
}

void App_AutoTrack_Reset(void)
{
    memset(&st, 0, sizeof(st));
    st.state = APP_AUTO_TRACK_START_STATE;
    Alg_Track_Reset();
}

void App_AutoTrack_Set_Side(AutoTrack_Side_e side)
{
    if (side <= AUTO_TRACK_SIDE_BLUE) {
        cur_side = side;
    }
}

void App_AutoTrack_Set_Route(AutoTrack_Route_e route)
{
    if (route >= AUTO_TRACK_ROUTE_1 && route <= AUTO_TRACK_ROUTE_3) {
        cur_route = route;
    }
}

AutoTrack_Side_e App_AutoTrack_Get_Side(void)
{
    return cur_side;
}

AutoTrack_Route_e App_AutoTrack_Get_Route(void)
{
    return cur_route;
}

AutoTrack_State_e App_AutoTrack_Get_State(void)
{
    return st.state;
}

uint8_t App_AutoTrack_VisionStep(void)
{
#if (VISION_AUTO_HOOKS != 0U)
    /* 1. 入圆时开启串口接收，并通知视觉切换到红绿灯模型 */
    if (bsp_vision_get_stage() == 1U) {
        if (st.state == AUTO_STATE_CIRCLE_APPROACH || st.state == AUTO_STATE_CIRCLE_LOOP) {
            bsp_vision_set_stage(2U);
            bsp_vision_rx_enable(1U);
            for (uint8_t i = 0U; i < 3U; i++) {
                bsp_vision_send_cmd(2U);
            }
        }
    }

    /* 2. 隧道口前停等：仅在等灯时读帧，绿灯(2)放行并关串口，其余原地等待 */
    if (st.state == AUTO_STATE_TO_TUNNEL && st.light_st == 1U) {
        VisionFrame_t vis;
        bsp_vision_get_filtered(2U, &vis);
        if (vis.light == 2U) {
            st.light_st = 2U;
            bsp_vision_rx_enable(0U);
        } else {
            return 1U;
        }
    }
#endif
    return 0U;
}

void App_AutoTrack_Step_10ms(uint8_t mask, uint8_t active_cnt, float fwd_delta, float turn_delta,
                             App_AutoTrack_Output_t *out)
{
    uint8_t inner_left = (cur_side == AUTO_TRACK_SIDE_RED);
    uint8_t inner = GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1;
    uint8_t outer = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1;
    int8_t ccw = -1;
    uint8_t eff_mask = mask;
    Track_Config_t scfg = base_cfg;
    Track_Output_t tout;
    float vy_cmd = 0.0f;

    if (inner_left) {
        inner = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1;
        outer = GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1;
        ccw = 1;
    }
    st.state_p += fwd_delta;

    switch (st.state) {
    case AUTO_STATE_LEAVE_START: {
        uint8_t tri = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R2;
        uint8_t hit_fork = (active_cnt >= 4U || (mask & tri) == tri);
        scfg.sharp_turn_en = 0U;
        if (debounce(hit_fork && st.state_p >= MM(FORK_MIN_MM), &st.fork_cnt, 2U)) {
            st.fork_seen = 1U;
            set_state(AUTO_STATE_FORK_DISPATCH);
            if (cur_route == AUTO_TRACK_ROUTE_1) {
                Alg_Track_Start_Turn(ccw, scfg.corner_advance_pulses, scfg.blind_turn_pulses);
            } else if (cur_route == AUTO_TRACK_ROUTE_3) {
                Alg_Track_Start_Turn((int8_t)(-ccw), scfg.corner_advance_pulses, scfg.blind_turn_pulses);
            }
        }
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        break;
    }

    case AUTO_STATE_FORK_DISPATCH:
        if (cur_route == AUTO_TRACK_ROUTE_2) {
            uint8_t mid = (uint8_t)(mask & (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1));
            scfg.sharp_turn_en = 0U;
            if (mid != 0U) {
                eff_mask = mid;
            }
        }
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        if (cur_route == AUTO_TRACK_ROUTE_2) {
            if (st.state_p >= MM(FORK_SKIP_MM)) {
                set_state(AUTO_STATE_ROUTE_BRANCH);
            }
        } else if (!Alg_Track_Is_Busy()) {
            set_state(AUTO_STATE_ROUTE_BRANCH);
        }
        break;

    case AUTO_STATE_ROUTE_BRANCH:
        if (cur_route == AUTO_TRACK_ROUTE_3) {
            eff_mask = pick_cluster(mask, st.ref_err);
            scfg.base_vx = WHEEL_RPM_TO_CNT(62.0f);
            scfg.min_vx = WHEEL_RPM_TO_CNT(12.0f);
            scfg.recover_vw = WHEEL_RPM_TO_CNT(62.0f);
            scfg.kp_milli = 50;
            scfg.kd_milli = 60;
            scfg.sharp_turn_en = 0U;
        }
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        if (cur_route == AUTO_TRACK_ROUTE_3) {
            if (eff_mask != 0U) {
                st.ref_err = tout.err;
            }
            if (tout.state != TRACK_STATE_FOLLOW) {
                st.curve_ff = 0.0f;
            } else {
                if (tout.err == 0) {
                    st.curve_ff *= 0.85f;
                } else if ((float)tout.err * st.curve_ff < 0.0f) {
                    st.curve_ff = 0.0f;
                } else {
                    st.curve_ff = clampf(st.curve_ff + (float)tout.err * 0.0018f,
                                         -WHEEL_RPM_TO_CNT(22.0f), WHEEL_RPM_TO_CNT(26.0f));
                }
                tout.vw = clampf(tout.vw + st.curve_ff, -WHEEL_RPM_TO_CNT(95.0f), WHEEL_RPM_TO_CNT(95.0f));
            }
        }
        if (!Alg_Track_Is_Busy() && st.state_p >= MM(route_min_mm[cur_route - 1U])) {
            set_state(AUTO_STATE_CIRCLE_APPROACH);
        }
        break;

    case AUTO_STATE_CIRCLE_APPROACH: {
        uint8_t cusp = GRAYSCALE_BIT_R2;
        uint8_t hit_junc;

        if (inner_left) {
            cusp = GRAYSCALE_BIT_L2;
        }
        set_circ_cfg(&scfg, 80.0f, 24.0f, 48, 24);
        scfg.loss_recover_en = 1U;
        if ((mask & cusp) != 0U && (mask & (GRAYSCALE_BIT_M | outer)) != 0U) {
            eff_mask = (uint8_t)(mask & (uint8_t)(~cusp));
        }
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        hit_junc = debounce(st.state_p >= MM(CIRC_APPROACH_JUNC_MM) && is_circ_junc(eff_mask, inner, outer),
                            &st.junc_cnt, 2U);
        if (hit_junc || st.state_p >= MM(CIRC_APPROACH_MAX_MM)) {
            st.guard_on = hit_junc;
            st.circ_p = 0.0f;
            st.circ_yaw = 0.0f;
            st.exit_armed = 0U;
            set_state(AUTO_STATE_CIRCLE_LOOP);
        }
        break;
    }

    case AUTO_STATE_CIRCLE_LOOP:
        st.circ_p += fwd_delta;
        st.circ_yaw += (float)ccw * turn_delta;
        if (st.circ_p >= MM(CIRC_EXIT_MIN_MM) && st.circ_yaw >= CIRC_EXIT_MIN_YAW) {
            st.exit_armed = 1U;
        }
        if (!st.exit_armed) {
            if (!st.guard_on || st.circ_p >= MM(CIRC_INNER_GUARD_MM)) {
                eff_mask = filter_circ(mask, 1U, inner, outer);
            }
        } else {
            eff_mask = filter_circ(mask, 0U, inner, outer);
            if (debounce((mask & outer) != 0U, &st.junc_cnt, 2U)) {
                set_state(AUTO_STATE_CIRCLE_EXIT);
            } else if (st.circ_p >= MM(CIRC_EXIT_MAX_MM)) {
                enter_tunnel();
            }
        }
        set_circ_cfg(&scfg, 96.0f, 44.0f, 53, 0);
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        if (active_cnt == 0U) {
            tout.vx = WHEEL_RPM_TO_CNT(18.0f);
            tout.vw = -scfg.recover_vw;
            if (tout.last_valid_err >= 0) {
                tout.vw = scfg.recover_vw;
            }
        } else {
            float scale = clampf(st.circ_p / MM(CIRC_FF_RAMP_MM), 0.0f, 1.0f);
            float ff_rpm = 65.0f;
            if (st.exit_armed) {
                ff_rpm = 35.0f;
            }
            tout.vw = clampf(tout.vw + (float)ccw * WHEEL_RPM_TO_CNT(ff_rpm) * scale,
                             -scfg.max_speed, scfg.max_speed);
        }
        vy_cmd = clampf(tout.vw * 0.06f, -base_cfg.max_speed * 0.5f, base_cfg.max_speed * 0.5f);
        break;

    case AUTO_STATE_CIRCLE_EXIT:
        eff_mask = filter_circ(mask, 0U, inner, outer);
        set_circ_cfg(&scfg, 96.0f, 40.0f, 55, 16);
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        if (active_cnt == 0U) {
            tout.vx = scfg.min_vx;
            tout.vw = 0.0f;
        }
        if (st.state_p >= MM(CIRC_EXIT_COMMIT_MM)) {
            enter_tunnel();
        }
        break;

    case AUTO_STATE_TO_TUNNEL: {
        uint8_t busy_now = 0U;
        uint8_t force_str = 0U;
        uint8_t dark_now = 0U;

        st.since_turn_p += fwd_delta;
        scfg.base_vx = WHEEL_RPM_TO_CNT(125.0f);
        scfg.recover_vw = WHEEL_RPM_TO_CNT(90.0f);
#if (VISION_AUTO_HOOKS != 0U)
        if (st.light_st == 0U && st.turns >= 1U) {
            if (st.since_turn_p >= MM(TUNNEL_LIGHT_MM)) {
                st.light_st = 1U;
                Alg_Track_Reset_Ramp();
                tout = (Track_Output_t){ .state = TRACK_STATE_FOLLOW };
                break;
            }
        }
#endif
        if (!st.prev_busy) {
            if (st.turns == 0U && st.state_p >= MM(TUNNEL_SHADOW_START_MM)) {
                st.turns = 1U;
            }
            if (st.turns == 1U && st.state_p < MM(TUNNEL_SHADOW_END_MM)) {
                uint8_t center = (uint8_t)(mask & (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1));
                scfg.sharp_turn_en = 0U;
                scfg.loss_recover_en = 0U;
                scfg.base_vx = DASHED_BLIND_VX;
                scfg.kp_milli = 45;
                scfg.kd_milli = 28;
                if (active_cnt == 0U || active_cnt >= 4U) {
                    force_str = 1U;
                } else if (center == 0U && st.state_p >= MM(TUNNEL_DARK_START_MM)) {
                    force_str = 1U;
                }
                if (force_str) {
                    eff_mask = 0U;
                } else if (center != 0U) {
                    eff_mask = center;
                }
            }
        }
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        if (tout.state == TRACK_STATE_CORNER_ADVANCE || tout.state == TRACK_STATE_SHARP_TURN) {
            busy_now = 1U;
        }
        dark_now = (active_cnt == 0U && !busy_now);
        if (force_str) {
            dark_now = 0U;
        }
        if (debounce(dark_now, &st.lost_cnt, DARK_BLIND_TICKS) && st.turns >= 1U) {
            if (tout.corner_flag == 0) {
                force_str = 1U;
            }
        }
        if (force_str) {
            Alg_Track_Reset();
            st.prev_busy = 0U;
            busy_now = 0U;
            tout.vx = DASHED_BLIND_VX;
            tout.vw = 0.0f;
        }
        if (st.prev_busy && !busy_now) {
            if (st.since_turn_p >= MM(TUNNEL_GAP_MM)) {
                st.turns++;
                st.since_turn_p = 0.0f;
            }
        }
        st.prev_busy = busy_now;
        if (!busy_now && st.turns >= 2U) {
            set_state(AUTO_STATE_DASHED_LINE);
        } else if (st.state_p >= MM(TUNNEL_MAX_MM)) {
            set_state(AUTO_STATE_DASHED_LINE);
        }
        break;
    }

    case AUTO_STATE_DASHED_LINE:
        if (step_dashed(mask, active_cnt, fwd_delta, turn_delta, &scfg, &tout)) {
            Alg_Track_Reset();
            set_state(AUTO_STATE_FINISH_PLACE);
        }
        break;

    case AUTO_STATE_FINISH_PLACE:
        st.tick++;
        tout = (Track_Output_t){ .state = TRACK_STATE_FOLLOW };
        if (st.tick <= FIN_BACK_TICKS) {
            tout.vx = FIN_BACK_VX;
        } else if (st.tick <= FIN_BACK_TICKS + FIN_SPIN_TICKS) {
            tout.vw = (float)ccw * FIN_SPIN_VW;
        } else if (st.tick <= FIN_BACK_TICKS + FIN_SPIN_TICKS + FIN_FWD_TICKS) {
            tout.vx = FIN_FWD_VX;
        } else {
            set_state(AUTO_STATE_FINISH_STOP);
        }
        break;

    default:
        tout = (Track_Output_t){ .state = TRACK_STATE_FOLLOW };
        break;
    }

    *out = (App_AutoTrack_Output_t){
        .fsm_state = st.state,
        .fork_seen = st.fork_seen,
        .finished = (st.state == AUTO_STATE_FINISH_STOP),
        .vx = tout.vx,
        .vy = vy_cmd,
        .vw = tout.vw,
        .max_speed = base_cfg.max_speed
    };
}
