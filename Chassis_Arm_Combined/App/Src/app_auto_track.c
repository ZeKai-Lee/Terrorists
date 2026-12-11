#include "app_auto_track.h"
#include "drv_grayscale.h"
#include "drv_motor.h"
#include <string.h>

static AutoTrack_Side_e s_side = APP_AUTO_TRACK_DEFAULT_SIDE;
static AutoTrack_Route_e s_route = APP_AUTO_TRACK_DEFAULT_ROUTE;

static struct {
    AutoTrack_State_e state;
    float total_p, state_p, circ_p, circ_yaw, since_turn_p, curve_ff;
    int32_t ref_err;
    uint8_t fork_cnt, junc_cnt, exit_armed, fork_seen, turns, prev_busy, lost_cnt, guard_on;
    Track_Dashed_State_t dashed;
} s;

static float absf(float v) { return (v >= 0.0f) ? v : -v; }
static int32_t abs_i32(int32_t v) { return (v >= 0) ? v : -v; }
static float clampf(float v, float lo, float hi) { return (v < lo) ? lo : ((v > hi) ? hi : v); }
static float mm2p(float mm, const App_AutoTrack_Config_t *cfg) { return mm * cfg->pulses_per_mm; }
static float p2mm(float p, const App_AutoTrack_Config_t *cfg) { return p / cfg->pulses_per_mm; }

static void set_state(AutoTrack_State_e next) {
    s.state = next;
    s.state_p = 0.0f;
    s.fork_cnt = 0U;
    s.junc_cnt = 0U;
    s.lost_cnt = 0U;
    s.curve_ff = 0.0f;
    s.ref_err = 0;
}

static void enter_tunnel(const App_AutoTrack_Config_t *cfg) {
    Alg_Track_Reset();
    s.turns = 0U;
    s.prev_busy = 0U;
    s.since_turn_p = mm2p(cfg->tunnel_corner_min_gap_mm, cfg);
    set_state(AUTO_STATE_TO_TUNNEL);
}

/* S 弯多线干扰抑制：单遍扫描连通簇，选与 ref_err 最近的簇 */
static uint8_t pick_cluster(uint8_t mask, int32_t ref_err) {
    static const int32_t pos[GRAYSCALE_CH_NUM] = {-430, -150, 0, 150, 430};
    uint8_t best = mask, best_cnt = 0U, has_best = 0U, cur = 0U, cnt = 0U;
    int32_t best_dist = 0, best_abs = 0, sum = 0;

    for (uint8_t i = 0U; i <= GRAYSCALE_CH_NUM; i++) {
        uint8_t bit = (i < GRAYSCALE_CH_NUM) ? (uint8_t)(1U << (4U - i)) : 0U;
        if (bit && (mask & bit)) {
            cur |= bit;
            sum += pos[i];
            cnt++;
        } else if (cnt > 0U) {
            int32_t e = -(sum / (int32_t)cnt);
            int32_t d = abs_i32(e - ref_err);
            int32_t a = abs_i32(e);
            if (!has_best || d < best_dist || (d == best_dist && a < best_abs) ||
                (d == best_dist && a == best_abs && cnt > best_cnt)) {
                best = cur;
                best_dist = d;
                best_abs = a;
                best_cnt = cnt;
                has_best = 1U;
            }
            cur = 0U;
            sum = 0;
            cnt = 0U;
        }
    }
    return best;
}

static uint8_t is_circ_junc(uint8_t mask, uint8_t inner, uint8_t outer) {
    if ((mask & inner) && (mask & outer))
        return 1U;
    uint8_t m = mask;
    while (m && !(m & 1U))
        m >>= 1U;
    return (m & (m + 1U)) != 0U;
}

static uint8_t filter_circ(uint8_t mask, uint8_t keep_inner, uint8_t inner, uint8_t outer) {
    if (keep_inner) {
        if (!is_circ_junc(mask, inner, outer) || !(mask & inner))
            return mask;
        return !(mask & GRAYSCALE_BIT_M) ? (uint8_t)(mask & inner) : (uint8_t)(mask & (uint8_t)(~outer));
    }
    uint8_t tangent = (uint8_t)(mask & (GRAYSCALE_BIT_M | outer));
    if ((mask & inner) && ((mask & outer) || is_circ_junc(mask, inner, outer)) && tangent)
        return tangent;
    return mask;
}

static void set_circ_cfg(Track_Config_t *scfg, float base_rpm, float min_rpm, int32_t kp, int32_t kd) {
    scfg->base_vx = clampf(WHEEL_RPM_TO_CNT(base_rpm), 0.0f, scfg->max_speed);
    scfg->min_vx = clampf(WHEEL_RPM_TO_CNT(min_rpm), 0.0f, scfg->base_vx);
    scfg->kp_milli = kp;
    scfg->kd_milli = kd;
    scfg->sharp_turn_en = 0U;
    scfg->loss_recover_en = 0U;
}

void Alg_Track_Dashed_Get_Default_Config(Track_Dashed_Cfg_t *cfg) {
    *cfg = (Track_Dashed_Cfg_t){
        .blind_vx = WHEEL_RPM_TO_CNT(115.0f),
        .blank_confirm_ticks = 2U, .line_confirm_ticks = 2U, .t_bar_confirm_ticks = 2U,
        .min_gap_pulses = 60.0f * TRACK_DEFAULT_PULSES_PER_MM,
        .max_blind_pulses = 320.0f * TRACK_DEFAULT_PULSES_PER_MM,
        .target_gaps = 2U, .stop_on_t_bar = 1U
    };
}

void Alg_Track_Dashed_Init(Track_Dashed_State_t *st) { memset(st, 0, sizeof(*st)); }

uint8_t Alg_Track_Is_T_Bar(uint8_t mask, uint8_t active_cnt) {
    return active_cnt >= 4U || (mask & (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_R2)) == (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_R2);
}

uint8_t Alg_Track_Dashed_Step(Track_Dashed_State_t *st, const Track_Dashed_Cfg_t *dcfg,
                              const Track_Config_t *tcfg, uint8_t mask, uint8_t active_cnt,
                              float fwd_delta, float turn_delta, Track_Output_t *out) {
    if (st->done) {
        *out = (Track_Output_t){ .state = TRACK_STATE_BLIND_STRAIGHT };
        return 1U;
    }
    st->t_bar_cnt = (dcfg->stop_on_t_bar && st->gap_cnt >= dcfg->target_gaps && Alg_Track_Is_T_Bar(mask, active_cnt))
                        ? (uint8_t)(st->t_bar_cnt + 1U) : 0U;
    if (st->t_bar_cnt >= dcfg->t_bar_confirm_ticks) {
        st->t_bar_seen = 1U;
        st->done = 1U;
        *out = (Track_Output_t){ .state = TRACK_STATE_FOLLOW };
        return 1U;
    }
    if (!st->in_blank) {
        Track_Config_t seg = *tcfg;
        seg.sharp_turn_en = 0U;
        seg.loss_recover_en = 0U;
        Alg_Track_Step(mask, fwd_delta, turn_delta, &seg, out);
        st->blank_cnt = (active_cnt == 0U) ? (uint8_t)(st->blank_cnt + 1U) : 0U;
        if (st->blank_cnt >= dcfg->blank_confirm_ticks) {
            st->in_blank = 1U;
            st->blank_cnt = 0U;
            st->current_gap_pulses = 0.0f;
            *out = (Track_Output_t){ .vx = dcfg->blind_vx, .state = TRACK_STATE_BLIND_STRAIGHT };
        }
        return 0U;
    }
    st->current_gap_pulses += fwd_delta;
    *out = (Track_Output_t){ .vx = dcfg->blind_vx, .state = TRACK_STATE_BLIND_STRAIGHT };
    if (st->current_gap_pulses >= dcfg->max_blind_pulses) {
        st->done = 1U;
        out->vx = 0.0f;
        return 1U;
    }
    st->line_cnt = (active_cnt > 0U) ? (uint8_t)(st->line_cnt + 1U) : 0U;
    if (st->line_cnt >= dcfg->line_confirm_ticks) {
        if (st->current_gap_pulses >= dcfg->min_gap_pulses) {
            st->gap_cnt++;
            st->last_gap_pulses = st->current_gap_pulses;
        }
        st->in_blank = 0U;
        st->line_cnt = 0U;
        Alg_Track_Reset();
    }
    return 0U;
}

void App_AutoTrack_Get_Default_Config(App_AutoTrack_Config_t *cfg) {
    *cfg = (App_AutoTrack_Config_t){
        .side = APP_AUTO_TRACK_DEFAULT_SIDE, .route = APP_AUTO_TRACK_DEFAULT_ROUTE,
        .pulses_per_mm = TRACK_DEFAULT_PULSES_PER_MM,
        .start_to_fork_min_mm = 40.0f, .fork_confirm_ticks = 2U, .fork_cross_skip_mm = 60.0f,
        .route_to_approach_min_mm = {1520.0f, 1310.0f, 1300.0f},
        .circle_speed_rpm = 96.0f, .circle_vy_gain = 0.06f, .circle_approach_max_mm = 150.0f,
        .circle_circumference_mm = 503.0f, .circle_inner_guard_mm = 20.0f,
        .circle_exit_min_ratio = 1.35f, .circle_exit_max_ratio = 2.00f,
        .circle_exit_min_yaw_pulses = 7100.0f, .circle_exit_commit_mm = 90.0f,
        .tunnel_corner_min_gap_mm = 450.0f, .to_tunnel_fallback_max_mm = 1650.0f,
        .dark_tunnel_blind_ticks = 8U
    };
    Alg_Track_Get_Default_Config(&cfg->track_cfg);
    Alg_Track_Dashed_Get_Default_Config(&cfg->dashed_cfg);
}

void App_AutoTrack_Init(const App_AutoTrack_Config_t *cfg) {
    App_AutoTrack_Reset();
    s_side = (cfg && cfg->side <= AUTO_TRACK_SIDE_BLUE) ? cfg->side : APP_AUTO_TRACK_DEFAULT_SIDE;
    s_route = (cfg && cfg->route >= AUTO_TRACK_ROUTE_1 && cfg->route <= AUTO_TRACK_ROUTE_3) ? cfg->route : APP_AUTO_TRACK_DEFAULT_ROUTE;
}

void App_AutoTrack_Reset(void) {
    memset(&s, 0, sizeof(s));
    s.state = APP_AUTO_TRACK_START_STATE;
    Alg_Track_Reset();
    Alg_Track_Dashed_Init(&s.dashed);
}

void App_AutoTrack_Set_Side(AutoTrack_Side_e side) { if (side <= AUTO_TRACK_SIDE_BLUE) s_side = side; }
void App_AutoTrack_Set_Route(AutoTrack_Route_e route) { if (route >= AUTO_TRACK_ROUTE_1 && route <= AUTO_TRACK_ROUTE_3) s_route = route; }
AutoTrack_State_e App_AutoTrack_Get_State(void) { return s.state; }
uint8_t App_AutoTrack_Is_Finished(void) { return s.state == AUTO_STATE_FINISH_STOP; }

void App_AutoTrack_Step_10ms(uint8_t mask, uint8_t active_cnt, float fwd_delta, float turn_delta,
                             const App_AutoTrack_Config_t *cfg, App_AutoTrack_Output_t *out) {
    uint8_t inner_left = (s_side == AUTO_TRACK_SIDE_RED);
    uint8_t inner = inner_left ? (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1) : (GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1);
    uint8_t outer = inner_left ? (GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1) : (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1);
    int8_t ccw = inner_left ? 1 : -1;
    uint8_t eff_mask = mask, ridx = (uint8_t)(s_route - 1U);
    Track_Config_t scfg = cfg->track_cfg;
    Track_Output_t tout;
    float vy_cmd = 0.0f;

    s.total_p += fwd_delta;
    s.state_p += fwd_delta;

    switch (s.state) {
    case AUTO_STATE_LEAVE_START: {
        uint8_t fork = active_cnt >= 4U || (mask & (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R2)) ==
                                           (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R2);
        scfg.sharp_turn_en = 0U;
        s.fork_cnt = (s.state_p >= mm2p(cfg->start_to_fork_min_mm, cfg) && fork) ? (uint8_t)(s.fork_cnt + 1U) : 0U;
        if (s.fork_cnt >= cfg->fork_confirm_ticks) {
            s.fork_seen = 1U;
            set_state(AUTO_STATE_FORK_DISPATCH);
            if (s_route != AUTO_TRACK_ROUTE_2)
                Alg_Track_Start_Turn((s_route == AUTO_TRACK_ROUTE_1) ? ccw : (int8_t)(-ccw),
                                     scfg.corner_advance_pulses, scfg.blind_turn_pulses);
        }
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        break;
    }
    case AUTO_STATE_FORK_DISPATCH:
        if (s_route == AUTO_TRACK_ROUTE_2) {
            scfg.sharp_turn_en = 0U;
            if (mask & (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1))
                eff_mask = (uint8_t)(mask & (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1));
        }
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        if ((s_route == AUTO_TRACK_ROUTE_2) ? (s.state_p >= mm2p(cfg->fork_cross_skip_mm, cfg)) : !Alg_Track_Is_Busy())
            set_state(AUTO_STATE_ROUTE_BRANCH);
        break;
    case AUTO_STATE_ROUTE_BRANCH:
        if (s_route == AUTO_TRACK_ROUTE_3) {
            eff_mask = pick_cluster(mask, s.ref_err);
            scfg.base_vx = WHEEL_RPM_TO_CNT(62.0f);
            scfg.min_vx = WHEEL_RPM_TO_CNT(12.0f);
            scfg.recover_vw = WHEEL_RPM_TO_CNT(62.0f);
            scfg.kp_milli = 50;
            scfg.kd_milli = 60;
            scfg.sharp_turn_en = 0U;
        }
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        if (s_route == AUTO_TRACK_ROUTE_3) {
            if (eff_mask)
                s.ref_err = tout.err;
            if (tout.state == TRACK_STATE_FOLLOW) {
                if (tout.err == 0)
                    s.curve_ff *= 0.85f;
                else if ((tout.err > 0 && s.curve_ff < 0.0f) || (tout.err < 0 && s.curve_ff > 0.0f))
                    s.curve_ff = 0.0f;
                else
                    s.curve_ff = clampf(s.curve_ff + (float)tout.err * 0.0018f, -WHEEL_RPM_TO_CNT(22.0f), WHEEL_RPM_TO_CNT(26.0f));
                tout.vw = clampf(tout.vw + s.curve_ff, -WHEEL_RPM_TO_CNT(95.0f), WHEEL_RPM_TO_CNT(95.0f));
            } else
                s.curve_ff = 0.0f;
        }
        if (!Alg_Track_Is_Busy() && s.state_p >= mm2p(cfg->route_to_approach_min_mm[ridx], cfg))
            set_state(AUTO_STATE_CIRCLE_APPROACH);
        break;
    case AUTO_STATE_CIRCLE_APPROACH: {
        uint8_t cusp = inner_left ? GRAYSCALE_BIT_L2 : GRAYSCALE_BIT_R2;
        set_circ_cfg(&scfg, 80.0f, 24.0f, 48, 24);
        scfg.loss_recover_en = 1U;
        if ((mask & cusp) && (mask & (GRAYSCALE_BIT_M | outer)))
            eff_mask = (uint8_t)(mask & (uint8_t)(~cusp));
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        s.junc_cnt = (s.state_p >= mm2p(70.0f, cfg) && is_circ_junc(eff_mask, inner, outer)) ? (uint8_t)(s.junc_cnt + 1U) : 0U;
        if (s.junc_cnt >= 2U || s.state_p >= mm2p(cfg->circle_approach_max_mm, cfg)) {
            s.guard_on = (s.junc_cnt >= 2U);
            s.circ_p = 0.0f;
            s.circ_yaw = 0.0f;
            s.exit_armed = 0U;
            set_state(AUTO_STATE_CIRCLE_LOOP);
        }
        break;
    }
    case AUTO_STATE_CIRCLE_LOOP: {
        s.circ_p += fwd_delta;
        s.circ_yaw += (float)ccw * turn_delta;
        if (s.circ_p >= mm2p(cfg->circle_circumference_mm * cfg->circle_exit_min_ratio, cfg) &&
            s.circ_yaw >= cfg->circle_exit_min_yaw_pulses)
            s.exit_armed = 1U;
        if (!s.exit_armed) {
            if (!s.guard_on || s.circ_p >= mm2p(cfg->circle_inner_guard_mm, cfg))
                eff_mask = filter_circ(mask, 1U, inner, outer);
        } else {
            eff_mask = filter_circ(mask, 0U, inner, outer);
            s.junc_cnt = (mask & outer) ? (uint8_t)(s.junc_cnt + 1U) : 0U;
            if (s.junc_cnt >= 2U)
                set_state(AUTO_STATE_CIRCLE_EXIT);
            else if (s.circ_p >= mm2p(cfg->circle_circumference_mm * cfg->circle_exit_max_ratio, cfg))
                enter_tunnel(cfg);
        }
        set_circ_cfg(&scfg, cfg->circle_speed_rpm, 44.0f, 53, 0);
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        if (active_cnt == 0U) {
            tout.vx = WHEEL_RPM_TO_CNT(18.0f);
            tout.vw = (tout.last_valid_err >= 0 ? 1.0f : -1.0f) * scfg.recover_vw;
        } else {
            float rp = mm2p(45.0f, cfg);
            float scale = (s.circ_p < rp) ? (s.circ_p / rp) : 1.0f;
            tout.vw = clampf(tout.vw + (float)ccw * WHEEL_RPM_TO_CNT(s.exit_armed ? 35.0f : 65.0f) * scale,
                             -scfg.max_speed, scfg.max_speed);
        }
        vy_cmd = clampf(tout.vw * cfg->circle_vy_gain, -cfg->track_cfg.max_speed * 0.5f, cfg->track_cfg.max_speed * 0.5f);
        break;
    }
    case AUTO_STATE_CIRCLE_EXIT:
        eff_mask = filter_circ(mask, 0U, inner, outer);
        set_circ_cfg(&scfg, cfg->circle_speed_rpm, 40.0f, 55, 16);
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        if (active_cnt == 0U) {
            tout.vx = scfg.min_vx;
            tout.vw = 0.0f;
        }
        if (s.state_p >= mm2p(cfg->circle_exit_commit_mm, cfg))
            enter_tunnel(cfg);
        break;
    case AUTO_STATE_TO_TUNNEL: {
        uint8_t busy_now, force_str = 0U;
        float gs = mm2p(320.0f, cfg), ds = mm2p(650.0f, cfg), ge = mm2p(1180.0f, cfg);
        s.since_turn_p += fwd_delta;
        scfg.base_vx = WHEEL_RPM_TO_CNT(125.0f);
        scfg.recover_vw = WHEEL_RPM_TO_CNT(90.0f);
        if (!s.prev_busy && s.turns == 0U && s.state_p >= gs)
            s.turns = 1U;
        if (!s.prev_busy && (s.turns == 1U || s.state_p >= gs) && s.state_p < ge) {
            uint8_t center = (uint8_t)(mask & (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1));
            scfg.sharp_turn_en = 0U;
            scfg.loss_recover_en = 0U;
            scfg.base_vx = cfg->dashed_cfg.blind_vx;
            scfg.kp_milli = 45;
            scfg.kd_milli = 28;
            if (active_cnt == 0U || active_cnt >= 4U || (!center && s.state_p >= ds)) {
                force_str = 1U;
                eff_mask = 0U;
            } else if (center)
                eff_mask = center;
        }
        Alg_Track_Step(eff_mask, fwd_delta, turn_delta, &scfg, &tout);
        busy_now = (tout.state == TRACK_STATE_CORNER_ADVANCE || tout.state == TRACK_STATE_SHARP_TURN);
        s.lost_cnt = (!force_str && active_cnt == 0U && !busy_now)
                         ? ((s.lost_cnt < cfg->dark_tunnel_blind_ticks) ? (uint8_t)(s.lost_cnt + 1U) : s.lost_cnt)
                         : 0U;
        if (force_str || (!busy_now && s.turns >= 1U && active_cnt == 0U && !tout.corner_flag &&
                          s.lost_cnt >= cfg->dark_tunnel_blind_ticks)) {
            Alg_Track_Reset();
            s.prev_busy = 0U;
            busy_now = 0U;
            tout.vx = cfg->dashed_cfg.blind_vx;
            tout.vw = 0.0f;
        }
        if (s.prev_busy && !busy_now && s.since_turn_p >= mm2p(cfg->tunnel_corner_min_gap_mm, cfg)) {
            s.turns++;
            s.since_turn_p = 0.0f;
        }
        s.prev_busy = busy_now;
        if ((s.turns >= 2U && !busy_now) || s.state_p >= mm2p(cfg->to_tunnel_fallback_max_mm, cfg)) {
            Alg_Track_Dashed_Init(&s.dashed);
            set_state(AUTO_STATE_DASHED_LINE);
        }
        break;
    }
    case AUTO_STATE_DASHED_LINE:
        if (Alg_Track_Dashed_Step(&s.dashed, &cfg->dashed_cfg, &cfg->track_cfg,
                                  mask, active_cnt, fwd_delta, turn_delta, &tout)) {
            Alg_Track_Reset();
            set_state(AUTO_STATE_FINISH_STOP);
        }
        break;
    default:
        tout = (Track_Output_t){ .last_valid_mask = mask, .state = TRACK_STATE_FOLLOW };
        break;
    }

    *out = (App_AutoTrack_Output_t){
        .fsm_state = s.state, .track_state = tout.state, .raw_mask = mask, .filtered_mask = eff_mask,
        .active_cnt = active_cnt, .corner_flag = tout.corner_flag, .err = tout.err,
        .exit_armed = s.exit_armed, .fork_seen = s.fork_seen, .post_circle_turns = s.turns,
        .in_blank = s.dashed.in_blank, .gap_cnt = s.dashed.gap_cnt, .t_bar_seen = s.dashed.t_bar_seen,
        .finished = (s.state == AUTO_STATE_FINISH_STOP),
        .total_odom_mm = p2mm(s.total_p, cfg), .state_odom_mm = p2mm(s.state_p, cfg),
        .circle_odom_mm = p2mm(s.circ_p, cfg), .circle_yaw_pulses = absf(s.circ_yaw),
        .vx = tout.vx, .vy = vy_cmd, .vw = tout.vw
    };
}
