#include "app_auto_track.h"
#include "drv_grayscale.h"
#include "drv_motor.h"

typedef struct {
    AutoTrack_State_e state;
    AutoTrack_Side_e active_side;
    AutoTrack_Route_e active_route;
    float total_fwd_pulses;
    float state_fwd_pulses;
    float circle_fwd_pulses;
    float circle_yaw_pulses;
    float since_turn_fwd_pulses;        /* 距上次完成 90 度弯的前进脉冲，防重复计数 */
    uint8_t fork_confirm_cnt;
    uint8_t branch_confirm_cnt;
    uint8_t exit_armed;
    uint8_t fork_seen;
    uint8_t post_circle_turns;
    uint8_t prev_turn_busy;             /* 上一拍转弯忙标志，用于下降沿计数 */
    uint8_t lost_in_tunnel_cnt;
    uint8_t circle_guard_active;        /* 入圆前段过 2cm 后开启保内圈过滤 */
    Track_Dashed_State_t dashed_state;
} App_AutoTrack_Ctx_t;

static App_AutoTrack_Ctx_t s_ctx;

static float auto_abs_f(float v)
{
    return (v >= 0.0f) ? v : -v;
}

static float auto_mm_to_pulses(float mm, const App_AutoTrack_Config_t *cfg)
{
    float ppm = (cfg != 0 && cfg->pulses_per_mm > 0.0f) ? cfg->pulses_per_mm : TRACK_DEFAULT_PULSES_PER_MM;
    return mm * ppm;
}

static float auto_pulses_to_mm(float pulses, const App_AutoTrack_Config_t *cfg)
{
    float ppm = (cfg != 0 && cfg->pulses_per_mm > 0.0f) ? cfg->pulses_per_mm : TRACK_DEFAULT_PULSES_PER_MM;
    return pulses / ppm;
}

static void auto_enter_state(AutoTrack_State_e next_state)
{
    s_ctx.state = next_state;
    s_ctx.state_fwd_pulses = 0.0f;
    s_ctx.fork_confirm_cnt = 0U;
    s_ctx.branch_confirm_cnt = 0U;
    s_ctx.lost_in_tunnel_cnt = 0U;
}

/* 三岔横杠特征: 至少 4 路压线或 L2+M+R2 同时压线 */
static uint8_t auto_is_fork_crossbar(uint8_t mask, uint8_t active_cnt)
{
    if (active_cnt >= 4U)
    {
        return 1U;
    }
    if ((mask & (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R2)) ==
        (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R2))
    {
        return 1U;
    }
    return 0U;
}

/* 仅在两侧同时见黑或存在白间隔时视为切点分叉，避免小圆正常弯曲误判 */
static uint8_t auto_is_circle_junction(uint8_t mask, uint8_t inner_is_left)
{
    uint8_t has_gap = 0U;
    uint8_t seen_on = 0U;
    uint8_t seen_off_after_on = 0U;
    uint8_t inner_bits = (inner_is_left != 0U)
                             ? (uint8_t)(GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1)
                             : (uint8_t)(GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1);
    uint8_t outer_bits = (inner_is_left != 0U)
                             ? (uint8_t)(GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1)
                             : (uint8_t)(GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1);

    if ((mask & inner_bits) != 0U && (mask & outer_bits) != 0U)
    {
        return 1U;
    }

    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++)
    {
        uint8_t bit = (uint8_t)(1U << (((uint8_t)GRAYSCALE_CH_NUM - 1U) - i));
        if ((mask & bit) != 0U)
        {
            if (seen_off_after_on != 0U)
            {
                has_gap = 1U;
                break;
            }
            seen_on = 1U;
        }
        else if (seen_on != 0U)
        {
            seen_off_after_on = 1U;
        }
    }

    return has_gap;
}

/* 圆环岔口灰度过滤: keep_inner=1 压内侧留环，0 压切线出圆 */
static uint8_t auto_filter_circle_mask(uint8_t mask,
                                       uint8_t active_cnt,
                                       uint8_t keep_inner,
                                       uint8_t inner_is_left)
{
    uint8_t inner_bits = (inner_is_left != 0U)
                             ? (uint8_t)(GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1)
                             : (uint8_t)(GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1);
    uint8_t outer_bits = (inner_is_left != 0U)
                             ? (uint8_t)(GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1)
                             : (uint8_t)(GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1);
    uint8_t tangent_bits = (uint8_t)(GRAYSCALE_BIT_M | outer_bits);

    (void)active_cnt;

    if (keep_inner != 0U)
    {
        /* 仅双侧明显分叉且 M 未压线时才屏蔽外侧，避免小圆误切为纯内侧死转 */
        if (auto_is_circle_junction(mask, inner_is_left) != 0U && (mask & inner_bits) != 0U)
        {
            uint8_t keep_no_outer = (uint8_t)(mask & (uint8_t)(~outer_bits));
            uint8_t keep_inner_only = (uint8_t)(mask & inner_bits);
            if ((mask & GRAYSCALE_BIT_M) == 0U && keep_inner_only != 0U)
            {
                return keep_inner_only;
            }
            if (keep_no_outer != 0U)
            {
                return keep_no_outer;
            }
        }
        return mask;
    }

    /* 出圆导向：绕满1圈后若M/外侧仍在线且内侧圆弧同时亮起，抑制内侧弧线让车顺切线直行出圆 */
    if ((mask & inner_bits) != 0U && (mask & tangent_bits) != 0U)
    {
        uint8_t filtered = (uint8_t)(mask & tangent_bits);
        if (filtered != 0U)
        {
            return filtered;
        }
    }
    return mask;
}

static void auto_apply_circle_motion_cfg(const App_AutoTrack_Config_t *cfg, Track_Config_t *step_cfg)
{
    float circle_vx = WHEEL_RPM_TO_CNT(cfg->circle_speed_rpm);
    if (circle_vx > 0.0f && circle_vx < step_cfg->max_speed)
    {
        step_cfg->base_vx = circle_vx;
        step_cfg->min_vx = circle_vx * 0.45f;
    }
    step_cfg->sharp_turn_en = 0U;
    step_cfg->loss_recover_en = 0U;
}

static float auto_calc_circle_vy(float vw, const App_AutoTrack_Config_t *cfg)
{
    float vy = vw * cfg->circle_vy_gain;
    float vy_cap = cfg->track_cfg.max_speed * 0.5f;
    if (vy > vy_cap)
    {
        vy = vy_cap;
    }
    else if (vy < -vy_cap)
    {
        vy = -vy_cap;
    }
    return vy;
}

void App_AutoTrack_Get_Default_Config(App_AutoTrack_Config_t *cfg)
{
    if (cfg == 0)
    {
        return;
    }

    cfg->side = APP_AUTO_TRACK_DEFAULT_SIDE;
    cfg->route = APP_AUTO_TRACK_DEFAULT_ROUTE;
    cfg->pulses_per_mm = TRACK_DEFAULT_PULSES_PER_MM;

    cfg->start_to_fork_min_mm = 40.0f;      /* 避开启动区刚起步阶段，过4cm再检三岔横杠 */
    cfg->fork_confirm_ticks = 2U;           /* 连续20ms确认横杠 */
    cfg->fork_cross_skip_mm = 60.0f;        /* 2号路直跨过23mm横杠的屏蔽距离 */

    /* 从三岔路口至汇合斜线前的最小保底里程 */
    cfg->route_to_approach_min_mm[0] = 1520.0f;
    cfg->route_to_approach_min_mm[1] = 1780.0f;
    cfg->route_to_approach_min_mm[2] = 1480.0f;

    cfg->circle_speed_rpm = 55.0f;
    cfg->circle_vy_gain = 0.55f;            /* vy>0 向右，加外甩抵消探头前伸 */
    cfg->circle_approach_max_mm = 220.0f;
    cfg->circle_circumference_mm = 503.0f;  /* R=8cm 周长约 503mm */
    cfg->circle_inner_guard_mm = 20.0f;
    cfg->circle_exit_min_ratio = 0.96f;
    cfg->circle_exit_max_ratio = 1.24f;
    cfg->circle_exit_min_yaw_pulses = 1150.0f;
    cfg->circle_exit_commit_mm = 70.0f;

    cfg->tunnel_corner_min_gap_mm = 450.0f;
    cfg->to_tunnel_fallback_max_mm = 2600.0f;
    cfg->dark_tunnel_blind_ticks = 6U;

    Alg_Track_Get_Default_Config(&cfg->track_cfg);
    Alg_Track_Dashed_Get_Default_Config(&cfg->dashed_cfg);
}

void App_AutoTrack_Init(const App_AutoTrack_Config_t *cfg)
{
    App_AutoTrack_Reset();
    if (cfg != 0 && (cfg->side == AUTO_TRACK_SIDE_RED || cfg->side == AUTO_TRACK_SIDE_BLUE))
    {
        s_ctx.active_side = cfg->side;
    }
    else
    {
        s_ctx.active_side = APP_AUTO_TRACK_DEFAULT_SIDE;
    }

    if (cfg != 0 && cfg->route >= AUTO_TRACK_ROUTE_1 && cfg->route <= AUTO_TRACK_ROUTE_3)
    {
        s_ctx.active_route = cfg->route;
    }
    else
    {
        s_ctx.active_route = APP_AUTO_TRACK_DEFAULT_ROUTE;
    }
}

void App_AutoTrack_Reset(void)
{
    s_ctx.state = APP_AUTO_TRACK_START_STATE;
    s_ctx.total_fwd_pulses = 0.0f;
    s_ctx.state_fwd_pulses = 0.0f;
    s_ctx.circle_fwd_pulses = 0.0f;
    s_ctx.circle_yaw_pulses = 0.0f;
    s_ctx.since_turn_fwd_pulses = 0.0f;
    s_ctx.fork_confirm_cnt = 0U;
    s_ctx.branch_confirm_cnt = 0U;
    s_ctx.exit_armed = 0U;
    s_ctx.fork_seen = 0U;
    s_ctx.post_circle_turns = 0U;
    s_ctx.prev_turn_busy = 0U;
    s_ctx.lost_in_tunnel_cnt = 0U;
    s_ctx.circle_guard_active = 0U;
    Alg_Track_Reset();
    Alg_Track_Dashed_Init(&s_ctx.dashed_state);
}

void App_AutoTrack_Set_Side(AutoTrack_Side_e side)
{
    if (side == AUTO_TRACK_SIDE_RED || side == AUTO_TRACK_SIDE_BLUE)
    {
        s_ctx.active_side = side;
    }
}

void App_AutoTrack_Set_Route(AutoTrack_Route_e route)
{
    if (route >= AUTO_TRACK_ROUTE_1 && route <= AUTO_TRACK_ROUTE_3)
    {
        s_ctx.active_route = route;
    }
}

AutoTrack_State_e App_AutoTrack_Get_State(void)
{
    return s_ctx.state;
}

uint8_t App_AutoTrack_Is_Finished(void)
{
    return (s_ctx.state == AUTO_STATE_FINISH_STOP) ? 1U : 0U;
}

void App_AutoTrack_Step_10ms(uint8_t mask,
                             uint8_t active_cnt,
                             float avg_forward_delta,
                             float avg_turn_delta,
                             const App_AutoTrack_Config_t *cfg,
                             App_AutoTrack_Output_t *out)
{
    if (cfg == 0 || out == 0)
    {
        return;
    }

    uint8_t inner_is_left = (s_ctx.active_side == AUTO_TRACK_SIDE_RED) ? 1U : 0U;
    int8_t ccw_dir_sign = (s_ctx.active_side == AUTO_TRACK_SIDE_RED) ? 1 : -1;
    uint8_t eff_mask = mask;
    Track_Config_t step_cfg = cfg->track_cfg;
    Track_Output_t track_out;
    float vy_cmd = 0.0f;
    uint8_t route_idx;

    if (s_ctx.active_route >= AUTO_TRACK_ROUTE_1 && s_ctx.active_route <= AUTO_TRACK_ROUTE_3)
    {
        route_idx = (uint8_t)(s_ctx.active_route - 1U);
    }
    else
    {
        route_idx = 1U;
    }

    s_ctx.total_fwd_pulses += avg_forward_delta;
    s_ctx.state_fwd_pulses += avg_forward_delta;

    switch (s_ctx.state)
    {
        case AUTO_STATE_IDLE:
        {
            auto_enter_state(AUTO_STATE_LEAVE_START);
        }
        /* fall through */

        case AUTO_STATE_LEAVE_START:
        {
            step_cfg.sharp_turn_en = 0U;
            step_cfg.loss_recover_en = 1U;

            if (s_ctx.state_fwd_pulses >= auto_mm_to_pulses(cfg->start_to_fork_min_mm, cfg) &&
                auto_is_fork_crossbar(mask, active_cnt) != 0U)
            {
                if (s_ctx.fork_confirm_cnt < 255U)
                {
                    s_ctx.fork_confirm_cnt++;
                }
            }
            else
            {
                s_ctx.fork_confirm_cnt = 0U;
            }

            if (s_ctx.fork_confirm_cnt >= cfg->fork_confirm_ticks)
            {
                s_ctx.fork_seen = 1U;
                auto_enter_state(AUTO_STATE_FORK_DISPATCH);
                if (s_ctx.active_route == AUTO_TRACK_ROUTE_1)
                {
                    Alg_Track_Start_Turn(ccw_dir_sign,
                                         step_cfg.corner_advance_pulses,
                                         step_cfg.blind_turn_pulses);
                }
                else if (s_ctx.active_route == AUTO_TRACK_ROUTE_3)
                {
                    Alg_Track_Start_Turn((int8_t)(-ccw_dir_sign),
                                         step_cfg.corner_advance_pulses,
                                         step_cfg.blind_turn_pulses);
                }
            }

            Alg_Track_Step(eff_mask, avg_forward_delta, avg_turn_delta, &step_cfg, &track_out);
            break;
        }

        case AUTO_STATE_FORK_DISPATCH:
        {
            if (s_ctx.active_route == AUTO_TRACK_ROUTE_2)
            {
                /* 2号路：保持居中直行越过三岔横杠，屏蔽 L2/R2 避免横杠拉偏 */
                step_cfg.sharp_turn_en = 0U;
                step_cfg.loss_recover_en = 1U;
                if ((mask & (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1)) != 0U)
                {
                    eff_mask = (uint8_t)(mask & (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1));
                }
                Alg_Track_Step(eff_mask, avg_forward_delta, avg_turn_delta, &step_cfg, &track_out);

                if (s_ctx.state_fwd_pulses >= auto_mm_to_pulses(cfg->fork_cross_skip_mm, cfg))
                {
                    s_ctx.prev_turn_busy = 0U;
                    auto_enter_state(AUTO_STATE_ROUTE_BRANCH);
                }
            }
            else
            {
                /* 1号路/3号路：等待前冲对中+90°两段式自转并入支路 */
                Alg_Track_Step(eff_mask, avg_forward_delta, avg_turn_delta, &step_cfg, &track_out);
                if (Alg_Track_Is_Busy() == 0U)
                {
                    s_ctx.prev_turn_busy = 0U;
                    auto_enter_state(AUTO_STATE_ROUTE_BRANCH);
                }
            }
            break;
        }

        case AUTO_STATE_ROUTE_BRANCH:
        {
            uint8_t busy_now;

            step_cfg.sharp_turn_en = 1U;
            step_cfg.loss_recover_en = 1U;
            Alg_Track_Step(eff_mask, avg_forward_delta, avg_turn_delta, &step_cfg, &track_out);

            busy_now = Alg_Track_Is_Busy();

            if (busy_now == 0U &&
                s_ctx.state_fwd_pulses >= auto_mm_to_pulses(cfg->route_to_approach_min_mm[route_idx], cfg))
            {
                s_ctx.circle_fwd_pulses = 0.0f;
                s_ctx.circle_yaw_pulses = 0.0f;
                s_ctx.exit_armed = 0U;
                auto_enter_state(AUTO_STATE_CIRCLE_APPROACH);
            }
            break;
        }

        case AUTO_STATE_CIRCLE_APPROACH:
        {
            /* 汇合点后斜线段：关闭急转避免在 4:30 入圆口误触发自转，若 L2 擦到逆向 6:00 回弧则只取斜线正前 */
            uint8_t outer_tangent_bits = (inner_is_left != 0U)
                                             ? (uint8_t)(GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1 | GRAYSCALE_BIT_R2)
                                             : (uint8_t)(GRAYSCALE_BIT_M | GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_L2);
            uint8_t rear_cusp_bit = (inner_is_left != 0U) ? GRAYSCALE_BIT_L2 : GRAYSCALE_BIT_R2;

            auto_apply_circle_motion_cfg(cfg, &step_cfg);

            if ((mask & rear_cusp_bit) != 0U && (mask & outer_tangent_bits) != 0U)
            {
                eff_mask = (uint8_t)(mask & (uint8_t)(~rear_cusp_bit));
            }

            Alg_Track_Step(eff_mask, avg_forward_delta, avg_turn_delta, &step_cfg, &track_out);
            vy_cmd = auto_calc_circle_vy(track_out.vw, cfg);

            if (auto_is_circle_junction(mask, inner_is_left) != 0U)
            {
                if (s_ctx.branch_confirm_cnt < 255U)
                {
                    s_ctx.branch_confirm_cnt++;
                }
            }
            else
            {
                s_ctx.branch_confirm_cnt = 0U;
            }

            if (s_ctx.branch_confirm_cnt >= 2U)
            {
                s_ctx.circle_fwd_pulses = 0.0f;
                s_ctx.circle_yaw_pulses = 0.0f;
                s_ctx.exit_armed = 0U;
                s_ctx.circle_guard_active = 1U;
                auto_enter_state(AUTO_STATE_CIRCLE_LOOP);
            }
            else if (s_ctx.state_fwd_pulses >= auto_mm_to_pulses(cfg->circle_approach_max_mm, cfg))
            {
                s_ctx.circle_fwd_pulses = 0.0f;
                s_ctx.circle_yaw_pulses = 0.0f;
                s_ctx.exit_armed = 0U;
                s_ctx.circle_guard_active = 0U;
                auto_enter_state(AUTO_STATE_CIRCLE_LOOP);
            }
            break;
        }

        case AUTO_STATE_CIRCLE_LOOP:
        {
            float guard_pulses = auto_mm_to_pulses(cfg->circle_inner_guard_mm, cfg);
            float exit_min_pulses = auto_mm_to_pulses(cfg->circle_circumference_mm * cfg->circle_exit_min_ratio, cfg);
            float exit_max_pulses = auto_mm_to_pulses(cfg->circle_circumference_mm * cfg->circle_exit_max_ratio, cfg);

            s_ctx.circle_fwd_pulses += avg_forward_delta;
            s_ctx.circle_yaw_pulses += (float)ccw_dir_sign * avg_turn_delta;

            if (s_ctx.circle_fwd_pulses >= exit_min_pulses &&
                s_ctx.circle_yaw_pulses >= cfg->circle_exit_min_yaw_pulses)
            {
                s_ctx.exit_armed = 1U;
            }

            if (s_ctx.exit_armed == 0U)
            {
                /* 前半圈绕行：过4:30后激活保内圈滤波，经过第一个 3:00 切点时强锁圆弧不直冲出圆 */
                if (s_ctx.circle_guard_active == 0U || s_ctx.circle_fwd_pulses >= guard_pulses)
                {
                    eff_mask = auto_filter_circle_mask(mask, active_cnt, 1U, inner_is_left);
                }
            }
            else
            {
                /* 绕满1圈后出圆窗口：抑制内侧左弯圆弧，沿着 3:00 垂直切线出圆 */
                eff_mask = auto_filter_circle_mask(mask, active_cnt, 0U, inner_is_left);
                if (auto_is_circle_junction(mask, inner_is_left) != 0U)
                {
                    if (s_ctx.branch_confirm_cnt < 255U)
                    {
                        s_ctx.branch_confirm_cnt++;
                    }
                }
                else
                {
                    s_ctx.branch_confirm_cnt = 0U;
                }

                if (s_ctx.branch_confirm_cnt >= 2U)
                {
                    auto_enter_state(AUTO_STATE_CIRCLE_EXIT);
                }
                else if (s_ctx.circle_fwd_pulses >= exit_max_pulses)
                {
                    /* 超距兜底时直接进出圆后主线并启用急转，保证不耽误 3:00 后右上90°拐角 */
                    s_ctx.post_circle_turns = 0U;
                    s_ctx.prev_turn_busy = 0U;
                    s_ctx.since_turn_fwd_pulses = auto_mm_to_pulses(cfg->tunnel_corner_min_gap_mm, cfg);
                    auto_enter_state(AUTO_STATE_TO_TUNNEL);
                }
            }

            auto_apply_circle_motion_cfg(cfg, &step_cfg);
            Alg_Track_Step(eff_mask, avg_forward_delta, avg_turn_delta, &step_cfg, &track_out);

            /* 若 8cm 急弧短时脱线：保持带前冲与记忆方向的弧线搜回，不触发 vx=0 原地死转 */
            if (active_cnt == 0U)
            {
                int8_t rec_dir = (track_out.last_valid_err >= 0) ? 1 : -1;
                track_out.vx = step_cfg.min_vx;
                track_out.vw = (float)rec_dir * (step_cfg.recover_vw * 0.8f);
            }
            vy_cmd = auto_calc_circle_vy(track_out.vw, cfg);
            break;
        }

        case AUTO_STATE_CIRCLE_EXIT:
        {
            /* 刚离开 3:00 切点后继续优先切线，彻底脱离圆弧后再进入过转运区/隧道状态 */
            eff_mask = auto_filter_circle_mask(mask, active_cnt, 0U, inner_is_left);
            step_cfg.sharp_turn_en = 0U;
            step_cfg.loss_recover_en = 1U;
            Alg_Track_Step(eff_mask, avg_forward_delta, avg_turn_delta, &step_cfg, &track_out);
            vy_cmd = 0.0f;

            if (s_ctx.state_fwd_pulses >= auto_mm_to_pulses(cfg->circle_exit_commit_mm, cfg))
            {
                s_ctx.post_circle_turns = 0U;
                s_ctx.prev_turn_busy = 0U;
                s_ctx.since_turn_fwd_pulses = auto_mm_to_pulses(cfg->tunnel_corner_min_gap_mm, cfg);
                auto_enter_state(AUTO_STATE_TO_TUNNEL);
            }
            break;
        }

        case AUTO_STATE_TO_TUNNEL:
        {
            uint8_t busy_now;

            s_ctx.since_turn_fwd_pulses += avg_forward_delta;
            step_cfg.sharp_turn_en = 1U;
            step_cfg.loss_recover_en = 1U;

            if (active_cnt == 0U)
            {
                if (s_ctx.lost_in_tunnel_cnt < 255U)
                {
                    s_ctx.lost_in_tunnel_cnt++;
                }
            }
            else
            {
                s_ctx.lost_in_tunnel_cnt = 0U;
            }

            /* 若隧道内部极端暗光丢失黑线且无拐角触发，保持平直盲走穿过隧道 */
            Alg_Track_Step(eff_mask, avg_forward_delta, avg_turn_delta, &step_cfg, &track_out);
            if (active_cnt == 0U &&
                track_out.corner_flag == 0 &&
                s_ctx.post_circle_turns == 1U &&
                s_ctx.lost_in_tunnel_cnt >= cfg->dark_tunnel_blind_ticks)
            {
                track_out.vx = cfg->dashed_cfg.blind_vx;
                track_out.vw = 0.0f;
            }

            busy_now = Alg_Track_Is_Busy();
            if (s_ctx.prev_turn_busy != 0U && busy_now == 0U)
            {
                if (s_ctx.since_turn_fwd_pulses >= auto_mm_to_pulses(cfg->tunnel_corner_min_gap_mm, cfg))
                {
                    if (s_ctx.post_circle_turns < 255U)
                    {
                        s_ctx.post_circle_turns++;
                    }
                    s_ctx.since_turn_fwd_pulses = 0.0f;
                }
            }
            s_ctx.prev_turn_busy = busy_now;

            if ((s_ctx.post_circle_turns >= 2U && busy_now == 0U) ||
                s_ctx.state_fwd_pulses >= auto_mm_to_pulses(cfg->to_tunnel_fallback_max_mm, cfg))
            {
                Alg_Track_Dashed_Init(&s_ctx.dashed_state);
                auto_enter_state(AUTO_STATE_DASHED_LINE);
            }
            break;
        }

        case AUTO_STATE_DASHED_LINE:
        {
            uint8_t done = Alg_Track_Dashed_Step(&s_ctx.dashed_state,
                                                 &cfg->dashed_cfg,
                                                 &cfg->track_cfg,
                                                 mask,
                                                 active_cnt,
                                                 avg_forward_delta,
                                                 avg_turn_delta,
                                                 &track_out);
            if (done != 0U)
            {
                Alg_Track_Reset();
                track_out.vx = 0.0f;
                track_out.vw = 0.0f;
                auto_enter_state(AUTO_STATE_FINISH_STOP);
            }
            break;
        }

        case AUTO_STATE_FINISH_STOP:
        default:
        {
            track_out.vx = 0.0f;
            track_out.vw = 0.0f;
            track_out.err = 0;
            track_out.d_err = 0;
            track_out.last_valid_err = 0;
            track_out.last_valid_mask = mask;
            track_out.corner_flag = 0;
            track_out.state = TRACK_STATE_FOLLOW;
            break;
        }
    }

    out->fsm_state = s_ctx.state;
    out->track_state = track_out.state;
    out->raw_mask = mask;
    out->filtered_mask = eff_mask;
    out->active_cnt = active_cnt;
    out->corner_flag = track_out.corner_flag;
    out->err = track_out.err;
    out->exit_armed = s_ctx.exit_armed;
    out->fork_seen = s_ctx.fork_seen;
    out->post_circle_turns = s_ctx.post_circle_turns;
    out->in_blank = s_ctx.dashed_state.in_blank;
    out->gap_cnt = s_ctx.dashed_state.gap_cnt;
    out->t_bar_seen = s_ctx.dashed_state.t_bar_seen;
    out->finished = (s_ctx.state == AUTO_STATE_FINISH_STOP) ? 1U : 0U;
    out->total_odom_mm = auto_pulses_to_mm(s_ctx.total_fwd_pulses, cfg);
    out->state_odom_mm = auto_pulses_to_mm(s_ctx.state_fwd_pulses, cfg);
    out->circle_odom_mm = auto_pulses_to_mm(s_ctx.circle_fwd_pulses, cfg);
    out->circle_yaw_pulses = auto_abs_f(s_ctx.circle_yaw_pulses);
    out->vx = track_out.vx;
    out->vy = vy_cmd;
    out->vw = track_out.vw;
}
