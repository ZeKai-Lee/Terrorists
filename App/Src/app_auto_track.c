#include "app_auto_track.h"
#include "app_vision_hook.h"
#include "drv_grayscale.h"
#include "drv_motor.h"
#include <stdlib.h>
#include <string.h>

/* 毫米转编码器脉冲数 */
#define MM_TO_PULSES(mm)    ((mm) * TRACK_DEFAULT_PULSES_PER_MM)

/* 三条支路切换至入圆前的最小行驶里程（mm），下标 0..2 对应 1..3 号路 */
static const float route_branch_min_mm[3] = {
    ROUTE1_BRANCH_MIN_MM,
    ROUTE2_BRANCH_MIN_MM,
    ROUTE3_BRANCH_MIN_MM
};

/* 红蓝方独立绕圆参数，下标 0=红方，1=蓝方 */
typedef struct {
    float exit_min_mm;
    float base_rpm;
    float min_rpm;
    int32_t kp_milli;
    float feedforward_rpm;
    float max_turn_rpm;
} Circle_LoopParams_t;

static const Circle_LoopParams_t circle_loop_params[2] = {
    [AUTO_FIELD_RED] = {
        RED_CIRCLE_EXIT_MIN_MM,
        RED_CIRCLE_LOOP_BASE_RPM,
        RED_CIRCLE_LOOP_MIN_RPM,
        RED_CIRCLE_LOOP_KP_MILLI,
        RED_CIRCLE_LOOP_FF_RPM,
        RED_CIRCLE_LOOP_MAX_VW_RPM
    },
    [AUTO_FIELD_BLUE] = {
        BLUE_CIRCLE_EXIT_MIN_MM,
        BLUE_CIRCLE_LOOP_BASE_RPM,
        BLUE_CIRCLE_LOOP_MIN_RPM,
        BLUE_CIRCLE_LOOP_KP_MILLI,
        BLUE_CIRCLE_LOOP_FF_RPM,
        BLUE_CIRCLE_LOOP_MAX_VW_RPM
    }
};

static Field_Color_e current_field_color = (Field_Color_e)DEFAULT_FIELD_COLOR;
static Track_Route_e current_route_id = (Track_Route_e)DEFAULT_ROUTE_ID;
static Track_Config_t default_track_config;

/* 自动循迹状态机运行数据 */
static struct {
    Track_Stage_e stage;
    float stage_distance_pulses;        /* 当前阶段累计前进脉冲 */
    float circle_distance_pulses;       /* 圆环阶段累计前进脉冲 */
    float circle_yaw_pulses;            /* 圆环阶段累计转向脉冲 */
    float distance_since_turn_pulses;   /* 隧道段：上次转弯后的累计前进脉冲 */
    float curve_feedforward;            /* 3 号路 S 弯转向积分前馈 */
    float dashed_gap_pulses;            /* 虚线段：当前空白区的累计盲走脉冲 */
    float finish_yaw_pulses;            /* 终点放块：原地旋转累计转向脉冲 */
    int32_t reference_error;            /* 3 号路多线滤波参考偏差 */
    uint8_t confirm_ticks;              /* 通用事件消抖计数（三岔/分岔/终点） */
    uint8_t circle_exit_armed;          /* 1=已绕圆接近一圈，允许识别出圆切线 */
    uint8_t fork_reached;               /* 1=已过三岔横杠（通知机械臂收臂） */
    uint8_t tunnel_turns_completed;     /* 隧道段已完成的 90 度弯次数 */
    uint8_t tunnel_was_turning;         /* 上一拍是否正在执行急转 */
    uint8_t tunnel_light_passed;        /* 1=已通过隧道口红绿灯检测点 */
    uint8_t dashed_in_blank;            /* 1=当前处于虚线空白区 */
    uint8_t dashed_gap_count;           /* 已越过的有效虚线空白段数量 */
    uint8_t dashed_edge_ticks;          /* 虚线进/出空白区消抖计数 */
    uint8_t finish_claw_open;           /* 1=已触发终点张开夹爪放块 */
    uint8_t finish_place_step;          /* 终点放块步骤（0=倒车1，1=转180度，2=倒车进区，3=松爪等待，4=前进脱离） */
    uint16_t finish_pause_ticks;        /* 终点放块步骤间停稳倒计时（10ms/拍） */
} track_state;

/* ============================ 核心辅助函数 ============================ */

/** @brief 把浮点数限制在 [min_value, max_value] 之间 */
static float clamp_float(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

/** @brief 条件连续满足 required_ticks 拍才返回 1，否则清零 */
static uint8_t confirm_for_ticks(uint8_t condition_met, uint8_t *counter, uint8_t required_ticks)
{
    if (condition_met == 0U) {
        *counter = 0U;
        return 0U;
    }
    if (*counter < required_ticks) {
        (*counter)++;
    }
    return (uint8_t)(*counter >= required_ticks);
}

/** @brief 切换赛道阶段并清空当前阶段状态 */
static void enter_stage(Track_Stage_e next_stage)
{
    track_state.stage = next_stage;
    track_state.stage_distance_pulses = 0.0f;
    track_state.confirm_ticks = 0U;
    track_state.curve_feedforward = 0.0f;
    track_state.reference_error = 0;
    track_state.finish_yaw_pulses = 0.0f;
    track_state.finish_place_step = 0U;
    track_state.finish_pause_ticks = 0U;

    if (next_stage == TRACK_STAGE_FINISH_PLACE) {
        track_state.finish_pause_ticks = FINISH_ARRIVE_HOLD_TICKS;
    }
    if (next_stage == TRACK_STAGE_FINISH_STOP) {
        track_state.finish_claw_open = 1U;
    }
    if (next_stage == TRACK_STAGE_TUNNEL) {
        Alg_Track_Reset();
        track_state.tunnel_turns_completed = 0U;
        track_state.tunnel_was_turning = 0U;
        track_state.tunnel_light_passed = 0U;
        track_state.distance_since_turn_pulses = MM_TO_PULSES(TUNNEL_TURN_GAP_MM);
    }
}

/** @brief 给圆环相关阶段设置速度和 PD 参数 */
static void set_stage_pid(Track_Config_t *stage_config, float base_rpm, float min_rpm, int32_t kp, int32_t kd)
{
    stage_config->base_vx = WHEEL_RPM_TO_CNT(base_rpm);
    stage_config->min_vx = WHEEL_RPM_TO_CNT(min_rpm);
    stage_config->kp_milli = kp;
    stage_config->kd_milli = kd;
    stage_config->sharp_turn_en = 0U;
    stage_config->loss_recover_en = 0U;
}

/** @brief S 弯多线滤波，只留离上次位置最近的一段黑线 */
static uint8_t select_closest_line_segment(uint8_t sensor_mask, int32_t reference_error)
{
    static const int32_t probe_position[GRAYSCALE_CH_NUM] = {-430, -150, 0, 150, 430};
    uint8_t best_mask = sensor_mask;
    uint8_t has_best = 0U;
    uint8_t index = 0U;
    int32_t best_distance = 0;

    while (index < GRAYSCALE_CH_NUM) {
        uint8_t segment_mask = 0U;
        uint8_t segment_count = 0U;
        int32_t position_sum = 0;

        /* 找一段连续压到黑线的探头 */
        while (index < GRAYSCALE_CH_NUM) {
            uint8_t bit_mask = (uint8_t)(1U << (4U - index));
            if ((sensor_mask & bit_mask) == 0U) {
                break;
            }
            segment_mask |= bit_mask;
            position_sum += probe_position[index];
            segment_count++;
            index++;
        }

        if (segment_count == 0U) {
            index++;
            continue;
        }

        int32_t segment_error = -(position_sum / (int32_t)segment_count);
        int32_t distance_to_ref = abs(segment_error - reference_error);

        /* 只留离上次偏差最近的那一段 */
        if (has_best == 0U || distance_to_ref < best_distance) {
            best_mask = segment_mask;
            best_distance = distance_to_ref;
            has_best = 1U;
        }
    }
    return best_mask;
}

/** @brief 圆环分岔滤波：绕圈滤掉外线，出圆滤掉内弧 */
static uint8_t filter_circle_mask(uint8_t sensor_mask, uint8_t keep_inner_arc, uint8_t inner_mask, uint8_t outer_mask)
{
    uint8_t has_inner = (uint8_t)((sensor_mask & inner_mask) != 0U);
    uint8_t has_outer = (uint8_t)((sensor_mask & outer_mask) != 0U);

    if (has_inner == 0U) {
        return sensor_mask;
    }

    /* 绕圈保内弧，出圆保外切线 */
    if (keep_inner_arc != 0U) {
        if (has_outer == 0U) {
            return sensor_mask;
        }
        if ((sensor_mask & GRAYSCALE_BIT_M) == 0U) {
            return (uint8_t)(sensor_mask & inner_mask);
        }
        return (uint8_t)(sensor_mask & (uint8_t)(~outer_mask));
    }

    uint8_t outer_tangent = (uint8_t)(sensor_mask & (GRAYSCALE_BIT_M | outer_mask));
    if (outer_tangent != 0U && has_outer != 0U) {
        return outer_tangent;
    }
    return sensor_mask;
}

/** @brief 终点放块动作：停 1s -> 倒车 -> 转 180 度 -> 倒进区 -> 松爪 -> 退出 */
static void run_finish_place_sequence(float turn_pulse_delta,
                                      int8_t spin_sign,
                                      Track_Output_t *step_output)
{
    /* 各动作间统一停稳倒计时，停稳结束时清零里程与转向，避免滑行干扰下一步 */
    if (track_state.finish_pause_ticks > 0U) {
        track_state.finish_pause_ticks--;
        if (track_state.finish_pause_ticks == 0U) {
            track_state.stage_distance_pulses = 0.0f;
            track_state.finish_yaw_pulses = 0.0f;
            Alg_Track_Reset();
        }
        return;
    }

    switch (track_state.finish_place_step) {
    case 0U: /* 第 1 步：慢速倒车离开终点横杠，留出转弯空间 */
        step_output->vx = -WHEEL_RPM_TO_CNT(FINISH_BACK1_RPM);
        if ((-track_state.stage_distance_pulses) >= MM_TO_PULSES(FINISH_BACK1_MM)) {
            track_state.finish_place_step = 1U;
            track_state.finish_pause_ticks = FINISH_STEP_PAUSE_TICKS;
        }
        break;

    case 1U: /* 第 2 步：原地旋转 180 度（红方顺时针，蓝方逆时针） */
        track_state.finish_yaw_pulses += (float)spin_sign * turn_pulse_delta;
        step_output->vw = (float)spin_sign * WHEEL_RPM_TO_CNT(FINISH_SPIN_RPM);
        if (track_state.finish_yaw_pulses >= FINISH_SPIN_YAW_PULSES) {
            track_state.finish_place_step = 2U;
            track_state.finish_pause_ticks = FINISH_STEP_PAUSE_TICKS;
        }
        break;

    case 2U: /* 第 3 步：直线慢速倒车进入搭建区，完成后停稳准备松爪 */
        step_output->vx = -WHEEL_RPM_TO_CNT(FINISH_BACK2_RPM);
        if ((-track_state.stage_distance_pulses) >= MM_TO_PULSES(FINISH_BACK2_MM)) {
            track_state.finish_place_step = 3U;
            track_state.finish_pause_ticks = FINISH_STEP_PAUSE_TICKS;
        }
        break;

    case 3U: /* 第 4 步：原地松开夹爪，并等待舵机完全张开 */
        track_state.finish_claw_open = 1U;
        track_state.finish_place_step = 4U;
        track_state.finish_pause_ticks = FINISH_CLAW_OPEN_WAIT_TICKS;
        break;

    default: /* 第 5 步：松爪后直线前进脱离放块区，到达距离后彻底停车 */
        step_output->vx = WHEEL_RPM_TO_CNT(FINISH_LEAVE_FWD_RPM);
        if (track_state.stage_distance_pulses >= MM_TO_PULSES(FINISH_LEAVE_FWD_MM)) {
            step_output->vx = 0.0f;
            enter_stage(TRACK_STAGE_FINISH_STOP);
        }
        break;
    }
}

/* ============================ 对外公开接口 ============================ */

/** @brief 初始化自动循迹和场边、路线参数 */
void App_AutoTrack_Init(Field_Color_e field_color, Track_Route_e route_id)
{
    Alg_Track_Get_Default_Config(&default_track_config);
    App_AutoTrack_Reset();
    App_AutoTrack_SetFieldColor(field_color);
    App_AutoTrack_SetRoute(route_id);
}

/** @brief 重置自动循迹状态和里程 */
void App_AutoTrack_Reset(void)
{
    memset(&track_state, 0, sizeof(track_state));
    track_state.stage = TRACK_STAGE_LEAVE_START;
    Alg_Track_Reset();
}

/** @brief 设置红蓝场边颜色 */
void App_AutoTrack_SetFieldColor(Field_Color_e field_color)
{
    if (field_color <= AUTO_FIELD_BLUE) {
        current_field_color = field_color;
    }
}

/** @brief 设置走的支路编号（1/2/3） */
void App_AutoTrack_SetRoute(Track_Route_e route_id)
{
    if (route_id >= AUTO_ROUTE_1 && route_id <= AUTO_ROUTE_3) {
        current_route_id = route_id;
    }
}

/* ============================ 全流程主状态机 ============================ */

/** @brief 自动循迹 10ms 状态机，输出速度指令和联动标志 */
void App_AutoTrack_Step_10ms(uint8_t sensor_mask,
                             uint8_t active_sensor_count,
                             float forward_pulse_delta,
                             float turn_pulse_delta,
                             AutoTrack_Command_t *command_out)
{
    /* 默认按蓝方配置，红方在下方左右镜像 */
    uint8_t inner_mask = GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1;
    uint8_t outer_mask = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1;
    uint8_t approach_cusp_bit = GRAYSCALE_BIT_R2;
    int8_t inner_turn_sign = -1;

    uint8_t effective_mask = sensor_mask;
    Track_Config_t stage_config = default_track_config;
    Track_Output_t step_output;
    float lateral_speed = 0.0f;

    memset(&step_output, 0, sizeof(step_output));
    step_output.state = TRACK_STATE_FOLLOW;

    if (current_field_color == AUTO_FIELD_RED) {
        inner_mask = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1;
        outer_mask = GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1;
        approach_cusp_bit = GRAYSCALE_BIT_L2;
        inner_turn_sign = 1;
    }

    track_state.stage_distance_pulses += forward_pulse_delta;

    switch (track_state.stage) {

    /* 阶段 1：出起跑区，沿直道前进直到识别到三岔横杠 */
    case TRACK_STAGE_LEAVE_START: {
        uint8_t three_way_mask = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R2;
        uint8_t is_fork_bar = 0U;
        uint8_t fork_ready = 0U;

        if (active_sensor_count >= 4U || (sensor_mask & three_way_mask) == three_way_mask) {
            is_fork_bar = 1U;
        }
        if (is_fork_bar != 0U && track_state.stage_distance_pulses >= MM_TO_PULSES(FORK_DETECT_MIN_MM)) {
            fork_ready = 1U;
        }

        stage_config.sharp_turn_en = 0U;
        if (confirm_for_ticks(fork_ready, &track_state.confirm_ticks, TRACK_EVENT_CONFIRM_TICKS) != 0U) {
            track_state.fork_reached = 1U;
            enter_stage(TRACK_STAGE_FORK_TURN);
            if (current_route_id == AUTO_ROUTE_1) {
                Alg_Track_Start_Turn(inner_turn_sign, stage_config.corner_advance_pulses, stage_config.blind_turn_pulses);
            }
            if (current_route_id == AUTO_ROUTE_3) {
                Alg_Track_Start_Turn((int8_t)(-inner_turn_sign), stage_config.corner_advance_pulses, stage_config.blind_turn_pulses);
            }
        }
        Alg_Track_Step(effective_mask, forward_pulse_delta, turn_pulse_delta, &stage_config, &step_output);
        break;
    }

    /* 阶段 2：三岔路口分道（1/3 号路盲转切道，2 号路直行跨过横杠） */
    case TRACK_STAGE_FORK_TURN: {
        if (current_route_id == AUTO_ROUTE_2) {
            uint8_t center_mask = (uint8_t)(sensor_mask & (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1));
            stage_config.sharp_turn_en = 0U;
            if (center_mask != 0U) {
                effective_mask = center_mask;
            }
        }

        Alg_Track_Step(effective_mask, forward_pulse_delta, turn_pulse_delta, &stage_config, &step_output);

        if (current_route_id == AUTO_ROUTE_2) {
            if (track_state.stage_distance_pulses >= MM_TO_PULSES(FORK_ROUTE2_STRAIGHT_MM)) {
                enter_stage(TRACK_STAGE_ROUTE_BRANCH);
            }
            break;
        }
        if (Alg_Track_Is_Busy() == 0U) {
            enter_stage(TRACK_STAGE_ROUTE_BRANCH);
        }
        break;
    }

    /* 阶段 3：沿 1/2/3 号支路行驶至汇合点，随后切入入圆斜坡 */
    case TRACK_STAGE_ROUTE_BRANCH: {
        float min_branch_pulses = MM_TO_PULSES(route_branch_min_mm[current_route_id - 1U]);

        if (current_route_id == AUTO_ROUTE_3) {
            effective_mask = select_closest_line_segment(sensor_mask, track_state.reference_error);
            stage_config.base_vx = WHEEL_RPM_TO_CNT(ROUTE3_BASE_RPM);
            stage_config.min_vx = WHEEL_RPM_TO_CNT(ROUTE3_MIN_RPM);
            stage_config.recover_vw = WHEEL_RPM_TO_CNT(ROUTE3_RECOVER_RPM);
            stage_config.kp_milli = ROUTE3_KP_MILLI;
            stage_config.kd_milli = ROUTE3_KD_MILLI;
            stage_config.sharp_turn_en = 0U;
        }

        Alg_Track_Step(effective_mask, forward_pulse_delta, turn_pulse_delta, &stage_config, &step_output);

        /* 3 号路 S 弯：叠加弯道积分前馈，防止连续大弯甩出 */
        if (current_route_id == AUTO_ROUTE_3) {
            if (effective_mask != 0U) {
                track_state.reference_error = step_output.err;
            }
            if (step_output.state != TRACK_STATE_FOLLOW) {
                track_state.curve_feedforward = 0.0f;
            } else if (step_output.err == 0) {
                track_state.curve_feedforward *= ROUTE3_CURVE_FF_DECAY;
            } else if (((float)step_output.err * track_state.curve_feedforward) < 0.0f) {
                track_state.curve_feedforward = 0.0f;
            } else {
                float next_ff = track_state.curve_feedforward + ((float)step_output.err * ROUTE3_CURVE_FF_GAIN);
                track_state.curve_feedforward = clamp_float(next_ff,
                                                            WHEEL_RPM_TO_CNT(ROUTE3_CURVE_FF_MIN_RPM),
                                                            WHEEL_RPM_TO_CNT(ROUTE3_CURVE_FF_MAX_RPM));
            }
            step_output.vw = clamp_float(step_output.vw + track_state.curve_feedforward,
                                         -WHEEL_RPM_TO_CNT(ROUTE3_VW_LIMIT_RPM),
                                         WHEEL_RPM_TO_CNT(ROUTE3_VW_LIMIT_RPM));
        }

        if (Alg_Track_Is_Busy() == 0U && track_state.stage_distance_pulses >= min_branch_pulses) {
            enter_stage(TRACK_STAGE_CIRCLE_APPROACH);
            App_VisionHook_OnEnterCircle();
        }
        break;
    }

    /* 阶段 4：入圆切线斜坡，屏蔽内侧尖角并识别圆环分岔口 */
    case TRACK_STAGE_CIRCLE_APPROACH: {
        uint8_t main_line_mask = (uint8_t)(GRAYSCALE_BIT_M | outer_mask);
        uint8_t hit_inner_arc = 0U;
        uint8_t hit_circle_junction = 0U;

        set_stage_pid(&stage_config, CIRCLE_APPROACH_BASE_RPM, CIRCLE_APPROACH_MIN_RPM,
                      CIRCLE_APPROACH_KP_MILLI, CIRCLE_APPROACH_KD_MILLI);
        stage_config.loss_recover_en = 1U;

        if ((sensor_mask & approach_cusp_bit) != 0U && (sensor_mask & main_line_mask) != 0U) {
            hit_inner_arc = 1U;
            effective_mask = (uint8_t)(sensor_mask & (uint8_t)(~approach_cusp_bit));
        }

        Alg_Track_Step(effective_mask, forward_pulse_delta, turn_pulse_delta, &stage_config, &step_output);

        /* 跑够最小距离后看分岔，超长就直接进圆 */
        if (track_state.stage_distance_pulses >= MM_TO_PULSES(CIRCLE_APPROACH_JUNCTION_MM)) {
            if (hit_inner_arc != 0U || sensor_mask == (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_R1)) {
                hit_circle_junction = 1U;
            }
        }
        uint8_t should_enter_loop = confirm_for_ticks(hit_circle_junction,
                                                      &track_state.confirm_ticks,
                                                      TRACK_EVENT_CONFIRM_TICKS);
        if (track_state.stage_distance_pulses >= MM_TO_PULSES(CIRCLE_APPROACH_MAX_MM)) {
            should_enter_loop = 1U;
        }
        if (should_enter_loop != 0U) {
            track_state.circle_distance_pulses = 0.0f;
            track_state.circle_yaw_pulses = 0.0f;
            track_state.circle_exit_armed = 0U;
            enter_stage(TRACK_STAGE_CIRCLE_LOOP);
        }
        break;
    }

    /* 阶段 5：圆环绕行一圈，绕满一圈后切到外侧切线滤波并准备出圆 */
    case TRACK_STAGE_CIRCLE_LOOP: {
        const Circle_LoopParams_t *circle_param = &circle_loop_params[current_field_color];

        if (forward_pulse_delta > 0.0f) {
            track_state.circle_distance_pulses += forward_pulse_delta;
        }
        track_state.circle_yaw_pulses += (float)inner_turn_sign * turn_pulse_delta;

        /* 绕够里程和角度后再开始找出口 */
        if (track_state.circle_distance_pulses >= MM_TO_PULSES(circle_param->exit_min_mm)
            && track_state.circle_yaw_pulses >= CIRCLE_EXIT_MIN_YAW_PULSES) {
            track_state.circle_exit_armed = 1U;
        }

        if (track_state.circle_exit_armed == 0U) {
            effective_mask = filter_circle_mask(sensor_mask, 1U, inner_mask, outer_mask);
        } else {
            uint8_t hit_outer = (uint8_t)((sensor_mask & outer_mask) != 0U);
            effective_mask = filter_circle_mask(sensor_mask, 0U, inner_mask, outer_mask);
            if (confirm_for_ticks(hit_outer, &track_state.confirm_ticks, TRACK_EVENT_CONFIRM_TICKS) != 0U) {
                enter_stage(TRACK_STAGE_CIRCLE_EXIT);
            } else if (track_state.circle_distance_pulses >= MM_TO_PULSES(CIRCLE_EXIT_MAX_MM)) {
                enter_stage(TRACK_STAGE_TUNNEL);
            }
        }

        set_stage_pid(&stage_config, circle_param->base_rpm, circle_param->min_rpm,
                      circle_param->kp_milli, CIRCLE_LOOP_KD_MILLI);
        Alg_Track_Step(effective_mask, forward_pulse_delta, turn_pulse_delta, &stage_config, &step_output);

        /* 圆环内短暂丢线时朝圆心内侧缓行回正 */
        if (active_sensor_count == 0U) {
            step_output.vx = WHEEL_RPM_TO_CNT(CIRCLE_LOST_CREEP_RPM);
            step_output.vw = (float)inner_turn_sign * stage_config.recover_vw;
            lateral_speed = step_output.vw * CIRCLE_LATERAL_VY_RATIO;
            break;
        }

        /* 前馈按距离慢慢加上去，顺带加一点横移防甩出 */
        float ramp_ratio = clamp_float(track_state.circle_distance_pulses / MM_TO_PULSES(CIRCLE_FF_RAMP_MM), 0.0f, 1.0f);
        float feedforward_rpm = circle_param->feedforward_rpm;
        if (track_state.circle_exit_armed != 0U) {
            feedforward_rpm = CIRCLE_EXIT_ARMED_FF_RPM;
        }
        float feedforward_turn = (float)inner_turn_sign * WHEEL_RPM_TO_CNT(feedforward_rpm) * ramp_ratio;
        float max_circle_turn = WHEEL_RPM_TO_CNT(circle_param->max_turn_rpm);
        step_output.vw = clamp_float(step_output.vw + feedforward_turn, -max_circle_turn, max_circle_turn);
        lateral_speed = step_output.vw * CIRCLE_LATERAL_VY_RATIO;
        break;
    }

    /* 阶段 6：出圆切线确认，沿外侧直行 90mm 后进入隧道段 */
    case TRACK_STAGE_CIRCLE_EXIT: {
        effective_mask = filter_circle_mask(sensor_mask, 0U, inner_mask, outer_mask);
        set_stage_pid(&stage_config, CIRCLE_EXIT_BASE_RPM, CIRCLE_EXIT_MIN_RPM,
                      CIRCLE_EXIT_KP_MILLI, CIRCLE_EXIT_KD_MILLI);
        Alg_Track_Step(effective_mask, forward_pulse_delta, turn_pulse_delta, &stage_config, &step_output);

        if (active_sensor_count == 0U) {
            step_output.vx = stage_config.min_vx;
            step_output.vw = 0.0f;
        }
        if (track_state.stage_distance_pulses >= MM_TO_PULSES(CIRCLE_EXIT_COMMIT_MM)) {
            enter_stage(TRACK_STAGE_TUNNEL);
        }
        break;
    }

    /* 阶段 7：出圆后经隧道两次 90 度弯（第一次弯后按 TUNNEL_LIGHT_CHECK_MM 停等红绿灯） */
    case TRACK_STAGE_TUNNEL: {
        uint8_t is_turning_now = 0U;

        track_state.distance_since_turn_pulses += forward_pulse_delta;
        stage_config.base_vx = WHEEL_RPM_TO_CNT(TUNNEL_CRUISE_RPM);
        stage_config.recover_vw = WHEEL_RPM_TO_CNT(TUNNEL_RECOVER_RPM);

        /* 隧道口红绿灯检测点（开启视觉联动时等绿灯放行，免视觉模式直接通过） */
        if (track_state.tunnel_light_passed == 0U && track_state.tunnel_turns_completed >= 1U) {
            if (track_state.distance_since_turn_pulses >= MM_TO_PULSES(TUNNEL_LIGHT_CHECK_MM)) {
                if (App_VisionHook_ShouldWaitTunnelLight() != 0U) {
                    Alg_Track_Reset_Ramp();
                    break;
                }
                track_state.tunnel_light_passed = 1U;
            }
        }

        /* 隧道阴影段：只用中间三路防止杂光误判，全白或全黑时直行通过 */
        if (track_state.tunnel_was_turning == 0U && track_state.tunnel_turns_completed == 1U) {
            if (track_state.stage_distance_pulses < MM_TO_PULSES(TUNNEL_SHADOW_END_MM)) {
                uint8_t center_mask = (uint8_t)(sensor_mask & (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1));

                stage_config.sharp_turn_en = 0U;
                stage_config.loss_recover_en = 0U;
                stage_config.base_vx = WHEEL_RPM_TO_CNT(DASHED_BLIND_RPM);
                stage_config.kp_milli = TUNNEL_SHADOW_KP_MILLI;
                stage_config.kd_milli = TUNNEL_SHADOW_KD_MILLI;

                if (active_sensor_count == 0U || active_sensor_count >= 4U) {
                    Alg_Track_Reset();
                    step_output.vx = WHEEL_RPM_TO_CNT(DASHED_BLIND_RPM);
                    step_output.vw = 0.0f;
                    break;
                }
                if (center_mask != 0U) {
                    effective_mask = center_mask;
                }
            }
        }

        Alg_Track_Step(effective_mask, forward_pulse_delta, turn_pulse_delta, &stage_config, &step_output);

        /* 转弯结束且跑够间隔才算完成一次 90 度弯 */
        if (step_output.state == TRACK_STATE_CORNER_ADVANCE || step_output.state == TRACK_STATE_SHARP_TURN) {
            is_turning_now = 1U;
        }
        if (track_state.tunnel_was_turning != 0U && is_turning_now == 0U) {
            if (track_state.distance_since_turn_pulses >= MM_TO_PULSES(TUNNEL_TURN_GAP_MM)) {
                track_state.tunnel_turns_completed++;
                track_state.distance_since_turn_pulses = 0.0f;
            }
        }
        track_state.tunnel_was_turning = is_turning_now;

        if (is_turning_now == 0U && track_state.tunnel_turns_completed >= 2U) {
            enter_stage(TRACK_STAGE_DASHED_LINE);
            break;
        }
        if (track_state.stage_distance_pulses >= MM_TO_PULSES(TUNNEL_MAX_MM)) {
            enter_stage(TRACK_STAGE_DASHED_LINE);
        }
        break;
    }

    /* 阶段 8：虚线段（两段 150mm 空白盲走）与终点横杠 ⊥ 识别 */
    case TRACK_STAGE_DASHED_LINE: {
        uint8_t ends_mask = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_R2;
        uint8_t is_finish_bar = 0U;
        uint8_t finish_ready = 0U;
        float blind_speed = WHEEL_RPM_TO_CNT(DASHED_BLIND_RPM);

        if (active_sensor_count >= 4U || (sensor_mask & ends_mask) == ends_mask) {
            is_finish_bar = 1U;
        }
        if (track_state.dashed_gap_count >= 2U && is_finish_bar != 0U) {
            finish_ready = 1U;
        }

        /* 过完两段虚线再扫到终点横杠就准备放块 */
        if (confirm_for_ticks(finish_ready, &track_state.confirm_ticks, TRACK_EVENT_CONFIRM_TICKS) != 0U) {
            Alg_Track_Reset();
            enter_stage(TRACK_STAGE_FINISH_PLACE);
            break;
        }

        if (track_state.dashed_in_blank == 0U) {
            stage_config.sharp_turn_en = 0U;
            stage_config.loss_recover_en = 0U;
            Alg_Track_Step(effective_mask, forward_pulse_delta, turn_pulse_delta, &stage_config, &step_output);

            if (confirm_for_ticks((uint8_t)(active_sensor_count == 0U),
                                  &track_state.dashed_edge_ticks,
                                  TRACK_EVENT_CONFIRM_TICKS) != 0U) {
                track_state.dashed_in_blank = 1U;
                track_state.dashed_edge_ticks = 0U;
                track_state.dashed_gap_pulses = 0.0f;
                step_output.vx = blind_speed;
                step_output.vw = 0.0f;
            }
            break;
        }

        /* 虚线空白区：直线匀速盲走，直到重新扫到黑线 */
        track_state.dashed_gap_pulses += forward_pulse_delta;
        step_output.vx = blind_speed;
        step_output.vw = 0.0f;

        if (track_state.dashed_gap_pulses >= MM_TO_PULSES(DASHED_MAX_BLIND_MM)) {
            step_output.vx = 0.0f;
            Alg_Track_Reset();
            enter_stage(TRACK_STAGE_FINISH_STOP);
            break;
        }
        if (confirm_for_ticks((uint8_t)(active_sensor_count > 0U),
                              &track_state.dashed_edge_ticks,
                              TRACK_EVENT_CONFIRM_TICKS) != 0U) {
            if (track_state.dashed_gap_pulses >= MM_TO_PULSES(DASHED_MIN_GAP_MM)) {
                track_state.dashed_gap_count++;
            }
            track_state.dashed_in_blank = 0U;
            track_state.dashed_edge_ticks = 0U;
            Alg_Track_Reset();
        }
        break;
    }

    /* 阶段 9：终点 ⊥ 自动搭建序列（停 1s -> 倒车 -> 转 180 度 -> 倒车进区 -> 停稳松爪 -> 前进脱离） */
    case TRACK_STAGE_FINISH_PLACE:
        run_finish_place_sequence(turn_pulse_delta, (int8_t)(-inner_turn_sign), &step_output);
        break;

    default:
        break;
    }

    /* 把本拍状态和速度指令填进输出结构体 */
    command_out->stage = track_state.stage;
    command_out->fork_reached = track_state.fork_reached;
    command_out->finish_claw_open = track_state.finish_claw_open;
    command_out->mission_finished = (uint8_t)(track_state.stage == TRACK_STAGE_FINISH_STOP);
    command_out->forward_speed = step_output.vx;
    command_out->lateral_speed = lateral_speed;
    command_out->turn_speed = step_output.vw;
    command_out->max_wheel_speed = default_track_config.max_speed;
}
