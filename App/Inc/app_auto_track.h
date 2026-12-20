#ifndef CHASSIS_ARM_COMBINED_APP_AUTO_TRACK_H
#define CHASSIS_ARM_COMBINED_APP_AUTO_TRACK_H

#include <stdint.h>
#include "alg_track.h"
#include "app_track_config.h"

/* 场边颜色枚举 */
typedef enum {
    AUTO_FIELD_RED  = FIELD_COLOR_RED,      /* 红方：从左侧入圆、逆时针绕圆 */
    AUTO_FIELD_BLUE = FIELD_COLOR_BLUE      /* 蓝方：从右侧入圆、顺时针绕圆 */
} Field_Color_e;

/* 支路编号枚举 */
typedef enum {
    AUTO_ROUTE_1 = ROUTE_1_ZIGZAG,          /* 1 号路：折线 */
    AUTO_ROUTE_2 = ROUTE_2_SQUARE,          /* 2 号路：直角方波 */
    AUTO_ROUTE_3 = ROUTE_3_S_CURVE          /* 3 号路：S 型曲线 */
} Track_Route_e;

/* 全流程自动循迹状态机阶段 */
typedef enum {
    TRACK_STAGE_IDLE = 0U,                  /* 待机 */
    TRACK_STAGE_LEAVE_START,                /* 出起跑区，等待三岔横杠 */
    TRACK_STAGE_FORK_TURN,                  /* 三岔路口选道转向/直行 */
    TRACK_STAGE_ROUTE_BRANCH,               /* 1/2/3 号支路行驶至圆环前 */
    TRACK_STAGE_CIRCLE_APPROACH,            /* 入圆切线斜坡 */
    TRACK_STAGE_CIRCLE_LOOP,                /* 圆环绕行一圈 */
    TRACK_STAGE_CIRCLE_EXIT,                /* 出圆切线确认 */
    TRACK_STAGE_TUNNEL,                     /* 出圆后经隧道两次 90 度弯 */
    TRACK_STAGE_DASHED_LINE,                /* 两段 150mm 虚线盲走与终点识别 */
    TRACK_STAGE_FINISH_PLACE,               /* 终点 ⊥ 自动搭建标定序列 */
    TRACK_STAGE_FINISH_STOP                 /* 终点全部动作完成，彻底停车 */
} Track_Stage_e;

/* 自动循迹单拍输出控制量 */
typedef struct {
    Track_Stage_e stage;                    /* 当前所处赛道阶段 */
    uint8_t fork_reached;                   /* 1=已过三岔路口（触发收臂） */
    uint8_t finish_claw_open;               /* 1=已到位触发张开夹爪放块 */
    uint8_t mission_finished;               /* 1=终点全部动作完成，底盘彻底停车 */
    float forward_speed;                    /* 前进速度指令，单位：脉冲/10ms */
    float lateral_speed;                    /* 横移速度指令，单位：脉冲/10ms */
    float turn_speed;                       /* 旋转角速度指令，左转为正 */
    float max_wheel_speed;                  /* 单轮最大速度限幅 */
} AutoTrack_Command_t;

/** @brief 初始化自动循迹模块，设置初始场边颜色与支路编号 */
void App_AutoTrack_Init(Field_Color_e field_color, Track_Route_e route_id);

/** @brief 重置自动循迹状态机与内部里程 */
void App_AutoTrack_Reset(void);

/** @brief 设置红/蓝场边颜色 */
void App_AutoTrack_SetFieldColor(Field_Color_e field_color);

/** @brief 设置支路编号（1 / 2 / 3） */
void App_AutoTrack_SetRoute(Track_Route_e route_id);

/** @brief 自动循迹单拍推进（每 10ms 调用一次） */
void App_AutoTrack_Step_10ms(uint8_t sensor_mask,
                             uint8_t active_sensor_count,
                             float forward_pulse_delta,
                             float turn_pulse_delta,
                             AutoTrack_Command_t *command_out);

#endif /* CHASSIS_ARM_COMBINED_APP_AUTO_TRACK_H */
