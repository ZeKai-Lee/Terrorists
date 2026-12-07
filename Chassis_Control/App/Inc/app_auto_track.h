#ifndef CHASSIS_CONTROL_APP_AUTO_TRACK_H
#define CHASSIS_CONTROL_APP_AUTO_TRACK_H

#include <stdint.h>
#include "alg_track.h"

/* 自动循迹默认测试配置 */
#define APP_AUTO_TRACK_DEFAULT_SIDE     AUTO_TRACK_SIDE_RED     /* 红方，蓝方左右镜像 */
#define APP_AUTO_TRACK_DEFAULT_ROUTE    AUTO_TRACK_ROUTE_3      /* 默认路线 1/2/3 */
#define APP_AUTO_TRACK_START_STATE      AUTO_STATE_LEAVE_START  /* 起始状态 */

typedef enum {
    AUTO_TRACK_SIDE_RED = 0U,   /* 红方视角，逆时针绕圆 */
    AUTO_TRACK_SIDE_BLUE = 1U   /* 蓝方视角，左右镜像 */
} AutoTrack_Side_e;

typedef enum {
    AUTO_TRACK_ROUTE_NONE = 0U,
    AUTO_TRACK_ROUTE_1    = 1U, /* 1号路 折线 */
    AUTO_TRACK_ROUTE_2    = 2U, /* 2号路 直角方波 */
    AUTO_TRACK_ROUTE_3    = 3U  /* 3号路 S型曲线 */
} AutoTrack_Route_e;

typedef enum {
    AUTO_STATE_IDLE = 0U,           /* 待机等待 */
    AUTO_STATE_LEAVE_START,         /* 出起跑区，等待三岔横杠 */
    AUTO_STATE_FORK_DISPATCH,       /* 三岔选道 */
    AUTO_STATE_ROUTE_BRANCH,        /* 支路行驶至汇合点 */
    AUTO_STATE_CIRCLE_APPROACH,     /* 入圆切线斜坡 */
    AUTO_STATE_CIRCLE_LOOP,         /* 圆环绕行一圈 */
    AUTO_STATE_CIRCLE_EXIT,         /* 出圆切线确认 */
    AUTO_STATE_TO_TUNNEL,           /* 出圆后经隧道两次 90 度弯进建筑区 */
    AUTO_STATE_DASHED_LINE,         /* 两段 150mm 虚线盲走与终点识别 */
    AUTO_STATE_FINISH_STOP          /* 终点 ⊥ 停车 */
} AutoTrack_State_e;

typedef struct {
    AutoTrack_Side_e side;
    AutoTrack_Route_e route;
    float pulses_per_mm;                /* 默认 6.6208 脉冲/mm */

    /* 三岔路口参数 */
    float start_to_fork_min_mm;         /* 检测横杠前最小起步里程 */
    uint8_t fork_confirm_ticks;         /* 横杠确认拍数，10ms/拍 */
    float fork_cross_skip_mm;           /* 2号路直过横杠屏蔽距离 */

    /* 1~3 号支路到达汇合前的最小里程，单位 mm */
    float route_to_approach_min_mm[3];

    /* 圆环段参数 */
    float circle_speed_rpm;             /* 环内基准速度，建议 50~65 RPM */
    float circle_vy_gain;               /* 绕圆外甩补偿 vy = gain * vw */
    float circle_approach_max_mm;       /* 入圆斜线保底切入里程 */
    float circle_circumference_mm;      /* 圆环周长估计，R=80mm 约 503mm */
    float circle_inner_guard_mm;        /* 激活保内圈过滤前最小里程 */
    float circle_exit_min_ratio;        /* 绕圈出圆下限比例 */
    float circle_exit_max_ratio;        /* 绕圈超距强切上限比例 */
    float circle_exit_min_yaw_pulses;   /* 绕满一圈自转角积分下限 */
    float circle_exit_commit_mm;        /* 出圆切线稳定距离 */

    /* 出圆后至虚线区参数 */
    float tunnel_corner_min_gap_mm;     /* 两处 90 度弯之间防重计数间隔 */
    float to_tunnel_fallback_max_mm;    /* 超距强切虚线区上限 */
    uint8_t dark_tunnel_blind_ticks;    /* 隧道全白失线直行切换阈值，单位 拍 */

    Track_Config_t track_cfg;
    Track_Dashed_Cfg_t dashed_cfg;
} App_AutoTrack_Config_t;

typedef struct {
    AutoTrack_State_e fsm_state;
    Track_State_e track_state;
    uint8_t raw_mask;
    uint8_t filtered_mask;
    uint8_t active_cnt;
    int8_t corner_flag;
    int32_t err;
    uint8_t exit_armed;
    uint8_t fork_seen;
    uint8_t post_circle_turns;
    uint8_t in_blank;
    uint8_t gap_cnt;
    uint8_t t_bar_seen;
    uint8_t finished;
    float total_odom_mm;
    float state_odom_mm;
    float circle_odom_mm;
    float circle_yaw_pulses;
    float vx;
    float vy;
    float vw;
} App_AutoTrack_Output_t;

void App_AutoTrack_Get_Default_Config(App_AutoTrack_Config_t *cfg);
void App_AutoTrack_Init(const App_AutoTrack_Config_t *cfg);
void App_AutoTrack_Reset(void);
void App_AutoTrack_Set_Side(AutoTrack_Side_e side);
void App_AutoTrack_Set_Route(AutoTrack_Route_e route);
AutoTrack_State_e App_AutoTrack_Get_State(void);
uint8_t App_AutoTrack_Is_Finished(void);
void App_AutoTrack_Step_10ms(uint8_t mask,
                             uint8_t active_cnt,
                             float avg_forward_delta,
                             float avg_turn_delta,
                             const App_AutoTrack_Config_t *cfg,
                             App_AutoTrack_Output_t *out);

#endif /* CHASSIS_CONTROL_APP_AUTO_TRACK_H */
