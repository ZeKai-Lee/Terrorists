#ifndef CHASSIS_CONTROL_APP_AUTO_TRACK_H
#define CHASSIS_CONTROL_APP_AUTO_TRACK_H

#include <stdint.h>
#include "alg_track.h"

/* 比赛默认场边与兜底路线（视觉未发路线时使用） */
#define APP_AUTO_TRACK_DEFAULT_SIDE     AUTO_TRACK_SIDE_RED
#define APP_AUTO_TRACK_DEFAULT_ROUTE    AUTO_TRACK_ROUTE_1
#define APP_AUTO_TRACK_START_STATE      AUTO_STATE_LEAVE_START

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
    AUTO_STATE_IDLE = 0U,           /* 待机 */
    AUTO_STATE_LEAVE_START,         /* 出起跑区，等待三岔横杠 */
    AUTO_STATE_FORK_DISPATCH,       /* 三岔选道 */
    AUTO_STATE_ROUTE_BRANCH,        /* 支路行驶至汇合点 */
    AUTO_STATE_CIRCLE_APPROACH,     /* 入圆切线斜坡 */
    AUTO_STATE_CIRCLE_LOOP,         /* 圆环绕行一圈 */
    AUTO_STATE_CIRCLE_EXIT,         /* 出圆切线确认 */
    AUTO_STATE_TO_TUNNEL,           /* 出圆后经隧道两次 90 度弯 */
    AUTO_STATE_DASHED_LINE,         /* 两段 150mm 虚线盲走与终点识别 */
    AUTO_STATE_FINISH_PLACE,        /* 终点 ⊥ 后退、旋转 180 度、前进放块 */
    AUTO_STATE_FINISH_STOP          /* 终点放块完成停车并张爪 */
} AutoTrack_State_e;

typedef struct {
    AutoTrack_State_e fsm_state;
    uint8_t fork_seen;
    uint8_t finished;
    float vx;
    float vy;
    float vw;
    float max_speed;
} App_AutoTrack_Output_t;

/** @brief 初始化自动循迹模块并设置场边与默认路线 */
void App_AutoTrack_Init(AutoTrack_Side_e side, AutoTrack_Route_e route);

/** @brief 重置自动循迹状态机与内部里程 */
void App_AutoTrack_Reset(void);

/** @brief 设置红/蓝场边方向 */
void App_AutoTrack_Set_Side(AutoTrack_Side_e side);

/** @brief 设置支路编号（1/2/3） */
void App_AutoTrack_Set_Route(AutoTrack_Route_e route);

/** @brief 获取当前场边方向 */
AutoTrack_Side_e App_AutoTrack_Get_Side(void);

/** @brief 获取当前支路编号 */
AutoTrack_Route_e App_AutoTrack_Get_Route(void);

/** @brief 获取当前自动循迹状态机编号 */
AutoTrack_State_e App_AutoTrack_Get_State(void);

/** @brief 自动阶段视觉挂接：入圆开启串口并切红绿灯模型，隧道口前等绿灯放行（返回 1 停车） */
uint8_t App_AutoTrack_VisionStep(void);

/** @brief 比赛全流程自动循迹单拍推进（10ms 周期调用） */
void App_AutoTrack_Step_10ms(uint8_t mask,
                             uint8_t active_cnt,
                             float fwd_delta,
                             float turn_delta,
                             App_AutoTrack_Output_t *out);

#endif
