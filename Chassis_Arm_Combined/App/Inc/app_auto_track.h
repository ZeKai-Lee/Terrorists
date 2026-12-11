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
    AUTO_STATE_FINISH_STOP          /* 终点 ⊥ 停车 */
} AutoTrack_State_e;

typedef struct {
    AutoTrack_State_e fsmState;
    uint8_t forkSeen;
    uint8_t finished;
    float vx;
    float vy;
    float vw;
    float maxSpeed;
} App_AutoTrack_Output_t;

void App_AutoTrack_Init(AutoTrack_Side_e side, AutoTrack_Route_e route);
void App_AutoTrack_Reset(void);
void App_AutoTrack_Set_Side(AutoTrack_Side_e side);
void App_AutoTrack_Set_Route(AutoTrack_Route_e route);
AutoTrack_Route_e App_AutoTrack_Get_Route(void);
AutoTrack_State_e App_AutoTrack_Get_State(void);
uint8_t App_AutoTrack_VisionStep(void);
void App_AutoTrack_Step_10ms(uint8_t mask,
                             uint8_t activeCnt,
                             float fwdDelta,
                             float turnDelta,
                             App_AutoTrack_Output_t *out);

#endif
