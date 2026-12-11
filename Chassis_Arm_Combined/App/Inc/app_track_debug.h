#ifndef CHASSIS_CONTROL_APP_TRACK_DEBUG_H
#define CHASSIS_CONTROL_APP_TRACK_DEBUG_H

#include <stdint.h>
#include "alg_track.h"
#include "app_auto_track.h"

/* 分阶段调试模式 */
#define TRACK_DEBUG_MODE_NONE               0U  /* 关闭调试 */
#define TRACK_DEBUG_MODE_STAGE1_GRAYSCALE   1U  /* 5 路灰度原始电平与消抖掩码 */
#define TRACK_DEBUG_MODE_STAGE2_LINE_PD     2U  /* 定点 PD 循迹与丢线回正 */
#define TRACK_DEBUG_MODE_STAGE2_ODOM_500MM  3U  /* 500mm 直线里程标定 */
#define TRACK_DEBUG_MODE_STAGE3_TURN_90     4U  /* 前冲对中与 90 度转弯 */
#define TRACK_DEBUG_MODE_STAGE3_DASHED      5U  /* 150mm 虚线盲走与 ⊥ 停车 */
#define TRACK_DEBUG_MODE_STAGE4_FSM         6U  /* 指定路号跑全流程状态机 */

#define TRACK_DEBUG_ACTIVE_MODE             TRACK_DEBUG_MODE_STAGE1_GRAYSCALE
#define TRACK_STAGE1_LOCK_CHASSIS           1U  /* 1U=Stage1 锁死底盘, 0U=允许遥控移动 */

typedef struct {
    uint8_t raw_level_mask;     /* 原始物理电平掩码 0x00~0x1F */
    uint8_t black_mask;         /* 消抖后黑线掩码, bit4..bit0=L2..R2 */
    uint8_t active_cnt;         /* 压线探头数 0~5 */
    uint8_t l2;                 /* PA4, 1=黑线 */
    uint8_t l1;                 /* PC3, 1=黑线 */
    uint8_t m;                  /* PC2, 1=黑线 */
    uint8_t r1;                 /* PC1, 1=黑线 */
    uint8_t r2;                 /* PC0, 1=黑线 */
    uint32_t sample_ticks;
} TrackDebug_Stage1_Watch_t;

typedef struct {
    uint8_t run_enable;         /* 1=运行, 0=原地制动 */
    uint8_t odom_done;          /* 模式 3 走完目标脉冲标志 */
    uint8_t mask;
    uint8_t active_cnt;
    uint8_t state;
    int8_t corner_flag;         /* -1=L2, +1=R2, 0=无 */
    int32_t err;                /* 单位 0.1mm */
    int32_t d_err;
    int32_t last_valid_err;
    float vx_cmd;
    float vw_cmd;
    float odom_pulses;
    float odom_mm;
    uint32_t sample_ticks;
} TrackDebug_Stage2_Watch_t;

typedef struct {
    uint8_t run_enable;         /* 1=运行, 0=暂停 */
    int8_t manual_turn_req;     /* 写 +1 左转 90 度, -1 右转 90 度, 触发后自动清零 */
    uint8_t mask;
    uint8_t active_cnt;
    uint8_t state;
    int8_t corner_flag;         /* -1=左, +1=右, 0=无 */
    int32_t err;
    uint8_t turn_count;
    float last_turn_pulses;
    uint8_t in_blank;
    uint8_t gap_cnt;
    uint8_t t_bar_seen;
    uint8_t dashed_done;
    float current_gap_pulses;
    float last_gap_pulses;
    float vx_cmd;
    float vw_cmd;
    uint32_t sample_ticks;
} TrackDebug_Stage3_Watch_t;

typedef struct {
    uint8_t run_enable;         /* 1=运行, 0=暂停 */
    uint8_t side;               /* 0=红方, 1=蓝方 */
    uint8_t route;              /* 目标路线 1/2/3 */
    uint8_t fsm_state;
    uint8_t track_state;
    uint8_t mask;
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
    float vx_cmd;
    float vw_cmd;
    uint32_t sample_ticks;
} TrackDebug_Stage4_Watch_t;

extern volatile uint8_t g_track_debug_mode;          /* 运行时调试子模式 0~6，支持在线切换 */
extern volatile uint8_t g_track_stage1_lock_chassis; /* 1=Stage1 锁死底盘, 0=允许遥控测试干扰 */
extern volatile TrackDebug_Stage1_Watch_t g_track_debug_s1;
extern volatile TrackDebug_Stage2_Watch_t g_track_debug_s2;
extern Track_Config_t g_track_debug_s2_cfg;
extern volatile TrackDebug_Stage3_Watch_t g_track_debug_s3;
extern Track_Config_t g_track_debug_s3_cfg;
extern Track_Dashed_Cfg_t g_track_debug_s3_dashed_cfg;
extern volatile TrackDebug_Stage4_Watch_t g_track_debug_s4;
extern App_AutoTrack_Config_t g_track_debug_s4_cfg;
extern volatile float g_track_pulses_per_mm;
extern volatile float g_track_odom_target_pulses;

void App_TrackDebug_Init(void);
void App_TrackDebug_SyncS4(const App_AutoTrack_Output_t *out);
uint8_t App_TrackDebug_Is_Chassis_Override(void);
void App_TrackDebug_Step_10ms(void);
void App_TrackDebug_PostLoop_10ms(void);

#endif /* CHASSIS_CONTROL_APP_TRACK_DEBUG_H */
