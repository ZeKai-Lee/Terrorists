#ifndef CHASSIS_CONTROL_ALG_TRACK_H
#define CHASSIS_CONTROL_ALG_TRACK_H

#include <stdint.h>

/* 50mm 麦轮 + 1040 计数/圈：1040 / (pi * 50) ≈ 6.6208 脉冲/mm */
#define TRACK_DEFAULT_PULSES_PER_MM     6.6208f
/* M 探头相对四轮中心前伸量 130mm 对应的理论脉冲数 */
#define TRACK_M_OFFSET_PULSES           (130.0f * TRACK_DEFAULT_PULSES_PER_MM)

/* 循迹运行子状态 */
typedef enum {
    TRACK_STATE_FOLLOW = 0,         /* 正常压线 PD 循迹 */
    TRACK_STATE_CORNER_ADVANCE,     /* 拐角前冲，把旋转中心送到拐角上方 */
    TRACK_STATE_SHARP_TURN,         /* 盲转避开旧线后扫线对中 */
    TRACK_STATE_LOST_RECOVER,       /* 丢线后原地回正 */
    TRACK_STATE_BLIND_STRAIGHT      /* 虚线空白区直线盲走 */
} Track_State_e;

/* 循迹算法可调参数 */
typedef struct {
    float max_speed;                /* 自动循迹转速上限，默认 100 RPM */
    float base_vx;                  /* 居中全速前进速度，单位 脉冲/10ms */
    float min_vx;                   /* 最外侧大偏差时的保留前冲速度 */
    float recover_vw;               /* 丢线回正与急转旋转角速度 */
    int32_t kp_milli;               /* 比例系数 x1000，对应 0.1mm 偏差 */
    int32_t kd_milli;               /* 微分系数 x1000 */
    uint16_t corner_flag_timeout;   /* 外侧探头标记超时节拍，10ms/拍 */
    uint8_t corner_clear_ticks;     /* M 探头连续居中多少拍后清除外侧标记 */
    float corner_advance_pulses;    /* 拐角前冲脉冲数，0=立即急转 */
    float blind_turn_pulses;        /* 急转初期忽略旧线的盲转脉冲数 */
    uint8_t sharp_turn_en;          /* 1=启用外侧标记急转弯 */
    uint8_t loss_recover_en;        /* 1=启用丢线记忆回正 */
} Track_Config_t;

/* 循迹单拍输出与状态快照 */
typedef struct {
    float vx;                       /* 前后速度，向前为正 */
    float vw;                       /* 旋转角速度，左转为正 */
    int32_t err;                    /* 当前偏差，单位 0.1mm，正值表示线在左侧 */
    int32_t d_err;                  /* 偏差差分 */
    int32_t last_valid_err;         /* 丢线前最后一次有效偏差 */
    uint8_t last_valid_mask;        /* 丢线前最后一次有效灰度掩码 */
    int8_t corner_flag;             /* 拐角标记: -1=左拐 L2, +1=右拐 R2, 0=无 */
    Track_State_e state;            /* 当前循迹子状态 */
} Track_Output_t;

/* 断续虚线盲走参数配置 */
typedef struct {
    float blind_vx;                 /* 空白区直线盲走速度，约 50 RPM */
    uint8_t blank_confirm_ticks;    /* 连续全白确认拍数，默认 2 拍 */
    uint8_t line_confirm_ticks;     /* 重新压线确认拍数，默认 2 拍 */
    uint8_t t_bar_confirm_ticks;    /* 终点横杠确认拍数，默认 2 拍 */
    float min_gap_pulses;           /* 计为有效虚线间隔的最小盲走脉冲，约 60mm */
    float max_blind_pulses;         /* 盲走超距保护阈值，约 320mm */
    uint8_t target_gaps;            /* 终点前需跨过的空白段数量，赛题为 2 */
    uint8_t stop_on_t_bar;          /* 1=跨过指定空白段后遇 ⊥ 停车 */
} Track_Dashed_Cfg_t;

/* 断续虚线盲走运行时状态 */
typedef struct {
    uint8_t in_blank;               /* 1=处于空白区直线盲走，0=正常 PD 循迹 */
    uint8_t done;                   /* 1=已完成停车或触发超距保护 */
    uint8_t t_bar_seen;             /* 1=已检测到终点 ⊥ 横杠 */
    uint8_t gap_cnt;                /* 已跨过的有效空白段数 */
    uint8_t blank_cnt;              /* 连续全白拍数 */
    uint8_t line_cnt;               /* 空白中连续压线拍数 */
    uint8_t t_bar_cnt;              /* 连续横杠拍数 */
    float current_gap_pulses;       /* 当前空白段累计盲走脉冲 */
    float last_gap_pulses;          /* 最近一次跨过空白段的脉冲数 */
} Track_Dashed_State_t;

void Alg_Track_Get_Default_Config(Track_Config_t *cfg);
void Alg_Track_Init(void);
void Alg_Track_Reset(void);
void Alg_Track_Start_Turn(int8_t spin_dir, float advance_pulses, float blind_pulses);
uint8_t Alg_Track_Is_Busy(void);
float Alg_Track_Get_Last_Turn_Pulses(void);
void Alg_Track_Step(uint8_t mask,
                    float avg_forward_delta,
                    float avg_turn_delta,
                    const Track_Config_t *cfg,
                    Track_Output_t *out);

void Alg_Track_Dashed_Get_Default_Config(Track_Dashed_Cfg_t *cfg);
void Alg_Track_Dashed_Init(Track_Dashed_State_t *st);
uint8_t Alg_Track_Is_T_Bar(uint8_t mask, uint8_t active_cnt);
uint8_t Alg_Track_Dashed_Step(Track_Dashed_State_t *st,
                              const Track_Dashed_Cfg_t *dcfg,
                              const Track_Config_t *tcfg,
                              uint8_t mask,
                              uint8_t active_cnt,
                              float avg_forward_delta,
                              float avg_turn_delta,
                              Track_Output_t *out);

#endif /* CHASSIS_CONTROL_ALG_TRACK_H */
