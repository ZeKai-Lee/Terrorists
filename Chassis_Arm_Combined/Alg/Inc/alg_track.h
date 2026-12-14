#ifndef CHASSIS_CONTROL_ALG_TRACK_H
#define CHASSIS_CONTROL_ALG_TRACK_H

#include <stdint.h>

/* 50mm 麦轮 + 1040 计数/圈：约 6.6208 脉冲/mm */
#define TRACK_DEFAULT_PULSES_PER_MM     6.6208f

/* 循迹运行子状态 */
typedef enum {
    TRACK_STATE_FOLLOW = 0,         /* 正常压线 PD 循迹 */
    TRACK_STATE_CORNER_ADVANCE,     /* 拐角前冲，把旋转中心送到拐角上方 */
    TRACK_STATE_SHARP_TURN,         /* 盲转避开旧线后扫线对中 */
    TRACK_STATE_LOST_RECOVER,       /* 丢线后原地回正 */
    TRACK_STATE_BLIND_STRAIGHT      /* 虚线空白区直线盲走 */
} Track_State_e;

/* 循迹算法参数 */
typedef struct {
    float max_speed;                /* 自动循迹转速上限 */
    float base_vx;                  /* 居中前进速度，单位 脉冲/10ms */
    float min_vx;                   /* 大偏差时的保留前冲速度 */
    float recover_vw;               /* 丢线回正与急转角速度 */
    int32_t kp_milli;               /* 比例系数 x1000 */
    int32_t kd_milli;               /* 微分系数 x1000 */
    uint16_t corner_flag_timeout;   /* 外侧拐角标记超时拍数 */
    uint8_t corner_clear_ticks;     /* 中间探头连续居中清标记拍数 */
    float corner_advance_pulses;    /* 拐角前冲脉冲数，0=立即急转 */
    float blind_turn_pulses;        /* 急转初期忽略旧线的盲转脉冲数 */
    uint8_t sharp_turn_en;          /* 1=启用外侧标记急转弯 */
    uint8_t loss_recover_en;        /* 1=启用丢线记忆回正 */
} Track_Config_t;

/* 循迹单拍输出 */
typedef struct {
    float vx;                       /* 前后速度，向前为正 */
    float vw;                       /* 旋转角速度，左转为正 */
    int32_t err;                    /* 当前偏差，0.1mm，正值表示线在左侧 */
    int32_t last_valid_err;         /* 丢线前最后一次有效偏差 */
    int8_t corner_flag;             /* 拐角标记: -1=左拐, +1=右拐, 0=无 */
    Track_State_e state;            /* 当前循迹子状态 */
} Track_Output_t;

/** @brief 填充实车标定好的默认循迹参数 */
void Alg_Track_Get_Default_Config(Track_Config_t *cfg);

/** @brief 初始化底层循迹模块 */
void Alg_Track_Init(void);

/** @brief 清零底层循迹状态与记忆偏差 */
void Alg_Track_Reset(void);

/** @brief 暂停停车时清零前进缓加速斜坡，保证重新起步平稳不冲车 */
void Alg_Track_Reset_Ramp(void);

/** @brief 主动触发一次“前冲 + 盲转扫线”动作（用于三岔变道） */
void Alg_Track_Start_Turn(int8_t spin_dir, float adv_pulses, float blind_pulses);

/** @brief 返回 1 表示正在执行转弯或丢线回正动作 */
uint8_t Alg_Track_Is_Busy(void);

/** @brief 底层循迹单拍解算，输出前进速度 vx 与旋转速度 vw */
void Alg_Track_Step(uint8_t mask,
                    float fwd_delta,
                    float turn_delta,
                    const Track_Config_t *cfg,
                    Track_Output_t *out);

#endif
