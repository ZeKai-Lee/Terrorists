#ifndef CHASSIS_ARM_COMBINED_DRV_SERVO_H
#define CHASSIS_ARM_COMBINED_DRV_SERVO_H

#include <stdint.h>

#define SERVO_MAX_ID        16U
#define SERVO_SYNC_MAX_CH   8U
#define SERVO_PWM_MIN       500U
#define SERVO_PWM_MAX       2500U
#define SERVO_TIME_MAX      9999U

typedef struct {
    uint16_t pos;          /* 最近读回的脉宽 500~2500 */
    uint32_t last_rx_tick; /* 最近回读时间戳 ms */
    uint8_t  valid;        /* 1=已有有效回读 */
} Servo_State_t;

void Drv_Servo_Init(void);
void Drv_Servo_Poll(void);
uint8_t Drv_Servo_IsTxReady(void);

uint8_t Drv_Servo_MoveSingle(uint8_t id, uint16_t pwm, uint16_t time_ms);
uint8_t Drv_Servo_MoveSync2(uint8_t id1, uint16_t pwm1,
                            uint8_t id2, uint16_t pwm2,
                            uint16_t time_ms);
uint8_t Drv_Servo_MoveSync(const uint16_t *pwm_arr, uint8_t count, uint16_t time_ms);
uint8_t Drv_Servo_MoveSync4(const uint16_t pwm[4], uint16_t time_ms);

/* 卸力 / 恢复锁力 / 回读位置 */
uint8_t Drv_Servo_ReleaseTorque(uint8_t id);
uint8_t Drv_Servo_RestoreTorque(uint8_t id);
uint8_t Drv_Servo_RequestPos(uint8_t id);

/* 0~270 度转 500~2500 脉宽 */
uint16_t Drv_Servo_AngleToPwm(uint16_t angle_deg);

uint8_t Drv_Servo_GetState(uint8_t id, Servo_State_t *out_state);
uint32_t Drv_Servo_GetOkCount(void);

#endif /* CHASSIS_ARM_COMBINED_DRV_SERVO_H */
