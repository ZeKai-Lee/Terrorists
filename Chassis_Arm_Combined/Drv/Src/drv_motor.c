#include "drv_motor.h"
#include "main.h"
#include <string.h>

#define FB_OUT_CAP  1200.0f

static Motor_Device_t motors[Motor_NUM];
static uint8_t fbMask = 0U;          /* 丢码软接管位图: bit0=LF, bit2=RB */
static float prevTarget[Motor_NUM];
static uint8_t dropCnt[Motor_NUM];
static uint8_t recCnt[Motor_NUM];
static float lastOut[Motor_NUM];
static float goodSpd[Motor_NUM];

static const struct {
    float kp, ki, kd, maxIout;
} pidCfg[Motor_NUM] = {
    [Motor_LF] = {20.0f, 1.0f, 0.0f, 2000.0f},
    [Motor_LB] = {20.0f, 1.0f, 0.0f, 2000.0f},
    [Motor_RB] = {20.0f, 1.0f, 0.0f, 2000.0f},
    [Motor_RF] = {20.0f, 1.0f, 0.0f, 2000.0f}
};

static float absf(float x)
{
    if (x < 0.0f)
        return -x;
    return x;
}

static float clampf(float x, float lo, float hi)
{
    if (x < lo)
        return lo;
    if (x > hi)
        return hi;
    return x;
}

static uint8_t fb_watched(Motor_ID_e id) { return id == Motor_LF || id == Motor_RB; }
static uint8_t fb_on(Motor_ID_e id) { return (fbMask & (1U << id)) != 0U; }

static void fb_reset_one(Motor_ID_e id)
{
    fbMask &= (uint8_t)(~(1U << id));
    dropCnt[id] = 0U;
    recCnt[id] = 0U;
    lastOut[id] = 0.0f;
    goodSpd[id] = 0.0f;
}

static uint8_t peer_ok(float peerOut, float absPt, float absTgt)
{
    if (absf(peerOut) > FB_OUT_CAP || absPt < 0.1f)
        return 0U;
    if (absPt >= 4.0f || absf(absPt - absTgt) <= 0.5f)
        return 1U;
    return 0U;
}

/** @brief 编码器丢码接管输出：借用健康轮 PWM 与积分按转速比例估算，防止单轮飞车 */
static float fb_follow_peer(Motor_ID_e id, float target, const float wheelOut[Motor_NUM], float *ioutOut)
{
    static const Motor_ID_e peers[3] = {Motor_LB, Motor_RF, Motor_RB};
    float absTgt = absf(target);
    float dir = -1.0f, sumOut = 0.0f, sumI = 0.0f, outPwm = 0.0f, peerI = 0.0f;
    float lo = -FB_OUT_CAP, hi = 0.0f;
    uint8_t cnt = 0U;

    if (target >= 0.0f)
        dir = 1.0f;

    for (uint8_t k = 0U; k < 3U; k++) {
        Motor_ID_e peer = peers[k];
        if (k == 2U && id == Motor_RB)
            peer = Motor_LF;
        if (fb_on(peer))
            continue;
        if (id == Motor_RB && peer == Motor_LF)
            continue;
        float pt = motors[peer].target_speed;
        if (pt * target > 0.0f && peer_ok(wheelOut[peer], absf(pt), absTgt)) {
            float ratio = clampf(target / pt, 0.5f, 1.5f);
            sumOut += wheelOut[peer] * ratio;
            sumI += motors[peer].pid.Iout * ratio;
            cnt++;
        }
    }

    if (cnt > 0U) {
        outPwm = sumOut / (float)cnt;
        peerI = sumI / (float)cnt;
    } else {
        for (uint8_t k = 0U; k < 2U; k++) {
            Motor_ID_e peer = peers[k];
            float absPt = absf(motors[peer].target_speed);
            if (peer_ok(wheelOut[peer], absPt, absTgt)) {
                float ratio = clampf(absTgt / absPt, 0.5f, 1.5f);
                sumOut += absf(wheelOut[peer]) * ratio;
                sumI += absf(motors[peer].pid.Iout) * ratio;
                cnt++;
            }
        }
        if (cnt > 0U) {
            outPwm = dir * (sumOut / (float)cnt);
            peerI = dir * (sumI / (float)cnt);
        } else if (absTgt >= 10.0f) {
            outPwm = lastOut[id];
            peerI = motors[id].pid.Iout;
        }
    }

    if (target > 0.0f) {
        lo = 0.0f;
        hi = FB_OUT_CAP;
    }
    *ioutOut = clampf(peerI, lo, hi);
    return clampf(outPwm, lo, hi);
}

/** @brief 检测 LF/RB 轮编码器是否丢码并自动切入或退出软接管 */
static void fb_update(Motor_ID_e id, float target, float healthySpd)
{
    Motor_ID_e sib = Motor_LF;
    float dir = -1.0f;
    float absTgt = absf(target);
    float estDir = healthySpd;

    if (id == Motor_LF)
        sib = Motor_RB;
    if (target > 0.0f)
        dir = 1.0f;

    float curDir = motors[id].current_speed * dir;
    if (!fb_on(sib)) {
        float est;
        if (id == Motor_LF)
            est = motors[Motor_LB].current_speed + motors[Motor_RB].current_speed - motors[Motor_RF].current_speed;
        else
            est = motors[Motor_LF].current_speed + motors[Motor_RF].current_speed - motors[Motor_LB].current_speed;
        estDir = est * dir;
    }

    float prevDir = goodSpd[id] * dir;
    if (prevDir > absTgt) {
        prevDir = absTgt;
        goodSpd[id] = dir * prevDir;
    }

    if (!fb_on(id)) {
        uint8_t dropped = 0U;
        if (absTgt >= 11.0f && absf(motors[id].current_speed) <= 3.0f) {
            if (estDir >= 8.0f || prevDir >= 15.0f)
                dropped = 1U;
        }
        if (absTgt >= 11.0f && estDir >= 14.0f) {
            if (curDir < 0.35f * estDir)
                dropped = 1U;
        }
        if (absTgt >= 15.0f && prevDir >= 15.0f) {
            if (curDir < 0.40f * prevDir)
                dropped = 1U;
        }

        if (dropped) {
            dropCnt[id]++;
            if (dropCnt[id] >= 2U) {
                fbMask |= (uint8_t)(1U << id);
                recCnt[id] = 0U;
            }
        } else {
            dropCnt[id] = 0U;
            if (curDir >= 4.0f)
                goodSpd[id] = motors[id].current_speed;
        }
        return;
    }

    float ref = absTgt;
    uint8_t need = 0U;
    if (estDir >= 6.0f)
        ref = estDir;
    if (absTgt < 10.0f && estDir < 12.0f) {
        if (curDir >= 3.0f || absTgt < 8.0f)
            need = 3U;
    } else if (curDir >= 6.0f && curDir >= 0.70f * ref) {
        need = 5U;
    }

    if (need > 0U) {
        recCnt[id]++;
        if (recCnt[id] >= need) {
            fbMask &= (uint8_t)(~(1U << id));
            dropCnt[id] = 0U;
            recCnt[id] = 0U;
            goodSpd[id] = motors[id].current_speed;
        }
    } else {
        recCnt[id] = 0U;
    }
}

/** @brief 初始化四路电机硬件、编码器和速度环 PID */
void Drv_Motor_Init(void)
{
    Bsp_Motor_Init();
    fbMask = 0U;
    memset(dropCnt, 0, sizeof(dropCnt));
    memset(recCnt, 0, sizeof(recCnt));
    memset(lastOut, 0, sizeof(lastOut));
    memset(goodSpd, 0, sizeof(goodSpd));

    for (uint8_t i = 0U; i < Motor_NUM; i++) {
        motors[i].target_speed = 0.0f;
        motors[i].current_speed = 0.0f;
        PID_Init(&motors[i].pid, BSP_MAX_PWM, pidCfg[i].maxIout,
                 pidCfg[i].kp, pidCfg[i].ki, pidCfg[i].kd);
    }
}

/** @brief 设置四轮目标转速（单位 脉冲/10ms，自动限幅） */
void Drv_Motor_Set_All_Speed(float lf, float lb, float rb, float rf)
{
    motors[Motor_LF].target_speed = clampf(lf, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
    motors[Motor_LB].target_speed = clampf(lb, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
    motors[Motor_RB].target_speed = clampf(rb, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
    motors[Motor_RF].target_speed = clampf(rf, -WHEEL_SPEED_LIMIT, WHEEL_SPEED_LIMIT);
}

/** @brief 获取单轮速度；若该轮处于丢码接管，则用麦轮运动学约束反推 */
float Drv_Motor_Get_Current_Speed(Motor_ID_e id)
{
    float dir = -1.0f;

    if (id >= Motor_NUM)
        return 0.0f;
    if (!fb_on(id))
        return motors[id].current_speed;
    if (id == Motor_LF && !fb_on(Motor_RB))
        return motors[Motor_LB].current_speed + motors[Motor_RB].current_speed - motors[Motor_RF].current_speed;
    if (id == Motor_RB && !fb_on(Motor_LF))
        return motors[Motor_LF].current_speed + motors[Motor_RF].current_speed - motors[Motor_LB].current_speed;
    if (motors[id].target_speed >= 0.0f)
        dir = 1.0f;
    return dir * 0.5f * (absf(motors[Motor_LB].current_speed) + absf(motors[Motor_RF].current_speed));
}

/**
 * @brief 10ms 四轮速度闭环主循环
 * 先采样全部编码器，再按 LB->RF->RB->LF 顺序更新 PID 或丢码接管输出并下发 PWM。
 */
void Drv_Motor_Loop(void)
{
    static const Motor_ID_e order[Motor_NUM] = {Motor_LB, Motor_RF, Motor_RB, Motor_LF};
    float wheelOut[Motor_NUM] = {0.0f};

    for (uint8_t i = 0U; i < Motor_NUM; i++)
        motors[i].current_speed = Bsp_Motor_Read_Speed((Motor_ID_e)i);
    float healthySpd = 0.5f * (absf(motors[Motor_LB].current_speed) + absf(motors[Motor_RF].current_speed));

    for (uint8_t idx = 0U; idx < Motor_NUM; idx++) {
        Motor_ID_e i = order[idx];
        float target = motors[i].target_speed;
        float outPwm;

        if (target == 0.0f) {
            if (fb_watched(i))
                fb_reset_one(i);
            PID_Reset(&motors[i].pid);
            Bsp_Motor_Brake(i);
            prevTarget[i] = 0.0f;
            continue;
        }
        if (target * prevTarget[i] < 0.0f) {
            if (fb_watched(i))
                fb_reset_one(i);
            PID_Reset(&motors[i].pid);
        }
        if (fb_watched(i))
            fb_update(i, target, healthySpd);

        if (fb_on(i)) {
            float peerI = 0.0f;
            outPwm = fb_follow_peer(i, target, wheelOut, &peerI);
            PID_Reset(&motors[i].pid);
            motors[i].pid.set = target;
            motors[i].pid.fdb = Drv_Motor_Get_Current_Speed(i);
            motors[i].pid.Iout = peerI;
            motors[i].pid.out = outPwm;
        } else {
            outPwm = PID_Calc(&motors[i].pid, motors[i].current_speed, target);
            if (target > 0.0f) {
                if (motors[i].pid.Iout < 0.0f)
                    motors[i].pid.Iout = 0.0f;
                if (outPwm < 0.0f)
                    outPwm = 0.0f;
            } else {
                if (motors[i].pid.Iout > 0.0f)
                    motors[i].pid.Iout = 0.0f;
                if (outPwm > 0.0f)
                    outPwm = 0.0f;
            }
            motors[i].pid.out = outPwm;
        }

        wheelOut[i] = outPwm;
        if (fb_watched(i))
            lastOut[i] = outPwm;
        Bsp_Motor_Set_PWM(i, outPwm);
        prevTarget[i] = target;
    }
}
