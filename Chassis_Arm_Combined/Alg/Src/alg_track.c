#include "alg_track.h"
#include "drv_grayscale.h"
#include "drv_motor.h"
#include <string.h>

#define TRACK_MAX_POS       430
#define TRACK_D_CLAMP       150
#define TRACK_LOSS_TICKS    3U
#define TRACK_VX_STEP       1.15f

static const int32_t probePos[GRAYSCALE_CH_NUM] = {-430, -150, 0, 150, 430};

static struct {
    Track_State_e state;
    int32_t prevErr, lastErr;
    uint8_t hasPrev, postIgnore, lossCnt, centerCnt;
    int8_t corner, spin;
    uint16_t cornerTo;
    float phaseP, lastVx, advTarget, blindTarget;
} trk;

static float absf(float v)
{
    if (v < 0.0f)
        return -v;
    return v;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

static uint8_t is_centered(uint8_t mask, int8_t spin)
{
    if ((mask & GRAYSCALE_BIT_M) != 0U)
        return 1U;
    if (spin > 0 && (mask & GRAYSCALE_BIT_R1) != 0U)
        return 1U;
    if (spin < 0 && (mask & GRAYSCALE_BIT_L1) != 0U)
        return 1U;
    return 0U;
}

/** @brief 按 5 路探头坐标算黑线中心偏差（0.1mm，正值表示线偏左） */
static void calc_err(uint8_t mask, int32_t *errOut, uint8_t *cntOut)
{
    int32_t sum = 0;
    uint8_t cnt = 0U;

    for (uint8_t i = 0U; i < GRAYSCALE_CH_NUM; i++) {
        uint8_t bit = (uint8_t)(1U << (4U - i));
        if ((mask & bit) != 0U) {
            sum += probePos[i];
            cnt++;
        }
    }
    *cntOut = cnt;
    *errOut = 0;
    if (cnt > 0U)
        *errOut = -(sum / (int32_t)cnt);
}

/* 外侧双探头压线视为拐角预判，中间稳定或超时后清除 */
static void update_corner(uint8_t mask, const Track_Config_t *cfg)
{
    uint8_t leftPair = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1;
    uint8_t rightPair = GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1;
    uint8_t leftHit = ((mask & leftPair) == leftPair) && ((mask & GRAYSCALE_BIT_R2) == 0U);
    uint8_t rightHit = ((mask & rightPair) == rightPair) && ((mask & GRAYSCALE_BIT_L2) == 0U);

    if (leftHit || rightHit) {
        trk.corner = 1;
        if (leftHit)
            trk.corner = -1;
        trk.cornerTo = cfg->corner_flag_timeout;
        trk.centerCnt = 0U;
        return;
    }

    uint8_t onlyCenter = ((mask & GRAYSCALE_BIT_M) != 0U) && ((mask & (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_R2)) == 0U);
    if (onlyCenter) {
        if (trk.centerCnt < cfg->corner_clear_ticks)
            trk.centerCnt++;
        if (trk.centerCnt >= cfg->corner_clear_ticks) {
            trk.corner = 0;
            trk.cornerTo = 0U;
        }
    } else if (trk.cornerTo > 0U) {
        trk.centerCnt = 0U;
        trk.cornerTo--;
        if (trk.cornerTo == 0U)
            trk.corner = 0;
    }
}

static void begin_turn(int8_t spin, float adv, float blind)
{
    trk.spin = -1;
    if (spin >= 0)
        trk.spin = 1;
    trk.phaseP = 0.0f;
    trk.corner = 0;
    trk.lossCnt = 0U;
    trk.cornerTo = 0U;
    trk.advTarget = adv;
    trk.blindTarget = blind;
    trk.state = TRACK_STATE_SHARP_TURN;
    if (adv > 0.0f)
        trk.state = TRACK_STATE_CORNER_ADVANCE;
}

/** @brief 填充实车标定好的默认循迹参数 */
void Alg_Track_Get_Default_Config(Track_Config_t *cfg)
{
    *cfg = (Track_Config_t){
        .max_speed = WHEEL_RPM_TO_CNT(210.0f), .base_vx = WHEEL_RPM_TO_CNT(145.0f),
        .min_vx = WHEEL_RPM_TO_CNT(10.0f), .recover_vw = WHEEL_RPM_TO_CNT(95.0f),
        .kp_milli = 60, .kd_milli = 56, .corner_flag_timeout = 60U, .corner_clear_ticks = 30U,
        .corner_advance_pulses = 650.0f, .blind_turn_pulses = 1220.0f,
        .sharp_turn_en = 1U, .loss_recover_en = 1U
    };
}

void Alg_Track_Init(void) { Alg_Track_Reset(); }
void Alg_Track_Reset(void) { memset(&trk, 0, sizeof(trk)); }

/** @brief 主动触发一次“前冲 + 盲转扫线”动作（用于三岔变道） */
void Alg_Track_Start_Turn(int8_t spinDir, float advPulses, float blindPulses)
{
    begin_turn(spinDir, advPulses, blindPulses);
}

uint8_t Alg_Track_Is_Busy(void) { return trk.state != TRACK_STATE_FOLLOW; }

/**
 * @brief 底层循迹单拍解算：完成压线 PD 纠偏、直角前冲急转和丢线回正
 * @param mask      当前 5 路灰度掩码
 * @param fwdDelta  本拍直行编码器增量
 * @param turnDelta 本拍自转编码器增量
 * @param cfg       循迹参数
 * @param out       输出底盘速度与循迹状态
 */
void Alg_Track_Step(uint8_t mask, float fwdDelta, float turnDelta,
                    const Track_Config_t *cfg, Track_Output_t *out)
{
    int32_t err = 0, dErr = 0;
    uint8_t cnt = 0U;
    float vx = 0.0f, vw = 0.0f;
    float cap = WHEEL_SPEED_LIMIT;

    if (cfg->max_speed > 0.0f && cfg->max_speed <= WHEEL_SPEED_LIMIT)
        cap = cfg->max_speed;
    float baseVx = clampf(cfg->base_vx, 0.0f, cap);
    float creep = clampf(baseVx * 0.5f, cfg->min_vx, cap);
    calc_err(mask, &err, &cnt);

    switch (trk.state) {
    case TRACK_STATE_CORNER_ADVANCE:
        trk.phaseP += fwdDelta;
        vx = creep;
        if (trk.phaseP >= trk.advTarget) {
            trk.state = TRACK_STATE_SHARP_TURN;
            trk.phaseP = 0.0f;
            vx = 0.0f;
            vw = (float)trk.spin * cfg->recover_vw;
        }
        break;

    case TRACK_STATE_SHARP_TURN:
        trk.phaseP += absf(turnDelta);
        vw = (float)trk.spin * cfg->recover_vw;
        if (trk.phaseP >= trk.blindTarget)
            vw *= 0.60f;
        if (trk.phaseP >= trk.blindTarget && is_centered(mask, trk.spin)) {
            trk.state = TRACK_STATE_FOLLOW;
            trk.postIgnore = 10U;
            trk.prevErr = err;
            trk.hasPrev = 1U;
            vw = 0.0f;
        }
        break;

    case TRACK_STATE_LOST_RECOVER: {
        uint8_t found = (cnt > 0U);
        trk.phaseP += absf(turnDelta);
        if (cfg->sharp_turn_en)
            found = is_centered(mask, trk.spin);
        if (!found) {
            vw = (float)trk.spin * cfg->recover_vw;
            break;
        }
        trk.state = TRACK_STATE_FOLLOW;
        trk.prevErr = err;
        trk.hasPrev = 1U;
        /* fall through */
    }

    default:
        if (cnt > 0U) {
            trk.lossCnt = 0U;
            trk.lastErr = err;
            if (trk.postIgnore > 0U)
                trk.postIgnore--;
            else
                update_corner(mask, cfg);
            if (trk.hasPrev)
                dErr = clamp_i32(err - trk.prevErr, -TRACK_D_CLAMP, TRACK_D_CLAMP);
            trk.prevErr = err;
            trk.hasPrev = 1U;
            vw = (float)(err * cfg->kp_milli + dErr * cfg->kd_milli) / 1000.0f;
            float rem = 1.0f - absf((float)err) / (float)TRACK_MAX_POS;
            vx = clampf(cfg->min_vx + (baseVx - cfg->min_vx) * (rem * rem), 0.0f, cap);
            break;
        }
        if (!cfg->sharp_turn_en && !cfg->loss_recover_en) {
            vx = creep;
            break;
        }
        if (trk.lossCnt < TRACK_LOSS_TICKS)
            trk.lossCnt++;
        if (trk.lossCnt < TRACK_LOSS_TICKS) {
            if (cfg->sharp_turn_en && trk.corner != 0) {
                vx = creep;
            } else if (cfg->loss_recover_en && trk.lastErr != 0) {
                vx = creep;
                vw = -0.5f * cfg->recover_vw;
                if (trk.lastErr > 0)
                    vw = 0.5f * cfg->recover_vw;
            }
        } else if (cfg->sharp_turn_en && trk.corner != 0) {
            int8_t dir = 1;
            if (trk.corner > 0)
                dir = -1;
            begin_turn(dir, cfg->corner_advance_pulses, cfg->blind_turn_pulses);
            if (trk.state == TRACK_STATE_CORNER_ADVANCE)
                vx = creep;
            else
                vw = (float)trk.spin * cfg->recover_vw;
        } else if (cfg->loss_recover_en && trk.lastErr != 0) {
            trk.lossCnt = 0U;
            trk.spin = -1;
            if (trk.lastErr > 0)
                trk.spin = 1;
            trk.phaseP = 0.0f;
            trk.state = TRACK_STATE_LOST_RECOVER;
            vw = (float)trk.spin * cfg->recover_vw;
        } else if (cfg->loss_recover_en) {
            vx = creep;
        }
        break;
    }

    if (vx > 0.0f && vx > trk.lastVx + TRACK_VX_STEP)
        vx = trk.lastVx + TRACK_VX_STEP;
    trk.lastVx = vx;
    *out = (Track_Output_t){
        .vx = vx, .vw = vw, .err = err, .last_valid_err = trk.lastErr,
        .corner_flag = trk.corner, .state = trk.state
    };
}
