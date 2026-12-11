#include "app_auto_track.h"
#include "app_config.h"
#include "bsp_vision.h"
#include "drv_grayscale.h"
#include "drv_motor.h"
#include <stdlib.h>
#include <string.h>

#define MM(x)               ((x) * TRACK_DEFAULT_PULSES_PER_MM)
#define CIRC_LEN_MM         503.0f
#define TUNNEL_GAP_MM       450.0f
#define DASHED_BLIND_VX     WHEEL_RPM_TO_CNT(115.0f)

static const float routeMinMm[3] = {1520.0f, 1310.0f, 1300.0f};
static AutoTrack_Side_e curSide = APP_AUTO_TRACK_DEFAULT_SIDE;
static AutoTrack_Route_e curRoute = APP_AUTO_TRACK_DEFAULT_ROUTE;
static Track_Config_t baseCfg;

static struct {
    AutoTrack_State_e state;
    float stateP, circP, circYaw, sinceTurnP, curveFf, gapP;
    int32_t refErr;
    uint8_t forkCnt, juncCnt, exitArmed, forkSeen, turns, prevBusy, lostCnt, guardOn;
    uint8_t inBlank, gapCnt, blankCnt, lineCnt, tBarCnt;
} st;

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 连续满足 cond 达到 need 拍返回 1，否则清零 */
static uint8_t debounce(uint8_t cond, uint8_t *cnt, uint8_t need)
{
    if (!cond) {
        *cnt = 0U;
        return 0U;
    }
    if (*cnt < need)
        (*cnt)++;
    return *cnt >= need;
}

static void set_state(AutoTrack_State_e next)
{
    st.state = next;
    st.stateP = 0.0f;
    st.forkCnt = 0U;
    st.juncCnt = 0U;
    st.lostCnt = 0U;
    st.curveFf = 0.0f;
    st.refErr = 0;
}

static void enter_tunnel(void)
{
    Alg_Track_Reset();
    st.turns = 0U;
    st.prevBusy = 0U;
    st.sinceTurnP = MM(TUNNEL_GAP_MM);
    set_state(AUTO_STATE_TO_TUNNEL);
}

/** @brief S 弯多线滤波：把压线探头拆成连续几段，只留离上次偏差最近的那一段 */
static uint8_t pick_cluster(uint8_t mask, int32_t refErr)
{
    static const int32_t pos[GRAYSCALE_CH_NUM] = {-430, -150, 0, 150, 430};
    uint8_t best = mask, i = 0U;
    int32_t bestScore = 100000000;

    while (i < GRAYSCALE_CH_NUM) {
        uint8_t cur = 0U, cnt = 0U;
        int32_t sum = 0;
        while (i < GRAYSCALE_CH_NUM) {
            uint8_t bit = (uint8_t)(1U << (4U - i));
            if ((mask & bit) == 0U)
                break;
            cur |= bit;
            sum += pos[i];
            cnt++;
            i++;
        }
        if (cnt == 0U) {
            i++;
            continue;
        }
        int32_t err = -(sum / (int32_t)cnt);
        /* 优先离 refErr 近，其次离中心近，再其次压线探头多 */
        int32_t score = abs(err - refErr) * 10000 + abs(err) * 10 - (int32_t)cnt;
        if (score < bestScore) {
            bestScore = score;
            best = cur;
        }
    }
    return best;
}

/* 内外两侧同时见线，或 5 路探头出现两段分离的黑线，说明踩到圆环分岔口 */
static uint8_t is_circ_junc(uint8_t mask, uint8_t inner, uint8_t outer)
{
    uint8_t segs = 0U, prev = 0U;
    if ((mask & inner) != 0U && (mask & outer) != 0U)
        return 1U;
    for (uint8_t i = 0U; i < GRAYSCALE_CH_NUM; i++) {
        uint8_t on = (mask >> i) & 1U;
        if (on != 0U && prev == 0U)
            segs++;
        prev = on;
    }
    return segs >= 2U;
}

/** @brief 圆环分岔滤波：绕圈时只留内侧圆弧，准备出圆时只留外侧切线 */
static uint8_t filter_circ(uint8_t mask, uint8_t keepInner, uint8_t inner, uint8_t outer)
{
    uint8_t hasInner = (mask & inner) != 0U;
    uint8_t hasOuter = (mask & outer) != 0U;
    if (keepInner) {
        if (!hasInner || !is_circ_junc(mask, inner, outer))
            return mask;
        if ((mask & GRAYSCALE_BIT_M) == 0U)
            return (uint8_t)(mask & inner);
        return (uint8_t)(mask & (uint8_t)(~outer));
    }
    uint8_t tangent = (uint8_t)(mask & (GRAYSCALE_BIT_M | outer));
    if (!hasInner || tangent == 0U)
        return mask;
    if (hasOuter || is_circ_junc(mask, inner, outer))
        return tangent;
    return mask;
}

static void set_circ_cfg(Track_Config_t *scfg, float baseRpm, float minRpm, int32_t kp, int32_t kd)
{
    scfg->base_vx = clampf(WHEEL_RPM_TO_CNT(baseRpm), 0.0f, scfg->max_speed);
    scfg->min_vx = clampf(WHEEL_RPM_TO_CNT(minRpm), 0.0f, scfg->base_vx);
    scfg->kp_milli = kp;
    scfg->kd_milli = kd;
    scfg->sharp_turn_en = 0U;
    scfg->loss_recover_en = 0U;
}

/** @brief 虚线段单拍控制：有线按 PD 走，全白直线盲走计数，过两段空白遇 ⊥ 停车 */
static uint8_t step_dashed(uint8_t mask, uint8_t activeCnt, float fwdDelta, float turnDelta,
                           Track_Config_t *scfg, Track_Output_t *out)
{
    uint8_t bothEnds = (mask & (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_R2)) == (GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_R2);
    uint8_t isBar = (activeCnt >= 4U || bothEnds);
    if (debounce(st.gapCnt >= 2U && isBar, &st.tBarCnt, 2U)) {
        *out = (Track_Output_t){ .state = TRACK_STATE_FOLLOW };
        return 1U;
    }
    if (!st.inBlank) {
        scfg->sharp_turn_en = 0U;
        scfg->loss_recover_en = 0U;
        Alg_Track_Step(mask, fwdDelta, turnDelta, scfg, out);
        if (debounce(activeCnt == 0U, &st.blankCnt, 2U)) {
            st.inBlank = 1U;
            st.blankCnt = 0U;
            st.gapP = 0.0f;
            *out = (Track_Output_t){ .vx = DASHED_BLIND_VX, .state = TRACK_STATE_BLIND_STRAIGHT };
        }
        return 0U;
    }
    st.gapP += fwdDelta;
    *out = (Track_Output_t){ .vx = DASHED_BLIND_VX, .state = TRACK_STATE_BLIND_STRAIGHT };
    if (st.gapP >= MM(320.0f)) {
        out->vx = 0.0f;
        return 1U;
    }
    if (debounce(activeCnt > 0U, &st.lineCnt, 2U)) {
        if (st.gapP >= MM(60.0f))
            st.gapCnt++;
        st.inBlank = 0U;
        st.lineCnt = 0U;
        Alg_Track_Reset();
    }
    return 0U;
}

/** @brief 初始化自动循迹模块并设置场边与默认路线 */
void App_AutoTrack_Init(AutoTrack_Side_e side, AutoTrack_Route_e route)
{
    Alg_Track_Get_Default_Config(&baseCfg);
    App_AutoTrack_Reset();
    curSide = APP_AUTO_TRACK_DEFAULT_SIDE;
    curRoute = APP_AUTO_TRACK_DEFAULT_ROUTE;
    App_AutoTrack_Set_Side(side);
    App_AutoTrack_Set_Route(route);
}

void App_AutoTrack_Reset(void)
{
    memset(&st, 0, sizeof(st));
    st.state = APP_AUTO_TRACK_START_STATE;
    Alg_Track_Reset();
}

void App_AutoTrack_Set_Side(AutoTrack_Side_e side) { if (side <= AUTO_TRACK_SIDE_BLUE) curSide = side; }
void App_AutoTrack_Set_Route(AutoTrack_Route_e r) { if (r >= AUTO_TRACK_ROUTE_1 && r <= AUTO_TRACK_ROUTE_3) curRoute = r; }
AutoTrack_Route_e App_AutoTrack_Get_Route(void) { return curRoute; }
AutoTrack_State_e App_AutoTrack_Get_State(void) { return st.state; }

/**
 * @brief 自动阶段视觉挂接点：起步按车牌选路线，出圆切红绿灯模式，隧道遇红黄灯停等
 * @return 1 表示红黄灯暂停底盘，0 表示正常放行
 */
uint8_t App_AutoTrack_VisionStep(void)
{
    uint8_t hold = 0U;
#if (VISION_AUTO_HOOKS != 0U)
    VisionFrame_t vis;
    uint8_t stage = bsp_vision_get_stage();
    bsp_vision_get_filtered(stage, &vis);

    /* 1. 起步段：收到车牌号 1/2/3 自动切换支路 */
    if (st.state == AUTO_STATE_LEAVE_START) {
        if (vis.plate >= AUTO_TRACK_ROUTE_1 && vis.plate <= AUTO_TRACK_ROUTE_3)
            curRoute = (AutoTrack_Route_e)vis.plate;
    }
    /* 2. 出圆进隧道前：切到红绿灯识别模式 */
    if (stage == 1U) {
        if (st.state == AUTO_STATE_CIRCLE_EXIT || st.state == AUTO_STATE_TO_TUNNEL) {
            bsp_vision_set_stage(2U);
            for (uint8_t i = 0U; i < 3U; i++)
                bsp_vision_send_cmd(2U);
        }
    }
    /* 3. 隧道段：红灯(1)或黄灯(3)暂停前进 */
    if (st.state == AUTO_STATE_TO_TUNNEL) {
        if (vis.light == 1U || vis.light == 3U)
            hold = 1U;
    }
#endif
    return hold;
}

/**
 * @brief 比赛全流程自动循迹状态机，10ms 调用一次
 * 按 起步->三岔->支路->入圆->绕圆->出圆->隧道->虚线->终点停车 推进。
 */
void App_AutoTrack_Step_10ms(uint8_t mask, uint8_t activeCnt, float fwdDelta, float turnDelta,
                             App_AutoTrack_Output_t *out)
{
    uint8_t innerLeft = (curSide == AUTO_TRACK_SIDE_RED);
    uint8_t inner = GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1;
    uint8_t outer = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1;
    int8_t ccw = -1;
    uint8_t effMask = mask;
    Track_Config_t scfg = baseCfg;
    Track_Output_t tout;
    float vyCmd = 0.0f;

    if (innerLeft) {
        inner = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_L1;
        outer = GRAYSCALE_BIT_R2 | GRAYSCALE_BIT_R1;
        ccw = 1;
    }
    st.stateP += fwdDelta;

    switch (st.state) {
    case AUTO_STATE_LEAVE_START: {
        uint8_t tri = GRAYSCALE_BIT_L2 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R2;
        uint8_t hitFork = (activeCnt >= 4U || (mask & tri) == tri);
        scfg.sharp_turn_en = 0U;
        if (debounce(hitFork && st.stateP >= MM(40.0f), &st.forkCnt, 2U)) {
            st.forkSeen = 1U;
            set_state(AUTO_STATE_FORK_DISPATCH);
            if (curRoute == AUTO_TRACK_ROUTE_1)
                Alg_Track_Start_Turn(ccw, scfg.corner_advance_pulses, scfg.blind_turn_pulses);
            else if (curRoute == AUTO_TRACK_ROUTE_3)
                Alg_Track_Start_Turn((int8_t)(-ccw), scfg.corner_advance_pulses, scfg.blind_turn_pulses);
        }
        Alg_Track_Step(effMask, fwdDelta, turnDelta, &scfg, &tout);
        break;
    }

    case AUTO_STATE_FORK_DISPATCH:
        if (curRoute == AUTO_TRACK_ROUTE_2) {
            uint8_t mid = (uint8_t)(mask & (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1));
            scfg.sharp_turn_en = 0U;
            if (mid != 0U)
                effMask = mid;
        }
        Alg_Track_Step(effMask, fwdDelta, turnDelta, &scfg, &tout);
        if (curRoute == AUTO_TRACK_ROUTE_2) {
            if (st.stateP >= MM(60.0f))
                set_state(AUTO_STATE_ROUTE_BRANCH);
        } else if (!Alg_Track_Is_Busy()) {
            set_state(AUTO_STATE_ROUTE_BRANCH);
        }
        break;

    case AUTO_STATE_ROUTE_BRANCH:
        if (curRoute == AUTO_TRACK_ROUTE_3) {
            effMask = pick_cluster(mask, st.refErr);
            scfg.base_vx = WHEEL_RPM_TO_CNT(62.0f);
            scfg.min_vx = WHEEL_RPM_TO_CNT(12.0f);
            scfg.recover_vw = WHEEL_RPM_TO_CNT(62.0f);
            scfg.kp_milli = 50;
            scfg.kd_milli = 60;
            scfg.sharp_turn_en = 0U;
        }
        Alg_Track_Step(effMask, fwdDelta, turnDelta, &scfg, &tout);
        if (curRoute == AUTO_TRACK_ROUTE_3) {
            if (effMask != 0U)
                st.refErr = tout.err;
            if (tout.state != TRACK_STATE_FOLLOW) {
                st.curveFf = 0.0f;
            } else {
                if (tout.err == 0)
                    st.curveFf *= 0.85f;
                else if ((float)tout.err * st.curveFf < 0.0f)
                    st.curveFf = 0.0f;
                else
                    st.curveFf = clampf(st.curveFf + (float)tout.err * 0.0018f,
                                        -WHEEL_RPM_TO_CNT(22.0f), WHEEL_RPM_TO_CNT(26.0f));
                tout.vw = clampf(tout.vw + st.curveFf, -WHEEL_RPM_TO_CNT(95.0f), WHEEL_RPM_TO_CNT(95.0f));
            }
        }
        if (!Alg_Track_Is_Busy() && st.stateP >= MM(routeMinMm[curRoute - 1U]))
            set_state(AUTO_STATE_CIRCLE_APPROACH);
        break;

    case AUTO_STATE_CIRCLE_APPROACH: {
        uint8_t cusp = GRAYSCALE_BIT_R2;
        if (innerLeft)
            cusp = GRAYSCALE_BIT_L2;
        set_circ_cfg(&scfg, 80.0f, 24.0f, 48, 24);
        scfg.loss_recover_en = 1U;
        if ((mask & cusp) != 0U && (mask & (GRAYSCALE_BIT_M | outer)) != 0U)
            effMask = (uint8_t)(mask & (uint8_t)(~cusp));
        Alg_Track_Step(effMask, fwdDelta, turnDelta, &scfg, &tout);
        uint8_t hitJunc = debounce(st.stateP >= MM(70.0f) && is_circ_junc(effMask, inner, outer), &st.juncCnt, 2U);
        if (hitJunc || st.stateP >= MM(150.0f)) {
            st.guardOn = hitJunc;
            st.circP = 0.0f;
            st.circYaw = 0.0f;
            st.exitArmed = 0U;
            set_state(AUTO_STATE_CIRCLE_LOOP);
        }
        break;
    }

    case AUTO_STATE_CIRCLE_LOOP:
        st.circP += fwdDelta;
        st.circYaw += (float)ccw * turnDelta;
        if (st.circP >= MM(CIRC_LEN_MM * 1.35f) && st.circYaw >= 7100.0f)
            st.exitArmed = 1U;
        if (!st.exitArmed) {
            if (!st.guardOn || st.circP >= MM(20.0f))
                effMask = filter_circ(mask, 1U, inner, outer);
        } else {
            effMask = filter_circ(mask, 0U, inner, outer);
            if (debounce((mask & outer) != 0U, &st.juncCnt, 2U))
                set_state(AUTO_STATE_CIRCLE_EXIT);
            else if (st.circP >= MM(CIRC_LEN_MM * 2.00f))
                enter_tunnel();
        }
        set_circ_cfg(&scfg, 96.0f, 44.0f, 53, 0);
        Alg_Track_Step(effMask, fwdDelta, turnDelta, &scfg, &tout);
        if (activeCnt == 0U) {
            tout.vx = WHEEL_RPM_TO_CNT(18.0f);
            tout.vw = -scfg.recover_vw;
            if (tout.last_valid_err >= 0)
                tout.vw = scfg.recover_vw;
        } else {
            float scale = clampf(st.circP / MM(45.0f), 0.0f, 1.0f);
            float ffRpm = 65.0f;
            if (st.exitArmed)
                ffRpm = 35.0f;
            tout.vw = clampf(tout.vw + (float)ccw * WHEEL_RPM_TO_CNT(ffRpm) * scale,
                             -scfg.max_speed, scfg.max_speed);
        }
        vyCmd = clampf(tout.vw * 0.06f, -baseCfg.max_speed * 0.5f, baseCfg.max_speed * 0.5f);
        break;

    case AUTO_STATE_CIRCLE_EXIT:
        effMask = filter_circ(mask, 0U, inner, outer);
        set_circ_cfg(&scfg, 96.0f, 40.0f, 55, 16);
        Alg_Track_Step(effMask, fwdDelta, turnDelta, &scfg, &tout);
        if (activeCnt == 0U) {
            tout.vx = scfg.min_vx;
            tout.vw = 0.0f;
        }
        if (st.stateP >= MM(90.0f))
            enter_tunnel();
        break;

    case AUTO_STATE_TO_TUNNEL: {
        uint8_t busyNow = 0U, forceStr = 0U;
        st.sinceTurnP += fwdDelta;
        scfg.base_vx = WHEEL_RPM_TO_CNT(125.0f);
        scfg.recover_vw = WHEEL_RPM_TO_CNT(90.0f);
        if (!st.prevBusy) {
            if (st.turns == 0U && st.stateP >= MM(320.0f))
                st.turns = 1U;
            if (st.turns == 1U && st.stateP < MM(1180.0f)) {
                uint8_t center = (uint8_t)(mask & (GRAYSCALE_BIT_L1 | GRAYSCALE_BIT_M | GRAYSCALE_BIT_R1));
                scfg.sharp_turn_en = 0U;
                scfg.loss_recover_en = 0U;
                scfg.base_vx = DASHED_BLIND_VX;
                scfg.kp_milli = 45;
                scfg.kd_milli = 28;
                if (activeCnt == 0U || activeCnt >= 4U)
                    forceStr = 1U;
                else if (center == 0U && st.stateP >= MM(650.0f))
                    forceStr = 1U;
                if (forceStr)
                    effMask = 0U;
                else if (center != 0U)
                    effMask = center;
            }
        }
        Alg_Track_Step(effMask, fwdDelta, turnDelta, &scfg, &tout);
        if (tout.state == TRACK_STATE_CORNER_ADVANCE || tout.state == TRACK_STATE_SHARP_TURN)
            busyNow = 1U;
        uint8_t darkNow = (activeCnt == 0U && !busyNow);
        if (forceStr)
            darkNow = 0U;
        if (debounce(darkNow, &st.lostCnt, 8U) && st.turns >= 1U) {
            if (tout.corner_flag == 0)
                forceStr = 1U;
        }
        if (forceStr) {
            Alg_Track_Reset();
            st.prevBusy = 0U;
            busyNow = 0U;
            tout.vx = DASHED_BLIND_VX;
            tout.vw = 0.0f;
        }
        if (st.prevBusy && !busyNow) {
            if (st.sinceTurnP >= MM(TUNNEL_GAP_MM)) {
                st.turns++;
                st.sinceTurnP = 0.0f;
            }
        }
        st.prevBusy = busyNow;
        if (!busyNow && st.turns >= 2U)
            set_state(AUTO_STATE_DASHED_LINE);
        else if (st.stateP >= MM(1650.0f))
            set_state(AUTO_STATE_DASHED_LINE);
        break;
    }

    case AUTO_STATE_DASHED_LINE:
        if (step_dashed(mask, activeCnt, fwdDelta, turnDelta, &scfg, &tout)) {
            Alg_Track_Reset();
            set_state(AUTO_STATE_FINISH_STOP);
        }
        break;

    default:
        tout = (Track_Output_t){ .state = TRACK_STATE_FOLLOW };
        break;
    }

    *out = (App_AutoTrack_Output_t){
        .fsmState = st.state, .forkSeen = st.forkSeen,
        .finished = (st.state == AUTO_STATE_FINISH_STOP),
        .vx = tout.vx, .vy = vyCmd, .vw = tout.vw, .maxSpeed = baseCfg.max_speed
    };
}
