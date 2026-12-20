#ifndef CHASSIS_ARM_COMBINED_APP_TRACK_CONFIG_H
#define CHASSIS_ARM_COMBINED_APP_TRACK_CONFIG_H

/* ============================================================================
 * 第一部分：比赛快速配置区（改场边颜色、选路线、开关终点动作只改这里）
 * ============================================================================ */

/* 场边颜色定义（红方与蓝方左右完全镜像） */
#define FIELD_COLOR_RED                 0U  /* 红方：从左侧入圆、逆时针绕圆 */
#define FIELD_COLOR_BLUE                1U  /* 蓝方：从右侧入圆、顺时针绕圆 */

/* 支路编号定义 */
#define ROUTE_1_ZIGZAG                  1U  /* 1 号路：折线 */
#define ROUTE_2_SQUARE                  2U  /* 2 号路：直角方波（三岔口直行） */
#define ROUTE_3_S_CURVE                 3U  /* 3 号路：S 型曲线 */

/* 默认比赛参数*/
#define DEFAULT_FIELD_COLOR             1U
#define DEFAULT_ROUTE_ID                1U

/* 切入自动模式后的发车前静止延时（10ms/拍，100U = 1.0 秒） */
#define AUTO_START_DELAY_TICKS          100U

/* 终点 ⊥ 放块动作总开关：
 *   1U = 到达终点横杠后执行「停 1s -> 倒车 -> 转 180 度 -> 向前纠偏 -> 倒车进区 -> 停稳松爪 -> 前进脱离」
 *   0U = 到达终点横杠后直接停车并张开夹爪（方便单独调试循迹时跳过转圈）
 */
#define ENABLE_FINISH_TURN_AND_PLACE    1U


/* ============================================================================
 * 第二部分：各赛道阶段里程与速度调参区（单位已标注，均基于实车标定）
 * ============================================================================ */

/* 通用事件连续消抖确认拍数（10ms/拍，用于三岔/分岔/虚线/终点判定） */
#define TRACK_EVENT_CONFIRM_TICKS       2U

/* 1. 起跑区与三岔路口 */
#define FORK_DETECT_MIN_MM              80.0f   /* 出发至少走多少后才允许识别三岔横杠 */
#define FORK_ROUTE2_STRAIGHT_MM         60.0f   /* 2 号路直行跨过三岔横杠的距离 (mm) */

/* 2. 三条支路切换至入圆前的最小行驶里程 (mm) */
#define ROUTE1_BRANCH_MIN_MM            1520.0f
#define ROUTE2_BRANCH_MIN_MM            1450.0f
#define ROUTE3_BRANCH_MIN_MM            1380.0f

/* 3. 3 号路 S 型曲线专用参数 */
#define ROUTE3_BASE_RPM                 62.0f   /* 居中基础前进转速 (RPM) */
#define ROUTE3_MIN_RPM                  12.0f   /* 大偏差保留前进转速 (RPM) */
#define ROUTE3_RECOVER_RPM              62.0f   /* 丢线回正角速度 (RPM) */
#define ROUTE3_KP_MILLI                 50      /* 比例系数 x1000 */
#define ROUTE3_KD_MILLI                 70      /* 微分系数 x1000 */
#define ROUTE3_CURVE_FF_GAIN            0.0018f /* 弯道转向积分前馈增益 */
#define ROUTE3_CURVE_FF_DECAY           0.85f   /* 误差归零时前馈衰减系数 */
#define ROUTE3_CURVE_FF_MIN_RPM         (-22.0f)
#define ROUTE3_CURVE_FF_MAX_RPM         26.0f
#define ROUTE3_VW_LIMIT_RPM             95.0f   /* 叠加前馈后的转向速度上限 (RPM) */

/* 4. 入圆切线斜坡阶段 */
#define CIRCLE_APPROACH_BASE_RPM        80.0f
#define CIRCLE_APPROACH_MIN_RPM         24.0f
#define CIRCLE_APPROACH_KP_MILLI        48
#define CIRCLE_APPROACH_KD_MILLI        24
#define CIRCLE_APPROACH_JUNCTION_MM     70.0f   /* 至少行驶 70mm 后开始检测圆环分岔口 */
#define CIRCLE_APPROACH_MAX_MM          260.0f  /* 超过 260mm 兜底切入绕圆阶段（正常由圆弧分岔触发） */

/* 5. 圆环绕行一圈阶段（红蓝方独立标定，适配左右轮动力差异） */
#define CIRCLE_LENGTH_MM                503.0f  /* 圆环参考周长基准 (mm) */
#define CIRCLE_EXIT_MAX_MM              (CIRCLE_LENGTH_MM * 2.00f)  /* 绕圆超时兜底里程 */
#define CIRCLE_EXIT_MIN_YAW_PULSES      6900.0f /* 准备出圆所需的最小累计转向脉冲 */
#define CIRCLE_FF_RAMP_MM               45.0f   /* 入圆转向内倾前馈爬坡距离 (mm) */
#define CIRCLE_LOOP_KD_MILLI            0
#define CIRCLE_LOST_CREEP_RPM           18.0f   /* 圆环内短暂丢线时的缓行速度 (RPM) */
#define CIRCLE_EXIT_ARMED_FF_RPM        35.0f   /* 准备出圆后减小的转向补偿 (RPM) */
#define CIRCLE_LATERAL_VY_RATIO         0.06f   /* 绕圆时附加的侧向横移比例 */

/* 红方圆环参数（沿用已验证稳定的原标定值） */
#define RED_CIRCLE_EXIT_MIN_MM          (CIRCLE_LENGTH_MM * 1.00f)
#define RED_CIRCLE_LOOP_BASE_RPM        96.0f
#define RED_CIRCLE_LOOP_MIN_RPM         44.0f
#define RED_CIRCLE_LOOP_KP_MILLI        53
#define RED_CIRCLE_LOOP_FF_RPM          48.0f
#define RED_CIRCLE_LOOP_MAX_VW_RPM      210.0f

/* 蓝方圆环参数（低线速 + 高曲率比，避免右前轮 RF 出力饱和与外侧探头缝隙抽搐） */
#define BLUE_CIRCLE_EXIT_MIN_MM         (CIRCLE_LENGTH_MM * 0.55f)
#define BLUE_CIRCLE_LOOP_BASE_RPM       45.0f
#define BLUE_CIRCLE_LOOP_MIN_RPM        25.0f
#define BLUE_CIRCLE_LOOP_KP_MILLI       25
#define BLUE_CIRCLE_LOOP_FF_RPM         80.0f
#define BLUE_CIRCLE_LOOP_MAX_VW_RPM     110.0f
#define BLUE_CIRCLE_OUTER_GAP_TICKS     8U      /* 蓝方外侧 L1/L2 丢线宽容拍数（8 拍 = 80ms，跨过 L2-L1 探头缝隙） */
#define BLUE_CIRCLE_OUTER_GAP_VW_RPM    40.0f   /* 蓝方外侧丢线跨缝时的贴圆顺时针转向速度 (RPM) */

/* 6. 出圆切线确认阶段 */
#define CIRCLE_EXIT_COMMIT_MM           90.0f   /* 沿外侧切线直行 90mm 后进入隧道段 */
#define CIRCLE_EXIT_BASE_RPM            96.0f
#define CIRCLE_EXIT_MIN_RPM             40.0f
#define CIRCLE_EXIT_KP_MILLI            55
#define CIRCLE_EXIT_KD_MILLI            16

/* 7. 出圆至隧道段（含两次 90 度弯与隧道盲区直行保护） */
#define TUNNEL_CRUISE_RPM               125.0f  /* 常规段前进速度 (RPM) */
#define TUNNEL_RECOVER_RPM              90.0f   /* 急转与回正角速度 (RPM) */
#define TUNNEL_LIGHT_CHECK_MM           200.0f  /* 第一次弯后直行 20cm 处停等红绿灯 */
#define TUNNEL_SHADOW_END_MM            1180.0f /* 隧道阴影保护结束里程 (mm) */
#define TUNNEL_TURN_GAP_MM              600.0f  /* 两次 90 度弯之间的最小间隔里程 (mm) */
#define TUNNEL_MAX_MM                   1650.0f /* 隧道段最大兜底里程 (mm) */
#define TUNNEL_SHADOW_KP_MILLI          55
#define TUNNEL_SHADOW_KD_MILLI          25

/* 8. 两段 150mm 虚线盲走与终点识别阶段 */
#define DASHED_BLIND_RPM                115.0f  /* 虚线空白区直线盲走转速 (RPM) */
#define DASHED_MIN_GAP_MM               60.0f   /* 计为一段有效虚线空白的最小长度 (mm) */
#define DASHED_MAX_BLIND_MM             320.0f  /* 单次空白盲走最大保护距离 (mm) */

/* 9. 终点 ⊥ 自动搭建标定参数（到达 T 停 1s -> 倒车 -> 转 180 度 -> 向前找线纠偏 -> 倒车进区 -> 停稳松爪 -> 前进脱离） */
#define FINISH_ARRIVE_HOLD_TICKS        100U    /* 第 0 步：到达 T 字终点后静止停稳 1.0 秒 */
#define FINISH_BACK1_MM                 100.0f  /* 第 1 步：倒车离开横杠距离 (mm) */
#define FINISH_BACK1_RPM                45.0f   /* 第 1 步：慢速倒车速度 (RPM) */
#define FINISH_SPIN_YAW_PULSES          3600.0f /* 第 2 步：原地旋转 180 度累计转向脉冲 */
#define FINISH_SPIN_RPM                 90.0f   /* 第 2 步：原地旋转速度 (RPM) */
#define FINISH_ALIGN_FWD_MM             0.0f  /* 第 3 步：转完后向前找线纠偏距离 (mm) */
#define FINISH_ALIGN_BASE_RPM           42.0f   /* 第 3 步：向前找线纠偏基础速度 (RPM) */
#define FINISH_ALIGN_MIN_RPM            22.0f   /* 第 3 步：向前纠偏大偏差最低速度 (RPM) */
#define FINISH_ALIGN_KP_MILLI           55      /* 第 3 步：向前纠偏比例系数 x1000 */
#define FINISH_ALIGN_KD_MILLI           35      /* 第 3 步：向前纠偏微分系数 x1000 */
#define FINISH_BACK2_MM                 30.0f  /* 第 4 步：纠偏后直线倒车进搭建区距离 (mm) */
#define FINISH_BACK2_RPM                38.0f   /* 第 4 步：进区低速倒车速度 (RPM) */
#define FINISH_CLAW_OPEN_WAIT_TICKS     110U    /* 第 5 步：松爪后原地等待时间：110 拍 = 1.10 秒（对应张爪耗时 1.0 秒） */
#define FINISH_LEAVE_FWD_MM             50.0f   /* 第 6 步：松爪后纯直线前进脱离距离 (mm) */
#define FINISH_LEAVE_FWD_RPM            38.0f   /* 第 6 步：松爪后低速直线前进速度 (RPM) */
#define FINISH_STEP_PAUSE_TICKS         30U     /* 相邻动作间停稳延时：30 拍 = 0.30 秒 */

#endif /* CHASSIS_ARM_COMBINED_APP_TRACK_CONFIG_H */
