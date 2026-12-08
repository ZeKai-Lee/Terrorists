#include "drv_servo.h"
#include "bsp_uart3.h"
#include "app_config.h"
#include <string.h>

static Servo_State_t s_servo_state[SERVO_MAX_ID];
static uint32_t s_ok_count = 0U;

static uint8_t s_frame_buf[24];                     /* 回传帧拼装缓冲 */
static uint8_t s_frame_idx = 0U;
static uint8_t s_in_frame = 0U;

/**
 * @brief  把脉宽或时间限制到 [min_val, max_val]
 * @param  val      原始值
 * @param  min_val  下限
 * @param  max_val  上限
 * @return 限制后的值
 */
static uint16_t clamp_u16(uint16_t val, uint16_t min_val, uint16_t max_val)
{
    if (val < min_val)
    {
        return min_val;
    }
    if (val > max_val)
    {
        return max_val;
    }
    return val;
}

/**
 * @brief  判断字符是否为 ASCII 数字 '0'~'9'
 * @param  ch  待判断字符
 * @return 1=是数字，0=否
 */
static uint8_t is_ascii_digit(uint8_t ch)
{
    return (ch >= (uint8_t)'0' && ch <= (uint8_t)'9') ? 1U : 0U;
}

/**
 * @brief  向缓冲追加一个字符，容量不足则失败
 * @param  buf  目标缓冲
 * @param  cap  缓冲总容量
 * @param  pos  写位置指针，成功后自增
 * @param  c    待写入字符
 * @return 1=成功，0=容量不足
 */
static uint8_t buf_append_char(char *buf, uint16_t cap, uint16_t *pos, char c)
{
    if (*pos >= cap)
    {
        return 0U;
    }
    buf[(*pos)++] = c;
    return 1U;
}

/**
 * @brief  追加一个以 '\0' 结尾的字符串
 * @param  buf  目标缓冲
 * @param  cap  缓冲总容量
 * @param  pos  写位置指针，成功后自增
 * @param  s    待写入字符串
 * @return 1=成功，0=容量不足
 */
static uint8_t buf_append_str(char *buf, uint16_t cap, uint16_t *pos, const char *s)
{
    while (*s != '\0')
    {
        if (buf_append_char(buf, cap, pos, *s++) == 0U)
        {
            return 0U;
        }
    }
    return 1U;
}

/**
 * @brief  追加 3 位定宽十进制数，不足补 0（000~999）
 * @param  buf  目标缓冲
 * @param  cap  缓冲总容量
 * @param  pos  写位置指针，成功后自增 3
 * @param  v    待写入数值
 * @return 1=成功，0=容量不足
 */
static uint8_t buf_append_uint3(char *buf, uint16_t cap, uint16_t *pos, uint16_t v)
{
    if ((*pos + 3U) > cap)
    {
        return 0U;
    }
    buf[(*pos)++] = (char)('0' + (v / 100U) % 10U);
    buf[(*pos)++] = (char)('0' + (v / 10U) % 10U);
    buf[(*pos)++] = (char)('0' + (v % 10U));
    return 1U;
}

/**
 * @brief  追加 4 位定宽十进制数，不足补 0（0000~9999）
 * @param  buf  目标缓冲
 * @param  cap  缓冲总容量
 * @param  pos  写位置指针，成功后自增 4
 * @param  v    待写入数值
 * @return 1=成功，0=容量不足
 */
static uint8_t buf_append_uint4(char *buf, uint16_t cap, uint16_t *pos, uint16_t v)
{
    if ((*pos + 4U) > cap)
    {
        return 0U;
    }
    buf[(*pos)++] = (char)('0' + (v / 1000U) % 10U);
    buf[(*pos)++] = (char)('0' + (v / 100U) % 10U);
    buf[(*pos)++] = (char)('0' + (v / 10U) % 10U);
    buf[(*pos)++] = (char)('0' + (v % 10U));
    return 1U;
}

/**
 * @brief  拼一段舵机运动子句 #IDPxxxxTxxxx!
 * @param  buf      目标缓冲
 * @param  cap      缓冲总容量
 * @param  pos      写位置指针，成功后自增
 * @param  id       舵机 ID，1~255，占 3 位
 * @param  pwm      目标脉宽，占 4 位
 * @param  time_ms  运动时间，占 4 位
 * @return 1=成功，0=容量不足
 */
static uint8_t buf_append_move_seg(char *buf, uint16_t cap, uint16_t *pos,
                                   uint8_t id, uint16_t pwm, uint16_t time_ms)
{
    if (buf_append_char(buf, cap, pos, '#') == 0U ||
        buf_append_uint3(buf, cap, pos, id) == 0U ||
        buf_append_char(buf, cap, pos, 'P') == 0U ||
        buf_append_uint4(buf, cap, pos, pwm) == 0U ||
        buf_append_char(buf, cap, pos, 'T') == 0U ||
        buf_append_uint4(buf, cap, pos, time_ms) == 0U ||
        buf_append_char(buf, cap, pos, '!') == 0U)
    {
        return 0U;
    }
    return 1U;
}

/**
 * @brief  解析一帧完整回传：#OK! 累加计数，#IDPxxxx! 更新该 ID 的回读状态
 * @param  buf  帧起始地址（以 '#' 开头）
 * @param  len  帧长度（以 '!' 结尾）
 * @note   关键变量：s_ok_count、s_servo_state
 * @note   其余格式一律忽略，不报错
 */
static void parse_complete_frame(const uint8_t *buf, uint8_t len)
{
    if (len == 4U && buf[0] == '#' && buf[1] == 'O' && buf[2] == 'K' && buf[3] == '!')
    {
        s_ok_count++;
        return;
    }

    if (len == 10U && buf[0] == '#' && buf[4] == 'P' && buf[9] == '!')
    {
        if (is_ascii_digit(buf[1]) && is_ascii_digit(buf[2]) && is_ascii_digit(buf[3]) &&
            is_ascii_digit(buf[5]) && is_ascii_digit(buf[6]) &&
            is_ascii_digit(buf[7]) && is_ascii_digit(buf[8]))
        {
            uint16_t id = (uint16_t)(buf[1] - '0') * 100U
                        + (uint16_t)(buf[2] - '0') * 10U
                        + (uint16_t)(buf[3] - '0');

            uint16_t pos = (uint16_t)(buf[5] - '0') * 1000U
                         + (uint16_t)(buf[6] - '0') * 100U
                         + (uint16_t)(buf[7] - '0') * 10U
                         + (uint16_t)(buf[8] - '0');

            if (id < SERVO_MAX_ID)
            {
                s_servo_state[id].pos = pos;
                s_servo_state[id].last_rx_tick = BSP_UART3_GetTick();
                s_servo_state[id].valid = 1U;
            }
        }
    }
}

/**
 * @brief  清空舵机状态与拼帧状态，并启动 USART3 接收
 * @note   关键变量：s_servo_state、s_ok_count、s_frame_idx、s_in_frame
 */
void Drv_Servo_Init(void)
{
    memset(s_servo_state, 0, sizeof(s_servo_state));
    s_ok_count = 0U;
    s_frame_idx = 0U;
    s_in_frame = 0U;
    BSP_UART3_Init();
}

/**
 * @brief  查询发送通道是否空闲
 * @return 1=空闲可发，0=忙
 */
uint8_t Drv_Servo_IsTxReady(void)
{
    return BSP_UART3_IsTxReady();
}

/**
 * @brief  按编译开关选择 DMA 或阻塞方式发送
 * @param  data  数据首地址
 * @param  len   字节数
 * @return 1=成功，0=参数非法或通道忙
 * @note   关键变量：APP_SERVO_USE_DMA_TX
 */
static uint8_t servo_uart_send(const uint8_t *data, uint16_t len)
{
#if (APP_SERVO_USE_DMA_TX != 0U)
    return BSP_UART3_SendDMA(data, len);
#else
    return BSP_UART3_SendBlocking(data, len);
#endif
}

/**
 * @brief  取走 UART3 收到的字节，按 '#' 起始、'!' 结束拼帧并逐帧解析
 * @note   关键变量：s_frame_buf、s_frame_idx、s_in_frame、s_ok_count
 * @note   需 10ms 周期调用；拼帧缓冲满即丢弃当前帧重新同步
 */
void Drv_Servo_Poll(void)
{
    uint8_t rx_buf[BSP_UART3_RX_BUF_SIZE];
    uint16_t len = BSP_UART3_ReadFrame(rx_buf, sizeof(rx_buf));

    for (uint16_t i = 0U; i < len; i++)
    {
        uint8_t ch = rx_buf[i];

        if (ch == (uint8_t)'#')
        {
            s_frame_idx = 0U;
            s_frame_buf[s_frame_idx++] = ch;
            s_in_frame = 1U;
        }
        else if (s_in_frame != 0U)
        {
            if (s_frame_idx < sizeof(s_frame_buf))
            {
                s_frame_buf[s_frame_idx++] = ch;
            }
            else
            {
                s_in_frame = 0U;
                s_frame_idx = 0U;
                continue;
            }

            if (ch == (uint8_t)'!')
            {
                parse_complete_frame(s_frame_buf, s_frame_idx);
                s_in_frame = 0U;
                s_frame_idx = 0U;
            }
        }
    }
}

/**
 * @brief  发送短命令 #ID + 后缀（如 PULK!、PULR!、PRAD!）
 * @param  id      舵机 ID
 * @param  suffix  命令后缀字符串
 * @return 1=成功，0=参数非法或通道忙
 */
static uint8_t send_short_id_cmd(uint8_t id, const char *suffix)
{
    char cmd[16];
    uint16_t pos = 0U;

    if (buf_append_char(cmd, sizeof(cmd), &pos, '#') == 0U ||
        buf_append_uint3(cmd, sizeof(cmd), &pos, id) == 0U ||
        buf_append_str(cmd, sizeof(cmd), &pos, suffix) == 0U)
    {
        return 0U;
    }

    return servo_uart_send((const uint8_t *)cmd, pos);
}

/**
 * @brief  单舵机运动，帧格式 #IDPxxxxTxxxx!
 * @param  id       舵机 ID
 * @param  pwm      目标脉宽，内部夹紧到 SERVO_PWM_MIN~SERVO_PWM_MAX
 * @param  time_ms  运动时间，内部夹紧到 0~SERVO_TIME_MAX
 * @return 1=已下发，0=失败
 */
uint8_t Drv_Servo_MoveSingle(uint8_t id, uint16_t pwm, uint16_t time_ms)
{
    char cmd[24];
    uint16_t pos = 0U;

    pwm = clamp_u16(pwm, SERVO_PWM_MIN, SERVO_PWM_MAX);
    time_ms = clamp_u16(time_ms, 0U, SERVO_TIME_MAX);

    if (buf_append_move_seg(cmd, sizeof(cmd), &pos, id, pwm, time_ms) == 0U)
    {
        return 0U;
    }
    return servo_uart_send((const uint8_t *)cmd, pos);
}

/**
 * @brief  两舵机同步运动，帧格式 {G0000#ID1P..T..#ID2P..T..}
 * @param  id1      一号舵机 ID
 * @param  pwm1     一号舵机目标脉宽
 * @param  id2      二号舵机 ID
 * @param  pwm2     二号舵机目标脉宽
 * @param  time_ms  共同运动时间
 * @return 1=已下发，0=失败
 */
uint8_t Drv_Servo_MoveSync2(uint8_t id1, uint16_t pwm1,
                            uint8_t id2, uint16_t pwm2,
                            uint16_t time_ms)
{
    char cmd[48];
    uint16_t pos = 0U;

    pwm1 = clamp_u16(pwm1, SERVO_PWM_MIN, SERVO_PWM_MAX);
    pwm2 = clamp_u16(pwm2, SERVO_PWM_MIN, SERVO_PWM_MAX);
    time_ms = clamp_u16(time_ms, 0U, SERVO_TIME_MAX);

    if (buf_append_str(cmd, sizeof(cmd), &pos, "{G0000") == 0U ||
        buf_append_move_seg(cmd, sizeof(cmd), &pos, id1, pwm1, time_ms) == 0U ||
        buf_append_move_seg(cmd, sizeof(cmd), &pos, id2, pwm2, time_ms) == 0U ||
        buf_append_char(cmd, sizeof(cmd), &pos, '}') == 0U)
    {
        return 0U;
    }
    return servo_uart_send((const uint8_t *)cmd, pos);
}

/**
 * @brief  多舵机同步运动，ID 按数组下标自动编为 1..count
 * @param  pwm_arr  各路目标脉宽数组
 * @param  count    路数，1~SERVO_SYNC_MAX_CH
 * @param  time_ms  共同运动时间
 * @return 1=已下发，0=参数非法或命令超长
 * @note   关键变量：BSP_UART3_TX_BUF_SIZE（命令缓冲长度）、SERVO_SYNC_MAX_CH
 */
uint8_t Drv_Servo_MoveSync(const uint16_t *pwm_arr, uint8_t count, uint16_t time_ms)
{
    char cmd[BSP_UART3_TX_BUF_SIZE];
    uint16_t pos = 0U;

    if (pwm_arr == NULL || count == 0U || count > SERVO_SYNC_MAX_CH)
    {
        return 0U;
    }

    time_ms = clamp_u16(time_ms, 0U, SERVO_TIME_MAX);

    if (buf_append_str(cmd, sizeof(cmd), &pos, "{G0000") == 0U)
    {
        return 0U;
    }

    for (uint8_t i = 0U; i < count; i++)
    {
        uint16_t pwm = clamp_u16(pwm_arr[i], SERVO_PWM_MIN, SERVO_PWM_MAX);
        if (buf_append_move_seg(cmd, sizeof(cmd), &pos, (uint8_t)(i + 1U), pwm, time_ms) == 0U)
        {
            return 0U;
        }
    }

    if (buf_append_char(cmd, sizeof(cmd), &pos, '}') == 0U)
    {
        return 0U;
    }

    return servo_uart_send((const uint8_t *)cmd, pos);
}

/**
 * @brief  四舵机同步运动，机械臂专用封装
 * @param  pwm      4 路目标脉宽，顺序为 ID1~ID4
 * @param  time_ms  共同运动时间
 * @return 1=已下发，0=失败
 */
uint8_t Drv_Servo_MoveSync4(const uint16_t pwm[4], uint16_t time_ms)
{
    return Drv_Servo_MoveSync(pwm, 4U, time_ms);
}

/**
 * @brief  卸力，停止输出保持力矩
 * @param  id  舵机 ID
 * @return 1=已下发，0=失败
 */
uint8_t Drv_Servo_ReleaseTorque(uint8_t id)
{
    return send_short_id_cmd(id, "PULK!");
}

/**
 * @brief  恢复锁力
 * @param  id  舵机 ID
 * @return 1=已下发，0=失败
 */
uint8_t Drv_Servo_RestoreTorque(uint8_t id)
{
    return send_short_id_cmd(id, "PULR!");
}

/**
 * @brief  请求舵机回读当前位置，结果进 Drv_Servo_Poll 的解析流程
 * @param  id  舵机 ID
 * @return 1=已下发，0=失败
 */
uint8_t Drv_Servo_RequestPos(uint8_t id)
{
    return send_short_id_cmd(id, "PRAD!");
}

/**
 * @brief  角度线性映射到脉宽：0~270 度对应 500~2500us
 * @param  angle_deg  角度值，超过 270 按 270 处理
 * @return 对应脉宽
 * @note   关键变量：SERVO_PWM_MIN、SERVO_PWM_MAX
 */
uint16_t Drv_Servo_AngleToPwm(uint16_t angle_deg)
{
    if (angle_deg > 270U)
    {
        angle_deg = 270U;
    }
    return (uint16_t)(SERVO_PWM_MIN + ((uint32_t)angle_deg * (SERVO_PWM_MAX - SERVO_PWM_MIN)) / 270U);
}

/**
 * @brief  读取某 ID 最近一次回读的状态
 * @param  id         舵机 ID，须小于 SERVO_MAX_ID
 * @param  out_state  输出状态结构
 * @return 1=已有有效回读，0=无回读或参数非法
 * @note   关键变量：s_servo_state
 */
uint8_t Drv_Servo_GetState(uint8_t id, Servo_State_t *out_state)
{
    if (id >= SERVO_MAX_ID || out_state == NULL)
    {
        return 0U;
    }
    *out_state = s_servo_state[id];
    return s_servo_state[id].valid;
}

/**
 * @brief  取 #OK! 累计次数，用于判断总线通信是否正常
 * @return 累计计数
 * @note   关键变量：s_ok_count
 */
uint32_t Drv_Servo_GetOkCount(void)
{
    return s_ok_count;
}
