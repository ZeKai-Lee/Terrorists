#include "drv_servo.h"
#include "bsp_uart3.h"
#include "app_config.h"
#include <string.h>

static Servo_State_t s_servo_state[SERVO_MAX_ID];
static uint32_t s_ok_count = 0U;

static uint8_t s_frame_buf[24];                     /* 回传帧拼装缓冲 */
static uint8_t s_frame_idx = 0U;
static uint8_t s_in_frame = 0U;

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

static uint8_t is_ascii_digit(uint8_t ch)
{
    return (ch >= (uint8_t)'0' && ch <= (uint8_t)'9') ? 1U : 0U;
}

static uint8_t buf_append_char(char *buf, uint16_t cap, uint16_t *pos, char c)
{
    if (*pos >= cap)
    {
        return 0U;
    }
    buf[(*pos)++] = c;
    return 1U;
}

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

void Drv_Servo_Init(void)
{
    memset(s_servo_state, 0, sizeof(s_servo_state));
    s_ok_count = 0U;
    s_frame_idx = 0U;
    s_in_frame = 0U;
    BSP_UART3_Init();
}

uint8_t Drv_Servo_IsTxReady(void)
{
    return BSP_UART3_IsTxReady();
}

static uint8_t servo_uart_send(const uint8_t *data, uint16_t len)
{
#if (APP_SERVO_USE_DMA_TX != 0U)
    return BSP_UART3_SendDMA(data, len);
#else
    return BSP_UART3_SendBlocking(data, len);
#endif
}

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

uint8_t Drv_Servo_MoveSync4(const uint16_t pwm[4], uint16_t time_ms)
{
    return Drv_Servo_MoveSync(pwm, 4U, time_ms);
}

uint8_t Drv_Servo_ReleaseTorque(uint8_t id)
{
    return send_short_id_cmd(id, "PULK!");
}

uint8_t Drv_Servo_RestoreTorque(uint8_t id)
{
    return send_short_id_cmd(id, "PULR!");
}

uint8_t Drv_Servo_RequestPos(uint8_t id)
{
    return send_short_id_cmd(id, "PRAD!");
}

uint16_t Drv_Servo_AngleToPwm(uint16_t angle_deg)
{
    if (angle_deg > 270U)
    {
        angle_deg = 270U;
    }
    return (uint16_t)(SERVO_PWM_MIN + ((uint32_t)angle_deg * (SERVO_PWM_MAX - SERVO_PWM_MIN)) / 270U);
}

uint8_t Drv_Servo_GetState(uint8_t id, Servo_State_t *out_state)
{
    if (id >= SERVO_MAX_ID || out_state == NULL)
    {
        return 0U;
    }
    *out_state = s_servo_state[id];
    return s_servo_state[id].valid;
}

uint32_t Drv_Servo_GetOkCount(void)
{
    return s_ok_count;
}
