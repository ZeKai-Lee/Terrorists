#include "alg_vision.h"

#include <stdint.h>

/* 搜索 0xAA 0x55 帧头并校验前 10 字节累加和 */
uint8_t alg_vision_parse(const uint8_t *buf, uint16_t len, VisionFrame_t *out)
{
    uint16_t i;
    uint8_t  k;
    uint8_t  sum;

    if (len < VISION_FRAME_LEN)
    {
        return 0;
    }

    for (i = 0; i <= (uint16_t)(len - VISION_FRAME_LEN); i++)
    {
        if (buf[i] != 0xAA || buf[i + 1] != 0x55)
        {
            continue;
        }

        sum = 0;
        for (k = 0; k < 10; k++)
        {
            sum += buf[i + k];
        }

        if (sum != buf[i + 10])
        {
            continue;
        }

        out->type  = buf[i + 2];
        out->x     = (uint16_t)buf[i + 3] | ((uint16_t)buf[i + 4] << 8);
        out->y     = (uint16_t)buf[i + 5] | ((uint16_t)buf[i + 6] << 8);
        out->conf  = buf[i + 7];
        out->light = buf[i + 8];
        out->plate = buf[i + 9];

        return 1;
    }

    return 0;
}

/* stage 1 只保留车牌，stage 2 只保留红绿灯 */
void alg_vision_filter(const VisionFrame_t *in, uint8_t stage, VisionFrame_t *out)
{
    *out = *in;

    if (stage == 1)
    {
        out->light = 0;
    }
    else if (stage == 2)
    {
        out->plate = 0;
    }
}