#include "alg_vision.h"

#include <stdint.h>

/* 倒序搜索 0xAA 0x55 帧头并校验前 10 字节累加和，优先命中最新一帧 */
uint8_t alg_vision_parse(const uint8_t *buf, uint16_t len, VisionFrame_t *out)
{
    int32_t i;
    uint8_t k;
    uint8_t sum;

    for (i = (int32_t)len - VISION_FRAME_LEN; i >= 0; i--) {
        if (buf[i] != 0xAAU || buf[i + 1] != 0x55U) {
            continue;
        }

        sum = 0U;
        for (k = 0U; k < 10U; k++) {
            sum += buf[i + k];
        }
        if (sum != buf[i + 10]) {
            continue;
        }

        out->type  = buf[i + 2];
        out->x     = (uint16_t)buf[i + 3] | ((uint16_t)buf[i + 4] << 8);
        out->y     = (uint16_t)buf[i + 5] | ((uint16_t)buf[i + 6] << 8);
        out->conf  = buf[i + 7];
        out->light = buf[i + 8];
        out->plate = buf[i + 9];
        return 1U;
    }

    return 0U;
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