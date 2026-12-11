#include "drv_grayscale.h"

static Grayscale_Data_t grayData;
static uint8_t debCnt[GRAYSCALE_CH_NUM];
static uint8_t enabled = 0U;

static void sync_fields(uint8_t mask)
{
    uint8_t cnt = 0U;

    grayData.mask = mask;
    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++) {
        uint8_t bit = (uint8_t)(1U << (((uint8_t)GRAYSCALE_CH_NUM - 1U) - i));
        if ((mask & bit) != 0U) {
            grayData.ch[i] = 1U;
            cnt++;
        } else {
            grayData.ch[i] = 0U;
        }
    }
    grayData.active_cnt = cnt;
}

static uint8_t to_black_mask(uint8_t rawLevel)
{
    if (DRV_GRAYSCALE_BLACK_LEVEL == 1U) {
        return (uint8_t)(rawLevel & GRAYSCALE_MASK_ALL);
    }
    return (uint8_t)((~rawLevel) & GRAYSCALE_MASK_ALL);
}

void Drv_Grayscale_Deinit(void)
{
    enabled = 0U;
    grayData.raw_level_mask = 0U;
    grayData.raw_black_mask = 0U;
    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++) {
        debCnt[i] = 0U;
    }
    sync_fields(0U);
}

/** @brief 启动 5 路灰度采样并读取首帧黑线掩码 */
void Drv_Grayscale_Init(void)
{
    uint8_t raw;
    uint8_t blk;

    Drv_Grayscale_Deinit();
    raw = Bsp_Grayscale_Read_Raw_Mask();
    blk = to_black_mask(raw);
    grayData.raw_level_mask = raw;
    grayData.raw_black_mask = blk;
    sync_fields(blk);
    enabled = 1U;
}

/** @brief 10ms 灰度采样与消抖更新，连续确认后刷新有效掩码 */
void Drv_Grayscale_Update(void)
{
    uint8_t raw;
    uint8_t blk;
    uint8_t next;

    if (enabled == 0U) {
        return;
    }

    raw = Bsp_Grayscale_Read_Raw_Mask();
    blk = to_black_mask(raw);
    next = grayData.mask;
    grayData.raw_level_mask = raw;
    grayData.raw_black_mask = blk;

    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++) {
        uint8_t bit = (uint8_t)(1U << (((uint8_t)GRAYSCALE_CH_NUM - 1U) - i));
        if (((blk ^ grayData.mask) & bit) == 0U) {
            debCnt[i] = 0U;
        } else if (DRV_GRAYSCALE_DEBOUNCE_TICKS <= 1U || ++debCnt[i] >= DRV_GRAYSCALE_DEBOUNCE_TICKS) {
            next = (uint8_t)((next & (uint8_t)(~bit)) | (blk & bit));
            debCnt[i] = 0U;
        }
    }

    if (next != grayData.mask) {
        sync_fields(next);
    }
}

void Drv_Grayscale_Get_Data(Grayscale_Data_t *outData)
{
    if (outData != 0) {
        *outData = grayData;
    }
}
