#include "drv_grayscale.h"

static Grayscale_Data_t gray_data;
static uint8_t deb_cnt[GRAYSCALE_CH_NUM];
static uint8_t enabled = 0U;

static void sync_fields(uint8_t mask)
{
    uint8_t cnt = 0U;

    gray_data.mask = mask;
    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++) {
        uint8_t bit = (uint8_t)(1U << (((uint8_t)GRAYSCALE_CH_NUM - 1U) - i));
        if ((mask & bit) != 0U) {
            gray_data.ch[i] = 1U;
            cnt++;
        } else {
            gray_data.ch[i] = 0U;
        }
    }
    gray_data.active_cnt = cnt;
}

static uint8_t to_black_mask(uint8_t raw_level)
{
    if (DRV_GRAYSCALE_BLACK_LEVEL == 1U) {
        return (uint8_t)(raw_level & GRAYSCALE_MASK_ALL);
    }
    return (uint8_t)((~raw_level) & GRAYSCALE_MASK_ALL);
}

void Drv_Grayscale_Deinit(void)
{
    enabled = 0U;
    gray_data.raw_level_mask = 0U;
    gray_data.raw_black_mask = 0U;
    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++) {
        deb_cnt[i] = 0U;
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
    gray_data.raw_level_mask = raw;
    gray_data.raw_black_mask = blk;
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
    next = gray_data.mask;
    gray_data.raw_level_mask = raw;
    gray_data.raw_black_mask = blk;

    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++) {
        uint8_t bit = (uint8_t)(1U << (((uint8_t)GRAYSCALE_CH_NUM - 1U) - i));
        if (((blk ^ gray_data.mask) & bit) == 0U) {
            deb_cnt[i] = 0U;
        } else {
            deb_cnt[i]++;
            if (DRV_GRAYSCALE_DEBOUNCE_TICKS <= 1U || deb_cnt[i] >= DRV_GRAYSCALE_DEBOUNCE_TICKS) {
                next = (uint8_t)((next & (uint8_t)(~bit)) | (blk & bit));
                deb_cnt[i] = 0U;
            }
        }
    }

    if (next != gray_data.mask) {
        sync_fields(next);
    }
}

void Drv_Grayscale_Get_Data(Grayscale_Data_t *out_data)
{
    if (out_data != 0) {
        *out_data = gray_data;
    }
}
