#include "drv_grayscale.h"

static Grayscale_Data_t s_gray_data;
static uint8_t s_deb_cnt[GRAYSCALE_CH_NUM];
static uint8_t s_en = 0U;

static void sync_fields(uint8_t mask)
{
    uint8_t cnt = 0U;

    s_gray_data.mask = mask;
    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++)
    {
        uint8_t on = (mask & (uint8_t)(1U << (((uint8_t)GRAYSCALE_CH_NUM - 1U) - i))) != 0U;
        s_gray_data.ch[i] = on ? 1U : 0U;
        if (on) cnt++;
    }
    s_gray_data.active_cnt = cnt;
}

static uint8_t to_black_mask(uint8_t raw_level)
{
    if (DRV_GRAYSCALE_BLACK_LEVEL == 1U)
        return (uint8_t)(raw_level & GRAYSCALE_MASK_ALL);
    return (uint8_t)((~raw_level) & GRAYSCALE_MASK_ALL);
}

void Drv_Grayscale_Deinit(void)
{
    s_en = 0U;
    s_gray_data.raw_level_mask = 0U;
    s_gray_data.raw_black_mask = 0U;
    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++)
        s_deb_cnt[i] = 0U;
    sync_fields(0U);
}

void Drv_Grayscale_Init(void)
{
    Drv_Grayscale_Deinit();

    uint8_t raw = Bsp_Grayscale_Read_Raw_Mask();
    uint8_t blk = to_black_mask(raw);

    s_gray_data.raw_level_mask = raw;
    s_gray_data.raw_black_mask = blk;
    sync_fields(blk);
    s_en = 1U;
}

void Drv_Grayscale_Update(void)
{
    if (s_en == 0U) return;

    uint8_t raw = Bsp_Grayscale_Read_Raw_Mask();
    uint8_t blk = to_black_mask(raw);
    uint8_t next = s_gray_data.mask;

    s_gray_data.raw_level_mask = raw;
    s_gray_data.raw_black_mask = blk;

    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++)
    {
        uint8_t bit = (uint8_t)(1U << (((uint8_t)GRAYSCALE_CH_NUM - 1U) - i));
        if (((blk ^ s_gray_data.mask) & bit) == 0U)
        {
            s_deb_cnt[i] = 0U;
        }
        else if (DRV_GRAYSCALE_DEBOUNCE_TICKS <= 1U ||
                 ++s_deb_cnt[i] >= DRV_GRAYSCALE_DEBOUNCE_TICKS)
        {
            next = (uint8_t)((next & (uint8_t)(~bit)) | (blk & bit));
            s_deb_cnt[i] = 0U;
        }
    }

    if (next != s_gray_data.mask)
        sync_fields(next);
}

void Drv_Grayscale_Get_Data(Grayscale_Data_t *out_data)
{
    if (out_data != 0) *out_data = s_gray_data;
}
