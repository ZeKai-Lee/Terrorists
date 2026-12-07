#include "drv_grayscale.h"

static Grayscale_Data_t s_gray_data;
static uint8_t s_ch_debounce_cnt[GRAYSCALE_CH_NUM];
static uint8_t s_grayscale_enabled = 0U;              // 1=已使能并采集, 0=断开

static void drv_grayscale_sync_fields(uint8_t stable_mask)
{
    uint8_t count = 0U;

    s_gray_data.mask = stable_mask;

    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++)
    {
        uint8_t bit_shift = (uint8_t)(((uint8_t)GRAYSCALE_CH_NUM - 1U) - i);
        if ((stable_mask & (uint8_t)(1U << bit_shift)) != 0U)
        {
            s_gray_data.ch[i] = 1U;
            count++;
        }
        else
        {
            s_gray_data.ch[i] = 0U;
        }
    }

    s_gray_data.active_cnt = count;
}

static uint8_t drv_grayscale_normalize_polarity(uint8_t raw_level_mask)
{
    uint8_t black_mask = 0U;

    if (DRV_GRAYSCALE_BLACK_LEVEL == 1U)
    {
        black_mask = (uint8_t)(raw_level_mask & GRAYSCALE_MASK_ALL);
    }
    else
    {
        black_mask = (uint8_t)((~raw_level_mask) & GRAYSCALE_MASK_ALL);
    }

    return black_mask;
}

/* 断开并复位灰度状态，不访问 GPIO */
void Drv_Grayscale_Deinit(void)
{
    s_grayscale_enabled = 0U;
    s_gray_data.raw_level_mask = 0U;
    s_gray_data.raw_black_mask = 0U;
    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++)
    {
        s_ch_debounce_cnt[i] = 0U;
    }
    drv_grayscale_sync_fields(0U);
}

uint8_t Drv_Grayscale_Is_Enabled(void)
{
    return s_grayscale_enabled;
}

void Drv_Grayscale_Init(void)
{
    Drv_Grayscale_Deinit();
    Bsp_Grayscale_Init();

    uint8_t raw_level = Bsp_Grayscale_Read_Raw_Mask();
    uint8_t black_mask = drv_grayscale_normalize_polarity(raw_level);

    s_gray_data.raw_level_mask = raw_level;
    s_gray_data.raw_black_mask = black_mask;
    drv_grayscale_sync_fields(black_mask);
    s_grayscale_enabled = 1U;
}

void Drv_Grayscale_Update(void)
{
    if (s_grayscale_enabled == 0U)
    {
        return;
    }

    uint8_t raw_level = Bsp_Grayscale_Read_Raw_Mask();
    uint8_t black_mask = drv_grayscale_normalize_polarity(raw_level);
    uint8_t next_mask = s_gray_data.mask;

    s_gray_data.raw_level_mask = raw_level;
    s_gray_data.raw_black_mask = black_mask;

    for (uint8_t i = 0U; i < (uint8_t)GRAYSCALE_CH_NUM; i++)
    {
        uint8_t bit_mask = (uint8_t)(1U << (((uint8_t)GRAYSCALE_CH_NUM - 1U) - i));
        if (((black_mask ^ s_gray_data.mask) & bit_mask) == 0U)
        {
            s_ch_debounce_cnt[i] = 0U;
        }
        else
        {
            s_ch_debounce_cnt[i]++;
            if (DRV_GRAYSCALE_DEBOUNCE_TICKS <= 1U ||
                s_ch_debounce_cnt[i] >= DRV_GRAYSCALE_DEBOUNCE_TICKS)
            {
                next_mask = (uint8_t)((next_mask & (uint8_t)(~bit_mask)) | (black_mask & bit_mask));
                s_ch_debounce_cnt[i] = 0U;
            }
        }
    }

    if (next_mask != s_gray_data.mask)
    {
        drv_grayscale_sync_fields(next_mask);
    }
}

uint8_t Drv_Grayscale_Get_Mask(void)
{
    return s_gray_data.mask;
}

uint8_t Drv_Grayscale_Get_Active_Count(void)
{
    return s_gray_data.active_cnt;
}

void Drv_Grayscale_Get_Data(Grayscale_Data_t *out_data)
{
    if (out_data != 0)
    {
        *out_data = s_gray_data;
    }
}