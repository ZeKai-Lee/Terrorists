#include "drv_grayscale.h"

static Grayscale_Data_t s_gray_data;
static uint8_t s_ch_debounce_cnt[GRAYSCALE_CH_NUM];
static uint8_t s_grayscale_enabled = 0U;              // 1=已使能并采集, 0=断开

/**
 * @brief  由稳定掩码刷新对外结构：mask、逐通道 ch[]、压线数 active_cnt
 * @param  stable_mask  已去抖的黑线掩码，bit4..bit0 对应 L2..R2
 * @note   关键变量：s_gray_data
 */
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

/**
 * @brief  把原始电平掩码转成"黑线=1"的掩码
 * @param  raw_level_mask  探头原始电平掩码
 * @return 黑线掩码，bits布局与原掩码一致
 * @note   关键变量：DRV_GRAYSCALE_BLACK_LEVEL决定是否取反、GRAYSCALE_MASK_ALL
 */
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

/**
 * @brief  断开并复位灰度状态，不访问 GPIO
 * @note   关键变量：s_grayscale_enabled、s_gray_data、s_ch_debounce_cnt
 */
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

/**
 * @brief  查询灰度是否已使能
 * @return 1=已使能并在采集，0=已断开
 * @note   关键变量：s_grayscale_enabled
 */
uint8_t Drv_Grayscale_Is_Enabled(void)
{
    return s_grayscale_enabled;
}

/**
 * @brief  复位后采样一次作为初值，并使能采集
 * @note   关键变量：s_grayscale_enabled、s_gray_data
 * @note   初值直接当稳定值，不走去抖
 */
void Drv_Grayscale_Init(void)
{
    Drv_Grayscale_Deinit();

    uint8_t raw_level = Bsp_Grayscale_Read_Raw_Mask();
    uint8_t black_mask = drv_grayscale_normalize_polarity(raw_level);

    s_gray_data.raw_level_mask = raw_level;
    s_gray_data.raw_black_mask = black_mask;
    drv_grayscale_sync_fields(black_mask);
    s_grayscale_enabled = 1U;
}

/**
 * @brief  采样一次并逐通道去抖，某通道连续 DRV_GRAYSCALE_DEBOUNCE_TICKS 拍一致才更新掩码
 * @note   关键变量：s_ch_debounce_cnt、s_gray_data.mask、DRV_GRAYSCALE_DEBOUNCE_TICKS
 * @note   未使能时直接返回；raw_level_mask / raw_black_mask 每拍都刷新，只有 mask 需要去抖
 */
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

/**
 * @brief  取稳定后的黑线掩码
 * @return 黑线掩码，bit4..bit0 对应 L2..R2
 * @note   关键变量：s_gray_data.mask
 */
uint8_t Drv_Grayscale_Get_Mask(void)
{
    return s_gray_data.mask;
}

/**
 * @brief  取当前压线通道数
 * @return 压线通道数 0~5
 * @note   关键变量：s_gray_data.active_cnt
 */
uint8_t Drv_Grayscale_Get_Active_Count(void)
{
    return s_gray_data.active_cnt;
}

/**
 * @brief  整体拷出灰度观测结构
 * @param  out_data  输出结构，传0直接返回
 * @note   关键变量：s_gray_data
 */
void Drv_Grayscale_Get_Data(Grayscale_Data_t *out_data)
{
    if (out_data != 0)
    {
        *out_data = s_gray_data;
    }
}