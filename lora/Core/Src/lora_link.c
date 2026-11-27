#include "lora_link.h"
#include "main.h"

/* ==================== 硬件配置（按遥控器原理图） ==================== */
#define LORA_BAUD       9600u

#define LORA_TX_PIN     GPIO_PIN_9      /* PA9  = USART1_TX */
#define LORA_RX_PIN     GPIO_PIN_10     /* PA10 = USART1_RX */
#define LORA_M0_PIN     GPIO_PIN_11     /* PA11 = LORA_M0 */
#define LORA_M1_PIN     GPIO_PIN_8      /* PA8  = LORA_M1 */
#define LORA_AUX_PIN    GPIO_PIN_12     /* PA12 = LORA_AUX */
#define LORA_PORT       GPIOA

/**
 * @brief 初始化 LoRa 模块：USART1 9600 8N1，M0/M1 拉低进入透明传输
 * @note  USART1 直接操作寄存器，不依赖 HAL UART 驱动
 */
void LoraLink_Init(void)
{
    GPIO_InitTypeDef gi = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    /* PA9 = USART1_TX，复用推挽 */
    gi.Pin   = LORA_TX_PIN;
    gi.Mode  = GPIO_MODE_AF_PP;
    gi.Pull  = GPIO_NOPULL;
    gi.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(LORA_PORT, &gi);

    /* PA10 = USART1_RX，上拉输入（只发不收，防悬空） */
    gi.Pin  = LORA_RX_PIN;
    gi.Mode = GPIO_MODE_INPUT;
    gi.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(LORA_PORT, &gi);

    /* M0/M1 先写低再配置成输出，避免上电毛刺 */
    HAL_GPIO_WritePin(LORA_PORT, LORA_M0_PIN | LORA_M1_PIN, GPIO_PIN_RESET);
    gi.Pin   = LORA_M0_PIN | LORA_M1_PIN;
    gi.Mode  = GPIO_MODE_OUTPUT_PP;
    gi.Pull  = GPIO_NOPULL;
    gi.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LORA_PORT, &gi);

    /* AUX 输入（模块忙闲指示，本工程不用） */
    gi.Pin  = LORA_AUX_PIN;
    gi.Mode = GPIO_MODE_INPUT;
    gi.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(LORA_PORT, &gi);

    /* 重新配置 USART1：BRR = PCLK2 / 波特率（OVER8=0） */
    USART1->CR1 = 0;
    USART1->CR2 = 0;
    USART1->CR3 = 0;
    USART1->BRR = (uint16_t)((HAL_RCC_GetPCLK2Freq() + LORA_BAUD / 2u) / LORA_BAUD);
    USART1->CR1 = USART_CR1_TE | USART_CR1_UE;
}

/**
 * @brief 阻塞发送一帧（8 字节 @9600 约 8.3ms）
 */
void LoraLink_Send(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        while ((USART1->SR & USART_SR_TXE) == 0) { }
        USART1->DR = data[i];
    }
    while ((USART1->SR & USART_SR_TC) == 0) { }
}

/**
 * @brief  检查 LoRa 模块是否空闲（AUX 为高电平表示可接收新数据）
 * @retval 1=空闲可发，0=模块正忙
 */
uint8_t LoraLink_IsReady(void)
{
    if (HAL_GPIO_ReadPin(LORA_PORT, LORA_AUX_PIN) == GPIO_PIN_SET)
    {
        return 1;
    }
    return 0;
}