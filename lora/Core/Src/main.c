/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 遥控器固件
  *                   左摇杆 → LoRa 8 字节帧，OLED 显示电池电量
  ******************************************************************************
  * @attention
  *
  * 按键和右摇杆不使用；只有左摇杆参与控制。
  * LoRa：USART1（PA9=TX, PA10=RX, 9600），M0=PA11, M1=PA8, AUX=PA12
  * 摇杆：PA0 = 前后轴，PA1 = 左右轴
  * 电池：PA7 = ADC1_IN7，分压比 2:1
  * OLED：软件 I2C，SCL=PB6，SDA=PB7
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"
#include "lora_link.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* ==================== 可调参数 ==================== */
#define FRAME_LEN           8
#define FRAME_PERIOD_MS     40      /* 25Hz：LoRa 默认空中速率下不丢帧 */

/* 左摇杆 ADC 通道：PA0 / PA1 */
#define AXIS_FWD_CH         0       /* 前后轴 */
#define AXIS_LR_CH          1       /* 左右轴 */

/* 电池采样：PA7 = ADC1_IN7，(R1+R2)/R2 = 2 */
#define BAT_ADC_CH          7
#define BAT_DIV_NUM         2
#define BAT_DIV_DEN         1

#define JOY_SAMPLES         16
#define JOY_DZ_IN           25      /* 进入死区（Q10，约 2.4% 行程） */
#define JOY_DZ_OUT          15      /* 离开死区（带回差） */
#define JOY_EMA_SLOW        28
#define JOY_EMA_FAST        90
#define JOY_JUMP            200     /* 单帧变化超过该值切快速滤波 */

typedef struct {
    uint16_t avg;
} axis_t;

static axis_t   s_ax[2];
static int16_t  s_center[2];        /* 上电零点 */
static const uint8_t AX_CH[2] = { AXIS_FWD_CH, AXIS_LR_CH };

static int16_t  joy_span[2] = { 1200, 1200 };  /* 单边满量程，随实测自适应 */
static int32_t  joy_ema[2];
static uint8_t  joy_active;
static uint8_t  joy_out[2] = { 128, 128 };

static uint8_t  frame[FRAME_LEN];
static uint8_t  s_seq;

/* OLED 刷新状态 */
static uint32_t s_tDisp   = 0;
static uint32_t s_tPage   = 0;
static uint8_t  s_flushing = 0;
static uint32_t s_mvAvg   = 0;
static int16_t  s_pctDisp = -1;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void AppAdc_Init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
 * @brief 裸机 ADC 单次转换（轮询），返回 0..4095
 */
static uint16_t adc_read(uint8_t ch)
{
    ADC1->SQR1 = 0;                 /* 规则序列长度 = 1 */
    ADC1->SQR3 = ch;
    ADC1->SR   = 0;                 /* 清 EOC */
    ADC1->CR2 |= ADC_CR2_SWSTART;

    uint32_t guard = 20000;
    while (((ADC1->SR & ADC_SR_EOC) == 0) && --guard) { }
    return (uint16_t)ADC1->DR;      /* 读 DR 清 EOC */
}

/**
 * @brief 采集两轴各 16 次取平均
 */
static void axis_poll(void)
{
    for (uint8_t i = 0; i < 2; i++) {
        uint32_t sum = 0;
        for (uint8_t k = 0; k < JOY_SAMPLES; k++) {
            sum += adc_read(AX_CH[i]);
        }
        s_ax[i].avg = (uint16_t)(sum / JOY_SAMPLES);
    }
}

static uint32_t isqrt32(uint32_t v)
{
    uint32_t r = 0, b = 1u << 30;
    while (b > v) b >>= 2;
    while (b) {
        if (v >= r + b) { v -= r + b; r = (r >> 1) + b; }
        else r >>= 1;
        b >>= 2;
    }
    return r;
}

/**
 * @brief 自适应滤波 + 圆形死区 + 归一化，输出 0..255（0x80 居中）
 */
static void joy_process(void)
{
    /* 1) 自适应 EMA：慢速重滤波消抖，快速低延迟 */
    for (uint8_t i = 0; i < 2; i++) {
        int32_t dev = ((int32_t)s_ax[i].avg - s_center[i]) * 64;
        int32_t d   = dev - joy_ema[i];
        int32_t a   = (d > (JOY_JUMP * 64) || d < -(JOY_JUMP * 64)) ? JOY_EMA_FAST : JOY_EMA_SLOW;
        joy_ema[i] += (d * a) >> 8;

        /* 量程只增不减：推到底的实际行程会被记下来 */
        int32_t ad = joy_ema[i] / 64;
        if (ad < 0) ad = -ad;
        if (ad > joy_span[i] && ad < 2500) joy_span[i] = (int16_t)ad;
    }

    /* 2) 圆形死区 + 幅度重映射 */
    int32_t x = joy_ema[0] / 64;
    int32_t y = joy_ema[1] / 64;

    int32_t nx = (x * 1024) / joy_span[0];
    int32_t ny = (y * 1024) / joy_span[1];
    if (nx >  1024) nx =  1024;
    if (nx < -1024) nx = -1024;
    if (ny >  1024) ny =  1024;
    if (ny < -1024) ny = -1024;

    uint32_t mag = isqrt32((uint32_t)(nx * nx + ny * ny));
    int32_t  dz  = joy_active ? JOY_DZ_OUT : JOY_DZ_IN;

    int32_t ox = 0, oy = 0;
    if ((int32_t)mag > dz) {
        joy_active = 1;
        int32_t k = ((int32_t)mag - dz) * 1024 / (1024 - dz);
        if (k > 1024) k = 1024;
        ox = nx * k / (int32_t)mag;
        oy = ny * k / (int32_t)mag;
    } else {
        joy_active = 0;
    }

    joy_out[0] = (uint8_t)(128 + ox * 127 / 1024);
    joy_out[1] = (uint8_t)(128 + oy * 127 / 1024);
}

/**
 * @brief 组 8 字节帧：AA | 按键 | 序号 | 前后 | 左右 | 右X | 右Y | 异或
 * @note  按键和右摇杆固定为“无动作”，车上会忽略
 */
static void frame_build(void)
{
    frame[0] = 0xAA;
    frame[1] = 0x00;
    frame[2] = s_seq++;

    frame[3] = joy_out[0];      /* 左摇杆前后（上推变小） */
    frame[4] = joy_out[1];      /* 左摇杆左右（左推变大） */

    frame[5] = 128;             /* 右摇杆不用 */
    frame[6] = 128;

    frame[7] = 0;
    for (uint8_t i = 0; i < 7; i++) frame[7] ^= frame[i];
}

/**
 * @brief 电池电压（mV）
 */
static uint32_t bat_mv(void)
{
    uint32_t sum = 0;
    for (uint8_t i = 0; i < 16; i++) {
        sum += adc_read(BAT_ADC_CH);
    }
    return ((sum / 16) * 3300u * BAT_DIV_NUM) / (4095u * BAT_DIV_DEN);
}

/**
 * @brief 画电量画面：百分比 + 电池图标 + 电压
 */
static void disp_build(void)
{
    char buf[16];
    oled_clear();

    uint32_t mv = bat_mv();
    if (mv < 2500) {              /* 没接电池或分压不对 */
        oled_text(10, 20, "USB", 3);
        return;
    }

    /* 电压滑动平均（约 8 次刷新），抑制跳变 */
    if (s_mvAvg == 0) s_mvAvg = mv;
    else s_mvAvg = (s_mvAvg * 7u + mv) / 8u;
    mv = s_mvAvg;

    int pct = (int)(((int32_t)mv - 3300) * 100 / 900);   /* 3.3V=0%，4.2V=100% */
    if (pct < 0)   pct = 0;
    if (pct > 100) pct = 100;

    /* 显示值回差：变化不到 2% 不改，避免 64/65 来回跳 */
    if (s_pctDisp < 0)                        s_pctDisp = (int16_t)pct;
    else if (pct >= s_pctDisp + 2)            s_pctDisp = (int16_t)pct;
    else if (pct <= s_pctDisp - 2)            s_pctDisp = (int16_t)pct;
    pct = s_pctDisp;

    snprintf(buf, sizeof(buf), "%d%%", pct);
    oled_text(6, 4, buf, 3);
    oled_battery_icon(8, 34, pct);

    snprintf(buf, sizeof(buf), "%lu.%02luV",
             (unsigned long)(mv / 1000u),
             (unsigned long)((mv % 1000u) / 10u));
    oled_text(56, 44, buf, 1);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  /* USER CODE BEGIN 2 */
  AppAdc_Init();
  LoraLink_Init();

  /* 等摇杆供电稳定，再采 16 组平均作为零点 */
  HAL_Delay(200);
  axis_poll();
  HAL_Delay(20);
  {
      uint32_t acc[2] = {0};
      for (uint8_t k = 0; k < 16; k++) {
          axis_poll();
          acc[0] += s_ax[0].avg;
          acc[1] += s_ax[1].avg;
          HAL_Delay(10);
      }
      s_center[0] = (int16_t)(acc[0] / 16);
      s_center[1] = (int16_t)(acc[1] / 16);
      joy_ema[0] = joy_ema[1] = 0;
  }

  oled_init();

  uint32_t t_adc = 0, t_frame = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now = HAL_GetTick();

    /* 每 500ms 重画一次电量画面，随后分页刷屏（80ms 内刷完） */
    if (now - s_tDisp >= 500) {
        s_tDisp = now;
        disp_build();
        oled_flush_reset();
        s_flushing = 1;
    }
    if (s_flushing && (now - s_tPage >= 10)) {
        s_tPage = now;
        if (!oled_flush_page()) s_flushing = 0;
    }

    /* 每 10ms 采样 + 摇杆处理 */
    if (now - t_adc >= 10) {
        t_adc = now;
        axis_poll();
        joy_process();
    }

    /* 每 40ms 通过 LoRa 发一帧 */
    if (now - t_frame >= FRAME_PERIOD_MS && (LoraLink_IsReady() == 1)) {
        t_frame = now;
        frame_build();
        LoraLink_Send(frame, FRAME_LEN);
    }

    HAL_Delay(1);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/**
 * @brief 裸机 ADC1 初始化：PA0/PA1/PA7 模拟输入，通道 0/1/7
 */
static void AppAdc_Init(void)
{
  GPIO_InitTypeDef gi = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  gi.Pin  = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_7;
  gi.Mode = GPIO_MODE_ANALOG;
  gi.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &gi);

  __HAL_RCC_ADC1_CLK_ENABLE();

  /* ADC 时钟 = PCLK2 / 6（72MHz 时 12MHz，不超过 14MHz） */
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;

  ADC1->CR1 = 0;
  ADC1->CR2 = ADC_CR2_ADON;                 /* 上电 */
  for (volatile uint32_t i = 0; i < 2000; i++) { __NOP(); }  /* tSTAB */

  ADC1->CR2 |= ADC_CR2_RSTCAL;              /* 复位校准 */
  while (ADC1->CR2 & ADC_CR2_RSTCAL) { }
  ADC1->CR2 |= ADC_CR2_CAL;                 /* 开始校准 */
  while (ADC1->CR2 & ADC_CR2_CAL) { }

  /* 采样时间 55.5 周期：SMP0 / SMP1 / SMP7 = 101 */
  ADC1->SMPR2 = (5u << 0) | (5u << 3) | (5u << 21);

  /* 规则通道软件触发（SWSTART） */
  ADC1->CR2 |= ADC_CR2_EXTTRIG;
  ADC1->CR2 = (ADC1->CR2 & ~ADC_CR2_EXTSEL) | (7u << 17);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
