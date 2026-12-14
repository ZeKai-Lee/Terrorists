/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drv_motor.h"
#include "app_robot.h"
#include "bsp_vision.h"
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
volatile uint8_t g_ctrl_tick = 0;   // TIM6 10ms 周期节拍标志位
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 0=监控ST-Link变量不动轮子; 1=架空车体看四轮启停（直行40RPM，隧道口停等，绿灯再走1s） */
#define TEST_SPIN_WHEEL     0U

typedef struct {
    uint8_t step;       /* 0=等车牌 1=已关串口走支路 2=入圆已切红绿灯 3=隧道口停等绿灯 4=绿灯放行 5=测试结束 */
    uint8_t route;      /* 最终锁定的车牌路线 1/2/3 */
    uint8_t plate;      /* 实时收到的车牌 */
    uint8_t light;      /* 实时收到的红绿灯 0/1红/2绿/3黄 */
    uint8_t rx_open;    /* 当前串口接收状态 1=开 0=关 */
    uint8_t restart;    /* 在Watch里改成 1 可不复位直接重测一轮 */
} Vis_Test_t;

volatile Vis_Test_t vis_test;

static void test_wheel(float rpm)
{
#if (TEST_SPIN_WHEEL != 0U)
    float v = WHEEL_RPM_TO_CNT(rpm);
    Drv_Motor_Set_All_Speed(v, v, v, v);
#else
    (void)rpm;
    Drv_Motor_Set_All_Speed(0.0f, 0.0f, 0.0f, 0.0f);
#endif
}

static void vis_test_step(void)
{
    static uint16_t tick = 0U;
    static uint8_t got_plate = 0U;
    VisionFrame_t vis;

    if (vis_test.restart != 0U) {
        vis_test.restart = 0U;
        vis_test.step = 0U;
        vis_test.route = 0U;
        vis_test.plate = 0U;
        vis_test.light = 0U;
        vis_test.rx_open = 1U;
        tick = 0U;
        got_plate = 0U;
        bsp_vision_send_cmd(1U);
        bsp_vision_reset();
        test_wheel(0.0f);
        return;
    }

    switch (vis_test.step) {
    case 0U:    /* 阶段0：等满 1s 且至少收到 1 次车牌，取最后一次发车并关串口 */
        if (tick < 100U) {
            tick++;
        }
        bsp_vision_get_filtered(1U, &vis);
        vis_test.plate = vis.plate;
        if (vis.plate >= 1U && vis.plate <= 3U) {
            vis_test.route = vis.plate;
            got_plate = 1U;
        }
        if (tick >= 100U && got_plate) {
            bsp_vision_rx_enable(0U);
            vis_test.rx_open = 0U;
            vis_test.step = 1U;
            tick = 0U;
        }
        break;

    case 1U:    /* 阶段1：模拟发车后走 2s 到入圆口（串口保持关闭），到点开串口并切红绿灯模型 */
        test_wheel(40.0f);
        tick++;
        if (tick >= 200U) {
            bsp_vision_set_stage(2U);
            bsp_vision_rx_enable(1U);
            for (uint8_t i = 0U; i < 3U; i++) {
                bsp_vision_send_cmd(2U);
            }
            vis_test.rx_open = 1U;
            vis_test.step = 2U;
            tick = 0U;
        }
        break;

    case 2U:    /* 阶段2：模拟绕圆+出圆直行 2s 到隧道口前，然后刹停 */
        test_wheel(40.0f);
        tick++;
        if (tick >= 200U) {
            Drv_Motor_Set_All_Speed(0.0f, 0.0f, 0.0f, 0.0f);
            vis_test.step = 3U;
            tick = 0U;
        }
        break;

    case 3U:    /* 阶段3：停在隧道口死等绿灯(2)，红(1)/黄(3)/无(0)都不动 */
        Drv_Motor_Set_All_Speed(0.0f, 0.0f, 0.0f, 0.0f);
        bsp_vision_get_filtered(2U, &vis);
        vis_test.light = vis.light;{
            if (vis.light == 2U) {
                bsp_vision_rx_enable(0U);
                vis_test.rx_open = 0U;
                vis_test.step = 4U;
                tick = 0U;
            }
        }

        break;

    case 4U:    /* 阶段4：绿灯放行走 1s 进隧道后停车 */
        test_wheel(40.0f);
        tick++;
        if (tick >= 100U) {
            Drv_Motor_Set_All_Speed(0.0f, 0.0f, 0.0f, 0.0f);
            vis_test.step = 5U;
        }
        break;

    default:    /* 阶段5：测试结束保持停车 */
        Drv_Motor_Set_All_Speed(0.0f, 0.0f, 0.0f, 0.0f);
        break;
    }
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
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM6_Init();
  MX_TIM8_Init();
  MX_TIM5_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  App_Robot_Init();
  vis_test.restart = 1U;
  HAL_TIM_Base_Start_IT(&htim6);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (g_ctrl_tick == 1)
    {
      g_ctrl_tick = 0;
      //App_Robot_Step_10ms();
      vis_test_step();
      Drv_Motor_Loop();
      App_Robot_PostLoop_10ms();
    }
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
 * @brief 定时器更新中断回调：TIM6 到点后置位控制节拍标志，供主循环执行闭环
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    g_ctrl_tick = 1;
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
