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


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "leg_pca.h"    /* 18 路舵机驱动（2 x PCA9685，0x40 + 0x41） */
#include "leg_gait.h"   /* 三角步态（已内含 leg_angle.h / PID.h / balance.h / odom.h） */
#include "app_selftest.h"   /* 上电自检 / I2C 扫描（PCA_SELFTEST 开关也挪到这里了） */
#include "app_debug.h"      /* 调试模式协议与状态（Debug_Loop 在 app_debug.c） */
#include "app_pad.h"        /* 手柄链路：pad 控制量 + UART 接收 */
#include "app_gait.h"       /* 步态编排：App_GaitInit / App_Tick */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ============================================================================
 * PCA_SELFTEST —— 上电跑不跑第 5 关的扫角自检
 *
 *   0 = 直接起步态（装 18 个舵机、腿已装配时必须为 0）
 *   1 = 先跑扫角自检（只装 1~2 个舵机、裸机调试时用）
 *
 * 为什么装腿后必须为 0：
 *   自检会把 16 个通道同时拉到 0° 和 180° 的机械极限，
 *   腿顶死 -> 堵转 2.5A x 9 -> 电源塌陷 + 齿轮崩。
 * ==========================================================================*/
/* PCA_SELFTEST 已移到 app_selftest.h —— main.c 不再需要这个开关 */

/* 默认步幅（cm）。手柄没接时的兜底值。负值 = 后退 */
#define GAIT_V_DEFAULT   12.0f

/* 手柄推满时的步幅上限（cm）。先小一点，走稳了再放大 */

/* 手柄链路超时（ms）。超过这个时间没收到新包 -> 立刻站住 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;   /* 有线：CH340 → 手柄包 */
UART_HandleTypeDef huart1;   /* 无线：ESP32 → 手柄包 */

/* USER CODE BEGIN PV */
/* 步态工作区：必须 18 个元素（gait_init 只用前 9 个，leg_gait 要用满 18 个） */

/* 当前模式 / 期望模式。leg_gait 只在 k==2 和 k==6 两个安全帧才切换 */

/* 统计：跑了多少个步态周期，串口打出来看它有没有在转 */

/* 启动进度打印：卡在哪一步一眼看出来 */
#define TRACE(s)  do { const char _m[] = s; \
                       HAL_UART_Transmit(&huart2, (uint8_t *)_m, sizeof(_m) - 1, 500); } while (0)
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);   /* ← 新增 */
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */



/* ============================================================================
 * 手柄链路：串口收 16 字节包 -> 校验 -> 写控制量
 *
 * 协议（PC 端 bridge/protocol.py 定义，小端序，50Hz）：
 *   偏移  长度  内容
 *    0     2    magic   'H' 'X'
 *    2     1    version 0x01
 *    3     1    seq     0..255 循环
 *    4     1    flags   bit0=STOP  bit1=GAIT  bit2=HOME
 *    5     2    vx      int16  前后  -32767..32767
 *    7     2    vy      int16  左右（本固件未用）
 *    9     2    omega   int16  转向  -32767..32767
 *   11     2    body    int16  身体高度（本固件未用）
 *   13     1    speed   0..255
 *   14     1    gait    0=三角 1=波纹
 *   15     1    checksum = 前 15 字节按字节异或
 *
 * 为什么用状态机而不是直接收满 16 字节：
 *   串口是字节流，中途插上线/掉一帧会导致错位。
 *   按 'H''X' 重新对齐，坏包丢掉、下一包自动接上。
 * ==========================================================================*/


/* ============================================================================
 * 调试模式主循环 —— 每 20ms 转一圈，不跑步态、不碰 IK
 *
 *   进来条件：收到任何一个 0x02 版本的调试包
 *   退出条件：收到 DBG_EXIT，或 30 秒没有新包
 * ==========================================================================*/


/* HAL 的弱函数，这里覆盖掉 */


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
  MX_I2C1_Init();
  MX_USART2_UART_Init();
	MX_USART1_UART_Init();   /* ← 新增：无线链路 */

  /* ★ 两路 UART 都初始化完，再统一挂接收中断。
   *   提前挂的话 huart1.Instance 还是 NULL，HAL 会静默失败。 */
  Pad_Start();

  /* USER CODE BEGIN 2 */
  {
    /* 上电自检消息：证明 USART2 + CH340 通路活着 */
    const char hello[] = "\x0D\x0A\x0D\x0A=== hexapod_robot boot ===\x0D\x0A"
                          "UART2 ready @115200 8N1\x0D\x0A";
    HAL_UART_Transmit(&huart2, (uint8_t *)hello, sizeof(hello) - 1, 500);
  }
  /* ★ 复位原因：判断是掉电(BOR)、外部复位键(PIN)、还是软件/看门狗
   *   BOR   -> 舵机电流把 3.3V 拉塌了（供电问题，跟代码无关）
   *   PIN   -> 有人按了 NRST / 烧录器拉了复位
   *   SFT   -> 程序自己调的 NVIC_SystemReset
   *   IWDG  -> 看门狗（本工程没开）
   *   POR   -> 刚上电
   * 如果每次都是 BOR，那就是电源带不动，别再改代码了。 */
  {
    char rc[128];
    uint32_t csr = RCC->CSR;
    int n = snprintf(rc, sizeof(rc),
        "  RST: %s%s%s%s%s%s%s  CSR=0x%08lX\r\n",
        (csr & RCC_CSR_BORRSTF)  ? "BOR "  : "",
        (csr & RCC_CSR_PINRSTF)  ? "PIN "  : "",
        (csr & RCC_CSR_PORRSTF)  ? "POR "  : "",
        (csr & RCC_CSR_SFTRSTF)  ? "SFT "  : "",
        (csr & RCC_CSR_IWDGRSTF) ? "IWDG " : "",
        (csr & RCC_CSR_WWDGRSTF) ? "WWDG " : "",
        (csr & RCC_CSR_LPWRRSTF) ? "LPWR " : "",
        (unsigned long)csr);
    if (n > 0) { HAL_UART_Transmit(&huart2, (uint8_t *)rc, (uint16_t)n, 500); }
    __HAL_RCC_CLEAR_RESET_FLAGS();
  }
  {
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    g.Pin = GPIO_PIN_0;                                        HAL_GPIO_Init(GPIOE, &g);
    g.Pin = GPIO_PIN_9  | GPIO_PIN_10;                         HAL_GPIO_Init(GPIOF, &g);
    g.Pin = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15; HAL_GPIO_Init(GPIOD, &g);
    g.Pin = GPIO_PIN_0  | GPIO_PIN_1;                          HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;           HAL_GPIO_Init(GPIOC, &g);
    g.Pin = GPIO_PIN_6  | GPIO_PIN_7;                          HAL_GPIO_Init(GPIOA, &g);
  }
	SelfTest_Sweep();     /* 第 5 关扫角自检：PCA_SELFTEST=0 时是空函数，什么都不做 */

	App_GaitInit();      /* 步态初始化：舵机/腿几何/PID/归中位，约 1.2 秒 */
	
	/* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    App_Tick();      /* 心跳 -> 调试抢占 -> 手柄映射 -> 步态 -> 状态行 */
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */
  /* 手柄链路：接 USART2 接收中断。
   * ★ Pad_Start() 不在这里调了 —— 它要同时挂 huart1，
   *   而 huart1 在 MX_USART1_UART_Init() 里才初始化。
   *   调用点统一挪到 main() 里两个 UART 都初始化完之后。 */
  HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  /* USER CODE END USART2_Init 2 */

}

/* ============================================================================
 * USART1：无线手柄链路（ESP32-S3 桥接）
 *
 * 参数和 USART2 完全一致，原因：
 *   - ESP32 侧 UART 也配 115200 8N1，两边必须对齐
 *   - 包格式是同一套 16 字节手柄包，不需要不同速率
 *
 * ★ PA9 = TX（发往 ESP32 GPIO42）
 *   PA10 = RX（收自 ESP32 GPIO41）
 *   交叉接线！TX 接 RX，RX 接 TX，别直连。
 * ==========================================================================*/
static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */
  /* 中断优先级 5：和 USART2 同级。
   * 同级不会互相抢占，但都能打断主循环 —— 手柄包要的就是这个响应速度。 */
  HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* 注意：这里不挂 HAL_UART_Receive_IT。
   * 统一在 Pad_Start() 里挂，两路一起挂，避免初始化和接收逻辑分家。 */
  /* USER CODE END USART1_Init 2 */
}


/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pin : PE0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
