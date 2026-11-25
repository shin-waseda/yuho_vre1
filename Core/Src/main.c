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
#include "adc.h"
#include "dma.h"
#include "fatfs.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "interface/gyro.h"
#include "interface/motor.h"
#include "interface/fan.h"
#include "interface/battery.h"
#include "interface/encoder.h"
#include "interface/sdcard.h"
#include "interface/fault_diag.h"
#include "interface/sound.h"
#include "app/control_loop.h"
#include "app/failsafe.h"
#include "app/mode_ui.h"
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
// ad_r/ad_fr/ad_fl/ad_l/vabt の定義は interface/sensor.c に移動
// (宣言は global.h)。r_on/fr_on/...等の中間値は sensor.c 内に閉じた。
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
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
  FaultDiag_ReadAtBoot(); // リセットの原因と、前回の HardFault の記録を読む(表示は UART の初期化の後)
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_SPI2_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  MX_TIM6_Init();
  MX_FATFS_Init();
  /* USER CODE BEGIN 2 */
  setbuf(stdout, NULL);

  printf("Hello, World!\r\n");
  Sound_Init(); // ブザー(鳴らしている間も止まらない。SysTick で進める)
  FaultDiag_Print(); // HardFault の後に起動したなら、LED の点滅(約2秒)でも知らせる
  HAL_Delay(100);

  Gyro_Init();

  uint8_t whoami = Gyro_WhoAmI();
  printf("WHO_AM_I: 0x%02X\r\n", whoami);

  // ジャイロのゼロ点補正(約1.1秒)。この間は機体を動かさないこと。
  // App_ControlLoop_Init()がこの結果を取り込むので、必ずそれより前に行う。
  printf("Gyro calibrating... keep still\r\n");
  Gyro_CalibrateBlocking(1000);
  GyroOffset goff = Gyro_GetOffset();
  printf("Gyro offset X:%.1f Y:%.1f Z:%.1f\r\n", goff.x, goff.y, goff.z);

  Motor_Init();
  Fan_Init(); // 吸引ファン(TIM3 CH1)。デューティ 0 = 止まったままで始める

HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);  // ENC_L
HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);  // ENC_R

  App_ControlLoop_Init(); // 制御ループは無効状態で起動する。各モード内でApp_ControlLoop_SetEnabled(true)する

  // 起動時の電圧チェック(表示だけ)。TIM6割り込み開始前なのでADCを直接読む。
  // ここではフェイルセーフを発動させない。USB や ST-LINK の給電で先に起動してから
  // バッテリーの電源が入ると、この1回の測定だけ低く出てしまうため。
  // 電圧低下の判定は、TIM6割り込みの FailSafe_Update() が常に行っている(0.5秒続いたら発動)。
  float vbat = Battery_MeasureVoltageBlocking(16);
  printf("VBAT: %.2f V\r\n", vbat);
  if (vbat < FAILSAFE_LOW_VOLTAGE_V) {
    printf("WARNING: low battery at startup (< %.2f V)\r\n", FAILSAFE_LOW_VOLTAGE_V);
  }
  // 起動音: 電圧の 2 音 + リセットの原因の 2 音(interface/sound.c)。電池の表示の間に鳴り終わる
  Sound_Startup(vbat, FaultDiag_GetBootInfo()->reset_flags);
  ModeUI_ShowBattery(vbat, 1500);

  // SDカードのマウント。失敗しても起動は続け、ログのSD保存だけ無効になる。
  // (カードがないとHALの初期化のタイムアウト待ちで数秒かかることがある)
  if (SDCard_Mount()) {
    printf("SD: mounted\r\n");
  } else {
    printf("SD: not available (logs are UART only)\r\n");
  }

  // モード選択(右エンコーダの回転+ボタン確定)は、1kHz制御ループが
  // Encoder_GetDeltaR()を消費し始める前(=HAL_TIM_Base_Start_ITより前)に
  // 済ませる。でないとエンコーダの差分を奪い合ってしまう。
  RobotMode mode = ModeUI_Select();

  // モード選択中などに溜まったエンコーダの差分を捨ててから制御ループを始める。
  // (しないと最初のtickで左右の差分が一気に入り、オドメトリの向きが跳ぶ)
  Encoder_SyncDelta();
  HAL_TIM_Base_Start_IT(&htim6);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  ModeUI_Run(mode); // 今あるモードはどれも戻らない

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (FailSafe_IsTripped()) FailSafe_Halt();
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
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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

/* USER CODE BEGIN 4 */
int __io_putchar(int ch) {
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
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
