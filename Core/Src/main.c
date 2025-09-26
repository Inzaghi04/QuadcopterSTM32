/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include <math.h>
#include "ibus.h"
#include "PID_Controller.h"
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
__Pid_Controller pid_roll;
__Pid_Controller pid_pitch;
__Pid_Controller pid_yaw;

__Pid_Controller pid_rate_roll;
__Pid_Controller pid_rate_pitch;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MPU_ADDR 			(0x68 << 1)
#define MPU_CONFIG 		0x1A
#define GYRO_CONFIG 	0x1B
#define ACCEL_CONFIG 	0x1C
#define PWR_MGMT_1   	0x6B
#define ACCEL_XOUT_H	0x3B
#define GYRO_XOUT_H		0x43
#define LOOP_PERIOD_MS  4  
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_rx;

/* USER CODE BEGIN PV */
#ifdef __GNUC__
  #define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
  #define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif
PUTCHAR_PROTOTYPE
{
  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}
int16_t GyroX, GyroY, GyroZ;
int16_t AccXLSB, AccYLSB, AccZLSB;
float RateRoll, RatePitch, RateYaw;
float AccX, AccY, AccZ;
float AngleRoll, AnglePitch;
float RateCalibrationRoll, RateCalibrationPitch, RateCalibrationYaw;
float DesiredAngleRoll, DesiredAnglePitch, DesiredRateYaw;
float DesiredRateRoll,DesiredRatePitch;
uint16_t InputThrottle;
float complementaryAngleRoll = 0.0f;
float complementaryAnglePitch = 0.0f;
float pid_output_roll = 0.0f;
float pid_output_pitch = 0.0f;
float pid_output_yaw = 0.0f;

uint32_t loop_start_time = 0;
uint32_t current_time = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
void USART1_IdleHandler(void)
{
    HAL_UART_IRQHandler(&huart1);

    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE) != RESET)
    {
        __HAL_UART_CLEAR_IDLEFLAG(&huart1);
				HAL_UART_DMAStop(&huart1);
        // Sao ch�p tr?n 32 byte sang framebus d? x? l�
        memcpy(framebuf, ibus_buf, 32);
        // B�o cho main loop l� c� frame m?i
        ibus_frame_ready = true;
        HAL_UART_Receive_DMA(&huart1, ibus_buf, 32);
    }
}
void MPU6050_Init(void)
{
	uint8_t check;
	uint8_t data;
	HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, 0x75, 1, &check, 1, 1000);
	if (check == 0x68)
	{
		data = 0;
		HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, PWR_MGMT_1, 1, &data, 1, HAL_MAX_DELAY);
		
		data = 0x05;
		HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, MPU_CONFIG, 1, &data, 1, HAL_MAX_DELAY);
		
		data = 0x08;
		HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, GYRO_CONFIG, 1, &data, 1, HAL_MAX_DELAY);
		
		data = 0x10;
		HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, ACCEL_CONFIG, 1, &data, 1, HAL_MAX_DELAY);
	}
}
void MPU6050_Read(void)
{
    uint8_t buff1[6];
    uint8_t buff2[6];
    
    HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, GYRO_XOUT_H, 1, buff1, 6, HAL_MAX_DELAY);
    GyroX = (int16_t)(buff1[0] << 8) | (buff1[1]);
    GyroY = (int16_t)(buff1[2] << 8) | (buff1[3]);
    GyroZ = (int16_t)(buff1[4] << 8) | (buff1[5]);
    
    RatePitch = (float)GyroX / 65.5;
    RateRoll = (float)GyroY / 65.5;
    RateYaw = (float)GyroZ / 65.5;
    
    HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, ACCEL_XOUT_H, 1, buff2, 6, HAL_MAX_DELAY);
    AccXLSB = (int16_t)(buff2[0] << 8) | (buff2[1]);
    AccYLSB = (int16_t)(buff2[2] << 8) | (buff2[3]);
    AccZLSB = (int16_t)(buff2[4] << 8) | (buff2[5]);
    
    AccX = (float)AccXLSB / 4096.0f - 0.05f;  
    AccY = (float)AccYLSB / 4096.0f - 0.01f;
    AccZ = (float)AccZLSB / 4096.0f + 0.22f;
    
    // Tính góc từ accelerometer (đơn vị: độ)
    AnglePitch = atan2(AccX, sqrt(AccY * AccY + AccZ * AccZ)) * 57.29578f;
    AngleRoll = - atan2(AccY, sqrt(AccX * AccX + AccZ * AccZ)) * 57.29578f;
}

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

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
	HAL_UART_Receive_DMA(&huart1, ibus_buf, 32);
	HAL_Delay(100);
	MPU6050_Init();
	PID_Init(&pid_roll, 4.0f, 0.05f, 0.1f, 200.0f, 200.0f);
	PID_Init(&pid_pitch, 4.0f, 0.05f, 0.1f, 200.0f, 200.0f);
	PID_Init(&pid_rate_roll, 0.25f, 0.3f, 0.005f, 400.0f, 400.0f);
	PID_Init(&pid_rate_pitch, 0.25f, 0.3f, 0.005f, 400.0f, 400.0f);
	PID_Init(&pid_yaw, 0.3f, 0.3f, 0.0f, 400.0f, 400.0f);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 1000);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 1000);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 1000);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 1000);
	HAL_Delay(2000);

	// Reset PID
	PID_Reset(&pid_roll);
	PID_Reset(&pid_pitch);
	PID_Reset(&pid_yaw);
	PID_Reset(&pid_rate_roll);
	PID_Reset(&pid_rate_pitch);
  /* USER CODE BEGIN 2 */
	for (int i = 0; i < 2000; i++)
	{
		MPU6050_Read();
		RateCalibrationRoll += RateRoll;
    RateCalibrationPitch += RatePitch;
    RateCalibrationYaw += RateYaw;
		HAL_Delay(1);
	}
	 RateCalibrationRoll /= 2000;
   RateCalibrationPitch /= 2000;
   RateCalibrationYaw /= 2000;
	loop_start_time = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		loop_start_time = HAL_GetTick();
    /* USER CODE END WHILE */
		MPU6050_Read();
		RateRoll -= RateCalibrationRoll;
    RatePitch -= RateCalibrationPitch;
    RateYaw -= RateCalibrationYaw;
    complementaryAngleRoll=0.985*(complementaryAngleRoll+RateRoll*0.004) + 0.015*AngleRoll;
    complementaryAnglePitch=0.985*(complementaryAnglePitch+RatePitch*0.004) + 0.015*AnglePitch;
    // Clamping complementary filter roll angle to ±20 degrees
    complementaryAngleRoll = (complementaryAngleRoll > 20) ? 20 : ((complementaryAngleRoll < -20) ? -20 : complementaryAngleRoll);
    complementaryAnglePitch = (complementaryAnglePitch > 20) ? 20 : ((complementaryAnglePitch < -20) ? -20 : complementaryAnglePitch);
		if (ibus_frame_ready)
		{
			ibus_frame_ready = false;
			if (check_ibus(framebuf))
			{
				parse_ibus(framebuf);
			}
		}
				InputThrottle = throttle;
				DesiredAngleRoll = (roll - 1495) * 0.04;
				DesiredAnglePitch = (pitch - 1518) * 0.04;
				DesiredRateYaw = (yaw - 1497) * 0.1;
				
				DesiredRateRoll  = PID_Compute(&pid_roll,  DesiredAngleRoll,  complementaryAngleRoll, 0.004);
				DesiredRatePitch = PID_Compute(&pid_pitch, DesiredAnglePitch, complementaryAnglePitch, 0.004);
				
				pid_output_roll  = PID_Compute(&pid_rate_roll,  DesiredRateRoll,  RateRoll, 0.004);
				pid_output_pitch = PID_Compute(&pid_rate_pitch, DesiredRatePitch, RatePitch, 0.004);
				pid_output_yaw   = PID_Compute(&pid_yaw,       DesiredRateYaw,   RateYaw,  0.004);
				
				uint16_t m1 = InputThrottle - pid_output_roll + pid_output_pitch + pid_output_yaw;
				uint16_t m2 = InputThrottle + pid_output_roll + pid_output_pitch - pid_output_yaw;
				uint16_t m3 = InputThrottle + pid_output_roll - pid_output_pitch + pid_output_yaw;
				uint16_t m4 = InputThrottle - pid_output_roll - pid_output_pitch - pid_output_yaw;
				
				if (m1 < 1000) m1 = 1000; if (m1 > 2000) m1 = 2000;
				if (m2 < 1000) m2 = 1000; if (m2 > 2000) m2 = 2000;
				if (m3 < 1000) m3 = 1000; if (m3 > 2000) m3 = 2000;
				if (m4 < 1000) m4 = 1000; if (m4 > 2000) m4 = 2000;
				
				int ThrottleCutOff = 1100;
        if (AUX1 < 1150 || throttle < 1050) {
            m1 = ThrottleCutOff; 
            m2 = ThrottleCutOff;
            m3 = ThrottleCutOff; 
            m4 = ThrottleCutOff;
            PID_Reset(&pid_roll);
						PID_Reset(&pid_pitch);  
						PID_Reset(&pid_yaw);
        } 
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, m1);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, m2);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, m3);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, m4);
				printf("m1: %.d, m2: %.d, m3: %.d, m4: %.d\n", m1, m2, m3, m4);
				//printf("AngleRoll: %.2f, AnglePitch: %.2f\n", AngleRoll, AnglePitch);
		do {
        current_time = HAL_GetTick();
    } while ((current_time - loop_start_time) < LOOP_PERIOD_MS);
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
  hi2c1.Init.ClockSpeed = 100000;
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
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1000;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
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
	__HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);    // << ADD: enable IDLE interrupt
	HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);        // << ADD
	HAL_NVIC_EnableIRQ(USART1_IRQn);                // << ADD
  /* USER CODE END USART1_Init 2 */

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

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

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
