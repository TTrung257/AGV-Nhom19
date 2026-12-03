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
#include <stdlib.h> // Bắt buộc phải có để dùng hàm abs() cho số nguyên
#include <math.h>   // Để dùng các hàm tính toán dấu phẩy động
#include <string.h>
#include <stdio.h>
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
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
int16_t enc_left = 0;
int16_t enc_right = 0;

float khoang_cach_tho = 0.0f;
float khoang_cach_loc = 0.0f;

float Kp_Sync = 4.0f;
float Ki_Sync = 0.0f;
float Kd_Sync = 0.0f;

float pid_integral = 0.0f;
float pid_prev_error = 0.0f;

float TARGET_DISTANCE = 20.0f;
float Kp_Distance = 15.0f;
int MAX_FOLLOW_SPEED = 500;    // Giới hạn tốc độ đuổi theo
int MIN_FOLLOW_SPEED = 200;    // Tốc độ tối thiểu để thắng sức ỳ

int TURN_SPEED = 250;

uint8_t bt_rx_byte = 0;       // Byte thô vừa nhận từ HC-05
char bt_last_key = '-';       // Ký tự phím bấm gần nhất (ví dụ 'F', 'B', 'L', 'R', 'S')
uint8_t bt_last_ascii = 0;    // Mã ASCII của phím bấm (70='F', 66='B', 76='L', 82='R', 83='S')
uint32_t bt_rx_count = 0;     // Tổng số byte nhận được (tăng mỗi lần bấm/gửi từ điện thoại)
uint8_t bt_phone_linked = 0;  // 1 = có dữ liệu từ điện thoại trong 3 giây gần nhất, 0 = chưa có/quá 3s
uint32_t bt_last_tick = 0;    // Mốc thời gian nhận byte gần nhất
uint32_t bt_err_count = 0;
uint32_t bt_last_err = 0;

char bt_mode = 'x';          // 'X' = Bam vat (Xe_Bam_Theo_Vat), 'x' = Dieu khien tu xa
char bt_move_cmd = 'S';      // Lenh di chuyen: 'F', 'B', 'L', 'R', 'S'
char bt_prev_move_cmd = 'S'; // Luu lenh truoc do de reset PID khi doi chieu/lenh
uint8_t bt_pid_started = 0;  // 0 = can reset PID o nhip dau tien

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
void Robot_Drive(int left_speed, int right_speed);
void delay_us(uint16_t us);
float HCSR04_Read_Filtered(void);
void DC_TienLui_CM_Encoder(float distance_cm, int base_speed);
void Xe_Bam_Theo_Vat(void);
void Robot_Drive_PID_Straight(int base_speed, uint8_t reset_pid);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);

uint8_t ir_left = 0;
uint8_t ir_mid = 0;
uint8_t ir_right = 0;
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
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  	HAL_TIM_Base_Start(&htim2); // Kích hoạt Timer 2 bấm giờ
    // 1. Khởi động băm xung PWM điều tốc (TIM1)
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); // Bánh Trái
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2); // Bánh Phải

    // 2. Khởi động bộ đếm phần cứng Encoder (TIM3, TIM4)
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL); // Bánh Trái
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL); // Bánh Phải

    HAL_UART_Receive_IT(&huart2, &bt_rx_byte, 1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
      while (1)
      {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//    	  test bam vat
//    	  Xe_Bam_Theo_Vat();
//    	  HAL_Delay(50);
    	  /////////////////////////////////

    	  if (bt_phone_linked && ((HAL_GetTick() - bt_last_tick) > 3000))
    	      {
    	          bt_phone_linked = 0;
    	          bt_move_cmd = 'S';
    	          bt_pid_started = 0;
    	          Robot_Drive(0, 0);
    	      }

    	      if (bt_mode == 'X')
    	      {
    	          // Chế độ bám vật thể (dùng siêu âm + IR + PID thẳng bên trong Xe_Bam_Theo_Vat)
    	          Xe_Bam_Theo_Vat();
    	          HAL_Delay(20);
    	      }
    	      else // bt_mode == 'x' : Điều khiển từ xa
    	      {
    	          int drive_speed = 450; // Tăng nếu xe cần thêm lực thắng sức ỳ
    	          int turn_speed  = 350;

    	          switch (bt_move_cmd)
    	          {
    	              case 'F': // Tiến thẳng theo PID encoder
    	                  if (bt_pid_started == 0)
    	                  {
    	                      Robot_Drive_PID_Straight(drive_speed, 1);
    	                      bt_pid_started = 1;
    	                  }
    	                  else
    	                  {
    	                      Robot_Drive_PID_Straight(drive_speed, 0);
    	                  }
    	                  break;

    	              case 'B': // Lùi thẳng theo PID encoder (tốc độ âm)
    	                  if (bt_pid_started == 0)
    	                  {
    	                      Robot_Drive_PID_Straight(-drive_speed, 1);
    	                      bt_pid_started = 1;
    	                  }
    	                  else
    	                  {
    	                      Robot_Drive_PID_Straight(-drive_speed, 0);
    	                  }
    	                  break;

    	              case 'L': // Quay trái tại chỗ
    	                  bt_pid_started = 0;
    	                  Robot_Drive(-turn_speed, turn_speed);
    	                  break;

    	              case 'R': // Quay phải tại chỗ
    	                  bt_pid_started = 0;
    	                  Robot_Drive(turn_speed, -turn_speed);
    	                  break;

    	              case 'S': // Dừng
    	              default:
    	                  bt_pid_started = 0;
    	                  Robot_Drive(0, 0);
    	                  break;
    	          }

    	          HAL_Delay(15);
    	      }




    	  // Đi thẳng lên trước 50cm, tốc độ 400
//    	    DC_TienLui_CM_Encoder(100.0f, 500);
//    	    HAL_Delay(2000);

    	    // Lùi lại đúng 50cm, tốc độ -400
//    	    DC_TienLui_CM_Encoder(50.0f, -500);
//    	    HAL_Delay(2000);

    	  // ==========================================
    	      // KỊCH BẢN TEST CẢM BIẾN IR (ĐANG CHẠY)
    	      // ==========================================

    	      // Đọc trạng thái chân tín hiệu (1 = Không có vạch/vật cản, 0 = Có vạch/vật cản)
//    	      ir_left  = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);
//    	      ir_mid   = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4);
//    	      ir_right = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);
//
//    	      HAL_Delay(50); // Trễ 50ms để Live Expressions cập nhật mượt mà
        // ==========================================
        // KỊCH BẢN TEST CẢM BIẾN SIÊU ÂM (ĐANG CHẠY)
        // ==========================================

        // Gọi hàm đọc khoảng cách (kết quả sẽ lưu thẳng vào biến toàn cục khoang_cach_loc)
//        HCSR04_Read_Filtered();

        // Tạo trễ 50ms giữa các lần bắn xung (Tương đương while((TIM2->CNT - t_cho) < 50000) của bạn)
//        HAL_Delay(50);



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
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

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
  huart2.Init.BaudRate = 9600;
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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, DC_LEFT_1_Pin|DC_LEFT_2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, DC_RIGHT_2_Pin|DC_RIGHT_1_Pin|US_TRIG_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : DC_LEFT_1_Pin DC_LEFT_2_Pin */
  GPIO_InitStruct.Pin = DC_LEFT_1_Pin|DC_LEFT_2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : IR_MID_Pin IR_RIGHT_Pin */
  GPIO_InitStruct.Pin = IR_MID_Pin|IR_RIGHT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : DC_RIGHT_2_Pin DC_RIGHT_1_Pin US_TRIG_Pin */
  GPIO_InitStruct.Pin = DC_RIGHT_2_Pin|DC_RIGHT_1_Pin|US_TRIG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : IR_LEFT_Pin US_ECHO_Pin */
  GPIO_InitStruct.Pin = IR_LEFT_Pin|US_ECHO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// (Hàm delay_us và HCSR04_Read giữ nguyên không đổi)
void delay_us(uint16_t us) {
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    while (__HAL_TIM_GET_COUNTER(&htim2) < us);
}

void DC_TienLui_CM_Encoder(float distance_cm, int base_speed) {
    // Thông số phần cứng xe của bạn
    float wheel_diameter_cm = 6.5f;
    float pulses_per_rev = 937.2f;    // Xung động cơ GA25-370
    float PI = 3.14159f;

    // Tính số xung mục tiêu cần đạt
    float wheel_circumference = PI * wheel_diameter_cm;
    float pulses_per_cm = pulses_per_rev / wheel_circumference;
    int32_t target_pulses = (int32_t)(distance_cm * pulses_per_cm);

    // Reset bộ đếm Encoder về 0 trước khi chạy
    __HAL_TIM_SET_COUNTER(&htim4, 0); // Bánh Trái
    __HAL_TIM_SET_COUNTER(&htim3, 0); // Bánh Phải

    int32_t current_avg_pulse = 0;
    float error = 0, prev_error = 0, integral = 0, derivative = 0, pid_output = 0;

    int max_pwm = 999;
    int direction = (base_speed > 0) ? 1 : -1;
    int abs_speed = abs(base_speed);

    while (1) {
        // 1. Đọc xung hiện tại
        int16_t pulse_L = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
        int16_t pulse_R = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);

        // --- ĐÂY LÀ PHẦN SỬA LỖI ĐỂ XEM LIVE EXPRESSIONS ---
        enc_left = pulse_L;
        enc_right = pulse_R;
        // ----------------------------------------------------

        // 2. Lấy trị tuyệt đối số xung
        int32_t abs_pulse_L = abs((int)pulse_L);
        int32_t abs_pulse_R = abs((int)pulse_R);

        current_avg_pulse = (abs_pulse_L + abs_pulse_R) / 2;

        // Nếu xe đã đi đủ quãng đường -> Thoát vòng lặp
        if (current_avg_pulse >= target_pulses) {
            break;
        }

        // Tính PID đồng tốc
        error = (float)(abs_pulse_L - abs_pulse_R);

        integral += error;
        if (integral > 1000.0f) integral = 1000.0f;
        if (integral < -1000.0f) integral = -1000.0f;

        derivative = error - prev_error;

        pid_output = (Kp_Sync * error) + (Ki_Sync * integral) + (Kd_Sync * derivative);
        prev_error = error;

        // Bù trừ tốc độ PWM
        int pwm_left = abs_speed - (int)pid_output;
        int pwm_right = abs_speed + (int)pid_output;

        if (pwm_left > max_pwm) pwm_left = max_pwm;
        if (pwm_left < 0) pwm_left = 0;
        if (pwm_right > max_pwm) pwm_right = max_pwm;
        if (pwm_right < 0) pwm_right = 0;

        Robot_Drive(pwm_left * direction, pwm_right * direction);

        HAL_Delay(10);
    }

    Robot_Drive(0, 0);
}

// Hàm kích xung và tính khoảng cách (Đã tích hợp bộ lọc EMA)
float HCSR04_Read_Filtered(void) {
    uint32_t local_time = 0;

    // 1. Kích xung TRIG (PB8) 10us
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    delay_us(2);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    delay_us(10);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);

    // 2. Chờ chân ECHO (PB9) lên mức 1
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    while (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_RESET) {
        if (__HAL_TIM_GET_COUNTER(&htim2) > 25000) return khoang_cach_loc; // Trả về giá trị cũ nếu timeout
    }

    // 3. Bấm giờ xem chân ECHO giữ mức 1 trong bao lâu
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    while (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET) {
        local_time = __HAL_TIM_GET_COUNTER(&htim2);
        if (local_time > 30000) return khoang_cach_loc; // Giới hạn tầm đo
    }

    // 4. Tính khoảng cách thô (chia 58.0 theo tham chiếu)
    khoang_cach_tho = (float)local_time / 58.0f;

    // 5. Áp dụng bộ lọc tín hiệu số (EMA Filter)
    if (khoang_cach_tho >= 2.0f && khoang_cach_tho <= 300.0f) {
        if (khoang_cach_loc == 0.0f) {
            khoang_cach_loc = khoang_cach_tho; // Khởi tạo giá trị mốc cho lần chạy đầu tiên
        } else {
            khoang_cach_loc = (0.7f * khoang_cach_loc) + (0.3f * khoang_cach_tho);
        }
    }

    return khoang_cach_loc;
}

static uint8_t xe_dang_chay_pid = 0;

void Xe_Bam_Theo_Vat(void) {
    float current_distance = HCSR04_Read_Filtered();

    // Đọc trạng thái 2 mắt IR (Trái: PB3, Phải: PA6)
    uint8_t ir_left  = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);
    uint8_t ir_right = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);

    float TARGET_DISTANCE = 8.0f;
    float Kp_Distance = 25.0f;

    int MAX_FOLLOW_SPEED = 500;
    int MIN_FOLLOW_SPEED = 200;
    int TURN_SPEED = 250;

    // RÀ PHANH SỚM (Nới lỏng khi lùi)
    if (current_distance < 12.0f) {
        MAX_FOLLOW_SPEED = 300;
    }

    // Tính khoảng cách lệnh
    float distance_error = current_distance - TARGET_DISTANCE;
    int base_speed = (int)(Kp_Distance * distance_error);

    // ==========================================
    // LOGIC TỐC ĐỘ VÀ VÙNG CHẾT (DEADBAND)
    // ==========================================
    if (current_distance > 25.0f || current_distance <= 2.0f) {
        base_speed = 0; // Đứng im khi vật ở quá xa hoặc nhiễu/sát tường
    }
    else {
        // Giới hạn max
        if (base_speed > MAX_FOLLOW_SPEED) base_speed = MAX_FOLLOW_SPEED;
        if (base_speed < -MAX_FOLLOW_SPEED) base_speed = -MAX_FOLLOW_SPEED;

        // Bù sức ỳ động cơ
        if (base_speed > 0 && base_speed < MIN_FOLLOW_SPEED) base_speed = MIN_FOLLOW_SPEED;
        if (base_speed < 0 && base_speed > -MIN_FOLLOW_SPEED) base_speed = -MIN_FOLLOW_SPEED;

        // DEADBAND CHỐNG CẬP KÊNH:
        // Xe chỉ chạy lùi khi < 6.0cm, và chỉ chạy tiến khi > 7.5cm.
        // Nằm trong khoảng [6.0 - 7.5] thì tắt máy.
        if (current_distance >= 6.0f && current_distance <= 8.0f) {
            base_speed = 0;
        }
    }

    // ==========================================
    // LOGIC ĐIỀU HƯỚNG VÀ BƠM CỜ PID
    // ==========================================
    if (ir_left == 0) {
        Robot_Drive(-TURN_SPEED, TURN_SPEED);
        xe_dang_chay_pid = 0; // Báo hiệu ngắt đường thẳng
    }
    else if (ir_right == 0) {
        Robot_Drive(TURN_SPEED, -TURN_SPEED);
        xe_dang_chay_pid = 0; // Báo hiệu ngắt đường thẳng
    }
    else {
        // Không phải bẻ cua -> Dùng siêu âm để tới/lùi
        if (base_speed != 0) {
            // Có lệnh chạy
            if (xe_dang_chay_pid == 0) {
                // Nhịp đầu tiên chuyển từ "Đứng im" sang "Chạy"
                Robot_Drive_PID_Straight(base_speed, 1); // Bơm cờ reset = 1
                xe_dang_chay_pid = 1; // Khóa cờ lại
            } else {
                // Đang chạy thẳng ngon trớn, tiếp tục duy trì PID
                Robot_Drive_PID_Straight(base_speed, 0);
            }
        } else {
            // Lệnh phanh cứng (Nằm trong dải 6-7.5cm hoặc quá 20cm)
            Robot_Drive(0, 0);
            xe_dang_chay_pid = 0; // Báo hiệu đã dừng
        }
    }
}

void Robot_Drive_PID_Straight(int base_speed, uint8_t reset_pid) {
    int max_pwm = 999;

    // Nếu có cờ reset (xe vừa rẽ xong, bắt đầu đi thẳng lại)
    if (reset_pid) {
        __HAL_TIM_SET_COUNTER(&htim4, 0); // Reset Encoder Trái
        __HAL_TIM_SET_COUNTER(&htim3, 0); // Reset Encoder Phải
        pid_integral = 0.0f;
        pid_prev_error = 0.0f;
    }

    // Nếu lệnh là dừng xe, tắt PID và phanh cứng
    if (base_speed == 0) {
        Robot_Drive(0, 0);
        return;
    }

    // 1. Đọc xung hiện tại
    int16_t pulse_L = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
    int16_t pulse_R = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);

    // Cập nhật lên biến toàn cục để xem Live Expressions
    enc_left = pulse_L;
    enc_right = pulse_R;

    // 2. Tính toán sai số (Bánh nào quay nhanh hơn sẽ có xung lớn hơn)
    float error = (float)(abs((int)pulse_L) - abs((int)pulse_R));

    // 3. Tính PID
    pid_integral += error;
    if (pid_integral > 1000.0f) pid_integral = 1000.0f; // Chống bão hòa (Anti-windup)
    if (pid_integral < -1000.0f) pid_integral = -1000.0f;

    float derivative = error - pid_prev_error;
    float pid_output = (Kp_Sync * error) + (Ki_Sync * pid_integral) + (Kd_Sync * derivative);
    pid_prev_error = error;

    // 4. Bù trừ tốc độ PWM
    int abs_speed = abs(base_speed);
    int direction = (base_speed > 0) ? 1 : -1;

    // Bánh trái đi nhanh (error > 0) -> pid_output dương -> giảm bánh trái, tăng bánh phải
    int pwm_left = abs_speed - (int)pid_output;
    int pwm_right = abs_speed + (int)pid_output;

    // 5. Giới hạn an toàn (0 đến 999)
    if (pwm_left > max_pwm) pwm_left = max_pwm;
    if (pwm_left < 0) pwm_left = 0;
    if (pwm_right > max_pwm) pwm_right = max_pwm;
    if (pwm_right < 0) pwm_right = 0;

    // 6. Cấp lệnh chạy (Nhân lại với hướng để đi lùi hoặc tiến)
    Robot_Drive(pwm_left * direction, pwm_right * direction);
}

void Robot_Drive(int left_speed, int right_speed) {
    // ---- XỬ LÝ BÁNH TRÁI (Hướng: PA0, PA1 | PWM: TIM1_CH1_PA8) ----
    if (left_speed > 0) {
        // Chạy tới
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, left_speed);
    } else if (left_speed < 0) {
        // Chạy lùi
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, -left_speed);
    } else {
        // Dừng
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    }

    // ---- XỬ LÝ BÁNH PHẢI (Hướng: PB13, PB12 | PWM: TIM1_CH2_PA9) ----
    if (right_speed > 0) {
        // Chạy tới
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, right_speed);
    } else if (right_speed < 0) {
        // Chạy lùi
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, -right_speed);
    } else {
        // Dừng
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        bt_rx_count++;
        bt_last_tick = HAL_GetTick();
        bt_phone_linked = 1;
        bt_last_ascii = bt_rx_byte;

        char c = (char)bt_rx_byte;
        if (c >= 32 && c <= 126)
        {
            bt_last_key = c;
        }

        // 1. Chuyen che do bang nut den tren app: 'X' = Bam vat, 'x' = Dieu khien tay
        if (c == 'X' || c == 'x')
        {
            bt_mode = c;
            bt_move_cmd = 'S';
            bt_pid_started = 0;
        }
        else
        {
            // 2. Chuan hoa lenh di chuyen ve chu hoa
            char move_c = c;
            if (move_c >= 'a' && move_c <= 'z')
            {
                move_c = (char)(move_c - 'a' + 'A');
            }

            if (move_c == 'F' || move_c == 'B' || move_c == 'L' || move_c == 'R' || move_c == 'S')
            {
                bt_move_cmd = move_c;
                if (bt_move_cmd != bt_prev_move_cmd)
                {
                    bt_pid_started = 0; // Doi lenh/chieu thi reset PID de khong giat
                    bt_prev_move_cmd = bt_move_cmd;
                }
            }
        }

        // Bat buoc goi lai de nhan byte tiep theo
        HAL_UART_Receive_IT(&huart2, &bt_rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        bt_err_count++;
        bt_last_err = HAL_UART_GetError(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);
        HAL_UART_Receive_IT(&huart2, &bt_rx_byte, 1);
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
