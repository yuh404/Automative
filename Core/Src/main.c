/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Motor.h"
#include "encoder.h"
#include "PID.h"
#include "mpu6050.h"
#include "string.h"
#include "stdio.h"
#include "math.h"
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DELTA_T		0.02f
#define WHEEL_DIS	0.18f
#define WHEEL_RAD	0.0320f

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// Bộ PID Đã được giảm xuống mức an toàn để xe chạy mượt không giật
#define KP_R		30.0f
#define KI_R		50.0f
#define KD_R		0.0f
#define ALPHA_R		0.0f
#define U_ABOVE_R	7200.0f
#define U_BELOW_R	-7200.0f
#define PPR_R		330

#define KP_L		30.0f
#define KI_L		50.0f
#define KD_L		0.0f
#define ALPHA_L		0.0f
#define U_ABOVE_L	7200.0f
#define U_BELOW_L	-7200.0f
#define PPR_L		330

#define RX_BUFF_SIZE	128
#define TX_BUFF_SIZE    128
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx;

/* Definitions for ControlTask */
osThreadId_t ControlTaskHandle;
const osThreadAttr_t ControlTask_attributes = {
  .name = "ControlTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for CommTask */
osThreadId_t CommTaskHandle;
const osThreadAttr_t CommTask_attributes = {
  .name = "CommTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
typedef struct Encoder_x1{
	TIM_HandleTypeDef *htim;
	int32_t count_X4;
	int32_t count_X1;
	int32_t count_Pre;
	uint32_t count_PerRevol;
	float vel_Real;
	float vel_Pre;
	float vel_Fil;
	float Degree;
	float deltaT;
}Encoder_x1;

MotorDC DC_R_Motor = {
  .timDC = &htim2,
  .Channel1 = TIM_CHANNEL_1,
  .Channel2 = TIM_CHANNEL_2,
  .invPWM = MOTOR_PWM_NORMAL,
};
MotorDC DC_L_Motor = {
  .timDC = &htim2,
  .Channel1 = TIM_CHANNEL_3,
  .Channel2 = TIM_CHANNEL_4,
  .invPWM = MOTOR_PWM_NORMAL,
};

Encoder_x1 ENC_R_X1;
Encoder_x1 ENC_L_X1;
MPU6050_t mpu6050;

PID_Param PID_R;
PID_Param PID_L;

volatile int current_command = 0;
volatile float command_value = 0.0f;
volatile uint8_t new_command_flag = 0;
volatile int countL = 0, countR = 0;
float speedRead1 = 0.0f, speedRead2 = 0.0f;      // RPM
float speedRead1_m = 0.0f, speedRead2_m = 0.0f;  // m/s

float vx_set = 0.0f;
float wz_set = 0.0f;
float target_yaw = 0.0f;
uint8_t is_heading_locked = 0;
float kp_yaw = 1.0f; // Đã giảm để bớt lắc đuôi
float kd_yaw = 0.02f; // Đã giảm để bớt lắc đuôi
float last_yaw_error = 0.0f;
float v_L_set_m = 0.0f;
float v_R_set_m = 0.0f;
float DC_L_Target = 0.0f;
float DC_R_Target = 0.0f;

float my_yaw = 0.0f;
uint32_t last_mpu_time = 0;
float gx_offset = 0.0f;

float odom_x = 0.0f;
float odom_y = 0.0f;
float odom_th = 0.0f;

uint32_t last_cmd_time = 0;

char Rx_Buff[RX_BUFF_SIZE];
char Tx_Buff[TX_BUFF_SIZE];

volatile uint8_t flag_timer_20ms = 0;
volatile uint8_t flag_uart_50ms = 0;


// ====================================================================
// KHAI BÁO CÁC BIẾN CHO KỊCH BẢN TỰ HÀNH (STATE MACHINE)
// ====================================================================
typedef enum {
    STATE_INIT,
    STATE_FORWARD_1,
    STATE_TURN_180,
    STATE_FORWARD_2,
    STATE_TURN_LEFT_90,
    STATE_TURN_RIGHT_90,
    STATE_STOP
} RobotState;

RobotState robot_state = STATE_INIT;
float start_odom_x = 0.0f;
float start_odom_y = 0.0f;
float accumulated_yaw = 0.0f; // Biến lưu góc xoay tuyệt đối
uint8_t script_running = 1;
float run_speed = 0.2f;       // Tốc độ chạy thẳng
// ====================================================================
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
void StartDefaultTask(void *argument);
void StartTask02(void *argument);

/* USER CODE BEGIN PFP */
void encoder_Init_x1(Encoder_x1 *enc, uint16_t pulPerRev, float deltaT);
float encoder_GetSpeed_x1(Encoder_x1 *enc, int count);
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
  HAL_Delay(500);
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

  MotorDC_Init(&DC_R_Motor, &htim2, MOTOR_PWM_NORMAL, TIM_CHANNEL_1, TIM_CHANNEL_2);
  MotorDC_Init(&DC_L_Motor, &htim2, MOTOR_PWM_NORMAL, TIM_CHANNEL_3, TIM_CHANNEL_4);

  encoder_Init_x1(&ENC_R_X1, PPR_R, DELTA_T);
  encoder_Init_x1(&ENC_L_X1, PPR_L, DELTA_T);

  PID_SetParameters(&PID_R, KP_R, KI_R, KD_R, ALPHA_R, DELTA_T);
  PID_SetParameters(&PID_L, KP_L, KI_L, KD_L, ALPHA_L, DELTA_T);
  PID_SetSaturate(&PID_R, U_ABOVE_R, U_BELOW_R);
  PID_SetSaturate(&PID_L, U_ABOVE_L, U_BELOW_L);
  PID_Reset(&PID_L);
  PID_Reset(&PID_R);

  PID_R.kB = 20;
  PID_L.kB = 20;

  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, (uint8_t *)Rx_Buff, RX_BUFF_SIZE);

//  MPU6050_Init(&hi2c1);
//  HAL_Delay(100);
//  gx_offset = 0.0f;
//  int calib_count = 500;
//
//  for (int i = 0; i < calib_count; i++) {
//	  MPU6050_Read_All(&hi2c1, &mpu6050);
//	  gx_offset += mpu6050.Gx;
//	  HAL_Delay(2);
//  }
//  gx_offset = gx_offset / (float)calib_count;

  last_cmd_time = HAL_GetTick();
//  HAL_TIM_Base_Start_IT(&htim1);
  last_mpu_time = HAL_GetTick();
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ControlTask */
  ControlTaskHandle = osThreadNew(StartDefaultTask, NULL, &ControlTask_attributes);

  /* creation of CommTask */
  CommTaskHandle = osThreadNew(StartTask02, NULL, &CommTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 72-1;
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
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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

  /* USER CODE END USART1_Init 2 */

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
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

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

  /*Configure GPIO pins : en_B_L_Pin en_B_R_Pin */
  GPIO_InitStruct.Pin = en_B_L_Pin|en_B_R_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : en_A_L_Pin en_A_R_Pin */
  GPIO_InitStruct.Pin = en_A_L_Pin|en_A_R_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == en_A_L_Pin) {
    if (HAL_GPIO_ReadPin(en_B_L_GPIO_Port, en_B_L_Pin)) {
      countL++;
    } else {
      countL--;
    }
  }
  if (GPIO_Pin == en_A_R_Pin) {
    if (HAL_GPIO_ReadPin(en_B_R_GPIO_Port, en_B_R_Pin)) {
      countR++;
    } else {
      countR--;
    }
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if (huart->Instance == USART1) {
	        // CẬP NHẬT THỜI GIAN NHẬN LỆNH MỚI NHẤT ĐỂ RESET WATCHDOG
	        last_cmd_time = HAL_GetTick();

	        // 1. KIỂM TRA LỆNH DỪNG TUYỆT ĐỐI BẰNG CHUỖI
	        if (strstr(Rx_Buff, "(0.000;0.000)") != NULL) {
	            vx_set = 0.0f;
	            wz_set = 0.0f;
	        }
	        else {
	            // 2. Chỉ bóc tách lệnh chạy nếu không phải lệnh dừng
	            char *startbracket = strchr((char *)Rx_Buff, '(');
	            if (startbracket != NULL) {
	                char *semicolon = strchr(startbracket, ';');
	                char *endbracket = strchr(startbracket, ')');
	                if (semicolon != NULL && endbracket != NULL) {
	                    vx_set = atof(startbracket + 1);
	                    wz_set = atof(semicolon + 1);
	                }
	            }
	        }

	        // 3. Reset buffer sạch sẽ
	        memset(Rx_Buff, 0, RX_BUFF_SIZE);
	        HAL_UARTEx_ReceiveToIdle_DMA(huart, (uint8_t *)Rx_Buff, RX_BUFF_SIZE);
	    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART1) {
	        // Nếu UART bị kẹt do nhiễu hoặc tràn, ta phải Abort và mở lại DMA
	        HAL_UART_AbortReceive(huart);
	        memset(Rx_Buff, 0, RX_BUFF_SIZE);
	        HAL_UARTEx_ReceiveToIdle_DMA(huart, (uint8_t *)Rx_Buff, RX_BUFF_SIZE);
	    }
}

float encoder_GetSpeed_x1 (Encoder_x1 *enc,int count) {
	enc->vel_Real = ((count - enc->count_Pre)*60)/(enc->count_PerRevol*enc->deltaT);
	enc->vel_Fil = 0.854 * enc->vel_Fil + 0.0728 * enc->vel_Real+ 0.0728 * enc->vel_Pre;
	enc->vel_Pre = enc->vel_Real;
	enc->count_Pre = count;

	return enc->vel_Real;
}

void encoder_Init_x1(Encoder_x1 *enc, uint16_t pulPerRev, float deltaT)
{
  enc->count_PerRevol = pulPerRev;
  enc->deltaT = deltaT;
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the ControlTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */

	MPU6050_Init(&hi2c1);
	osDelay(100);           // Đã thay HAL_Delay bằng osDelay an toàn
	gx_offset = 0.0f;
	int calib_count = 500;

	for (int i = 0; i < calib_count; i++) {
		  MPU6050_Read_All(&hi2c1, &mpu6050);
		  gx_offset += mpu6050.Gx;
		  osDelay(2);         // Đã thay HAL_Delay bằng osDelay an toàn
	  }
	gx_offset = gx_offset / (float)calib_count;
	last_mpu_time = HAL_GetTick();
  /* Infinite loop */
  for(;;)
  {
	  // ====================================================================
	  	  // KHÔI PHỤC DMA (BẮT BUỘC ĐẶT Ở ĐÂY ĐỂ QUÉT LỖI MỖI 20MS)
	  	  // ====================================================================
	  	  if (huart1.RxState == HAL_UART_STATE_READY) {
	  	      HAL_UARTEx_ReceiveToIdle_DMA(&huart1, (uint8_t *)Rx_Buff, RX_BUFF_SIZE);
	  	  }
	  // 0. ĐỌC MPU6050 GỬI LÊN PI
	          MPU6050_Read_All(&hi2c1, &mpu6050);
	          uint32_t current_time = HAL_GetTick();
	          float dt_yaw = (float)(current_time - last_mpu_time) / 1000.0f;
	          last_mpu_time = current_time;
	          float gx_val = mpu6050.Gx - gx_offset;
	          if (gx_val > -0.3f && gx_val < 0.3f) gx_val = 0.0f;
	          my_yaw += (gx_val * dt_yaw);

	          // 1. LẤY MẪU ENCODER TÍNH GÓC RAW
	          __disable_irq();
	          int snap_R = countR;
	          int snap_L = countL;
	          __enable_irq();

	          static int last_snap_R = 0;
	          static int last_snap_L = 0;
	          int delta_R = snap_R - last_snap_R;
	          int delta_L = snap_L - last_snap_L;
	          last_snap_R = snap_R;
	          last_snap_L = snap_L;

	          float dist_R = (float)delta_R / (float)PPR_R * (2.0f * M_PI * WHEEL_RAD);
	          float dist_L = (float)delta_L / (float)PPR_L * (2.0f * M_PI * WHEEL_RAD);
	          float delta_dist = (dist_R + dist_L) / 2.0f;
	          float delta_theta = (dist_R - dist_L) / WHEEL_DIS;
//	          float turn_deg_this_tick = fabs(delta_theta) * (180.0f / M_PI);

	          odom_th += delta_theta;
	          if (odom_th > M_PI) odom_th -= 2.0f * M_PI;
	          else if (odom_th < -M_PI) odom_th += 2.0f * M_PI;
	          odom_x += delta_dist * cosf(odom_th);
	          odom_y += delta_dist * sinf(odom_th);

	          // ====================================================================
	                  // 2. CƠ CHẾ PHANH AN TOÀN (WATCHDOG CHO ROS 2)
	                  // ====================================================================
	                  // Trong ROS 2, Nav2 sẽ liên tục nã lệnh cmd_vel xuống mỗi 50ms.
	                  // Nếu qua 500ms (0.5 giây) mà STM32 không nhận được lệnh nào mới
	                  // (do rớt mạng Wi-Fi, máy tính treo, hoặc ROS 2 ra lệnh dừng),
	                  // hệ thống phải tự động cắt ga, đưa vx và wz về 0 để xe không bị đâm vào tường.
	                  if (HAL_GetTick() - last_cmd_time > 2000) {
	                      vx_set = 0.0f;
	                      wz_set = 0.0f;
	                      is_heading_locked = 0; // Nhả khóa vô lăng
	                  }

	                  // ====================================================================
	                          // 3. HEADING ASSIST (ĐÃ NÂNG CẤP DÙNG MPU6050 CHỐNG TRƯỢT BÁNH)
	                          // ====================================================================
	                          float wz_final = wz_set;

	                          // Thay vì dùng odom_th của Encoder, ta lấy trực tiếp my_yaw của La bàn
	                          float current_odom_deg = my_yaw;

	                          if (vx_set != 0.0f && wz_set == 0.0f) {
	                              if (!is_heading_locked) {
	                                  target_yaw = current_odom_deg;
	                                  is_heading_locked = 1;
	                                  last_yaw_error = 0.0f;
	                              }
	                              float yaw_error = target_yaw - current_odom_deg;
	                              if (yaw_error > 180.0f)  yaw_error -= 360.0f;
	                              if (yaw_error < -180.0f) yaw_error += 360.0f;

	                              if (yaw_error > -0.5f && yaw_error < 0.5f) {
	                                  wz_final = 0.0f;
	                              } else {
	                                  float error_derivative = (yaw_error - last_yaw_error) / DELTA_T;

	                                  // Tăng hệ số Kp lên 1.5 để vô lăng cứng hơn khi bị tác động
	                                  wz_final = (0.05f * yaw_error) + (0.01f * error_derivative);

	                                  // NỚI RỘNG TRẦN GIỚI HẠN TỪ 0.8 LÊN 2.5 rad/s ĐỂ GỒNG LẠI LỰC ĐẨY MẠNH
	                                  if (wz_final > 2.5f) wz_final = 2.5f;
	                                  else if (wz_final < -2.5f) wz_final = -2.5f;

	                                  last_yaw_error = yaw_error;
	                              }
	                          } else if (wz_set != 0.0f) {
	                              is_heading_locked = 0;
	                          }

	          // 4. TÍNH PID VÀ XUẤT ĐỘNG CƠ
	          v_L_set_m = vx_set - (wz_final * WHEEL_DIS / 2.0f);
	          v_R_set_m = vx_set + (wz_final * WHEEL_DIS / 2.0f);
	          DC_L_Target = (v_L_set_m * 60.0f) / (2.0f * M_PI * WHEEL_RAD);
	          DC_R_Target = (v_R_set_m * 60.0f) / (2.0f * M_PI * WHEEL_RAD);

	          encoder_GetSpeed_x1(&ENC_R_X1, snap_R);
	          encoder_GetSpeed_x1(&ENC_L_X1, snap_L);
	          speedRead2 = ENC_R_X1.vel_Fil;
	          speedRead1 = ENC_L_X1.vel_Fil;

	          if (DC_L_Target == 0.0f && DC_R_Target == 0.0f) {
	              PID_Reset(&PID_R); PID_Reset(&PID_L);
	              MotorDC_Drive(&DC_R_Motor, 0); MotorDC_Drive(&DC_L_Motor, 0);
	          } else {
	              float u_R = PID_Calculate(&PID_R, DC_R_Target, speedRead2);
	              float u_L = PID_Calculate(&PID_L, DC_L_Target, speedRead1);
	              MotorDC_Drive(&DC_R_Motor, (int32_t)u_R); MotorDC_Drive(&DC_L_Motor, -(int32_t)u_L);
	          }

	          // ⚠️ CHỐT CHẶN FREERTOS: Ngủ đúng 20ms
	          osDelay(20);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the CommTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
  /* Infinite loop */
  for(;;)
  {
	  // ĐÃ XÓA: huart1.gState = HAL_UART_STATE_READY;
	          // ĐÃ XÓA: huart1.Lock = HAL_UNLOCKED;

	          // Đóng gói data siêu gọn: ODOM | X(m) | Y(m) | Goc(rad)
	          sprintf(Tx_Buff, "ODOM|%.3f|%.3f|%.3f\n", odom_x, odom_y, odom_th);

	          // Gửi lên ESP32
	          HAL_UART_Transmit_IT(&huart1, (uint8_t *)Tx_Buff, strlen(Tx_Buff));

	          osDelay(50); // Báo cáo với tần số 20Hz cho ROS 2
  }
  /* USER CODE END StartTask02 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM3 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM3)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
