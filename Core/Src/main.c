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
#include "string.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <stdio.h>
#include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
    TickType_t sampleTick;
    uint32_t sequence;
    int32_t encoderCounts;

    uint16_t as5600RawAngle;
    float as5600AngleDeg;
    uint8_t as5600ReadValid;
    uint8_t as5600MagnetDetected;

    float distanceMm;
    float velocityMmS;
    float angleDeg;

    uint8_t valid;
    uint8_t enabled;
} TetherSensorData_t;

typedef struct
{
    TickType_t controlTick;
    uint32_t sensorSequence;
    int32_t encoderCounts;

    /*
     * Tether-following values included in the serial report so the
     * controller can be tested and tuned without using a debugger.
     */
    int32_t encoderHomeCounts;
    int32_t extensionCounts;
    int32_t encoderDeltaCounts;
    uint8_t followState;

    uint16_t as5600RawAngle;
    float as5600AngleDeg;
    uint8_t as5600ReadValid;
    uint8_t as5600MagnetDetected;

    float distanceMm;
    float velocityMmS;
    float angleDeg;

    float leftCommandPercent;
    float rightCommandPercent;

    uint32_t missedSensorSamples;
    uint8_t faultActive;
} MotorTelemetry_t;

//States used by the tether-following controller.
typedef enum
{
    FOLLOW_IDLE = 0,
    FOLLOW_ACTIVE,
    FOLLOW_SETTLING
} FollowState_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SENSOR_STACK_WORDS       512
#define MOTOR_CONTROL_STACK_WORDS    512
#define REPORT_STACK_WORDS           512

#define SENSOR_PRIORITY          (tskIDLE_PRIORITY + 2)
#define MOTOR_CONTROL_PRIORITY       (tskIDLE_PRIORITY + 3)
#define REPORT_PRIORITY              (tskIDLE_PRIORITY + 1)

// The simulated sensor runs every 20 ms, or 50 Hz. Reporting runs every 200 ms, or 5 Hz.
#define SENSOR_PERIOD_MS              20
#define REPORT_PERIOD_MS              200

#define SIM_DISTANCE_STEP_MM          10.0f
#define SIM_MAX_DISTANCE_MM           500.0f

#define SIM_ANGLE_STEP_DEG            5.0f
#define SIM_MAX_ANGLE_DEG             45.0f

#define MOTOR_PWM_MAX_PERCENT    60.0f

// Change either to 1 if that wheel runs backward + calibration
#define LEFT_MOTOR_REVERSED      0
#define RIGHT_MOTOR_REVERSED     0
#define LEFT_MOTOR_TRIM    1.00f
#define RIGHT_MOTOR_TRIM   1.00f

// Motor control macros
#define TETHER_TARGET_MM                100.0f
#define DISTANCE_DEADBAND_MM              5.0f
#define DISTANCE_KP                       0.5f

#define CONTROL_MAX_PERCENT              45.0f
#define REVERSE_MAX_PERCENT              30.0f
#define MOTOR_MIN_LINEAR_PERCENT         30.0f

#define COMMAND_SLEW_PERCENT_PER_CYCLE    5.0f

// AMT102-V
#define ENCODER_PULL_SIGN                         1
#define FOLLOW_START_COUNTS                    8000
#define FOLLOW_RELEASE_COUNTS                  1500
#define ENCODER_STILL_COUNTS_PER_SAMPLE          25
#define HOME_SETTLE_SAMPLES                      10
#define FOLLOW_POSITION_GAIN_PERCENT_PER_COUNT   0.0005f
#define FOLLOW_BASE_MAX_PERCENT                  40.0f
#define PULL_RATE_GAIN_PERCENT_PER_COUNT          0.004f
#define PULL_RATE_MAX_BOOST_PERCENT               5.0f
#define PULL_RATE_FILTER_NEW_SAMPLE_WEIGHT        0.35f

// AS5600 macros
#define AS5600_I2C_ADDRESS              (0x36 << 1)
#define AS5600_STATUS_REGISTER           0x0B
#define AS5600_RAW_ANGLE_HIGH_REGISTER   0x0C
#define AS5600_MAGNET_DETECTED_MASK      0x20

#define ANGLE_DEADBAND_DEG                4.0f
#define ANGLE_GAIN_PERCENT_PER_DEG        0.8f
#define TURN_MAX_PERCENT                 15.0f
#define AS5600_CALIBRATION_SAMPLES       25
#define AS5600_STEERING_SIGN              1.0f
#define AS5600_MAX_ANGLE_DEG             45.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
#if defined ( __ICCARM__ ) /*!< IAR Compiler */
#pragma location=0x2007c000
ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
#pragma location=0x2007c0a0
ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */

#elif defined ( __CC_ARM )  /* MDK ARM Compiler */

__attribute__((at(0x2007c000))) ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
__attribute__((at(0x2007c0a0))) ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */

#elif defined ( __GNUC__ ) /* GNU Compiler */

ETH_DMADescTypeDef DMARxDscrTab[ETH_RX_DESC_CNT] __attribute__((section(".RxDecripSection"))); /* Ethernet Rx DMA Descriptors */
ETH_DMADescTypeDef DMATxDscrTab[ETH_TX_DESC_CNT] __attribute__((section(".TxDecripSection")));   /* Ethernet Tx DMA Descriptors */
#endif

ETH_TxPacketConfig TxConfig;

ETH_HandleTypeDef heth;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart3;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
static QueueHandle_t keyboardQueue = NULL;
static QueueHandle_t sensorQueue = NULL;
static QueueHandle_t telemetryQueue = NULL;

static TaskHandle_t sensorTaskHandle = NULL;
static TaskHandle_t motorControlTaskHandle = NULL;
static TaskHandle_t reportingTaskHandle = NULL;

//needs uartRxByte to remain in memory after the receive function returns
static uint8_t uartRxByte = 0;
//record failures
static volatile uint32_t keyboardDropped = 0;
static volatile uint8_t uartRxFault = 0;
//these will help document invalid-input and communication testing
static volatile uint32_t invalidKeyboardCommands = 0;
static volatile uint32_t uartTxErrors = 0;

//AMT102-V
static uint16_t amt102PreviousRawCount = 0;
static int32_t amt102AccumulatedCounts = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_ETH_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_TIM3_Init(void);
static void MX_I2C1_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
extern void SEGGER_SYSVIEW_Conf(void);

static void SensorTask(void *argument);
static void MotorControlTask(void *argument);
static void ReportingTask(void *argument);
static void Motor_SetChannel(GPIO_TypeDef *in1Port,
                             uint16_t in1Pin,
                             GPIO_TypeDef *in2Port,
                             uint16_t in2Pin,
                             uint32_t timerChannel,
                             float speedPercent);

static void Motor_Set(float leftPercent, float rightPercent);
static void Motor_Disable(void);

static float ClampFloat(float value,
                        float minimum,
                        float maximum);

static float AbsoluteFloat(float value);

static float SlewLimit(float requested,
                       float previous,
                       float maximumStep);

//AMT102-V
static void AMT102_ResetCounts(void);
static int32_t AMT102_UpdateCounts(void);

//AS5600
static HAL_StatusTypeDef AS5600_ReadRaw(uint16_t *rawAngle,
										uint8_t *magnetDetected);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void Motor_SetChannel(GPIO_TypeDef *in1Port,
                             uint16_t in1Pin,
                             GPIO_TypeDef *in2Port,
                             uint16_t in2Pin,
                             uint32_t timerChannel,
                             float speedPercent)
{
    uint32_t pulse;

    if (speedPercent > MOTOR_PWM_MAX_PERCENT)
    {
        speedPercent = MOTOR_PWM_MAX_PERCENT;
    }
    else if (speedPercent < -MOTOR_PWM_MAX_PERCENT)
    {
        speedPercent = -MOTOR_PWM_MAX_PERCENT;
    }

    /*
     * Remove PWM before changing the direction pins.
     */
    __HAL_TIM_SET_COMPARE(&htim1, timerChannel, 0);

    if (speedPercent > 0.0f)
    {
        HAL_GPIO_WritePin(in1Port, in1Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(in2Port, in2Pin, GPIO_PIN_RESET);
    }
    else if (speedPercent < 0.0f)
    {
        HAL_GPIO_WritePin(in1Port, in1Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2Port, in2Pin, GPIO_PIN_SET);

        speedPercent = -speedPercent;
    }
    else
    {
        HAL_GPIO_WritePin(in1Port, in1Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2Port, in2Pin, GPIO_PIN_RESET);
        return;
    }

    pulse = (uint32_t)(
        (speedPercent * (float)htim1.Init.Period) / 100.0f);

    __HAL_TIM_SET_COMPARE(&htim1, timerChannel, pulse);
}

static void Motor_Set(float leftPercent, float rightPercent)
{
	//Feedforward calibration for motor mismatch.
	leftPercent *= LEFT_MOTOR_TRIM;
	rightPercent *= RIGHT_MOTOR_TRIM;

#if LEFT_MOTOR_REVERSED
    leftPercent = -leftPercent;
#endif

#if RIGHT_MOTOR_REVERSED
    rightPercent = -rightPercent;
#endif

    /* Motor A and TIM1 channel 1 control the left motor. */
    Motor_SetChannel(AIN1_GPIO_Port,
                     AIN1_Pin,
                     AIN2_GPIO_Port,
                     AIN2_Pin,
                     TIM_CHANNEL_1,
                     leftPercent);

    /* Motor B and TIM1 channel 2 control the right motor. */
    Motor_SetChannel(BIN1_GPIO_Port,
                     BIN1_Pin,
                     BIN2_GPIO_Port,
                     BIN2_Pin,
                     TIM_CHANNEL_2,
                     rightPercent);
}

static void Motor_Disable(void)
{
    /*
     * STBY low provides a hardware-level driver disable.
     */
    HAL_GPIO_WritePin(STBY_GPIO_Port,
                      STBY_Pin,
                      GPIO_PIN_RESET);

    Motor_Set(0.0f, 0.0f);
}

static float ClampFloat(float value,
                        float minimum,
                        float maximum)
{
    if (value > maximum)
    {
        return maximum;
    }

    if (value < minimum)
    {
        return minimum;
    }

    return value;
}

static float AbsoluteFloat(float value)
{
    if (value < 0.0f)
    {
        return -value;
    }

    return value;
}

static float SlewLimit(float requested,
                       float previous,
                       float maximumStep)
{
    float difference = requested - previous;

    if (difference > maximumStep)
    {
        return previous + maximumStep;
    }

    if (difference < -maximumStep)
    {
        return previous - maximumStep;
    }

    return requested;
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_ETH_Init();
  MX_TIM1_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_TIM3_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  SEGGER_SYSVIEW_Conf();


  //AMT102-V
  if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
  {
      Error_Handler();
  }

  AMT102_ResetCounts();


  //Motors
  Motor_Disable();

  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
      Error_Handler();
  }

  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK)
  {
      Error_Handler();
  }

  // Guarantee zero duty cycle after starting PWM.
  Motor_Disable();



  // Queues and Tasks:
  keyboardQueue = xQueueCreate(16, sizeof(uint8_t));
  sensorQueue = xQueueCreate(1, sizeof(TetherSensorData_t));
  telemetryQueue = xQueueCreate(1, sizeof(MotorTelemetry_t));

  if ((keyboardQueue == NULL) ||
      (sensorQueue == NULL) ||
      (telemetryQueue == NULL))
  {
      Error_Handler();
  }

  if (xTaskCreate(SensorTask,
                  "Sensor",
                  SENSOR_STACK_WORDS,
                  NULL,
                  SENSOR_PRIORITY,
                  &sensorTaskHandle) != pdPASS)
  {
      Error_Handler();
  }

  if (xTaskCreate(MotorControlTask,
                  "MotorCtrl",
                  MOTOR_CONTROL_STACK_WORDS,
                  NULL,
                  MOTOR_CONTROL_PRIORITY,
                  &motorControlTaskHandle) != pdPASS)
  {
      Error_Handler();
  }

  if (xTaskCreate(ReportingTask,
                  "Report",
                  REPORT_STACK_WORDS,
                  NULL,
                  REPORT_PRIORITY,
                  &reportingTaskHandle) != pdPASS)
  {
      Error_Handler();
  }

  vTaskStartScheduler();

  /* The scheduler should never return. */
  Error_Handler();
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
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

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

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ETH Initialization Function
  * @param None
  * @retval None
  */
static void MX_ETH_Init(void)
{

  /* USER CODE BEGIN ETH_Init 0 */

  /* USER CODE END ETH_Init 0 */

   static uint8_t MACAddr[6];

  /* USER CODE BEGIN ETH_Init 1 */

  /* USER CODE END ETH_Init 1 */
  heth.Instance = ETH;
  MACAddr[0] = 0x00;
  MACAddr[1] = 0x80;
  MACAddr[2] = 0xE1;
  MACAddr[3] = 0x00;
  MACAddr[4] = 0x00;
  MACAddr[5] = 0x00;
  heth.Init.MACAddr = &MACAddr[0];
  heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
  heth.Init.TxDesc = DMATxDscrTab;
  heth.Init.RxDesc = DMARxDscrTab;
  heth.Init.RxBuffLen = 1524;

  /* USER CODE BEGIN MACADDRESS */

  /* USER CODE END MACADDRESS */

  if (HAL_ETH_Init(&heth) != HAL_OK)
  {
    Error_Handler();
  }

  memset(&TxConfig, 0 , sizeof(ETH_TxPacketConfig));
  TxConfig.Attributes = ETH_TX_PACKETS_FEATURES_CSUM | ETH_TX_PACKETS_FEATURES_CRCPAD;
  TxConfig.ChecksumCtrl = ETH_CHECKSUM_IPHDR_PAYLOAD_INSERT_PHDR_CALC;
  TxConfig.CRCPadCtrl = ETH_CRC_PAD_INSERT;
  /* USER CODE BEGIN ETH_Init 2 */

  /* USER CODE END ETH_Init 2 */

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
  hi2c1.Init.Timing = 0x20303E5D;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 4799;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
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
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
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
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOF, BIN2_Pin|BIN1_Pin|AIN2_Pin|AIN1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : BIN2_Pin BIN1_Pin AIN2_Pin AIN1_Pin */
  GPIO_InitStruct.Pin = BIN2_Pin|BIN1_Pin|AIN2_Pin|AIN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pin : STBY_Pin */
  GPIO_InitStruct.Pin = STBY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STBY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void AMT102_ResetCounts(void)
{
    __HAL_TIM_SET_COUNTER(&htim3, 0);

    amt102PreviousRawCount = 0;
    amt102AccumulatedCounts = 0;
}

static int32_t AMT102_UpdateCounts(void)
{
    uint16_t currentRawCount;
    int32_t countDifference;

    currentRawCount = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    countDifference = (int32_t)currentRawCount - (int32_t)amt102PreviousRawCount;

    /*
     * Correct for the 16-bit timer wrapping between
     * 65535 and 0.
     */
    if (countDifference > 32767)
    {
        countDifference -= 65536;
    }
    else if (countDifference < -32768)
    {
        countDifference += 65536;
    }

    amt102PreviousRawCount = currentRawCount;
    amt102AccumulatedCounts += countDifference;

    return amt102AccumulatedCounts;
}

static HAL_StatusTypeDef AS5600_ReadRaw(uint16_t *rawAngle,
										uint8_t *magnetDetected)
{
    uint8_t status;
    uint8_t angleData[2];
    HAL_StatusTypeDef halStatus;

    if ((rawAngle == NULL) || (magnetDetected == NULL))
    {
        return HAL_ERROR;
    }

    halStatus = HAL_I2C_Mem_Read(&hi2c1,
    							 AS5600_I2C_ADDRESS,
								 AS5600_STATUS_REGISTER,
								 I2C_MEMADD_SIZE_8BIT,
								 &status,
								 1,
								 10);

    if (halStatus != HAL_OK)
    {
        return halStatus;
    }

    halStatus = HAL_I2C_Mem_Read(&hi2c1,
    							 AS5600_I2C_ADDRESS,
								 AS5600_RAW_ANGLE_HIGH_REGISTER,
								 I2C_MEMADD_SIZE_8BIT,
								 angleData,
								 2,
								 10);

    if (halStatus != HAL_OK)
    {
        return halStatus;
    }

    *rawAngle = (uint16_t)(((uint16_t)(angleData[0] & 0x0F) << 8) | angleData[1]);

    if ((status & AS5600_MAGNET_DETECTED_MASK) != 0)
    {
        *magnetDetected = 1;
    }
    else
    {
        *magnetDetected = 0;
    }

    return HAL_OK;
}


static void SensorTask(void *argument)
{
    TetherSensorData_t sensorData = {0};

    TickType_t lastWakeTime;
    const TickType_t sensorPeriod = pdMS_TO_TICKS(SENSOR_PERIOD_MS);

    uint8_t key = 0;
    float previousDistanceMm = 0.0f;

    /*
     * AS5600 startup calibration variables.
     *
     * The raw AS5600 angle wraps from 4095 back to 0, so calibration
     * readings are unwrapped around the first reading before averaging.
     */
    uint16_t as5600CenterRaw = 0;
    uint16_t as5600CalibrationReferenceRaw = 0;
    uint16_t as5600CalibrationCount = 0;

    int32_t as5600CalibrationSum = 0;
    int32_t as5600RawDifference = 0;
    int32_t as5600AverageRaw = 0;

    uint8_t as5600Calibrated = 0;

    (void)argument;

    sensorData.distanceMm = TETHER_TARGET_MM;
    sensorData.velocityMmS = 0.0f;
    sensorData.angleDeg = 0.0f;
    sensorData.valid = 1;
    sensorData.enabled = 1;

    /*
    * The previous and current distances must initially match.
    * Otherwise, the first velocity calculation would see a
    * false jump from 0 mm to the target distance.
    */
    previousDistanceMm = sensorData.distanceMm;

    /*
     * Begin interrupt-driven UART reception.
     */
    if (HAL_UART_Receive_IT(&huart3, &uartRxByte, 1) != HAL_OK)
    {
        Error_Handler();
    }

    lastWakeTime = xTaskGetTickCount();

    for (;;)
    {
        /*
         * Physical emergency stop
         * -----------------------
         * The blue USER button (B1) is connected to PC13 and reads
         * high while pressed.
         *
         * The stop is latched by setting enabled and valid to zero.
         * Releasing the button will not restart the motors; the board
         * must be reset before operation can resume.
         *
         * This task executes every 20 ms, so the button is checked
         * within one sensor period.
         */
        if (HAL_GPIO_ReadPin(USER_Btn_GPIO_Port,
                             USER_Btn_Pin) == GPIO_PIN_SET)
        {
            sensorData.enabled = 0;
            sensorData.valid = 0;

            /*
             * Disable the motor driver immediately instead of waiting
             * for the next motor-control calculation.
             */
            Motor_Disable();

            /*
             * Turn on the red LED to indicate that the emergency stop
             * has been latched.
             */
            HAL_GPIO_WritePin(LD3_GPIO_Port,
                              LD3_Pin,
                              GPIO_PIN_SET);
        }

        /*
         * Empty the keyboard queue once per sensor period.
         * Drain pending UART command events at the start of each
         * 20 ms sensor cycle. UART reception remains interrupt-driven.
         */
        while (xQueueReceive(keyboardQueue, &key, 0) == pdPASS)
        {
            /* Convert lowercase letters to uppercase. */
            if ((key >= 'a') && (key <= 'z'))
            {
                key = (uint8_t)(key - ('a' - 'A'));
            }

            switch (key)
            {
                case 'W':
                    sensorData.distanceMm += SIM_DISTANCE_STEP_MM;

                    if (sensorData.distanceMm > SIM_MAX_DISTANCE_MM)
                    {
                        sensorData.distanceMm = SIM_MAX_DISTANCE_MM;
                    }

                    HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
                    break;

                case 'S':
                    sensorData.distanceMm -= SIM_DISTANCE_STEP_MM;

                    if (sensorData.distanceMm < 0.0f)
                    {
                        sensorData.distanceMm = 0.0f;
                    }

                    HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
                    break;

                case 'A':
                    sensorData.angleDeg -= SIM_ANGLE_STEP_DEG;

                    if (sensorData.angleDeg < -SIM_MAX_ANGLE_DEG)
                    {
                        sensorData.angleDeg = -SIM_MAX_ANGLE_DEG;
                    }

                    HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
                    break;

                case 'D':
                    sensorData.angleDeg += SIM_ANGLE_STEP_DEG;

                    if (sensorData.angleDeg > SIM_MAX_ANGLE_DEG)
                    {
                        sensorData.angleDeg = SIM_MAX_ANGLE_DEG;
                    }

                    HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
                    break;

                case 'C':
                    sensorData.angleDeg = 0.0f;
                    HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
                    break;

                case 'X':
                    /*
                     * Latching software emergency stop.
                     * A board reset is required to restart this test.
                     */
                    sensorData.enabled = 0;
                    sensorData.valid = 0;

                    HAL_GPIO_WritePin(STBY_GPIO_Port,
                                      STBY_Pin,
                                      GPIO_PIN_RESET);

                    HAL_GPIO_WritePin(LD3_GPIO_Port,
                                      LD3_Pin,
                                      GPIO_PIN_SET);
                    break;

                case '\r':
                case '\n':
                    /* Ignore terminal line-ending characters. */
                    break;

                default:
                    invalidKeyboardCommands++;
                    break;
            }
        }


        /*
         * Read the AS5600 once during each 20 ms sensor cycle.
         */
        if (AS5600_ReadRaw(&sensorData.as5600RawAngle,
                           &sensorData.as5600MagnetDetected) == HAL_OK)
        {
            sensorData.as5600ReadValid = 1;

            /*
             * This is the absolute AS5600 angle displayed in PuTTY.
             * It ranges from approximately 0 to 359 degrees.
             */
            sensorData.as5600AngleDeg = ((float)sensorData.as5600RawAngle * 360.0f) / 4096.0f;

            if (sensorData.as5600MagnetDetected != 0)
            {
                if (as5600Calibrated == 0)
                {
                    /*
                     * Use the first valid reading as the reference around
                     * which the remaining calibration readings are unwrapped.
                     */
                    if (as5600CalibrationCount == 0)
                    {
                        as5600CalibrationReferenceRaw = sensorData.as5600RawAngle;
                        as5600CalibrationSum = sensorData.as5600RawAngle;
                    }
                    else
                    {
                        as5600RawDifference = (int32_t)sensorData.as5600RawAngle - (int32_t)as5600CalibrationReferenceRaw;

                        /*
                         * Correct differences that cross the AS5600's
                         * 0/4095 boundary.
                         */
                        if (as5600RawDifference > 2048)
                        {
                            as5600RawDifference -= 4096;
                        }
                        else if (as5600RawDifference < -2048)
                        {
                            as5600RawDifference += 4096;
                        }

                        as5600CalibrationSum += (int32_t)as5600CalibrationReferenceRaw + as5600RawDifference;
                    }

                    as5600CalibrationCount++;

                    /*
                     * Keep steering straight while calibration is running.
                     */
                    sensorData.angleDeg = 0.0f;

                    if (as5600CalibrationCount >= AS5600_CALIBRATION_SAMPLES)
                    {
                        as5600AverageRaw = as5600CalibrationSum / (int32_t)as5600CalibrationCount;

                        /*
                         * Convert the averaged unwrapped result back into
                         * the normal AS5600 range of 0 to 4095.
                         */
                        while (as5600AverageRaw < 0)
                        {
                            as5600AverageRaw += 4096;
                        }

                        while (as5600AverageRaw >= 4096)
                        {
                            as5600AverageRaw -= 4096;
                        }

                        as5600CenterRaw = (uint16_t)as5600AverageRaw;
                        as5600Calibrated = 1;
                    }
                }
                else
                {
                    /*
                     * Calculate the shortest angular difference between
                     * the current reading and the calibrated straight-ahead
                     * position.
                     */
                    as5600RawDifference = (int32_t)sensorData.as5600RawAngle - (int32_t)as5600CenterRaw;

                    if (as5600RawDifference > 2048)
                    {
                        as5600RawDifference -= 4096;
                    }
                    else if (as5600RawDifference < -2048)
                    {
                        as5600RawDifference += 4096;
                    }

                    /*
                     * Convert the signed raw difference into degrees.
                     */
                    sensorData.angleDeg = AS5600_STEERING_SIGN * ((float)as5600RawDifference * 360.0f) / 4096.0f;
                    sensorData.angleDeg = ClampFloat(sensorData.angleDeg, -AS5600_MAX_ANGLE_DEG, AS5600_MAX_ANGLE_DEG);
                }
            }
            else
            {
                /*
                 * I2C communication succeeded, but the AS5600 does not
                 * detect a usable magnetic field. Continue straight.
                 */
                sensorData.angleDeg = 0.0f;

                /*
                 * If startup calibration has not finished, restart it when
                 * the magnet becomes available.
                 */
                if (as5600Calibrated == 0)
                {
                    as5600CalibrationCount = 0;
                    as5600CalibrationSum = 0;
                }
            }
        }
        else
        {
            /*
             * An I2C failure disables steering but does not disable the
             * already-working forward tether-following controller.
             */
            sensorData.as5600RawAngle = 0;
            sensorData.as5600AngleDeg = 0.0f;
            sensorData.as5600ReadValid = 0;
            sensorData.as5600MagnetDetected = 0;
            sensorData.angleDeg = 0.0f;

            if (as5600Calibrated == 0)
            {
                as5600CalibrationCount = 0;
                as5600CalibrationSum = 0;
            }
        }

        sensorData.sampleTick = xTaskGetTickCount();
        sensorData.sequence++;
        sensorData.encoderCounts = AMT102_UpdateCounts();

        /*
         * Estimate velocity from the change in simulated distance
         * over the fixed 20 ms sampling period.
         */
        sensorData.velocityMmS = (sensorData.distanceMm - previousDistanceMm) / ((float)SENSOR_PERIOD_MS / 1000.0f);
        previousDistanceMm = sensorData.distanceMm;

        /*
         * sensorQueue has one position, so overwrite it with the
         * newest coherent sensor snapshot.
         */
        xQueueOverwrite(sensorQueue, &sensorData);

        /*
         * Maintain an absolute 20 ms schedule.
         */
        vTaskDelayUntil(&lastWakeTime, sensorPeriod);
    }
}

static void MotorControlTask(void *argument)
{
    TetherSensorData_t sensorData = {0};
    MotorTelemetry_t telemetry = {0};

    int32_t previousEncoderCounts = 0;
    int32_t encoderDeltaCounts = 0;
    int32_t absoluteEncoderDelta = 0;
    /*
     * homeEncoderCounts is the accumulated encoder position at which
     * the tether was last observed to be completely retracted.
     */
    int32_t homeEncoderCounts = 0;
    /*
     * extensionCounts is the pull distance relative to the adaptive
     * home position. Negative values are treated as zero.
     */
    int32_t extensionCounts = 0;

    uint8_t havePreviousEncoderCount = 0;
    uint16_t settleSampleCount = 0;

    FollowState_t followState = FOLLOW_IDLE;

    float linearCommand;
    float turnCommand;

    float leftRequested;
    float rightRequested;

    float leftCommand = 0.0f;
    float rightCommand = 0.0f;

    float previousLeftCommand = 0.0f;
    float previousRightCommand = 0.0f;

    float maximumMagnitude;
    float scale;

    float outwardEncoderDelta = 0.0f;
    float filteredOutwardEncoderDelta = 0.0f;
    float pullRateBoost = 0.0f;

    (void)argument;

    /*
     * Begin with the motor driver disabled.
     */
    Motor_Disable();

    for (;;)
    {
        if (xQueueReceive(sensorQueue,
                          &sensorData,
                          pdMS_TO_TICKS(100)) == pdPASS)	//fault timeout = 100ms; it blocks for 100ms
        {
            telemetry.controlTick = xTaskGetTickCount();
            telemetry.sensorSequence = sensorData.sequence;
            telemetry.encoderCounts = sensorData.encoderCounts;

            if (havePreviousEncoderCount == 0)
            {
                /*
                 * The first valid sample establishes the initial home.
                 * The tether should be retracted when the board starts.
                 */
                previousEncoderCounts = sensorData.encoderCounts;
                homeEncoderCounts = sensorData.encoderCounts;
                encoderDeltaCounts = 0;
                havePreviousEncoderCount = 1;
            }
            else
            {
                /*
                 * encoderCounts is already an unwrapped accumulated position,
                 * so a simple subtraction gives movement during this sample.
                 */
                encoderDeltaCounts = sensorData.encoderCounts - previousEncoderCounts;
                previousEncoderCounts = sensorData.encoderCounts;
            }

            /*
             * Convert the accumulated encoder position into tether extension
             * relative to the most recently established home position.
             */
            extensionCounts = ENCODER_PULL_SIGN * (sensorData.encoderCounts - homeEncoderCounts);

            /*
             * Positive outwardEncoderDelta means the tether is being pulled out.
             * Retraction does not generate a speed boost.
             */
            outwardEncoderDelta = ENCODER_PULL_SIGN * (float)encoderDeltaCounts;

            if (outwardEncoderDelta < (float)ENCODER_STILL_COUNTS_PER_SAMPLE)
            {
                outwardEncoderDelta = 0.0f;
            }

            /*
             * Smooth the measured pull rate to reduce sudden speed changes
             * caused by encoder noise.
             */
            filteredOutwardEncoderDelta = ((1.0f - PULL_RATE_FILTER_NEW_SAMPLE_WEIGHT) * filteredOutwardEncoderDelta)
            								+ (PULL_RATE_FILTER_NEW_SAMPLE_WEIGHT * outwardEncoderDelta);

            /*
             * A small amount of mechanical overshoot may place the retractor
             * slightly beyond its previous home position. That does not
             * represent a negative tether extension.
             */
            if (extensionCounts < 0)
            {
                extensionCounts = 0;
            }

            telemetry.as5600RawAngle = sensorData.as5600RawAngle;
            telemetry.as5600AngleDeg = sensorData.as5600AngleDeg;
            telemetry.as5600ReadValid = sensorData.as5600ReadValid;
            telemetry.as5600MagnetDetected = sensorData.as5600MagnetDetected;

            telemetry.distanceMm = sensorData.distanceMm;
            telemetry.velocityMmS = sensorData.velocityMmS;
            telemetry.angleDeg = sensorData.angleDeg;

            telemetry.faultActive = ((sensorData.valid == 0) ||
            						 (sensorData.enabled == 0));

            if (telemetry.faultActive != 0)
            {
                /*
                 * Faults stop immediately without acceleration limiting.
                 */
                leftCommand = 0.0f;
                rightCommand = 0.0f;

                previousLeftCommand = 0.0f;
                previousRightCommand = 0.0f;

                Motor_Disable();
            }
            else
            {
                /*
                 * Positive error means the tether is farther out than
                 * the desired distance, so the cart moves forward.
                 *
                 * Negative error commands reverse motion.
                 */

//            	/*
//            	 * Rate-based tether control.
//            	 * A positive outward change commands forward movement.
//            	 * Retraction and small encoder fluctuations command zero.
//            	 */
//            	if (outwardEncoderDelta <= ENCODER_DELTA_DEADBAND_COUNTS)
//            	{
//            	    linearCommand = 0.0f;
//            	}
//            	else
//            	{
//            	    linearCommand =
//            	        ENCODER_DELTA_GAIN_PERCENT * outwardEncoderDelta;
//
//            	    linearCommand = ClampFloat(linearCommand,
//            	                               0.0f,
//            	                               CONTROL_MAX_PERCENT);
//
//            	    /*
//            	     * Overcome motor static friction.
//            	     */
//            	    if (linearCommand < MOTOR_MIN_LINEAR_PERCENT)
//            	    {
//            	        linearCommand = MOTOR_MIN_LINEAR_PERCENT;
//            	    }

            	/*
            	 * Position-following tether control
            	 * ---------------------------------
            	 * The encoder's rate of change is used only to determine whether
            	 * the retractor has stopped moving. Motor operation is based on
            	 * how far the tether remains extended from its adaptive home.
            	 */

            	/* Calculate the magnitude of movement during this 20 ms sample. */
            	absoluteEncoderDelta = encoderDeltaCounts;

            	if (absoluteEncoderDelta < 0)
            	{
            	    absoluteEncoderDelta = -absoluteEncoderDelta;
            	}

            	/*
            	 * Hysteresis prevents repeated starting and stopping near the
            	 * released position:
            	 *
            	 * - Start above FOLLOW_START_COUNTS.
            	 * - Stop below FOLLOW_RELEASE_COUNTS.
            	 */
            	if (followState == FOLLOW_IDLE)
            	{
            	    if (extensionCounts >= FOLLOW_START_COUNTS)
            	    {
            	        followState = FOLLOW_ACTIVE;
            	        settleSampleCount = 0;
            	    }
            	}
            	else if (followState == FOLLOW_ACTIVE)
            	{
            	    if (extensionCounts <= FOLLOW_RELEASE_COUNTS)
            	    {
            	        /*
            	         * The tether has entered the released region. Command the
            	         * motors toward zero and wait for the mechanism to settle.
            	         */
            	        followState = FOLLOW_SETTLING;
            	        settleSampleCount = 0;
            	    }
            	}
            	else /* FOLLOW_SETTLING */
            	{
            	    /*
            	     * If the tether is pulled again before settling finishes,
            	     * immediately return to active following.
            	     */
            	    if (extensionCounts >= FOLLOW_START_COUNTS)
            	    {
            	        followState = FOLLOW_ACTIVE;
            	        settleSampleCount = 0;
            	    }
            	    else if (absoluteEncoderDelta <= ENCODER_STILL_COUNTS_PER_SAMPLE)
            	    {
            	        settleSampleCount++;

            	        if (settleSampleCount >= HOME_SETTLE_SAMPLES)
            	        {
            	            /*
            	             * The retractor has stopped inside the released region.
            	             * Its final position becomes zero for the next pull.
            	             * This accommodates endpoints such as 29, 600, or
            	             * 1100 counts without requiring an exact return to zero.
            	             */
            	            homeEncoderCounts = sensorData.encoderCounts;
            	            extensionCounts = 0;

            	            followState = FOLLOW_IDLE;
            	            settleSampleCount = 0;
            	        }
            	    }
            	    else
            	    {
            	        /*
            	         * Movement restarted, so the 200 ms settling timer must
            	         * begin again.
            	         */
            	        settleSampleCount = 0U;
            	    }
            	}

            	/*
            	 * Generate a forward command only while actively following.
            	 * The minimum output overcomes motor static friction, while the
            	 * position term increases speed as the tether is pulled farther.
            	 */
            	if (followState == FOLLOW_ACTIVE)
            	{
            	    /*
            	     * Base speed depends on how far the tether remains extended.
            	     */
            	    linearCommand =
            	        MOTOR_MIN_LINEAR_PERCENT +
            	        FOLLOW_POSITION_GAIN_PERCENT_PER_COUNT *
            	        (float)(extensionCounts - FOLLOW_RELEASE_COUNTS);

            	    linearCommand = ClampFloat(linearCommand,
            	                               MOTOR_MIN_LINEAR_PERCENT,
            	                               FOLLOW_BASE_MAX_PERCENT);

            	    /*
            	     * Add a temporary feed-forward boost when the user pulls the
            	     * tether outward quickly.
            	     */
            	    pullRateBoost = PULL_RATE_GAIN_PERCENT_PER_COUNT * filteredOutwardEncoderDelta;
            	    pullRateBoost = ClampFloat(pullRateBoost,
            	                               0.0f,
            	                               PULL_RATE_MAX_BOOST_PERCENT);
            	    linearCommand += pullRateBoost;
            	    linearCommand = ClampFloat(linearCommand,
            	                               MOTOR_MIN_LINEAR_PERCENT,
            	                               CONTROL_MAX_PERCENT);
            	}
            	else
            	{
            	    linearCommand = 0.0f;
            	    pullRateBoost = 0.0f;

            	    /*
            	     * Remove stored pull-rate history while stopped so an old pull
            	     * cannot affect the next movement.
            	     */
            	    filteredOutwardEncoderDelta = 0.0f;
            	}

            	/*
            	 * Convert the AS5600 tether angle into differential steering.
            	 *
            	 * Steering is disabled while stopped so moving the tether sideways
            	 * cannot make the robot rotate in place.
            	 *
            	 * Steering is also disabled if I2C communication or magnet detection
            	 * is unavailable. Forward tether following can still operate.
            	 */
            	if ((linearCommand <= 0.0f) ||
            	    (sensorData.as5600ReadValid == 0) ||
            	    (sensorData.as5600MagnetDetected == 0) ||
            	    (AbsoluteFloat(sensorData.angleDeg) <= ANGLE_DEADBAND_DEG))
            	{
            	    turnCommand = 0.0f;
            	}
            	else
            	{
            	    turnCommand = ANGLE_GAIN_PERCENT_PER_DEG * sensorData.angleDeg;

            	    /*
            	     * Prevent an aggressive steering command from reversing the
            	     * inside wheel.
            	     */
            	    turnCommand = ClampFloat(turnCommand,
            	                             -TURN_MAX_PERCENT,
            	                             TURN_MAX_PERCENT);
            	}

                /*
                 * Differential-drive mixing.
                 *
                 * Positive angle means the tether is pulled right:
                 * increase the left wheel and decrease the right wheel.
                 */
                leftRequested = linearCommand + turnCommand;
                rightRequested = linearCommand - turnCommand;

                /*
                 * Scale both commands together if either exceeds
                 * the commissioning limit. This preserves their ratio.
                 */
                maximumMagnitude = AbsoluteFloat(leftRequested);

                if (AbsoluteFloat(rightRequested) > maximumMagnitude)
                {
                    maximumMagnitude = AbsoluteFloat(rightRequested);
                }

                if (maximumMagnitude > CONTROL_MAX_PERCENT)
                {
                    scale = CONTROL_MAX_PERCENT / maximumMagnitude;
                    leftRequested *= scale;
                    rightRequested *= scale;
                }

                /*
                 * Limit normal acceleration and deceleration.
                 */
                leftCommand = SlewLimit(leftRequested,
                						previousLeftCommand,
										COMMAND_SLEW_PERCENT_PER_CYCLE);

                rightCommand = SlewLimit(rightRequested,
                						 previousRightCommand,
										 COMMAND_SLEW_PERCENT_PER_CYCLE);

                previousLeftCommand = leftCommand;
                previousRightCommand = rightCommand;

                if ((AbsoluteFloat(leftCommand) < 0.5f) &&
                    (AbsoluteFloat(rightCommand) < 0.5f))
                {
                    leftCommand = 0.0f;
                    rightCommand = 0.0f;

                    Motor_Disable();
                }
                else
                {
                    Motor_Set(leftCommand,
                              rightCommand);

                    HAL_GPIO_WritePin(STBY_GPIO_Port,
                                      STBY_Pin,
                                      GPIO_PIN_SET);
                }
            }

            /*
             * Publish internal controller state for PuTTY and SystemView
             * verification.
             */
            telemetry.encoderHomeCounts = homeEncoderCounts;
            telemetry.extensionCounts = extensionCounts;
            telemetry.encoderDeltaCounts = encoderDeltaCounts;
            telemetry.followState = (uint8_t)followState;

            telemetry.leftCommandPercent = leftCommand;
            telemetry.rightCommandPercent = rightCommand;
        }
        else
        {
            /*
             * Sensor data has become stale.
             */
            telemetry.controlTick = xTaskGetTickCount();
            telemetry.missedSensorSamples++;

            telemetry.leftCommandPercent = 0.0f;
            telemetry.rightCommandPercent = 0.0f;
            telemetry.faultActive = 1;

            previousLeftCommand = 0.0f;
            previousRightCommand = 0.0f;

            Motor_Disable();

            followState = FOLLOW_IDLE;
            settleSampleCount = 0;
        }

        xQueueOverwrite(telemetryQueue, &telemetry);
    }
}

static void ReportingTask(void *argument)
{
    MotorTelemetry_t telemetry = {0};

    TickType_t lastWakeTime;
    const TickType_t reportPeriod = pdMS_TO_TICKS(REPORT_PERIOD_MS);

    char message[300];
    int messageLength;

    (void)argument;

    lastWakeTime = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&lastWakeTime, reportPeriod);

        /*
         * Obtain the newest telemetry snapshot, if available.
         */
        if (xQueueReceive(telemetryQueue,
                          &telemetry,
                          0) == pdPASS)
        {
            /*
             * Integer casts avoid requiring floating-point printf
             * support at this stage.
             */
        	messageLength = snprintf(
        	    message,
        	    sizeof(message),
				"seq=%lu enc=%ld home=%ld ext=%ld dEnc=%ld follow=%u "
        	    "asRaw=%u asDeg=%ld mag=%u i2c=%u "
        	    "dist=%ldmm vel=%ldmm/s angle=%lddeg "
        	    "left=%ld%% right=%ld%% "
        	    "enabled=%u fault=%u missed=%lu "
        	    "dropped=%lu invalid=%lu\r\n",

        	    (unsigned long)telemetry.sensorSequence,
        	    (long)telemetry.encoderCounts,
				(long)telemetry.encoderHomeCounts,
				(long)telemetry.extensionCounts,
				(long)telemetry.encoderDeltaCounts,
				(unsigned int)telemetry.followState,

        	    (unsigned int)telemetry.as5600RawAngle,
        	    (long)telemetry.as5600AngleDeg,
        	    (unsigned int)telemetry.as5600MagnetDetected,
        	    (unsigned int)telemetry.as5600ReadValid,

        	    (long)telemetry.distanceMm,
        	    (long)telemetry.velocityMmS,
        	    (long)telemetry.angleDeg,

        	    (long)telemetry.leftCommandPercent,
        	    (long)telemetry.rightCommandPercent,

        	    (unsigned int)(telemetry.faultActive == 0),
        	    (unsigned int)telemetry.faultActive,
        	    (unsigned long)telemetry.missedSensorSamples,
        	    (unsigned long)keyboardDropped,
        	    (unsigned long)invalidKeyboardCommands);

            if (messageLength > 0)
            {
                if (messageLength >= (int)sizeof(message))
                {
                    messageLength = sizeof(message) - 1;
                }

                if (HAL_UART_Transmit(&huart3, (uint8_t *)message, (uint16_t)messageLength, 50) != HAL_OK)
                {
                    uartTxErrors++;
                }
            }
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        BaseType_t higherPriorityTaskWoken = pdFALSE;

        /*
         * Copy the received byte into the queue.
         * An interrupt must use a FromISR API function.
         */
        if (xQueueSendFromISR(keyboardQueue,
                              &uartRxByte,
                              &higherPriorityTaskWoken) != pdPASS)
        {
            keyboardDropped++;
        }

        /* Prepare USART3 to receive the next byte. */
        if (HAL_UART_Receive_IT(huart, &uartRxByte, 1) != HAL_OK)
        {
            uartRxFault = 1;
        }

        /*
         * Run the newly unblocked task immediately if it has
         * higher priority than the interrupted task.
         */
        portYIELD_FROM_ISR(higherPriorityTaskWoken);
    }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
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
