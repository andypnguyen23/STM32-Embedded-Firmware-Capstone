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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include "lsm6ds3.h"
#include "lsm6ds3_port.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    uint32_t seq;            // sample number, assigned by the sensor task
    uint32_t tick_ms;        // kernel tick count when the sample was read
    lsm6ds3_data_t d;        // converted values
} imu_sample_t;

typedef struct {
    volatile uint32_t irq_count;   // INT1 edges counted in the interrupt handler
    uint32_t reads_ok;             // successful SPI reads
    uint32_t bus_errors;           // failed SPI reads
    uint32_t missed_irq;           // data-ready edges that arrived before the previous one was handled
    uint32_t queue_drops;          // samples dropped because the queue was full
} imu_stats_t;

typedef struct {
    uint32_t tx_frames;            // frames accepted by a CAN1 transmit mailbox
    uint32_t tx_drops;             // frames dropped because no mailbox was free
    volatile uint32_t rx_frames;   // frames received by CAN2
    volatile uint32_t rx_gaps;     // sequence numbers CAN2 never saw
    volatile uint32_t rx_errors;   // malformed or unreadable frames
    volatile int16_t last_az_mg;   // last accelerometer Z value received over CAN
} can_stats_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SENSOR_FLAG_DRDY    0x01U
#define REPORT_FLAG_READY   0x01U
#define IMU_QUEUE_DEPTH     16
#define CANID_ACCEL   0x100U
#define CANID_GYRO    0x101U
#define CAN_LOOPBACK_TEST   0    // 1 = CAN1 loopback self-test, 0 = normal CAN1 -> CAN2
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* Button state */
#define BUTTON_RELEASED                    0U
#define BUTTON_PRESSED                     1U
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

__IO uint32_t BspButtonState = BUTTON_RELEASED;
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* Definitions for SensorTask */
osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
  .name = "SensorTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for ReportTask */
osThreadId_t ReportTaskHandle;
const osThreadAttr_t ReportTask_attributes = {
  .name = "ReportTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
volatile uint32_t tim2_ticks = 0;
lsm6ds3_t imu;
imu_stats_t stats;
osMessageQueueId_t imuQueue;
volatile int imu_init_rc = -99;

can_stats_t can_stats;
static uint16_t can_last_seq[2];
static uint8_t can_have_seq[2];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_SPI1_Init(void);
static void MX_CAN1_Init(void);
static void MX_CAN2_Init(void);
void StartSensorTask(void *argument);
void StartReportTask(void *argument);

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

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_SPI1_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  /* USER CODE BEGIN 2 */

  /* CAN: CAN1 transmits, CAN2 receives */
  {
    CAN_FilterTypeDef f = {0};
    f.FilterBank = 14;                           // banks 14 and up belong to CAN2
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh = 0;
    f.FilterIdLow = 0;
    f.FilterMaskIdHigh = 0;
    f.FilterMaskIdLow = 0;                       // mask of 0 accepts every frame
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation = ENABLE;
    f.SlaveStartFilterBank = 14;

    HAL_StatusTypeDef st_f = HAL_CAN_ConfigFilter(&hcan2, &f);

	#if CAN_LOOPBACK_TEST
    	CAN_FilterTypeDef f1 = f;
    	f1.FilterBank = 0;                           // banks 0 to 13 belong to CAN1
    	HAL_CAN_ConfigFilter(&hcan1, &f1);
	#endif

    HAL_StatusTypeDef st_1 = HAL_CAN_Start(&hcan1);
    HAL_StatusTypeDef st_2 = HAL_CAN_Start(&hcan2);
    HAL_StatusTypeDef st_n = HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);

	#if CAN_LOOPBACK_TEST
    	HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
	#endif

    char cm[80];
    int clen = snprintf(cm, sizeof(cm), "CAN init filter=%d can1=%d can2=%d irq=%d\r\n",
                        (int)st_f, (int)st_1, (int)st_2, (int)st_n);
    HAL_UART_Transmit(&huart2, (uint8_t *)cm, clen, 100);
  }
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  lsm6ds3_port_init();
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  imuQueue = osMessageQueueNew(IMU_QUEUE_DEPTH, sizeof(imu_sample_t), NULL);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of SensorTask */
  SensorTaskHandle = osThreadNew(StartSensorTask, NULL, &SensorTask_attributes);

  /* creation of ReportTask */
  ReportTaskHandle = osThreadNew(StartReportTask, NULL, &ReportTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* USER CODE BEGIN BSP */

  /* -- Sample board code to switch on leds ---- */
  //BSP_LED_On(LED2);

  /* USER CODE END BSP */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* -- Sample board code for User push-button in interrupt mode ---- */
    if (BspButtonState == BUTTON_PRESSED)
    {
      /* Update button state */
      BspButtonState = BUTTON_RELEASED;
      /* -- Sample board code to toggle leds ---- */
      //BSP_LED_Toggle(LED2);
      /* ..... Perform your action ..... */
    }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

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
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 6;
  hcan1.Init.Mode = CAN_LOOPBACK_TEST ? CAN_MODE_LOOPBACK : CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief CAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN2_Init(void)
{

  /* USER CODE BEGIN CAN2_Init 0 */

  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 6;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = ENABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = ENABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */

  /* USER CODE END CAN2_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  htim2.Init.Prescaler = 8399;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4999;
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

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : IMU_CS_Pin */
  GPIO_InitStruct.Pin = IMU_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(IMU_CS_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void imu_int1_isr(void)
{
  stats.irq_count++;
  if (SensorTaskHandle != NULL && osKernelGetState() == osKernelRunning)
  {
    osThreadFlagsSet(SensorTaskHandle, SENSOR_FLAG_DRDY);
  }
}
static void put16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)(v >> 8);
}

static void can_send_sample(const imu_sample_t *s)
{
  CAN_TxHeaderTypeDef h = {0};
  uint8_t d[8];
  uint32_t mailbox;
  uint16_t seq16 = (uint16_t)s->seq;

  h.IDE = CAN_ID_STD;
  h.RTR = CAN_RTR_DATA;
  h.DLC = 8;
  h.TransmitGlobalTime = DISABLE;

  /* Frame 0x100: accelerometer X, Y, Z in mg, then the sequence number */
  h.StdId = CANID_ACCEL;
  put16(&d[0], (uint16_t)(int16_t)s->d.ax_mg);
  put16(&d[2], (uint16_t)(int16_t)s->d.ay_mg);
  put16(&d[4], (uint16_t)(int16_t)s->d.az_mg);
  put16(&d[6], seq16);
  if (HAL_CAN_AddTxMessage(&hcan1, &h, d, &mailbox) == HAL_OK) { can_stats.tx_frames++; }
  else { can_stats.tx_drops++; }

  /* Frame 0x101: gyro X, Y, Z in units of 0.01 dps, then the sequence number */
  h.StdId = CANID_GYRO;
  put16(&d[0], (uint16_t)(int16_t)(s->d.gx_mdps / 10));
  put16(&d[2], (uint16_t)(int16_t)(s->d.gy_mdps / 10));
  put16(&d[4], (uint16_t)(int16_t)(s->d.gz_mdps / 10));
  put16(&d[6], seq16);
  if (HAL_CAN_AddTxMessage(&hcan1, &h, d, &mailbox) == HAL_OK) { can_stats.tx_frames++; }
  else { can_stats.tx_drops++; }
}

/* Runs in the CAN2 receive interrupt. Does not call any RTOS function. */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan != &hcan2 && hcan != &hcan1)
  {
    return;
  }

  CAN_RxHeaderTypeDef rxh;
  uint8_t d[8];

  while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
  {
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxh, d) != HAL_OK)
    {
      can_stats.rx_errors++;
      break;
    }
    if (rxh.IDE != CAN_ID_STD || rxh.DLC != 8U)
    {
      can_stats.rx_errors++;
      continue;
    }

    int idx;
    if (rxh.StdId == CANID_ACCEL)     { idx = 0; }
    else if (rxh.StdId == CANID_GYRO) { idx = 1; }
    else                              { continue; }

    uint16_t seq = (uint16_t)(((uint16_t)d[7] << 8) | d[6]);
    if (can_have_seq[idx])
    {
      can_stats.rx_gaps += (uint16_t)(seq - can_last_seq[idx] - 1U);
    }
    can_have_seq[idx] = 1;
    can_last_seq[idx] = seq;
    can_stats.rx_frames++;

    if (idx == 0)
    {
      can_stats.last_az_mg = (int16_t)(((uint16_t)d[5] << 8) | d[4]);
    }
  }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartSensorTask */
/**
  * @brief  Function implementing the SensorTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
	  osDelay(50);                                              // let the IMU finish powering up
	  imu_init_rc = lsm6ds3_init(&imu, &lsm6ds3_stm32_bus);
	  osThreadFlagsSet(ReportTaskHandle, REPORT_FLAG_READY);    // tell the report task the result is ready
	  if (imu_init_rc != LSM6DS3_OK)
	  {
	    for (;;) { osDelay(1000); }                             // nothing more to do without a working IMU
	  }

	  lsm6ds3_raw_t raw;
	  (void)lsm6ds3_read_raw(&imu, &raw);                       // clear the first pending sample so INT1 can fire
	  uint32_t last_irq = stats.irq_count;
	  uint32_t seq = 0;

	  for (;;)
	  {
	    osThreadFlagsWait(SENSOR_FLAG_DRDY, osFlagsWaitAny, osWaitForever);

	    uint32_t irq_now = stats.irq_count;
	    uint32_t new_edges = irq_now - last_irq;
	    last_irq = irq_now;
	    if (new_edges > 1)
	    {
	      stats.missed_irq += new_edges - 1;                    // edges that merged into one wake-up
	    }

	    if (lsm6ds3_read_raw(&imu, &raw) != LSM6DS3_OK)
	    {
	      stats.bus_errors++;
	      continue;
	    }
	    stats.reads_ok++;

	    imu_sample_t s;
	    s.seq = ++seq;
	    s.tick_ms = osKernelGetTickCount();
	    lsm6ds3_raw_to_units(&raw, &s.d);

	    if (osMessageQueuePut(imuQueue, &s, 0, 0) != osOK)
	    {
	      stats.queue_drops++;
	    }
	    can_send_sample(&s);
	  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartReportTask */
/**
* @brief Function implementing the ReportTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartReportTask */
void StartReportTask(void *argument)
{
  /* USER CODE BEGIN StartReportTask */
  char msg[200];
  int n;

  uint32_t expected_seq = 1;
  uint32_t gaps = 0;
  imu_sample_t s;

  osThreadFlagsWait(REPORT_FLAG_READY, osFlagsWaitAny, osWaitForever);

  n = snprintf(msg, sizeof(msg),
               "IMU init rc=%d cantx=%lu canrx=%lu cangap=%lu candrop=%lu canAz=%d\r\n",
               imu_init_rc,
               (unsigned long)can_stats.tx_frames, (unsigned long)can_stats.rx_frames,
               (unsigned long)can_stats.rx_gaps, (unsigned long)can_stats.tx_drops,
               (int)can_stats.last_az_mg);
  HAL_UART_Transmit(&huart2, (uint8_t *)msg, n, 100);

  for (;;)
  {
    if (osMessageQueueGet(imuQueue, &s, NULL, osWaitForever) != osOK)
    {
      continue;
    }

    if (s.seq != expected_seq)
    {
      gaps += s.seq - expected_seq;
    }
    expected_seq = s.seq + 1;

    if (s.seq % 10 == 0)
    {
    	n = snprintf(msg, sizeof(msg),
                   "t=%lu n=%lu A %ld %ld %ld G %ld %ld %ld err=%lu miss=%lu qdrop=%lu gaps=%lu "
                   "cantx=%lu canrx=%lu cangap=%lu candrop=%lu canAz=%d esr1=%08lX esr2=%08lX st1=%d st2=%d\r\n",
                   (unsigned long)s.tick_ms, (unsigned long)s.seq,
                   (long)s.d.ax_mg, (long)s.d.ay_mg, (long)s.d.az_mg,
                   (long)s.d.gx_mdps, (long)s.d.gy_mdps, (long)s.d.gz_mdps,
                   (unsigned long)stats.bus_errors, (unsigned long)stats.missed_irq,
                   (unsigned long)stats.queue_drops, (unsigned long)gaps,
                   (unsigned long)can_stats.tx_frames, (unsigned long)can_stats.rx_frames,
                   (unsigned long)can_stats.rx_gaps, (unsigned long)can_stats.tx_drops,
                   (int)can_stats.last_az_mg,
                   (unsigned long)CAN1->ESR, (unsigned long)CAN2->ESR,
                   (int)HAL_CAN_GetState(&hcan1), (int)HAL_CAN_GetState(&hcan2));
      HAL_UART_Transmit(&huart2, (uint8_t *)msg, n, 100);
    }
  }
  /* USER CODE END StartReportTask */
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
  * @brief EXTI line detection callbacks
  * @param GPIO_Pin: Specifies the pins connected EXTI line
  * @retval None
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if(GPIO_Pin==USER_BUTTON_PIN)
  {
    BspButtonState = BUTTON_PRESSED;
  }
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
