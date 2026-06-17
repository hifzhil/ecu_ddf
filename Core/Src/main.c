/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "stdarg.h"
#include "stdbool.h"
#include "utility.h"
#include "structdef.h"
#include "string.h"
#include "math.h"
#include "flash_keep_data.h"
#include "stm32f1xx_hal.h"


// #include "user_diskio_spi.h"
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
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
void myprintf(const char *fmt, ...);
void process_SD_card( void );


#define FLASH_STORAGE_M 0x08005000
#define FLASH_STORAGE_Q 0x08005500
#define page_size 0x800
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM4_Init(void);
static void MX_ADC2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#define IDLE   0
#define DONE   1
#define F_CLK  72000000UL

// Define the flash memory address where data will be stored
#define FLASH_USER_START_ADDR   ((uint32_t)0x0801FC00)   // Address of the last sector in flash memory


// timestep
uint32_t decryp_time = 0;

// boolean
bool engine_state_off = false;
bool engine_state_on = true;
bool flash_ready_ = false;
bool shasum_valid = true;
bool now_state_read = false;
bool now_state_write = false;
bool in_receiving = false;
/**
 * @brief : tabel properties
 * */
#define max_table_length_ 900
int cells_collumn_;
int cells_row_;
int cells_long;
struct table_cell table_[max_table_length_];

/**
 * @brief : sensor variable
 * */
uint32_t Frequency;
uint32_t Periods;
uint16_t ADC_VAL[2] = {0,0};
uint32_t old_periods = 0;
uint32_t current_periods = 0;
/**
 * @brief : data
 * */
char check_check[4];
int buff_here = 0;
uint16_t duty_cycle = 0;
uint16_t throttle = 0;
uint16_t pressure = 0;
uint16_t inj_ = 0;
char throttle_hex_buff_[4];
char rpm_hex_buff_[4];
char send_to_software[16] = "FFFA0000FFFB0000";
char send_throttle [124] 	= "FFFA000003E807D00BB80FA0138817701B581F402328FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF";
char send_rpm [124] 		= "FFFB0000006400C8012C019001F4025802BC03200384FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF";
char send_injection [404] 	= "FFFC0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000";
char send_state_engine[4] 	= "FFFD";

uint32_t send_thick = 0;

volatile uint8_t state = IDLE;
volatile uint8_t message[35] = {'\0'};
volatile uint32_t T1 = 0;
volatile uint32_t T2 = 0;
volatile uint32_t ticks = 0;
volatile uint16_t TIM4_OVC = 0;
volatile uint32_t frequency_ic = 0;

//index
int map_index = 0;


bool CalculationOK;
uint32_t THROTTLE_SENSOR = 0;
uint32_t PRESSURE_SENSOR = 1;
float gu32_CounterTicks = 0;
uint8_t byte_buff_uart[1];
volatile uint32_t pulseCount = 0;
volatile uint32_t lastCaptureValue = 0;


float frequency = 0;
bool is_data_received = false;
#define TIMCLOCK   90000000
#define PRESCALAR  90

uint32_t IC_Val1 = 0;
uint32_t IC_Val2 = 0;
uint32_t Difference = 0;
int Is_First_Captured = 0;




void myprintf(const char *fmt, ...);
void pwm_injection (uint16_t duty);
void start_injection ();
void stop_injection ();
void update_duty_cycle (uint8_t value);
void myprintf(const char *fmt, ...);
void blink_led();
void read_pressure_throttle ();
void ADC_Select_CH1 (void);
void ADC_Select_CH0 (void);
bool compare_2_char(char a[], char b[]);
int find_table_size (char data[], char pattern1[], char pattern2[]);
void read_flash(uint8_t* data,uint32_t address);
void save_to_flash(uint8_t *data, uint32_t address);



// Function to erase a flash memory sector
void Flash_EraseSector(void)
{
    HAL_FLASH_Unlock();

    FLASH_EraseInitTypeDef EraseInitStruct;
    uint32_t SectorError = 0;

    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.PageAddress = FLASH_USER_START_ADDR;
    EraseInitStruct.NbPages = 1;  // Number of pages to be erased (each page is 1KB)

    if (HAL_FLASHEx_Erase(&EraseInitStruct, &SectorError) != HAL_OK)
    {
        // Handle the error
        HAL_FLASH_Lock();
        return;
    }

    HAL_FLASH_Lock();
}

// Function to write data to flash memory
void Flash_WriteData(uint32_t address, uint8_t* data, uint16_t length)
{
    HAL_FLASH_Unlock();

    for (uint16_t i = 0; i < length; i++)
    {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, address + (i * 2), data[i]) != HAL_OK)
        {
            // Handle the error
            HAL_FLASH_Lock();
            return;
        }
    }

    HAL_FLASH_Lock();
}

// flag : urgent
#define aRxlong 3860

char aRxBuffer[aRxlong];
char rx_buffer_buff [aRxlong];

void call_data(bool state_);
bool sha2sum_c ();
void decrypt_data (char data[], struct table_cell *table_, int collumn, int row, int a);
bool sha_ddf_sum (char data[], char pattern1[]);
void periods_calculation(uint32_t tim_base, uint32_t tim_cnt);
//void print_table_map(&ddf_table, cells_collumn_);
volatile uint32_t counter_ = 0;
uint32_t millis();


char engine_check_[4];
uint8_t MSG[20] = {'\0'};
uint16_t CounterTicks = 0;

char write_data[50];
char read1_data[50];

//flash
#define FLASH_ADDRESS_COUNTER 0x080FF800
uint32_t counter;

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
  MX_ADC1_Init();
  MX_SPI1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_FATFS_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_ADC2_Init();
  /* USER CODE BEGIN 2 */
//  HAL_InitTick();

  HAL_Delay(1000); //a short delay is important to let the SD card settle
  //process_SD_card();
  //pb10 11
  HAL_TIM_PWM_Init(&htim2);
  HAL_TIM_Base_Start(&htim2);

  //pb1 0
  HAL_TIM_PWM_Init(&htim3);
  HAL_TIM_Base_Start(&htim3);

  start_injection();

//  HAL_GPIO_WritePin(***_GPIO_Port, ***_Pin, GPIO_PIN_SET);

  HAL_TIM_Base_Start(&htim1);
  HAL_TIM_Base_Start_IT(&htim4);
  HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_3);
  HAL_UART_Receive_IT(&huart1, aRxBuffer, aRxlong);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  SysTick_Config(SystemCoreClock / 1000);
  start_injection();
  current_periods = HAL_GetTick();
  if(current_periods - old_periods > 1000)
  {
	  HAL_UART_Transmit(&huart1, send_to_software,16, -1);
	  old_periods = HAL_GetTick();
  }
//  read_flash_memory(FLASH_ADDRESS_COUNTER, (uint8_t *)&counter, sizeof(counter));
//  if(counter == 0xffffffff)
//  {
//	counter = 0;
//  }
//  else
//  {
//	printf("counter value is %d \n", (int)counter);
//  }
    while (1)
    {

// flash_memory(FLASH_ADDRESS_COUNTER, (uint8_t *)&counter, sizeof(counter));
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    	read_pressure_throttle();
    	inj_ = dedaf_solve_injection_delay(&table_, cells_long, ADC_VAL[1], Frequency);
    	duty_cycle = inj_;

    	current_periods = HAL_GetTick();
    	if(!in_receiving)
    	{
    		if(current_periods - old_periods > 2000)
			{
				HAL_UART_Transmit(&huart1, send_to_software,16, -1);
				myprintf("\n");
				old_periods = HAL_GetTick();
			}
    	}

    	update_duty_cycle(duty_cycle);

        //		HAL_Delay(1000);
    }
//    call_data(true);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_RCC_MCOConfig(RCC_MCO, RCC_MCO1SOURCE_HSI, RCC_MCODIV_1);
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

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

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_ETRMODE2;
  sClockSourceConfig.ClockPolarity = TIM_CLOCKPOLARITY_NONINVERTED;
  sClockSourceConfig.ClockPrescaler = TIM_CLOCKPRESCALER_DIV1;
  sClockSourceConfig.ClockFilter = 10;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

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
  htim2.Init.Prescaler = 540;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 9999;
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
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 540;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 9999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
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
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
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
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 750;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 48000;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 2;
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Buildin_Led_GPIO_Port, Buildin_Led_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Gas_Valve_GPIO_Port, Gas_Valve_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, CS_SD_Pin|TEMP1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, TEMP2_Pin|TEMP3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : Buildin_Led_Pin */
  GPIO_InitStruct.Pin = Buildin_Led_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Buildin_Led_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : Gas_Valve_Pin CS_SD_Pin TEMP1_Pin */
  GPIO_InitStruct.Pin = Gas_Valve_Pin|CS_SD_Pin|TEMP1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : TEMP2_Pin TEMP3_Pin */
  GPIO_InitStruct.Pin = TEMP2_Pin|TEMP3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void start_injection ()
{
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
}

void stop_injection ()
{
	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4); //pb11
	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3); //pb10
	HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_4); //pb1
	HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_3); //pb0
}
void update_duty_cycle (uint8_t value)
{
	  /* jika data table dalam bentung ms
	   * f = 50Hz
	   * Period  = 1/f = 0.02 s = 20ms
	   * Period = ton + toff
	   * pulse  = 10.000
	   * duty = (x/10.000) * 100%
	   * duty = Ton / (Ton + Toff) * 100%
	   * */
	/*
	 * pulse = 10.000 (f = 50Hz, Clc timer = 36Mhz, Psc = 71)
	 * f = 50Hz
	 * duty/100 = (x/10.000) * 100%
	 * x = duty * 100
	 * */
//	uint16_t duty_ = 0;
//	if(value < 100)
//	{
//		duty_ = 100 - value;
//	}


	/**
	 * f = 13.3 hz
	 * T = 75ms
	 * Period = toff + ton
	 * Pulse = 10000
	 * Duty% = CCR/ARR * 100
	 *       = CCR/100
	 * */

	/*
	 * adding 5ms in the first
	 * */
	uint16_t duty_value;
	if (value > 0)
	{
		duty_value = value*9.3 + 400;
	}
	else
	{
		duty_value = 0;
	}

	htim2.Instance->CCR3 = duty_value;
	htim2.Instance->CCR4 = duty_value;
	htim3.Instance->CCR3 = duty_value;
	htim3.Instance->CCR4 = duty_value;

}

void process_SD_card( void )
{
  FATFS       FatFs;                //Fatfs handle
  FIL         fil;                  //File handle
  FRESULT     fres;                 //Result after operations
  char        buf[100];

  do
  {
    //Mount the SD Card
    fres = f_mount(&FatFs, "", 1);    //1=mount now
    if (fres != FR_OK)
    {
      myprintf("No SD Card found : (%i)\r\n", fres);
      break;
    }
    myprintf("SD Card Mounted Successfully!!!\r\n");

    //Read the SD Card Total size and Free Size
    FATFS *pfs;
    DWORD fre_clust;
    uint32_t totalSpace, freeSpace;

    f_getfree("", &fre_clust, &pfs);
    totalSpace = (uint32_t)((pfs->n_fatent - 2) * pfs->csize * 0.5);
    freeSpace = (uint32_t)(fre_clust * pfs->csize * 0.5);

    myprintf("TotalSpace : %lu bytes, FreeSpace = %lu bytes\n", totalSpace, freeSpace);

    //Open the file
    fres = f_open(&fil, "halo.txt", FA_WRITE | FA_READ | FA_CREATE_ALWAYS);
    if(fres != FR_OK)
    {
      myprintf("File creation/open Error : (%i)\r\n", fres);
      break;
    }

    myprintf("Writing data!!!\r\n");
    //write the data
    f_puts("apa kabar dunia", &fil);

    //close your file
    f_close(&fil);

    //Open the file
    fres = f_open(&fil, "halo.txt", FA_READ);
    if(fres != FR_OK)
    {
      myprintf("File opening Error : (%i)\r\n", fres);
      break;
    }

    //read the data
    f_gets(buf, sizeof(buf), &fil);

    myprintf("Read Data : %s\n", buf);

    //close your file
    f_close(&fil);
    myprintf("Closing File!!!\r\n");
#if 0
    //Delete the file.
    fres = f_unlink(EmbeTronicX.txt);
    if (fres != FR_OK)
    {
      printf("Cannot able to delete the file\n");
    }
#endif
  } while( false );

  //We're done, so de-mount the drive
  f_mount(NULL, "", 0);
  myprintf("SD Card Unmounted Successfully!!!\r\n");
}

void writeTxt(uint8_t rxData)
{
	FATFS       FatFs;                //Fatfs handle
	FIL         fil;                  //File handle
	FRESULT     fres;                 //Result after operations
	char        buf[100];

	do
	{
		  //Open the file
		fres = f_open(&fil, "halo.txt", FA_WRITE | FA_READ | FA_CREATE_ALWAYS);
		if(fres != FR_OK)
		{
			myprintf("File creation/open Error : (%i)\r\n", fres);
			break;
		}
		myprintf("Writing data!!!\r\n");
		    //write the data
		f_puts(rxData, &fil);
		f_close(&fil);

	}while( false );
}

void myprintf(const char *fmt, ...) {
  static char buffer[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);

  int len = strlen(buffer);
  HAL_UART_Transmit(&huart1, (uint8_t*)buffer, len, -1);

}

/* Solve ADC Multi Channel
 * */

void ADC_Select_CH0 (void)
{
	ADC_ChannelConfTypeDef sConfig = {0};
	  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
	  */
	  sConfig.Channel = ADC_CHANNEL_0;
	  sConfig.Rank = 1;
	  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
	  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
	  {
	    Error_Handler();
	  }
}

void ADC_Select_CH1 (void)
{
	ADC_ChannelConfTypeDef sConfig = {0};
	  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
	  */
	  sConfig.Channel = ADC_CHANNEL_1;
	  sConfig.Rank = 1;
	  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
	  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
	  {
	    Error_Handler();
	  }
}

void read_pressure_throttle ()
{
	  //ADC_Select_CH0();
	  HAL_ADC_Start(&hadc1);
	  HAL_ADC_PollForConversion(&hadc1, 1000);
	  ADC_VAL[0] = HAL_ADC_GetValue(&hadc1);
	  HAL_ADC_Stop(&hadc1);
	  //myprintf("Pressure : %d Throttle : %d\r\n", ADC_VAL[0], ADC_VAL[1]);
	  //HAL_Delay(50);
	  //ADC_Select_CH1();
	  HAL_ADC_Start(&hadc2);
	  HAL_ADC_PollForConversion(&hadc2, 1000);
	  ADC_VAL[1] = HAL_ADC_GetValue(&hadc2)*2;
	  HAL_ADC_Stop(&hadc2);
	  //myprintf("Pressure : %d Throttle : %d\r\n", ADC_VAL[0], ADC_VAL[1]);
	  dec2hex(ADC_VAL[1],throttle_hex_buff_);
	  for (int i = 4 ; i < 8; i++)
	  {
		  send_to_software[i] = throttle_hex_buff_[i-4];
	  }
}

void blink_led ()
{
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, 1);
	HAL_Delay(200);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, 0);
	HAL_Delay(200);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    if(htim->Instance == TIM4)
    {
        gu32_CounterTicks = TIM1->CNT;
        Frequency = gu32_CounterTicks * 60 * 2;
        dec2hex(Frequency,rpm_hex_buff_);
		for (int i = 12 ; i < 16; i++)
		{
			send_to_software[i] = rpm_hex_buff_[i-12];
		}
        TIM4->CNT = 0;
        TIM1->CNT = 0;
    }
}

//void periods_calculation(uint32_t tim_base, uint32_t tim_cnt)
//{
//	//di setting ioc, nilai maximum/ counter periods TIM4 = 48000
//	current_periods = tim_cnt;
//	if(tim_cnt%2 != 0)
//	{
//		current_periods = tim_base;
//		if (current_periods >= 0)
//		{
//			current_periods = current_periods;
//		}
//		else
//		{
//			current_periods = -current_periods;
//		}
//	}
//	else
//	{
//		old_periods = current_periods;
//	}
//}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
//	for(size_t i = 0; i < 100; ++i)
//	{
//		aRxBuffer[i] = 0;
//	}
	HAL_UART_Receive_IT(&huart1, aRxBuffer, aRxlong);
	in_receiving = true;
	//data mapping
	for(int v = 0; v < aRxlong ; v++)
	{
		rx_buffer_buff [v] = aRxBuffer[v];
	}
	memset(aRxBuffer, 0, sizeof(aRxBuffer));
	call_data(true);
	in_receiving = false;
//	memset(aRxBuffer, 0 , sizeof(aRxBuffer));

}

//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
//{
//	// Save data to flash memory
//	Flash_EraseSector();
//	Flash_WriteData(FLASH_USER_START_ADDR, (uint8_t*)rx_buffer_buff, aRxlong);
//
//	// Clear the aRxBuffer after saving data
//	memset(aRxBuffer, 0, sizeof(aRxBuffer));
//
//	call_data(true);
//	in_receiving = false;
//	// Restart UART reception
//	HAL_UART_Receive_IT(&huart1, aRxBuffer, aRxlong);
//}

void decrypt_data (char data[], struct table_cell *ddf_table, int collumn, int row, int a)
{
	uint16_t index = 0; //buff
	uint16_t throttle_index = 0;
	uint16_t injection_index = 0;
	uint16_t rpm_index = 0;
	uint16_t buff[4];
	uint16_t temp_ = 0;
	uint16_t z = 0;
    typedef enum ddf_bins {
        ROW_1 = 127,
        ROW_2 = 251,
		ROW_3 = 3856,
		ROW_4 = 3860,
    }ddf_bins;
	switch (a)
		{
		case 1:
			int check_idx = 0;
			for (int i = 0 ; i < (collumn + 1)*4; i++)
			{
				if(i<=3)
				{
					buff[check_idx] = data[i];
					check_check[check_idx] = data[i];
					if (check_idx == 3)
					{
						if(compare_2_char(check_check, "FFFR"))
						{
							now_state_read = true;
							now_state_write = false;
						}

						else if(find_pattern (check_check, "FFFW"))
						{
							now_state_read = false;
							now_state_write = true;
						}
						else
						{
							now_state_read = false;
							now_state_write = false;
						}
					}
					else
					{
						check_idx ++;
					}
				}
//
//				if(i>3 && i <=7)
//				{
//					buff[index] = data[i];
//					if (index == 3)
//					{
//						if(!find_pattern (buff, "FFFA"))
//						{
//							shasum_valid = false;
//						}
//					}
//					else
//					{
//						index ++;
//					}
//				}

				else if(i>7)
				{

					buff[index] = data[i];
					if (index == 3)
					{
						//std::cout<<"ur decimal : "<<utils::hex2dec(buff)<<std::endl;
						//collumn input
						temp_ = hex2dec(buff);
						for(int j = 0; j < collumn; j++)
						{
							ddf_table[throttle_index + collumn*j].throttle = temp_;
						}
						index = 0;
						throttle_index += 1;
					}
					else
					{
						index ++;
					}
				}
			}
			break;

		case 2:
			for (int i = ROW_1 ; i < ROW_1 + (row + 1)*4; i++)
			{
//				if(i < ROW_1 + 4)
//				{
//					buff[index] = data[i];
//					if (index == 3)
//					{
//						if(!find_pattern (buff, "FFFB"))
//						{
//							shasum_valid = false;
//						}
//					}
//					else
//					{
//						index ++;
//					}
//				}

				if(i > ROW_1 + 4)
				{
					buff[index] = data[i];
					if (index == 3)
					{
						//std::cout<<"ur decimal : "<<utils::hex2dec(buff)<<std::endl;
						//collumn input
						temp_ = hex2dec(buff);
						int flag = 0;
						Label:
							if(flag<row)
							{
								ddf_table[rpm_index*row + flag].rpm = temp_;
								flag++;
						goto Label;}
						index = 0;
						rpm_index += 1;
					}
					else
					{
						index ++;
					}
				}
			}
			break;

		case 3:
			for (int i = ROW_2 ; i < ROW_2 + ((collumn * row) + 1)*4 ; i++)
			{
//				if(i<=ROW_2 + 4)
//				{
//					buff[index] = data[i];
//					if (index == 3)
//					{
//						if(!find_pattern (buff, "FFFC"))
//						{
//							shasum_valid = false;
//						}
//					}
//					else
//					{
//						index ++;
//					}
//				}

				if (i > ROW_2 + 4)
				{
					buff[index] = data[i];
					if (index == 3)
					{
						ddf_table[injection_index].injection = hex2dec(buff);
						injection_index += 1;
						index = 0;
						z++;
						//std::cout<<table[injection_index].injection<<" index: "<<injection_index<<std::endl;
					}
					else
					{
						index ++;
					}
				}
			}
			break;

		case 4:
			for (int i = ROW_3; i < ROW_3 + 4; i++)
			{
				buff[index] = data[i];
				if (index == 3)
				{
					buff_here = hex2dec(buff);
					if(buff_here == 65533)
					{
						engine_state_on = true;
						engine_state_off = false;
					}
					else if(buff_here == 65534)
					{
						engine_state_on = false;
						engine_state_off = true;
					}
					else
					{

					}
					//std::cout<<table[injection_index].injection<<" index: "<<injection_index<<std::endl;
				}
				else
				{
					index ++;
				}
			}
			break;
		default:
			break;
	}
}

void print_table_map(struct table_cell *ddf_table, int cells)
{
    for (int i = 0; i < pow(cells,2); i++)
    {
 //       std::cout<<"TPS: "<<ddf_table[i].throttle<<"\t"<<"RPM: "<<ddf_table[i].rpm<<"\t"<<"Injection: "<<ddf_table[i].injection<<std::endl;
    }
}

void call_data(bool state_)
{
	if(state_)
	{
		cells_collumn_ = find_table_size(rx_buffer_buff, "FFFA", "FFFF");
		cells_row_ = find_table_size(rx_buffer_buff, "FFFB", "FFFF");
		cells_long = cells_collumn_*cells_row_;
//		print_table_map(&ddf_table, cells_collumn_);
		for(int w = 1 ; w <=4; w++)
		{
			decrypt_data(rx_buffer_buff, &table_, cells_collumn_, cells_row_, w);
		}
		is_data_received = false;
	}
	else
	{
	}
}

//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
//{
//    //HAL_UART_Transmit(&huart1, Rx_data, 12, 100);
//    HAL_UART_Receive_IT(&huart1, Rx_data, 12);
//    //myprintf("data received")
//}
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

#ifdef  USE_FULL_ASSERT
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
