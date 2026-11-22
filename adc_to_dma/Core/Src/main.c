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
#include <string.h>
#include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#pragma pack(push, 1)
typedef struct {
    uint8_t  sync_header[2]; /* 0xAA, 0x55 */
    uint16_t frame_index;
    uint16_t payload_len;
} PacketHeader_t;

typedef struct {
    uint16_t checksum;
    uint8_t  end_marker[2];  /* 0x55, 0xAA */
} PacketTail_t;
#pragma pack(pop)
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define HALF_BUF_LEN           (ADC_BUF_LEN / 2)
#define SYNC_BYTE_1            0xAA
#define SYNC_BYTE_2            0x55
#define END_BYTE_1             0x55
#define END_BYTE_2             0xAA
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

/* USER CODE BEGIN PV */
#define USE_FULL_HARDWARE_DMA  0  /* Set to 1 for Real Physical Board, 0 for Proteus Simulation */
#define ADC_BUF_LEN            1024

uint16_t adc_buffer[ADC_BUF_LEN];
volatile uint16_t buf_index = 0;
volatile uint8_t conv_completed = 0;
volatile uint8_t half_conv_completed = 0;

static uint8_t tx_frame_buffer[sizeof(PacketHeader_t) + (ADC_BUF_LEN * sizeof(uint16_t)) + sizeof(PacketTail_t)];
static volatile uint16_t tx_frame_sequence = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
static void MX_USART1_UART_Init(void);
void SoftUART_SendByte(uint8_t byte);
uint16_t Calculate_Checksum(const uint8_t *data, uint16_t len);
void Send_Oscilloscope_Frame(const uint16_t *sample_ptr, uint16_t sample_count);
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

  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();

  /* Stage 1: GPIO initialized -> Set PA1 HIGH */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);

  MX_DMA_Init();

  /* Initialize USART1 for PC / COMPIM Serial Transmission */
  MX_USART1_UART_Init();

  /* Stage 2: DMA initialized -> Keep PA1 HIGH */
  MX_ADC1_Init();

  /* Stage 3: ADC initialized -> Set PA1 LOW before starting DMA */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);

#if USE_FULL_HARDWARE_DMA
  /* Real STM32 Board Mode: 100% Autonomous Hardware DMA Transfer (Zero CPU) */
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buffer, ADC_BUF_LEN);
#else
  /* Proteus Simulation Mode: Hardware DMA2 moves sample from ADC1->DR into SRAM */
  DMA2_Stream0->PAR = (uint32_t)&ADC1->DR;
  HAL_ADC_Start_IT(&hadc1);
  ADC1->CR2 |= ADC_CR2_SWSTART;
#endif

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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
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

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* Configure PA1 as GPIO Output for Heartbeat LED */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */
static void MX_USART1_UART_Init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* Set TX idle state HIGH */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_SET);
}

static inline void SoftUART_Delay(void)
{
  /* Calibrated 9600 Baud bit delay for Proteus SPICE simulation */
  for (volatile int d = 0; d < 185; d++);
}

void SoftUART_SendByte(uint8_t byte)
{
  /* 1. Start Bit (LOW) - 1 cycle atomic write */
  GPIOA->BSRR = (uint32_t)GPIO_PIN_9 << 16;
  SoftUART_Delay();

  /* 2. 8 Data Bits (LSB first) */
  for (int i = 0; i < 8; i++)
  {
    if (byte & (1 << i))
      GPIOA->BSRR = GPIO_PIN_9;                  /* Set HIGH (1 cycle) */
    else
      GPIOA->BSRR = (uint32_t)GPIO_PIN_9 << 16;  /* Set LOW  (1 cycle) */
    SoftUART_Delay();
  }

  /* 3. Two Stop Bits (HIGH) for guaranteed receiver frame sync */
  GPIOA->BSRR = GPIO_PIN_9;
  SoftUART_Delay();
  SoftUART_Delay();
}

uint16_t Calculate_Checksum(const uint8_t *data, uint16_t len)
{
  uint16_t sum = 0;
  for (uint16_t i = 0; i < len; i++)
  {
    sum += data[i];
  }
  return sum;
}

void Send_Oscilloscope_Frame(const uint16_t *sample_ptr, uint16_t sample_count)
{
  /* 1. Header Marker */
  const char *prefix = "$WAVE:";
  for (int i = 0; prefix[i] != '\0'; i++)
  {
    SoftUART_SendByte((uint8_t)prefix[i]);
  }

  /* 2. Stream comma-separated SRAM samples */
  char num_str[8];
  for (uint16_t i = 0; i < sample_count; i++)
  {
    uint16_t val = sample_ptr[i];
    int len = 0;

    /* Fast integer-to-ASCII conversion */
    if (val == 0)
    {
      num_str[len++] = '0';
    }
    else
    {
      char temp[6];
      int t_idx = 0;
      while (val > 0)
      {
        temp[t_idx++] = '0' + (val % 10);
        val /= 10;
      }
      for (int k = t_idx - 1; k >= 0; k--)
      {
        num_str[len++] = temp[k];
      }
    }

    if (i < sample_count - 1)
    {
      num_str[len++] = ',';
    }
    else
    {
      num_str[len++] = ';';
      num_str[len++] = '\r';
      num_str[len++] = '\n';
    }

    for (int k = 0; k < len; k++)
    {
      SoftUART_SendByte((uint8_t)num_str[k]);
    }
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
  if (hadc->Instance == ADC1)
  {
#if USE_FULL_HARDWARE_DMA
    /* Real Board Mode: Called when full 1024-word buffer finishes via Hardware DMA */
    conv_completed = 1;
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);
#else
    /* Proteus Simulation Mode: Hardware DMA2 moves sample from ADC1->DR to memory */
    DMA2_Stream0->M0AR = (uint32_t)&adc_buffer[buf_index];
    DMA2_Stream0->NDTR = 1;
    DMA2_Stream0->CR  |= DMA_SxCR_EN;

    buf_index = (buf_index + 1) % ADC_BUF_LEN;
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);

    /* When 64 samples are in SRAM, transmit frame cleanly */
    if (buf_index == 64)
    {
      Send_Oscilloscope_Frame(adc_buffer, 64);
      buf_index = 0;
    }

    HAL_ADC_Start_IT(hadc);
#endif
  }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc)
{
  if (hadc->Instance == ADC1)
  {
    half_conv_completed = 1;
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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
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
