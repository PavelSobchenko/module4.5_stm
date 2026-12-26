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
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>

#include "protocol/protocol.h"
//#include "string.h"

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
SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void dbg(const char *fmt, ...) {
	char buf[96];
	va_list args;
	va_start(args, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, args);
	va_end(args);

	if (n <= 0) return;
	if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
	HAL_UART_Transmit(&huart1, (const uint8_t *)buf, n, 100);
}

static void dbg_hex(const char *name, const void *data, uint16_t len) {
	const uint8_t *b = data;
	dbg("%s [%u bytes]", name, len);
	for (uint16_t i = 0; i < len; i++) {
		if (i % 16 == 0) dbg("\r\n   ");
		dbg(" %02X", b[i]);
	}
	dbg("\r\n");
}

static void dbg_request(const Request *r) {
	dbg("\r\n--> %s count=%u\r\n",
		r->cmd == CMD_GET_ALL ? "GET_ALL" :
		r->cmd == CMD_GET_LAST ? "GET_LAST" : "UNKNOWN", r->count);
}

static void dbg_header(const ReplyHeader *h) {
	dbg("<-- magic=%02X status=%s count=%u\r\n", h->magic,
		h->status == ST_OK ? "OK" :
		h->status == ST_BAD_REQUEST ? "BAD_REQUEST" :
		h->status == ST_UNKNOWN_CMD ? "UNKNOWN_CMD" : "???", h->count);
}

static void dbg_records(const Record *r, int n) {
	for (int i = 0; i < n; i++)
		dbg("    [%d] t=%lu temp=%d mv=%d\r\n", i,
			(unsigned long)r[i].time_ms, r[i].temperature,
			(int)(r[i].voltage * 1000));
}

#define HISTORY_SIZE 10
#define SPI_CHUNK 64

static int wait_ready(const char *stage) {
	HAL_Delay(1);
	uint32_t t = HAL_GetTick();
	while (HAL_GPIO_ReadPin(READY_GPIO_Port, READY_Pin) == GPIO_PIN_RESET)
		if (HAL_GetTick() - t > 50) {
			dbg("!!! READY timeout: %s\r\n", stage);
			return 0;
		}
	return 1;
}

static void cs_low(void)  { HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_RESET); }
static void cs_high(void) { HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_SET); }

static int read_reply(Record *dst, uint8_t max) {
	ReplyHeader hdr = {0};

	HAL_StatusTypeDef st = HAL_SPI_Receive(&hspi1, (uint8_t *)&hdr, sizeof(hdr), 100);
	if (st != HAL_OK) {
		dbg("!!! header: SPI error, HAL status=%d\r\n", st);
		return -1;
	}

	dbg_hex("RX header", &hdr, sizeof(hdr));
	dbg_header(&hdr);

	if (hdr.magic != REPLY_MAGIC) {
		dbg("!!! header: bad magic, expected %02X, got %02X\r\n", REPLY_MAGIC, hdr.magic);
		return -1;
	}
	uint8_t hdr_sum = checksum(&hdr, sizeof(hdr) - 1);
	if (hdr.checksum != hdr_sum) {
		dbg("!!! header: bad checksum, received %02X, calculated %02X\r\n", hdr.checksum, hdr_sum);
		return -1;
	}
	if (hdr.status != ST_OK) {
		dbg("!!! slave returned error status=%u\r\n", hdr.status);
		return -1;
	}
	if (hdr.count > max) {
		dbg("!!! too many records: count=%u, max=%u\r\n", hdr.count, max);
		return -1;
	}
	if (hdr.count == 0) return 0;

	uint16_t len = hdr.count * sizeof(Record);

	uint8_t *p = (uint8_t *)dst;
	uint16_t left = len;
	uint16_t room = SPI_CHUNK - sizeof(hdr);

	while(left > 0) {
		if (room == 0) {
			cs_high();
			if (!wait_ready("next chunk")) return -1;
			cs_low();
			room = SPI_CHUNK;
		}

		uint16_t n = left < room ? left : room;
		st = HAL_SPI_Receive(&hspi1, p, n, 100);
		if (st != HAL_OK) {
			dbg("!!! chunk: SPI error, HAL status=%d\r\n", st);
			return -1;
		}
		dbg_hex("RX chunk", p, n);
		p += n;
		left -= n;
		room -= n;
	}

	uint8_t data_sum = checksum(dst, len);
	if (hdr.data_checksum != data_sum) {
		dbg("!!! data: bad checksum, received %02X, calculated %02X\r\n", hdr.data_checksum, data_sum);
		return -1;
	}
	return hdr.count;
}

int api_get(uint8_t cmd, uint8_t count, Record *dst, uint8_t max) {
	Request req = { .magic = REQ_MAGIC, .cmd = cmd, .count = count };
	req.checksum = checksum(&req, sizeof(req) - 1);

	dbg_request(&req);
	dbg_hex("TX request", &req, sizeof(req));

	if (!wait_ready("before request")) return -1;
	cs_low();
	HAL_StatusTypeDef st = HAL_SPI_Transmit(&hspi1, (uint8_t *)&req, sizeof(req), 100);
	cs_high();

	if (st != HAL_OK) {
		dbg("!!! request: SPI error, HAL status=%d\r\n", st);
		return -1;
	}

	if (!wait_ready("before reply")) return -1;
	cs_low();
	int n = read_reply(dst, max);
	cs_high();
	return n;
}

static Record recs[HISTORY_SIZE];
//static uint8_t records_head = 0;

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
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {

//	  int n = api_get(CMD_GET_LAST, 1, &recs[records_head], 1);
	  int n = api_get(CMD_GET_ALL, 0, recs, HISTORY_SIZE);
	  dbg("result n=%d\r\n", n);
	  dbg_records(recs, n);

//	  if (n == 1) {
//		  records_head = (records_head + 1) % HISTORY_SIZE;
//	  }

	  HAL_Delay(1000);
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : SPI_CS_Pin */
  GPIO_InitStruct.Pin = SPI_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(SPI_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : READY_Pin */
  GPIO_InitStruct.Pin = READY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(READY_GPIO_Port, &GPIO_InitStruct);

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
