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
#include "led_blink.h"
#include "crc8.h"
#include "string.h"
#include <stdlib.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

#define MAX_CRSF_FRAME_SIZE 				64
#define RING_BUFFER_SIZE 					64

#define CRSF_SYNC_BYTE 						0xC8
#define CRSF_FRAMETYPE_LINK_STATISTICS 		0x14
#define CRSF_FRAMETYPE_RC_CHANNELS 			0x16
#define CRSF_LQ_INDEX 						3

#define PACKET_TIMEOUT_MS  					40
#define LQ_CRITICAL_THRESHOLD 				30
#define LQ_SWITCH_THRESHOLD 				5
#define ALT_CHANNEL_TIMEOUT_MS 				40
#define CHANNEL_CHECK_INTERVAL_MS 			10
#define CONSECUTIVE_FAILURES_THRESHOLD 		3
#define CHANNEL_RESET_TIMEOUT_MS 			300  // для скидання статистики

typedef enum {CHANNEL_UART2, CHANNEL_UART3} crsf_channel_t;

volatile crsf_channel_t active_channel;

static bool system_initialized = false;

typedef enum {
    PARSE_STATE_SYNC,
    PARSE_STATE_LENGTH,
    PARSE_STATE_TYPE,
    PARSE_STATE_PAYLOAD,
    PARSE_STATE_CRC
} parse_state_t;

typedef struct {
    uint8_t *buffer;
    volatile uint32_t head;    // Куди DMA пише
    volatile uint32_t tail;    // Звідки читаємо
    uint32_t size;
} ring_buffer_t;

typedef struct {
    uint8_t lq;
    uint32_t last_packet_time;
    uint32_t consecutive_failures;
    bool ever_had_signal;
} crsf_stats_t;

typedef struct {
    parse_state_t state;
    uint8_t frame_buffer[MAX_CRSF_FRAME_SIZE];
    uint8_t frame_bytes_received;
    uint8_t frame_length;
    uint32_t sync_errors;
    uint32_t crc_errors;
} crsf_parser_t;


typedef struct {
    uint8_t raw[MAX_CRSF_FRAME_SIZE];
    uint8_t type;
    uint16_t size;
    uint32_t timestamp;
} crsf_packet_t;

crsf_stats_t stats_uart2 = {0}, stats_uart3 = {0};

// Ring buffers
uint8_t uart2_buffer[RING_BUFFER_SIZE];
uint8_t uart3_buffer[RING_BUFFER_SIZE];
ring_buffer_t uart2_ring = {uart2_buffer, 0, 0, RING_BUFFER_SIZE};
ring_buffer_t uart3_ring = {uart3_buffer, 0, 0, RING_BUFFER_SIZE};

// Парсери
crsf_parser_t parser_uart2 = {PARSE_STATE_SYNC, {0}, 0, 0, 0, 0};
crsf_parser_t parser_uart3 = {PARSE_STATE_SYNC, {0}, 0, 0, 0, 0};

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart1_tx;
DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart3_rx;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


/**
 * @brief Скидає парсер в початковий стан
 */
static void reset_parser(crsf_parser_t *parser) {
    parser->state = PARSE_STATE_SYNC;
    parser->frame_bytes_received = 0;
    parser->frame_length = 0;
}

/**
 * @brief Перевіряє CRC пакета
 */
static bool validate_crc(crsf_parser_t *parser) {
    uint8_t received_crc = parser->frame_buffer[parser->frame_bytes_received - 1];
    uint8_t calculated_crc = calc(&parser->frame_buffer[2], parser->frame_length - 1);
    return calculated_crc == received_crc;
}

/**
 * @brief Створює пакет з парсера
 */
static crsf_packet_t create_packet(crsf_parser_t *parser) {
    crsf_packet_t pkt;
    memcpy(pkt.raw, parser->frame_buffer, parser->frame_bytes_received);
    pkt.type = parser->frame_buffer[2];
    pkt.size = parser->frame_bytes_received;
    pkt.timestamp = HAL_GetTick();
    return pkt;
}

/**
 * @brief Оновлює статистику каналу
 */
static void update_channel_stats(crsf_stats_t *stats, const crsf_packet_t *pkt) {
    stats->last_packet_time = pkt->timestamp;
    stats->consecutive_failures = 0;
    stats->ever_had_signal = true;

    if (pkt->type == CRSF_FRAMETYPE_LINK_STATISTICS && pkt->size > CRSF_LQ_INDEX) {
        stats->lq = pkt->raw[CRSF_LQ_INDEX + 2];
    }
}

/**
 * @brief Пересилає пакет якщо канал активний
 */
static void forward_packet_if_active(crsf_channel_t source_channel, const crsf_packet_t *pkt) {
    if (source_channel == active_channel) {
        HAL_UART_Transmit_DMA(&huart1, (uint8_t*)pkt->raw, pkt->size);
    }
}

/**
 * @brief Обробляє завершений пакет
 */
static void process_complete_packet(crsf_parser_t *parser, crsf_channel_t channel) {
    crsf_packet_t pkt = create_packet(parser);
    crsf_stats_t *stats = (channel == CHANNEL_UART2) ? &stats_uart2 : &stats_uart3;

    update_channel_stats(stats, &pkt);
    forward_packet_if_active(channel, &pkt);
}
/**
 * @brief Читає один байт з ring buffer
 */
static bool ring_buffer_read_byte(ring_buffer_t *rb, uint8_t *byte) {
    if (rb->head == rb->tail) {
        return false; // Буфер порожній
    }

    *byte = rb->buffer[rb->tail];
    rb->tail = (rb->tail + 1) % rb->size;
    return true;
}
/**
 * @brief State machine парсер (ArduPilot style)
 */
static void process_byte(uint8_t byte, crsf_parser_t *parser, crsf_channel_t channel) {
    switch (parser->state) {
        case PARSE_STATE_SYNC:
            if (byte == CRSF_SYNC_BYTE) {
                parser->frame_buffer[0] = byte;
                parser->frame_bytes_received = 1;
                parser->state = PARSE_STATE_LENGTH;
            } else {
                parser->sync_errors++;
            }
            break;

        case PARSE_STATE_LENGTH:
            if (byte > 2 && byte <= MAX_CRSF_FRAME_SIZE - 2) {
                parser->frame_buffer[1] = byte;
                parser->frame_length = byte;
                parser->frame_bytes_received = 2;
                parser->state = PARSE_STATE_TYPE;
            } else {
                parser->sync_errors++;
                reset_parser(parser);
            }
            break;

        case PARSE_STATE_TYPE:
            parser->frame_buffer[parser->frame_bytes_received++] = byte;
            parser->state = PARSE_STATE_PAYLOAD;
            break;

        case PARSE_STATE_PAYLOAD:
            parser->frame_buffer[parser->frame_bytes_received++] = byte;
            if (parser->frame_bytes_received >= parser->frame_length + 1) {
                parser->state = PARSE_STATE_CRC;
            }
            break;

        case PARSE_STATE_CRC:
            parser->frame_buffer[parser->frame_bytes_received++] = byte;
            if (validate_crc(parser)) {
                process_complete_packet(parser, channel);
            } else {
                parser->crc_errors++;
            }
            reset_parser(parser);
            break;
    }
}

/**
 * @brief Обробляє доступні дані з ring buffer
 */
static void process_ring_buffer_data(ring_buffer_t *rb, crsf_parser_t *parser, crsf_channel_t channel) {
    uint8_t byte;
    uint32_t processed = 0;
    const uint32_t max_process = 64; // Обмежуємо кількість байтів за один цикл

    while (ring_buffer_read_byte(rb, &byte) && processed < max_process) {
        process_byte(byte, parser, channel);
        processed++;
    }
}

/**
 * @brief Оновлює статистику помилок каналу
 */
static void update_channel_errors(crsf_stats_t *stats) {
    uint32_t now = HAL_GetTick();
    // Повне скидання статистики після тривалої відсутності сигналу
    if (stats->ever_had_signal && (now - stats->last_packet_time > CHANNEL_RESET_TIMEOUT_MS)) {
        memset(stats, 0, sizeof(crsf_stats_t));  // Повне скидання
        return;
    }

    if (stats->ever_had_signal &&now - stats->last_packet_time > PACKET_TIMEOUT_MS) {
            stats->consecutive_failures++;
            stats->lq = 0;
     }
}

/**
 * @brief Перевіряє якість каналів та перемикає при необхідності
 */
void check_channel_quality(void) {
    uint32_t now = HAL_GetTick();

    // Оновлюємо статистику помилок
    update_channel_errors(&stats_uart2);
    update_channel_errors(&stats_uart3);

    // Швидке перемикання при втраті активного каналу
    crsf_stats_t* active_stats = (active_channel == CHANNEL_UART2) ? &stats_uart2 : &stats_uart3;
    bool active_alive = active_stats->ever_had_signal &&
                      (now - active_stats->last_packet_time < PACKET_TIMEOUT_MS);

    if (!active_alive) {
        crsf_stats_t* other_stats = (active_channel == CHANNEL_UART2) ? &stats_uart3 : &stats_uart2;
        bool other_alive = other_stats->ever_had_signal &&
                         (now - other_stats->last_packet_time < PACKET_TIMEOUT_MS);

        if (other_alive) {
            active_channel = (active_channel == CHANNEL_UART2) ? CHANNEL_UART3 : CHANNEL_UART2;
            LedBlink_SetActiveReceiver((active_channel == CHANNEL_UART2) ? 1 : 2);
            return;
        }
    }

    if (!system_initialized) {
        if (stats_uart2.ever_had_signal && !stats_uart3.ever_had_signal) {
            active_channel = CHANNEL_UART2;
            system_initialized = true;
            LedBlink_SetActiveReceiver(1);
        } else if (stats_uart3.ever_had_signal && !stats_uart2.ever_had_signal) {
            active_channel = CHANNEL_UART3;
            system_initialized = true;
            LedBlink_SetActiveReceiver(2);
        } else if (stats_uart2.ever_had_signal && stats_uart3.ever_had_signal) {
            active_channel = (stats_uart2.lq >= stats_uart3.lq) ? CHANNEL_UART2 : CHANNEL_UART3;
            system_initialized = true;
            LedBlink_SetActiveReceiver((active_channel == CHANNEL_UART2) ? 1 : 2);
        }
        return;
    }

    // Перевірка якості каналів
    bool uart2_alive = stats_uart2.ever_had_signal &&
                      (now - stats_uart2.last_packet_time < PACKET_TIMEOUT_MS);
    bool uart3_alive = stats_uart3.ever_had_signal &&
                      (now - stats_uart3.last_packet_time < PACKET_TIMEOUT_MS);

    bool uart2_good = uart2_alive &&
                     (stats_uart2.lq >= LQ_CRITICAL_THRESHOLD) &&
                     (stats_uart2.consecutive_failures <= CONSECUTIVE_FAILURES_THRESHOLD);

    bool uart3_good = uart3_alive &&
                     (stats_uart3.lq >= LQ_CRITICAL_THRESHOLD) &&
                     (stats_uart3.consecutive_failures <= CONSECUTIVE_FAILURES_THRESHOLD);

    crsf_channel_t best_channel = active_channel;

    if (uart2_alive && uart2_good && uart3_alive && uart3_good) {
        if (active_channel == CHANNEL_UART2) {
            best_channel = (stats_uart3.lq > stats_uart2.lq + LQ_SWITCH_THRESHOLD) ?
                          CHANNEL_UART3 : CHANNEL_UART2;
        } else {
            best_channel = (stats_uart2.lq > stats_uart3.lq + LQ_SWITCH_THRESHOLD) ?
                          CHANNEL_UART2 : CHANNEL_UART3;
        }
    }
    else if (uart2_alive && uart2_good) {
        best_channel = CHANNEL_UART2;
    }
    else if (uart3_alive && uart3_good) {
        best_channel = CHANNEL_UART3;
    }
    else if (uart2_alive) {
        best_channel = CHANNEL_UART2;
    }
    else if (uart3_alive) {
        best_channel = CHANNEL_UART3;
    }

    // Оновлюємо активний канал при зміні
    if (active_channel != best_channel) {
        active_channel = best_channel;
        LedBlink_SetActiveReceiver((active_channel == CHANNEL_UART2) ? 1 : 2);
    }
}

/**
 * @brief Головний цикл обробки
 */
void loop_tick(void) {
    static uint32_t last_check = 0;
    uint32_t now = HAL_GetTick();

    // Обробляємо дані з ring buffers
    process_ring_buffer_data(&uart2_ring, &parser_uart2, CHANNEL_UART2);
    process_ring_buffer_data(&uart3_ring, &parser_uart3, CHANNEL_UART3);

    // Перевіряємо якість каналів
    if (now - last_check > CHANNEL_CHECK_INTERVAL_MS) {
        check_channel_quality();
        last_check = now;
    }
}

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart) {
    if (huart == &huart2) {
        uart2_ring.head = RING_BUFFER_SIZE / 2;
    } else if (huart == &huart3) {
        uart3_ring.head = RING_BUFFER_SIZE / 2;
    }
}

/**
 * @brief DMA Complete callback - оновлює head pointer
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart == &huart2) {
        uart2_ring.head = 0;
    } else if (huart == &huart3) {
        uart3_ring.head = 0;
    }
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

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
   init_crc8();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  LedBlink_SetActiveReceiver(0);

  HAL_Delay(10);
  // Запускаємо циклічний DMA прийом
    HAL_UART_Receive_DMA(&huart2, uart2_buffer, RING_BUFFER_SIZE);
    HAL_UART_Receive_DMA(&huart3, uart3_buffer, RING_BUFFER_SIZE);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */
  	  loop_tick();
  	  LedBlink_Update();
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
  huart1.Init.BaudRate = 420000;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX;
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
  huart2.Init.BaudRate = 420000;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_RX;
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
  huart3.Init.BaudRate = 420000;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);
  /* DMA1_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
  /* DMA1_Channel6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);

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
  HAL_GPIO_WritePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : GREEN_LED_Pin */
  GPIO_InitStruct.Pin = GREEN_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GREEN_LED_GPIO_Port, &GPIO_InitStruct);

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
