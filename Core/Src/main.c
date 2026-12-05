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
#include "dma.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "rfm9x.h"
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Minimum gap between consecutive gateway transmits. The SX1276 is
 * half-duplex: RadioReference can't receive while it's busy sending its own
 * downlink telemetry (Rfm9XManagerCfg.fpp's TX_TX_HOLDOFF_MS enforces a
 * 500 ms quiet time between its own transmits), so commands fired back-to-
 * back in a burst statistically collide with one of those windows and are
 * physically missed -- confirmed via live register inspection (RxDone never
 * fires for the colliding packets; not a CRC/corruption failure). This
 * can't be fixed by polling faster or adding a DIO0 interrupt, since the
 * receiver front-end isn't listening during TX regardless of how fast the
 * MCU notices. Spacing gateway sends to match the flight side's own
 * holdoff cadence reduces (does not eliminate) the odds of landing inside
 * one of those windows. */
#define UPLINK_MIN_GAP_MS 600U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Uplink SPSC ring of fixed-size frame slots. HAL_UARTEx_RxEventCallback()
 * (idle-line DMA event -- a quiet gap on the wire marks a TC frame boundary
 * without this bridge needing CCSDS/F' awareness) fills a slot and re-arms
 * DMA into the next one immediately, from the ISR itself. This is required
 * because rfm9x_transmit() in main()'s loop blocks for the LoRa airtime
 * (tens of ms) -- long enough for GDS to send several more commands in that
 * window. A single-slot mailbox (the previous approach) let a later ISR
 * overwrite an earlier one before main() drained it, silently losing whole
 * commands; this ring lets the ISR keep accepting frames regardless of how
 * long main() is blocked, bounded only by UPLINK_QUEUE_DEPTH. */
#define UPLINK_QUEUE_DEPTH 8U
static uint8_t s_uplinkQueue[UPLINK_QUEUE_DEPTH][RFM9X_MAX_PAYLOAD_LEN];
static volatile uint16_t s_uplinkLen[UPLINK_QUEUE_DEPTH];
static volatile uint8_t s_uplinkHead = 0; /* next slot the ISR will fill */
static volatile uint8_t s_uplinkTail = 0; /* next slot main() will drain */
/* Tick of the last gateway-initiated transmit; see UPLINK_MIN_GAP_MS. */
static uint32_t s_lastUplinkTxTick = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief RFM9X failed to respond at boot: report it over the VCP and halt
 *        in a fast LED-blink loop so the failure is visible either way.
 */
static void radio_init_failed(void) {
    static const char msg[] = "[ERROR] RFM9X not detected\r\n";
    HAL_UART_Transmit(&huart2, (const uint8_t *)msg, sizeof(msg) - 1, 100);
    while (1) {
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        HAL_Delay(100);
    }
}

/* Idle-line DMA RX event (see s_uplinkQueue) -- overrides the HAL's weak
 * default, which does nothing. Re-arms DMA into the next ring slot
 * immediately so reception never stalls on main()'s blocking transmit.
 * s_uplinkHead is ISR-owned, s_uplinkTail is main()-owned -- neither side
 * writes the other's index, so no critical section is needed despite
 * main() holding a long blocking call (rfm9x_transmit) while this fires.
 * If the ring is full (main() can't keep up with the burst), the newest
 * frame is dropped (re-received into the same slot, overwriting it) rather
 * than disturbing a tail main() may already be mid-transmit on. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance != USART2) {
        return;
    }
    uint8_t head = s_uplinkHead;
    uint8_t nextHead = (uint8_t)((head + 1U) % UPLINK_QUEUE_DEPTH);
    if (nextHead == s_uplinkTail) {
        HAL_UARTEx_ReceiveToIdle_DMA(huart, s_uplinkQueue[head], RFM9X_MAX_PAYLOAD_LEN);
        return;
    }
    s_uplinkLen[head] = Size;
    s_uplinkHead = nextHead;
    HAL_UARTEx_ReceiveToIdle_DMA(huart, s_uplinkQueue[nextHead], RFM9X_MAX_PAYLOAD_LEN);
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

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */
  if (!rfm9x_init()) {
    radio_init_failed();
  }

  HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_uplinkQueue[0], RFM9X_MAX_PAYLOAD_LEN);
  /* DMA writes straight into s_uplinkQueue; this project isn't
   * cache-coherent DMA-safe memory aware (STM32F4, no D-cache), so no
   * invalidate needed. */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* Downlink: RF -> VCP */
    uint8_t rxbuf[RFM9X_MAX_PAYLOAD_LEN];
    uint8_t rxlen = 0;
    if (rfm9x_poll_rx(rxbuf, &rxlen)) {
      HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
      HAL_UART_Transmit(&huart2, rxbuf, rxlen, 100);
    }

    /* Uplink: VCP -> RF. Drain the ring the ISR fills (see s_uplinkQueue) --
     * DMA re-arming already happened inside the ISR, so this is safe to
     * leave stuck in the blocking rfm9x_transmit() below for as long as the
     * LoRa airtime takes; further commands just keep queuing. Gated by
     * UPLINK_MIN_GAP_MS (see its definition) so a burst of queued commands
     * doesn't fire at the radio faster than the flight side's own transmit
     * cadence -- it's half-duplex, so commands sent while it's mid-TX on
     * its own downlink are physically missed regardless of queueing. */
    if ((s_uplinkTail != s_uplinkHead) && ((HAL_GetTick() - s_lastUplinkTxTick) >= UPLINK_MIN_GAP_MS)) {
      uint8_t tail = s_uplinkTail;
      uint16_t uplink_len = s_uplinkLen[tail];
      HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
      rfm9x_transmit(s_uplinkQueue[tail], (uint8_t)uplink_len);
      s_lastUplinkTxTick = HAL_GetTick();
      s_uplinkTail = (uint8_t)((tail + 1U) % UPLINK_QUEUE_DEPTH);
    }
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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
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
