/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body - Smart Guitar Tuner (Phase 2: USART6 ESP32 Bridge)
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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SAMPLE_RATE      8000.0f // TIM2 triggers ADC1 at 8 kHz
#define AUDIO_BUF_SIZE   1024    // Circular DMA buffer: 2 halves x 512 samples
#define HALF_BUF_SIZE    512     // 512 samples @ 8 kHz = 64 ms per block
#define NOISE_THRESHOLD  160     // Calibrated in Step 1a (quiet P2P=48..110, pluck=268..997)
#define IN_TUNE_CENTS    5.0f    // Valid/In-tune deadband: -5.0 .. +5.0 cents
#define NUM_STRINGS      6
#define A4_MIN_HZ        415     // Lowest A4 reference pitch (Baroque)
#define A4_MAX_HZ        450     // Highest A4 reference pitch
#define A4_DEFAULT_HZ    440     // Standard ISO 16 concert pitch
#define ESP_RX_BUF_SIZE  64      // Max line length for ESP32-S3 UART6 RX commands
#define ESP_CMD_Q_LEN    4       // Lock-free SPSC queue depth for burst NETPIE commands
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart2_tx;

osThreadId defaultTaskHandle;
osThreadId AudioTaskHandle;
osThreadId UartTaskHandle;
osThreadId InputTaskHandle;
/* USER CODE BEGIN PV */
// Standard Guitar Reference at A4 = 440 Hz (String 6 -> String 1)
const char* STRING_NAMES[NUM_STRINGS]  = {"E2", "A2", "D3", "G3", "B3", "E4"};
const float STRING_FREQS[NUM_STRINGS]  = {82.41f, 110.00f, 146.83f, 196.00f, 246.94f, 329.63f};

// Ping-pong buffer filled continuously by ADC1 (PA0) via DMA2_Stream0
uint16_t adc_buf[AUDIO_BUF_SIZE];
volatile uint8_t dma_half_flag = 0; // 0 = idle, 1 = first half ready, 2 = second half ready

// Step 2 reference scale & NETPIE override flags (default: 440 Hz, Auto-detect ON)
volatile uint16_t a4_ref_hz        = A4_DEFAULT_HZ; // Adjusted by KY-040 (415..450 Hz)
volatile uint8_t  auto_string_mode = 1;             // 1 = Auto-detect, 0 = Manual string (Phase 2 NETPIE)
volatile uint8_t  manual_string    = 0;             // 0..5 = E2..E4 when auto_string_mode == 0

// Latest pitch detection state updated by AudioTask, printed by UartTask
volatile uint16_t measured_p2p    = 0;
volatile float    measured_freq   = 0.0f;
volatile float    measured_cents  = 0.0f;
volatile int8_t   target_string   = -1; // 0..5 = E2..E4, -1 = silent/invalid
volatile uint8_t  is_signal_valid = 0;  // 1 = periodic guitar note detected

// Dedicated async TX buffers for USART2 (ST-Link DMA) & USART6 (ESP32-S3 IT)
char uart_tx_buf[240];
char esp_tx_buf[160];

// USART6 RX interrupt line accumulator -> SPSC command queue for InputTask
volatile uint8_t  esp_rx_byte = 0;
char              esp_rx_isr_buf[ESP_RX_BUF_SIZE];
volatile uint16_t esp_rx_isr_len = 0;
volatile uint8_t  esp_rx_overflow = 0;
char              esp_cmd_queue[ESP_CMD_Q_LEN][ESP_RX_BUF_SIZE];
volatile uint8_t  esp_q_head = 0;
volatile uint8_t  esp_q_tail = 0;

// Latest parsed command notice printed once on USART2 (Tera Term)
char              rx_log_msg[64];
volatile uint8_t  rx_log_pending = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART6_UART_Init(void);
void StartDefaultTask(void const * argument);
void StartAudioTask(void const * argument);
void StartUartTask(void const * argument);
void StartInputTask(void const * argument);

/* USER CODE BEGIN PFP */
void Set_RGB_Color(uint8_t r, uint8_t g, uint8_t b);
float Calculate_Frequency(const uint16_t *samples, uint16_t len, uint16_t *p2p_out);
int8_t Find_Nearest_String(float freq, float ref_scale);
void Process_Esp_Command(const char *raw_cmd);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
  * @brief  Set KY-009 RGB LED color via TIM1 PWM (0..255) and mirror Green IN_TUNE on Nucleo LD2 (PA5)
  */
void Set_RGB_Color(uint8_t r, uint8_t g, uint8_t b) {
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, r); // PA8  -> Red
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, g); // PA9  -> Green
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, b); // PA10 -> Blue

    // Mirror pure green IN_TUNE indicator onto on-board LD2 (PA5)
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, (g > 0 && r == 0 && b == 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
  * @brief  Estimate fundamental frequency using Normalized Autocorrelation + Parabolic Interpolation.
  *         Returns 0.0f if signal is below NOISE_THRESHOLD or not clearly periodic.
  */
float Calculate_Frequency(const uint16_t *samples, uint16_t len, uint16_t *p2p_out) {
    // 1. Measure amplitude (P2P) and DC offset (~2097 on KY-037)
    uint32_t sum = 0;
    uint16_t min_val = 4095;
    uint16_t max_val = 0;
    for (uint16_t i = 0; i < len; i++) {
        uint16_t s = samples[i];
        sum += s;
        if (s < min_val) min_val = s;
        if (s > max_val) max_val = s;
    }

    uint16_t p2p = (max_val >= min_val) ? (max_val - min_val) : 0;
    if (p2p_out != NULL) {
        *p2p_out = p2p;
    }

    // Gate out quiet background noise before doing heavy math
    if (p2p < NOISE_THRESHOLD) {
        return 0.0f;
    }

    // 2. Remove DC offset so waveform oscillates around 0 (kept static off task stack)
    float mean = (float)sum / (float)len;
    static float centered[HALF_BUF_SIZE];
    for (uint16_t i = 0; i < len; i++) {
        centered[i] = (float)samples[i] - mean;
    }

    // 3. Normalized autocorrelation across guitar fundamental lags (65 Hz .. 400 Hz)
    //    Compute 1 extra lag on each side (min_lag-1 .. max_lag+1) for parabolic interpolation
    int min_lag = (int)(SAMPLE_RATE / 400.0f); // 20 samples
    int max_lag = (int)(SAMPLE_RATE / 65.0f);  // 123 samples
    if (min_lag < 2) min_lag = 2;
    if (max_lag + 1 >= (int)len / 2) max_lag = (int)len / 2 - 2;

    int win_len = (int)len - (max_lag + 1);    // Fixed comparison window (387 samples)
    static float corr_buf[140];                // Stores norm_corr[lag] for peak & parabolic fit
    float global_max = 0.0f;

    for (int lag = min_lag - 1; lag <= max_lag + 1; lag++) {
        float cross = 0.0f;
        float e1 = 0.0f;
        float e2 = 0.0f;
        for (int i = 0; i < win_len; i++) {
            float a = centered[i];
            float b = centered[i + lag];
            cross += a * b;
            e1 += a * a;
            e2 += b * b;
        }
        float norm = (e1 > 0.0f && e2 > 0.0f) ? (cross / sqrtf(e1 * e2)) : 0.0f;
        corr_buf[lag] = norm;
        if (lag >= min_lag && lag <= max_lag && norm > global_max) {
            global_max = norm;
        }
    }

    // Reject non-periodic sounds (claps, desk knocks, talking)
    if (global_max < 0.60f) {
        return 0.0f;
    }

    // 4. Pick first local peak >= 85% of global_max (avoids both 2x harmonic and sub-harmonic locks)
    float peak_thresh = global_max * 0.85f;
    int best_lag = 0;
    for (int lag = min_lag; lag <= max_lag; lag++) {
        float c = corr_buf[lag];
        if (c >= peak_thresh && c >= corr_buf[lag - 1] && c > corr_buf[lag + 1]) {
            best_lag = lag;
            break;
        }
    }
    if (best_lag == 0) {
        return 0.0f;
    }

    // 5. Parabolic interpolation around (best_lag-1, best_lag, best_lag+1) for sub-sample accuracy
    float y1 = corr_buf[best_lag - 1];
    float y2 = corr_buf[best_lag];
    float y3 = corr_buf[best_lag + 1];
    float denom = 2.0f * (y1 - 2.0f * y2 + y3);
    float delta = 0.0f;
    if (fabsf(denom) > 1e-6f) {
        delta = (y1 - y3) / denom;
        if (delta > 0.5f)  delta = 0.5f;
        if (delta < -0.5f) delta = -0.5f;
    }

    float refined_lag = (float)best_lag + delta;
    return SAMPLE_RATE / refined_lag;
}

/**
  * @brief  Find index (0..5) of the guitar string closest to measured freq (scaled by a4_ref_hz / 440)
  */
int8_t Find_Nearest_String(float freq, float ref_scale) {
    int8_t best_idx = 0;
    float min_abs_cents = 1e9f;
    for (int8_t i = 0; i < NUM_STRINGS; i++) {
        float target = STRING_FREQS[i] * ref_scale;
        float diff = fabsf(1200.0f * log2f(freq / target));
        if (diff < min_abs_cents) {
            min_abs_cents = diff;
            best_idx = i;
        }
    }
    return best_idx;
}

/**
  * @brief  DMA half-transfer callback: first 512 samples (adc_buf[0..511]) ready
  */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc) {
    if (hadc->Instance == ADC1) {
        dma_half_flag = 1;
    }
}

/**
  * @brief  DMA transfer-complete callback: second 512 samples (adc_buf[512..1023]) ready
  */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
    if (hadc->Instance == ADC1) {
        dma_half_flag = 2;
    }
}

/**
  * @brief  Parse a line-terminated NETPIE command forwarded by ESP32-S3 over USART6.
  *         Supported: MODE:AUTO, MODE:MAN, STR:0..5 (or STR:E2..E4; auto-switches to Manual).
  *         A4 reference changes stay exclusively on the local KY-040 rotary encoder.
  */
void Process_Esp_Command(const char *raw_cmd) {
    if (raw_cmd == NULL) return;

    char cmd[ESP_RX_BUF_SIZE];
    size_t out_len = 0;
    const char *p = raw_cmd;
    while (*p == ' ' || *p == '\t') p++;
    while (*p != '\0' && out_len < sizeof(cmd) - 1U) {
        cmd[out_len++] = (char)toupper((unsigned char)*p++);
    }
    while (out_len > 0 && (cmd[out_len - 1U] == ' ' || cmd[out_len - 1U] == '\t' ||
                           cmd[out_len - 1U] == '\r' || cmd[out_len - 1U] == '\n')) {
        out_len--;
    }
    cmd[out_len] = '\0';
    if (out_len == 0) return;

    char notice[sizeof(rx_log_msg)];
    if (strcmp(cmd, "MODE:AUTO") == 0 || strcmp(cmd, "AUTO:1") == 0 || strcmp(cmd, "AUTO=1") == 0) {
        auto_string_mode = 1;
        snprintf(notice, sizeof(notice), "MODE:AUTO -> AUTO=1");
    } else if (strcmp(cmd, "MODE:MAN") == 0 || strcmp(cmd, "AUTO:0") == 0 || strcmp(cmd, "AUTO=0") == 0) {
        auto_string_mode = 0;
        uint8_t cur = manual_string;
        if (cur >= NUM_STRINGS) cur = 0;
        snprintf(notice, sizeof(notice), "MODE:MAN -> AUTO=0,MAN=%s", STRING_NAMES[cur]);
    } else if (strncmp(cmd, "STR:", 4) == 0 || strncmp(cmd, "STR=", 4) == 0) {
        const char *arg = &cmd[4];
        while (*arg == ' ' || *arg == '\t') arg++;

        int matched = -1;
        if (arg[0] >= '0' && arg[0] <= '9' && arg[1] == '\0') {
            int idx = arg[0] - '0';
            if (idx >= 0 && idx < NUM_STRINGS) matched = idx;
        } else {
            for (int i = 0; i < NUM_STRINGS; i++) {
                if (strcmp(arg, STRING_NAMES[i]) == 0) {
                    matched = i;
                    break;
                }
            }
        }

        if (matched >= 0) {
            manual_string    = (uint8_t)matched;
            auto_string_mode = 0; // Automatically lock to selected string on NETPIE click
            snprintf(notice, sizeof(notice), "%.24s -> AUTO=0,MAN=%s", cmd, STRING_NAMES[matched]);
        } else {
            snprintf(notice, sizeof(notice), "INVALID %.32s", cmd);
        }
    } else if (strncmp(cmd, "A4:", 3) == 0 || strncmp(cmd, "A4=", 3) == 0) {
        // A4 reference adjustment is kept exclusively on local KY-040 rotary encoder
        snprintf(notice, sizeof(notice), "IGNORED %.24s (KY-040 only)", cmd);
    } else {
        snprintf(notice, sizeof(notice), "UNKNOWN (%.32s)", cmd);
    }

    taskENTER_CRITICAL();
    memcpy(rx_log_msg, notice, sizeof(rx_log_msg));
    rx_log_pending = 1;
    taskEXIT_CRITICAL();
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
  MX_TIM2_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  MX_TIM1_Init();
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */
  // Start TIM1 CH1-CH3 PWM for KY-009 RGB LED & run 300 ms R -> G -> B startup check
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  Set_RGB_Color(255, 0, 0); HAL_Delay(300); // Red check
  Set_RGB_Color(0, 255, 0); HAL_Delay(300); // Green check (+ LD2 ON)
  Set_RGB_Color(0, 0, 255); HAL_Delay(300); // Blue check
  Set_RGB_Color(0, 0, 0);                   // Off before FreeRTOS scheduler starts

  // Start TIM3 hardware quadrature encoder for KY-040 (PA6/PA7)
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

  // Start ADC1 circular DMA first, then start TIM2 (8 kHz trigger)
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buf, AUDIO_BUF_SIZE);
  HAL_TIM_Base_Start(&htim2);

  // Arm USART6 RX interrupt (PC7) for line-based commands from ESP32-S3
  HAL_UART_Receive_IT(&huart6, (uint8_t*)&esp_rx_byte, 1);
  /* USER CODE END 2 */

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
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of AudioTask */
  osThreadDef(AudioTask, StartAudioTask, osPriorityHigh, 0, 512);
  AudioTaskHandle = osThreadCreate(osThread(AudioTask), NULL);

  /* definition and creation of UartTask */
  osThreadDef(UartTask, StartUartTask, osPriorityNormal, 0, 256);
  UartTaskHandle = osThreadCreate(osThread(UartTask), NULL);

  /* definition and creation of InputTask */
  osThreadDef(InputTask, StartInputTask, osPriorityNormal, 0, 256);
  InputTaskHandle = osThreadCreate(osThread(InputTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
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
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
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
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  htim1.Init.Prescaler = 390;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 255;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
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
  htim2.Init.Prescaler = 124;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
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
  sConfig.IC1Filter = 15;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 15;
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
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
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
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6) {
    uint8_t ch = esp_rx_byte;
    if (ch == '\n') {
      if (!esp_rx_overflow && esp_rx_isr_len > 0) {
        esp_rx_isr_buf[esp_rx_isr_len] = '\0';
        uint8_t next_head = (uint8_t)((esp_q_head + 1U) % ESP_CMD_Q_LEN);
        if (next_head != esp_q_tail) {
          memcpy(esp_cmd_queue[esp_q_head], esp_rx_isr_buf, esp_rx_isr_len + 1U);
          esp_q_head = next_head;
        }
      }
      esp_rx_isr_len  = 0;
      esp_rx_overflow = 0;
    } else if (ch != '\r' && ch != '\0') {
      if (!esp_rx_overflow) {
        if (esp_rx_isr_len < (ESP_RX_BUF_SIZE - 1U)) {
          esp_rx_isr_buf[esp_rx_isr_len++] = (char)ch;
        } else {
          // Discard rest of overlong line until '\n' so subsequent commands stay aligned
          esp_rx_overflow = 1;
          esp_rx_isr_len  = 0;
        }
      }
    }
    HAL_UART_Receive_IT(&huart6, (uint8_t*)&esp_rx_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6) {
    esp_rx_isr_len  = 0;
    esp_rx_overflow = 0;
    HAL_UART_Receive_IT(&huart6, (uint8_t*)&esp_rx_byte, 1);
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
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN 5 */
  /* Idle placeholder: UartTask owns USART2 output from Step 1a onward */
  for(;;)
  {
    osDelay(1000);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartAudioTask */
/**
* @brief Function implementing the AudioTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartAudioTask */
void StartAudioTask(void const * argument)
{
  /* USER CODE BEGIN StartAudioTask */
  /* Run pitch DSP on each 512-sample (64 ms) DMA half-buffer & match string (Auto or Manual) */
  for(;;)
  {
    uint8_t flag = dma_half_flag;
    if (flag != 0) {
      dma_half_flag = 0;
      uint16_t *buf = (flag == 1) ? &adc_buf[0] : &adc_buf[HALF_BUF_SIZE];

      uint16_t p2p = 0;
      float freq = Calculate_Frequency(buf, HALF_BUF_SIZE, &p2p);
      measured_p2p = p2p;

      if (freq > 50.0f) {
        // Scale 440 Hz reference table by current KY-040 A4 setting (415..450 Hz)
        float ref_scale = (float)a4_ref_hz / 440.0f;

        // Use Auto-detect by default, or lock to manual_string when overridden by NETPIE
        uint8_t auto_mode = auto_string_mode;
        uint8_t man_idx = manual_string;
        if (man_idx >= NUM_STRINGS) man_idx = 0;

        int8_t idx = auto_mode ? Find_Nearest_String(freq, ref_scale) : (int8_t)man_idx;
        float target = STRING_FREQS[idx] * ref_scale;
        float cents = 1200.0f * log2f(freq / target);

        // Clamp display cents to standard tuner needle range (-50 .. +50)
        if (cents > 50.0f)  cents = 50.0f;
        if (cents < -50.0f) cents = -50.0f;

        measured_freq   = freq;
        measured_cents  = cents;
        target_string   = idx;
        is_signal_valid = 1;

        // Update KY-009 RGB LED (+ LD2 green) based on tuning accuracy
        if (fabsf(cents) <= IN_TUNE_CENTS) {
          Set_RGB_Color(0, 255, 0); // Green = In-tune
        } else if (cents < -IN_TUNE_CENTS) {
          Set_RGB_Color(0, 0, 255); // Blue = Flat (tune up)
        } else {
          Set_RGB_Color(255, 0, 0); // Red = Sharp (tune down)
        }
      } else {
        is_signal_valid = 0;
        measured_freq   = 0.0f;
        measured_cents  = 0.0f;
        target_string   = -1;
        Set_RGB_Color(0, 0, 0);     // Off when silent
      }
    }
    osDelay(5);
  }
  /* USER CODE END StartAudioTask */
}

/* USER CODE BEGIN Header_StartUartTask */
/**
* @brief Function implementing the UartTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUartTask */
void StartUartTask(void const * argument)
{
  /* USER CODE BEGIN StartUartTask */
  /* Stream tuning telemetry at 4 Hz to both USART6 (ESP32-S3 IT) and USART2 (ST-Link DMA) */
  static char telem_snap[160];

  for(;;)
  {
    if (huart2.gState == HAL_UART_STATE_READY || huart6.gState == HAL_UART_STATE_READY) {
      uint16_t p2p      = measured_p2p;
      uint8_t  valid    = is_signal_valid;
      float    freq     = measured_freq;
      float    cents    = measured_cents;
      int8_t   idx      = target_string;
      uint16_t enc_cnt  = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
      uint16_t a4_hz    = a4_ref_hz;
      uint8_t  auto_mod = auto_string_mode;
      uint8_t  man_idx  = manual_string;
      if (man_idx >= NUM_STRINGS) man_idx = 0;

      const char* note_str = (valid && idx >= 0 && idx < NUM_STRINGS) ? STRING_NAMES[idx] : "--";
      const char* zone_str = "SILENT";
      const char* rgb_str  = "OFF";
      if (valid) {
        if (fabsf(cents) <= IN_TUNE_CENTS) {
          zone_str = "IN_TUNE";
          rgb_str  = "GREEN";
        } else if (cents < 0.0f) {
          zone_str = "FLAT";
          rgb_str  = "BLUE";
        } else {
          zone_str = "SHARP";
          rgb_str  = "RED";
        }
      }

      // Scale floats to integers (x100 for Hz, x10 for cents) so snprintf works without float printf
      int freq_x100   = (int)roundf(freq * 100.0f);
      int cents_x10   = (int)roundf(cents * 10.0f);
      const char* sgn = (cents_x10 < 0) ? "-" : "";
      int abs_cents   = abs(cents_x10);

      int tlen = snprintf(telem_snap, sizeof(telem_snap),
                          "KY037_PITCH: P2P=%u,VALID=%u,FREQ=%d.%02d,NEAR=%s,CENTS=%s%d.%d,ZONE=%s\r\n"
                          "KY040_ENC: CNT=%u,A4=%u,AUTO=%u,MAN=%s,RGB=%s\r\n",
                          (unsigned int)p2p,
                          (unsigned int)valid,
                          freq_x100 / 100, freq_x100 % 100,
                          note_str,
                          sgn, abs_cents / 10, abs_cents % 10,
                          zone_str,
                          (unsigned int)enc_cnt,
                          (unsigned int)a4_hz,
                          (unsigned int)auto_mod,
                          STRING_NAMES[man_idx],
                          rgb_str);

      if (tlen > 0) {
        uint16_t telem_len = (tlen < (int)sizeof(telem_snap))
                             ? (uint16_t)tlen
                             : (uint16_t)(sizeof(telem_snap) - 1U);

        // 1. Send clean 2-line telemetry to ESP32-S3 via USART6 (PC6 TX)
        if (huart6.gState == HAL_UART_STATE_READY) {
          memcpy(esp_tx_buf, telem_snap, telem_len);
          HAL_UART_Transmit_IT(&huart6, (uint8_t*)esp_tx_buf, telem_len);
        }

        // 2. Send debug output (+ any latest RX command notice) to Tera Term via USART2 DMA
        if (huart2.gState == HAL_UART_STATE_READY) {
          char rx_copy[sizeof(rx_log_msg)];
          uint8_t has_rx_log = 0;

          taskENTER_CRITICAL();
          if (rx_log_pending) {
            memcpy(rx_copy, rx_log_msg, sizeof(rx_copy));
            rx_log_pending = 0;
            has_rx_log     = 1;
          }
          taskEXIT_CRITICAL();

          int ulen;
          if (has_rx_log) {
            ulen = snprintf(uart_tx_buf, sizeof(uart_tx_buf), "[ESP_RX] %.60s\r\n%s", rx_copy, telem_snap);
          } else {
            ulen = snprintf(uart_tx_buf, sizeof(uart_tx_buf), "%s", telem_snap);
          }

          if (ulen > 0) {
            uint16_t tx_len = (ulen < (int)sizeof(uart_tx_buf))
                              ? (uint16_t)ulen
                              : (uint16_t)(sizeof(uart_tx_buf) - 1U);
            HAL_UART_Transmit_DMA(&huart2, (uint8_t*)uart_tx_buf, tx_len);
          }
        }
      }
    }
    osDelay(100);
  }
  /* USER CODE END StartUartTask */
}

/* USER CODE BEGIN Header_StartInputTask */
/**
* @brief Function implementing the InputTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartInputTask */
void StartInputTask(void const * argument)
{
  /* USER CODE BEGIN StartInputTask */
  /* Handle queued ESP32 commands & poll TIM3 encoder every 20 ms for A4 (415..450 Hz) */
  uint16_t last_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);

  for(;;)
  {
    // Drain any NETPIE commands forwarded over USART6 RX
    while (esp_q_tail != esp_q_head) {
      char cmd_local[ESP_RX_BUF_SIZE];
      memcpy(cmd_local, esp_cmd_queue[esp_q_tail], sizeof(cmd_local));
      esp_q_tail = (uint8_t)((esp_q_tail + 1U) % ESP_CMD_Q_LEN);
      Process_Esp_Command(cmd_local);
    }

    uint16_t curr_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    int16_t diff = (int16_t)(curr_cnt - last_cnt); // Signed delta handles 16-bit wraparound cleanly

    // 1 physical click (detent) on KY-040 = 4 counts in TIM_ENCODERMODE_TI12
    if (diff >= 4 || diff <= -4) {
      int steps = diff / 4;
      last_cnt += (uint16_t)(steps * 4);

      int next_a4 = (int)a4_ref_hz + steps;
      if (next_a4 < A4_MIN_HZ) next_a4 = A4_MIN_HZ; // Stop at lower limit (415 Hz)
      if (next_a4 > A4_MAX_HZ) next_a4 = A4_MAX_HZ; // Stop at upper limit (450 Hz)
      a4_ref_hz = (uint16_t)next_a4;
    }
    osDelay(20);
  }
  /* USER CODE END StartInputTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM5 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM5)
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
