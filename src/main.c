#include "stm32f4xx_hal.h"

#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

UART_HandleTypeDef huart2;
TIM_HandleTypeDef htim1;
ADC_HandleTypeDef hadc1;

static volatile bool g_armed = false;
static volatile uint8_t g_throttle_pct = 0;
static volatile uint32_t g_telemetry_period_ms = 100;

static char g_rx_line[64];
static uint16_t g_rx_len = 0;
static uint32_t g_last_telem_ms = 0;

static const uint16_t ESC_MIN_US = 1000;
static const uint16_t ESC_MAX_US = 2000;
static const uint16_t ESC_PERIOD_US = 20000;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_ADC1_Init(void);
static void Error_Handler(void);

static void uart_send(const char* msg) {
  HAL_UART_Transmit(&huart2, (uint8_t*)msg, (uint16_t)strlen(msg), 100);
}

static uint16_t throttle_to_pulse_us(uint8_t throttle_pct) {
  if (throttle_pct > 100) throttle_pct = 100;
  return (uint16_t)(ESC_MIN_US + ((uint32_t)(ESC_MAX_US - ESC_MIN_US) * throttle_pct) / 100U);
}

static void set_esc_pulse_us(uint16_t pulse_us) {
  if (pulse_us < ESC_MIN_US) pulse_us = ESC_MIN_US;
  if (pulse_us > ESC_MAX_US) pulse_us = ESC_MAX_US;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse_us);
}

static void apply_output(void) {
  if (!g_armed) {
    set_esc_pulse_us(ESC_MIN_US);
    return;
  }
  set_esc_pulse_us(throttle_to_pulse_us(g_throttle_pct));
}

static uint16_t read_thrust_raw(void) {
  HAL_ADC_Start(&hadc1);
  if (HAL_ADC_PollForConversion(&hadc1, 2) != HAL_OK) {
    HAL_ADC_Stop(&hadc1);
    return 0;
  }
  uint16_t v = (uint16_t)HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);
  return v;
}

static void print_status(const char* tag) {
  char out[128];
  uint16_t pulse = g_armed ? throttle_to_pulse_us(g_throttle_pct) : ESC_MIN_US;
  uint16_t thrust = read_thrust_raw();
  snprintf(out, sizeof(out),
           "%s,armed=%u,thr_pct=%u,pwm_us=%u,thrust_raw=%u\r\n",
           tag, g_armed ? 1U : 0U, g_throttle_pct, pulse, thrust);
  uart_send(out);
}

static void to_upper_in_place(char* s) {
  while (*s != '\0') {
    *s = (char)toupper((unsigned char)*s);
    s++;
  }
}

static void handle_command(char* line) {
  char* cmd = strtok(line, " \t");
  if (cmd == NULL) return;
  to_upper_in_place(cmd);

  if (strcmp(cmd, "PING") == 0) {
    uart_send("PONG\r\n");
    return;
  }

  if (strcmp(cmd, "STOP") == 0) {
    g_throttle_pct = 0;
    g_armed = false;
    apply_output();
    print_status("OK,STOP");
    return;
  }

  if (strcmp(cmd, "STATUS") == 0) {
    print_status("OK,STATUS");
    return;
  }

  if (strcmp(cmd, "ARM") == 0) {
    char* arg = strtok(NULL, " \t");
    if (arg == NULL) {
      uart_send("ERR,ARM requires 0 or 1\r\n");
      return;
    }

    long v = strtol(arg, NULL, 10);
    if (v != 0 && v != 1) {
      uart_send("ERR,ARM requires 0 or 1\r\n");
      return;
    }

    g_armed = (v == 1);
    if (!g_armed) g_throttle_pct = 0;
    apply_output();
    print_status("OK,ARM");
    return;
  }

  if (strcmp(cmd, "THR") == 0) {
    char* arg = strtok(NULL, " \t");
    if (arg == NULL) {
      uart_send("ERR,THR requires percent 0..100\r\n");
      return;
    }

    long v = strtol(arg, NULL, 10);
    if (v < 0 || v > 100) {
      uart_send("ERR,THR out of range 0..100\r\n");
      return;
    }

    g_throttle_pct = (uint8_t)v;
    apply_output();
    print_status("OK,THR");
    return;
  }

  if (strcmp(cmd, "RATE") == 0) {
    char* arg = strtok(NULL, " \t");
    if (arg == NULL) {
      uart_send("ERR,RATE requires hz 1..200\r\n");
      return;
    }

    long hz = strtol(arg, NULL, 10);
    if (hz < 1 || hz > 200) {
      uart_send("ERR,RATE out of range 1..200\r\n");
      return;
    }

    g_telemetry_period_ms = (uint32_t)(1000UL / (uint32_t)hz);
    if (g_telemetry_period_ms == 0U) g_telemetry_period_ms = 1U;
    print_status("OK,RATE");
    return;
  }

  uart_send("ERR,Unknown command\r\n");
}

static void poll_uart(void) {
  uint8_t ch;
  while (HAL_UART_Receive(&huart2, &ch, 1, 0) == HAL_OK) {
    if (ch == '\r') continue;

    if (ch == '\n') {
      g_rx_line[g_rx_len] = '\0';
      handle_command(g_rx_line);
      g_rx_len = 0;
      continue;
    }

    if (g_rx_len < sizeof(g_rx_line) - 1U) {
      g_rx_line[g_rx_len++] = (char)ch;
    } else {
      g_rx_len = 0;
      uart_send("ERR,Line too long\r\n");
    }
  }
}

static void emit_telemetry(void) {
  uint32_t now = HAL_GetTick();
  if ((now - g_last_telem_ms) < g_telemetry_period_ms) return;
  g_last_telem_ms = now;

  char out[128];
  uint16_t pulse = g_armed ? throttle_to_pulse_us(g_throttle_pct) : ESC_MIN_US;
  uint16_t thrust = read_thrust_raw();
  snprintf(out, sizeof(out),
           "TELEM,t_ms=%lu,armed=%u,thr_pct=%u,pwm_us=%u,thrust_raw=%u\r\n",
           (unsigned long)now, g_armed ? 1U : 0U, g_throttle_pct, pulse, thrust);
  uart_send(out);
}

int main(void) {
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  set_esc_pulse_us(ESC_MIN_US);
  HAL_Delay(2000);

  uart_send("THRUST_STAND_READY\r\n");
  uart_send("Commands: PING | ARM 0/1 | THR <0..100> | RATE <1..200> | STATUS | STOP\r\n");
  print_status("BOOT");

  while (1) {
    poll_uart();
    emit_telemetry();
    HAL_Delay(1);
  }
}

void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

static void MX_USART2_UART_Init(void) {
  __HAL_RCC_USART2_CLK_ENABLE();

  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK) {
    Error_Handler();
  }
}

static void MX_TIM1_Init(void) {
  TIM_OC_InitTypeDef sConfigOC = {0};

  __HAL_RCC_TIM1_CLK_ENABLE();

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 84 - 1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = ESC_PERIOD_US - 1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) {
    Error_Handler();
  }

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = ESC_MIN_US;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }
}

static void MX_ADC1_Init(void) {
  ADC_ChannelConfTypeDef sConfig = {0};

  __HAL_RCC_ADC1_CLK_ENABLE();

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.NbrOfDiscConversion = 0;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
    Error_Handler();
  }
}

static void Error_Handler(void) {
  __disable_irq();
  while (1) {
  }
}
