/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Storm32 BGC v1.32 bring-up firmware entry point
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "battery.h"
#include "board.h"
#include "diag.h"
#include "mot0.h"
#include "mpu6050.h"
#include "usb_device.h"
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
#define MPU_SAMPLE_PERIOD_MS 10U
#define MPU_DIAG_PERIOD_MS   100U
#define MPU_RETRY_PERIOD_MS  1000U
#define MPU_FILTER_RESET_MS  100U

typedef struct
{
  uint8_t address;
  uint8_t who_am_i;
  uint8_t ready;
  uint8_t sample_valid;
  uint8_t filter_valid;
  uint32_t last_sample_ms;
  uint32_t last_diag_ms;
  uint32_t last_retry_ms;
  mpu6050_sensor_data_t sensor;
  mpu6050_filtered_angles_t angles;
} storm32_mpu_state_t;

static storm32_mpu_state_t s_mpu;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM3_Init(void);

/* USER CODE BEGIN PFP */
static void Storm32_MpuTryInit(uint32_t now_ms);
static void Storm32_MpuTask(uint32_t now_ms);
static void Storm32_MpuInvalidate(uint32_t now_ms);
static void Storm32_LogMpu(uint32_t now_ms);
static void Storm32_LogStatus(uint32_t now_ms);
/* USER CODE END PFP */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_TIM3_Init();
  MX_USB_DEVICE_Init();

  Board_Init();
  Diag_Init();
  uint8_t mot0_init_ok = Mot0_Init();

  uint32_t startup_ms = HAL_GetTick();
  Storm32_MpuTryInit(startup_ms);

  Diag_Printf("\r\nstorm32 bringup boot sysclk_hz=%lu mot0_init=%u mpu_addr=0x%02X mpu_init=%u\r\n",
              HAL_RCC_GetSysClockFreq(), mot0_init_ok, s_mpu.address, s_mpu.ready);

  uint32_t last_status_ms = 0U;

  while (1)
  {
    Mot0_Task();

    uint32_t now_ms = HAL_GetTick();
    Storm32_MpuTask(now_ms);

    if ((now_ms - last_status_ms) >= 1000U)
    {
      last_status_ms = now_ms;
      Storm32_LogStatus(now_ms);
    }
  }
}

/* USER CODE BEGIN 4 */
static void Storm32_MpuInvalidate(uint32_t now_ms)
{
  s_mpu.address = 0U;
  s_mpu.who_am_i = 0U;
  s_mpu.ready = 0U;
  s_mpu.sample_valid = 0U;
  s_mpu.filter_valid = 0U;
  s_mpu.angles.roll_deg = 0.0f;
  s_mpu.angles.pitch_deg = 0.0f;
  s_mpu.last_retry_ms = now_ms;
}

static void Storm32_MpuTryInit(uint32_t now_ms)
{
  s_mpu.last_retry_ms = now_ms;

  uint8_t address = Mpu6050_Probe();
  if (address == 0U)
  {
    Storm32_MpuInvalidate(now_ms);
    return;
  }

  uint8_t who_am_i = 0U;
  if ((Mpu6050_ReadWhoAmI(address, &who_am_i) != HAL_OK)
      || (who_am_i != MPU6050_WHO_AM_I_VAL)
      || (Mpu6050_Init(address,
                       MPU6050_GYRO_FS_1000,
                       MPU6050_ACCEL_FS_4,
                       MPU6050_DLPF_BW_44) != HAL_OK))
  {
    Storm32_MpuInvalidate(now_ms);
    return;
  }

  s_mpu.address = address;
  s_mpu.who_am_i = who_am_i;
  s_mpu.ready = 1U;
  s_mpu.sample_valid = 0U;
  s_mpu.filter_valid = 0U;
  s_mpu.last_sample_ms = now_ms;
  s_mpu.last_diag_ms = now_ms;
}

static int32_t Storm32_ScaleFloat(float value, float scale)
{
  float scaled = value * scale;
  return (scaled >= 0.0f) ? (int32_t)(scaled + 0.5f)
                          : (int32_t)(scaled - 0.5f);
}

static uint32_t Storm32_AbsI32(int32_t value)
{
  return (value < 0) ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
}

static void Storm32_LogMpu(uint32_t now_ms)
{
  int32_t roll_cdeg = Storm32_ScaleFloat(s_mpu.angles.roll_deg, 100.0f);
  int32_t pitch_cdeg = Storm32_ScaleFloat(s_mpu.angles.pitch_deg, 100.0f);
  int32_t accel_x_mg = Storm32_ScaleFloat(s_mpu.sensor.accel_x_g, 1000.0f);
  int32_t accel_y_mg = Storm32_ScaleFloat(s_mpu.sensor.accel_y_g, 1000.0f);
  int32_t accel_z_mg = Storm32_ScaleFloat(s_mpu.sensor.accel_z_g, 1000.0f);

  uint32_t roll_abs = Storm32_AbsI32(roll_cdeg);
  uint32_t pitch_abs = Storm32_AbsI32(pitch_cdeg);
  uint32_t accel_x_abs = Storm32_AbsI32(accel_x_mg);
  uint32_t accel_y_abs = Storm32_AbsI32(accel_y_mg);
  uint32_t accel_z_abs = Storm32_AbsI32(accel_z_mg);

  Diag_Printf("mpu t_ms=%lu roll_deg=%s%lu.%02lu pitch_deg=%s%lu.%02lu "
              "accel_g=(%s%lu.%03lu,%s%lu.%03lu,%s%lu.%03lu)\r\n",
              now_ms,
              (roll_cdeg < 0) ? "-" : "", roll_abs / 100U, roll_abs % 100U,
              (pitch_cdeg < 0) ? "-" : "", pitch_abs / 100U, pitch_abs % 100U,
              (accel_x_mg < 0) ? "-" : "", accel_x_abs / 1000U, accel_x_abs % 1000U,
              (accel_y_mg < 0) ? "-" : "", accel_y_abs / 1000U, accel_y_abs % 1000U,
              (accel_z_mg < 0) ? "-" : "", accel_z_abs / 1000U, accel_z_abs % 1000U);
}

static void Storm32_MpuTask(uint32_t now_ms)
{
  if (s_mpu.ready == 0U)
  {
    if ((now_ms - s_mpu.last_retry_ms) >= MPU_RETRY_PERIOD_MS)
    {
      Storm32_MpuTryInit(now_ms);
    }
    return;
  }

  uint32_t elapsed_ms = now_ms - s_mpu.last_sample_ms;
  if (elapsed_ms < MPU_SAMPLE_PERIOD_MS)
  {
    return;
  }
  s_mpu.last_sample_ms = now_ms;

  if (Mpu6050_ReadSensorData(s_mpu.address, &s_mpu.sensor) != HAL_OK)
  {
    Storm32_MpuInvalidate(now_ms);
    return;
  }

  if ((s_mpu.filter_valid == 0U) || (elapsed_ms > MPU_FILTER_RESET_MS))
  {
    mpu6050_angles_t accel_angles = { 0.0f, 0.0f };
    Mpu6050_ComputeAngles(&s_mpu.sensor, &accel_angles);
    s_mpu.angles.roll_deg = accel_angles.roll_deg;
    s_mpu.angles.pitch_deg = accel_angles.pitch_deg;
    s_mpu.filter_valid = 1U;
  }
  else
  {
    Mpu6050_FilterStep(&s_mpu.sensor,
                       (float)elapsed_ms / 1000.0f,
                       &s_mpu.angles);
  }
  s_mpu.sample_valid = 1U;

  if ((now_ms - s_mpu.last_diag_ms) >= MPU_DIAG_PERIOD_MS)
  {
    s_mpu.last_diag_ms = now_ms;
    Storm32_LogMpu(now_ms);
  }
}

static void Storm32_LogStatus(uint32_t now_ms)
{
  uint16_t vbat_raw = Battery_ReadRaw();
  uint16_t vbat_mv = Battery_RawToMillivolts(vbat_raw);
  uint8_t button = Board_ButtonPressed();

  if (s_mpu.ready != 0U)
  {
    Diag_Printf("storm32 bringup uptime_ms=%lu mpu=0x%02X mpu_whoami=0x%02X "
                "vbat_raw=%u vbat_mv=%u button=%u mot0=%s mot0_run=%u mot0_pwm_hz=%lu mot0_limit_mv=%u "
                "as5600=%u as5600_status=0x%02X as5600_raw=%u mot0_angle_mrad=%ld mot0_vel_mrad_s=%ld "
                "mot0_pp=%u mot0_pp_est_milli=%lu mot0_zero_mrad=%ld mot0_dir=%d\r\n",
                now_ms, s_mpu.address, s_mpu.who_am_i,
                vbat_raw, vbat_mv, button,
                Mot0_StateText(), Mot0_IsRunning(), Mot0_PwmFrequencyHz(),
                Mot0_VoltageLimitMillivolts(), Mot0_As5600Present(),
                Mot0_As5600Status(), Mot0_As5600Raw(), Mot0_AngleMillirad(),
                Mot0_VelocityMilliradPerSec(), Mot0_PolePairs(),
                Mot0_PolePairEstimateMilli(), Mot0_ZeroElectricMillirad(),
                Mot0_SensorDirection());
  }
  else
  {
    Diag_Printf("storm32 bringup uptime_ms=%lu mpu=missing vbat_raw=%u vbat_mv=%u button=%u "
                "mot0=%s mot0_run=%u mot0_pwm_hz=%lu mot0_limit_mv=%u as5600=%u as5600_status=0x%02X "
                "as5600_raw=%u mot0_angle_mrad=%ld mot0_vel_mrad_s=%ld mot0_pp=%u "
                "mot0_pp_est_milli=%lu mot0_zero_mrad=%ld mot0_dir=%d\r\n",
                now_ms, vbat_raw, vbat_mv, button,
                Mot0_StateText(), Mot0_IsRunning(), Mot0_PwmFrequencyHz(),
                Mot0_VoltageLimitMillivolts(), Mot0_As5600Present(),
                Mot0_As5600Status(), Mot0_As5600Raw(), Mot0_AngleMillirad(),
                Mot0_VelocityMilliradPerSec(), Mot0_PolePairs(),
                Mot0_PolePairEstimateMilli(), Mot0_ZeroElectricMillirad(),
                Mot0_SensorDirection());
  }
}
/* USER CODE END 4 */

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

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

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC | RCC_PERIPHCLK_USB;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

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

  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_I2C2_Init(void)
{
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_I2C1_Init(void)
{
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
}

static void MX_TIM3_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim3.Init.Period = 1799;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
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
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOB, LED0_Pin | LED1_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = LED0_Pin | LED1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = BUTTON_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BUTTON_GPIO_Port, &GPIO_InitStruct);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    for (volatile uint32_t delay = 0; delay < 250000U; delay++)
    {
    }
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif
