#include "mot0.h"

#include "main.h"
#include "simplefoc_storm32_pins.h"

#include "drivers/BLDCDriver3PWM.h"

#define MOT0_PWM_FREQUENCY_HZ 20000L
#define MOT0_POWER_SUPPLY_V 12.0f
#define MOT0_VOLTAGE_LIMIT_V 1.0f
#define MOT0_ARM_HOLD_MS 2000U
#define MOT0_AMPLITUDE_RAMP_MS 3000U
#define MOT0_ELECTRICAL_HZ 0.5f
#define MOT0_TWO_PI 6.28318530718f
#define MOT0_PHASE_120 2.09439510239f

typedef enum
{
  MOT0_STATE_DISABLED = 0,
  MOT0_STATE_ARMING,
  MOT0_STATE_RUNNING,
  MOT0_STATE_INIT_FAIL
} Mot0State;

static BLDCDriver3PWM mot0_driver(SIMPLEFOC_PIN_MOT0_A,
                                  SIMPLEFOC_PIN_MOT0_B,
                                  SIMPLEFOC_PIN_MOT0_C);

static uint8_t mot0_init_ok;
static uint8_t mot0_running;
static Mot0State mot0_state = MOT0_STATE_DISABLED;
static uint32_t mot0_button_since_ms;
static uint32_t mot0_run_started_ms;
static uint32_t mot0_last_update_ms;
static float mot0_angle_rad;

static uint8_t Mot0_ButtonPressed()
{
  return (HAL_GPIO_ReadPin(BUTTON_GPIO_Port, BUTTON_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
}

static float Mot0_Sin(float angle)
{
  static const uint16_t sine_array[65] = {
      0, 804, 1608, 2411, 3212, 4011, 4808, 5602,
      6393, 7180, 7962, 8740, 9512, 10279, 11039, 11793,
      12540, 13279, 14010, 14733, 15447, 16151, 16846, 17531,
      18205, 18868, 19520, 20160, 20788, 21403, 22006, 22595,
      23170, 23732, 24279, 24812, 25330, 25833, 26320, 26791,
      27246, 27684, 28106, 28511, 28899, 29269, 29622, 29957,
      30274, 30572, 30853, 31114, 31357, 31581, 31786, 31972,
      32138, 32286, 32413, 32522, 32610, 32679, 32729, 32758,
      32768};

  while (angle < 0.0f)
  {
    angle += MOT0_TWO_PI;
  }
  while (angle >= MOT0_TWO_PI)
  {
    angle -= MOT0_TWO_PI;
  }

  uint32_t index = (uint32_t)(angle * (64.0f * 4.0f * 256.0f / MOT0_TWO_PI));
  int32_t frac = (int32_t)(index & 0xFFU);
  index = (index >> 8U) & 0xFFU;

  int32_t y0;
  int32_t y1;
  if (index < 64U)
  {
    y0 = (int32_t)sine_array[index];
    y1 = (int32_t)sine_array[index + 1U];
  }
  else if (index < 128U)
  {
    y0 = (int32_t)sine_array[128U - index];
    y1 = (int32_t)sine_array[127U - index];
  }
  else if (index < 192U)
  {
    y0 = -(int32_t)sine_array[index - 128U];
    y1 = -(int32_t)sine_array[index - 127U];
  }
  else
  {
    y0 = -(int32_t)sine_array[256U - index];
    y1 = -(int32_t)sine_array[255U - index];
  }

  return (1.0f / 32768.0f) * (float)(y0 + (((y1 - y0) * frac) >> 8));
}

static void Mot0_SetZero()
{
  mot0_driver.setPwm(0.0f, 0.0f, 0.0f);
}

uint8_t Mot0_Init(void)
{
  mot0_driver.pwm_frequency = MOT0_PWM_FREQUENCY_HZ;
  mot0_driver.voltage_power_supply = MOT0_POWER_SUPPLY_V;
  mot0_driver.voltage_limit = MOT0_VOLTAGE_LIMIT_V;

  mot0_init_ok = (uint8_t)(mot0_driver.init() != 0);
  if (mot0_init_ok != 0U)
  {
    Mot0_Disable();
  }
  else
  {
    mot0_state = MOT0_STATE_INIT_FAIL;
  }

  return mot0_init_ok;
}

void Mot0_Disable(void)
{
  if (mot0_init_ok != 0U)
  {
    mot0_driver.disable();
    Mot0_SetZero();
  }

  mot0_running = 0U;
  mot0_button_since_ms = 0U;
  mot0_run_started_ms = 0U;
  mot0_last_update_ms = 0U;
  mot0_angle_rad = 0.0f;
  mot0_state = (mot0_init_ok != 0U) ? MOT0_STATE_DISABLED : MOT0_STATE_INIT_FAIL;
}

void Mot0_Task(void)
{
  uint32_t now_ms = HAL_GetTick();

  if (mot0_init_ok == 0U)
  {
    mot0_state = MOT0_STATE_INIT_FAIL;
    return;
  }

  if (Mot0_ButtonPressed() == 0U)
  {
    if ((mot0_state != MOT0_STATE_DISABLED) || (mot0_running != 0U))
    {
      Mot0_Disable();
    }
    return;
  }

  if (mot0_button_since_ms == 0U)
  {
    mot0_button_since_ms = now_ms;
  }

  if ((now_ms - mot0_button_since_ms) < MOT0_ARM_HOLD_MS)
  {
    mot0_state = MOT0_STATE_ARMING;
    Mot0_SetZero();
    return;
  }

  if (mot0_running == 0U)
  {
    mot0_driver.enable();
    mot0_running = 1U;
    mot0_run_started_ms = now_ms;
    mot0_last_update_ms = now_ms;
    mot0_angle_rad = 0.0f;
  }

  uint32_t elapsed_ms = now_ms - mot0_run_started_ms;
  uint32_t delta_ms = now_ms - mot0_last_update_ms;
  mot0_last_update_ms = now_ms;

  float ramp = (elapsed_ms >= MOT0_AMPLITUDE_RAMP_MS)
                   ? 1.0f
                   : ((float)elapsed_ms / (float)MOT0_AMPLITUDE_RAMP_MS);
  float center = (MOT0_VOLTAGE_LIMIT_V * ramp) * 0.5f;

  mot0_angle_rad += MOT0_TWO_PI * MOT0_ELECTRICAL_HZ * ((float)delta_ms / 1000.0f);
  while (mot0_angle_rad >= MOT0_TWO_PI)
  {
    mot0_angle_rad -= MOT0_TWO_PI;
  }

  float ua = center + (center * Mot0_Sin(mot0_angle_rad));
  float ub = center + (center * Mot0_Sin(mot0_angle_rad - MOT0_PHASE_120));
  float uc = center + (center * Mot0_Sin(mot0_angle_rad + MOT0_PHASE_120));

  mot0_driver.setPwm(ua, ub, uc);
  mot0_state = MOT0_STATE_RUNNING;
}

uint8_t Mot0_IsRunning(void)
{
  return mot0_running;
}

uint8_t Mot0_InitOk(void)
{
  return mot0_init_ok;
}

const char *Mot0_StateText(void)
{
  switch (mot0_state)
  {
    case MOT0_STATE_ARMING:
      return "arming";
    case MOT0_STATE_RUNNING:
      return "running";
    case MOT0_STATE_INIT_FAIL:
      return "init_fail";
    case MOT0_STATE_DISABLED:
    default:
      return "off";
  }
}

uint32_t Mot0_PwmFrequencyHz(void)
{
  return MOT0_PWM_FREQUENCY_HZ;
}

uint16_t Mot0_VoltageLimitMillivolts(void)
{
  return (uint16_t)(MOT0_VOLTAGE_LIMIT_V * 1000.0f);
}
