#include "main.h"
#include "simplefoc_storm32_pins.h"

#include "drivers/hardware_api.h"

extern "C" TIM_HandleTypeDef htim3;

typedef struct
{
  long pwm_frequency;
} Storm32DriverParams;

static Storm32DriverParams mot0_driver_params;

static uint32_t DutyToCompare(float duty_cycle)
{
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim3);
  float compare = duty_cycle * (float)(arr + 1U);

  if (compare < 0.0f)
  {
    return 0U;
  }

  if (compare > (float)arr)
  {
    return arr;
  }

  return (uint32_t)(compare + 0.5f);
}

void _delay(unsigned long ms)
{
  HAL_Delay(ms);
}

unsigned long _micros()
{
  uint32_t ticks_per_us = SystemCoreClock / 1000000UL;
  uint32_t tick_ms;
  uint32_t systick_val;

  do
  {
    tick_ms = HAL_GetTick();
    systick_val = SysTick->VAL;
  } while (tick_ms != HAL_GetTick());

  return (tick_ms * 1000UL)
       + ((SysTick->LOAD + 1UL - systick_val) / ticks_per_us);
}

void *_configure1PWM(long pwm_frequency, const int pinA)
{
  (void)pwm_frequency;
  (void)pinA;
  return SIMPLEFOC_DRIVER_INIT_FAILED;
}

void *_configure2PWM(long pwm_frequency, const int pinA, const int pinB)
{
  (void)pwm_frequency;
  (void)pinA;
  (void)pinB;
  return SIMPLEFOC_DRIVER_INIT_FAILED;
}

void *_configure3PWM(long pwm_frequency, const int pinA, const int pinB, const int pinC)
{
  if ((pinA != SIMPLEFOC_PIN_MOT0_A)
      || (pinB != SIMPLEFOC_PIN_MOT0_B)
      || (pinC != SIMPLEFOC_PIN_MOT0_C))
  {
    return SIMPLEFOC_DRIVER_INIT_FAILED;
  }

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0U);

  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
  {
    return SIMPLEFOC_DRIVER_INIT_FAILED;
  }
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3) != HAL_OK)
  {
    return SIMPLEFOC_DRIVER_INIT_FAILED;
  }
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) != HAL_OK)
  {
    return SIMPLEFOC_DRIVER_INIT_FAILED;
  }

  mot0_driver_params.pwm_frequency = pwm_frequency;
  return &mot0_driver_params;
}

void *_configure4PWM(long pwm_frequency, const int pin1A, const int pin1B, const int pin2A, const int pin2B)
{
  (void)pwm_frequency;
  (void)pin1A;
  (void)pin1B;
  (void)pin2A;
  (void)pin2B;
  return SIMPLEFOC_DRIVER_INIT_FAILED;
}

void *_configure6PWM(long pwm_frequency,
                     float dead_zone,
                     const int pinA_h,
                     const int pinA_l,
                     const int pinB_h,
                     const int pinB_l,
                     const int pinC_h,
                     const int pinC_l)
{
  (void)pwm_frequency;
  (void)dead_zone;
  (void)pinA_h;
  (void)pinA_l;
  (void)pinB_h;
  (void)pinB_l;
  (void)pinC_h;
  (void)pinC_l;
  return SIMPLEFOC_DRIVER_INIT_FAILED;
}

void _writeDutyCycle1PWM(float dc_a, void *params)
{
  (void)dc_a;
  (void)params;
}

void _writeDutyCycle2PWM(float dc_a, float dc_b, void *params)
{
  (void)dc_a;
  (void)dc_b;
  (void)params;
}

void _writeDutyCycle3PWM(float dc_a, float dc_b, float dc_c, void *params)
{
  if (params != &mot0_driver_params)
  {
    return;
  }

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, DutyToCompare(dc_a));
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, DutyToCompare(dc_b));
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, DutyToCompare(dc_c));
}

void _writeDutyCycle4PWM(float dc_1a, float dc_1b, float dc_2a, float dc_2b, void *params)
{
  (void)dc_1a;
  (void)dc_1b;
  (void)dc_2a;
  (void)dc_2b;
  (void)params;
}

void _writeDutyCycle6PWM(float dc_a, float dc_b, float dc_c, PhaseState *phase_state, void *params)
{
  (void)dc_a;
  (void)dc_b;
  (void)dc_c;
  (void)phase_state;
  (void)params;
}
