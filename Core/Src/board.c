#include "board.h"

void Board_Init(void)
{
  HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
}

void Board_Tick1ms(void)
{
  static uint16_t led_tick;

  led_tick++;
  if (led_tick >= 500U)
  {
    led_tick = 0U;
    HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
  }
}

uint8_t Board_ButtonPressed(void)
{
  return (HAL_GPIO_ReadPin(BUTTON_GPIO_Port, BUTTON_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
}
