#ifndef ARDUINO_H
#define ARDUINO_H

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include "main.h"

#ifndef SIMPLEFOC_DISABLE_DEBUG
#define SIMPLEFOC_DISABLE_DEBUG
#endif

#ifndef OUTPUT
#define OUTPUT 0x1
#endif

#ifndef HIGH
#define HIGH 0x1
#endif

#ifndef LOW
#define LOW 0x0
#endif

static inline void pinMode(int pin, int mode)
{
  (void)pin;
  (void)mode;
}

static inline void digitalWrite(int pin, int value)
{
  (void)pin;
  (void)value;
}

static inline unsigned long micros()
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

static inline void delay(unsigned long ms)
{
  HAL_Delay(ms);
}

static inline void delayMicroseconds(unsigned int us)
{
  uint32_t start = micros();
  while ((uint32_t)(micros() - start) < us)
  {
    __NOP();
  }
}

class Print
{
public:
  void print(const char *) {}
  void print(char) {}
  void print(int) {}
  void print(unsigned int) {}
  void print(long) {}
  void print(unsigned long) {}
  void print(float) {}
  void print(float, int) {}
  void println(const char *) {}
  void println(char) {}
  void println(int) {}
  void println(unsigned int) {}
  void println(long) {}
  void println(unsigned long) {}
  void println(float) {}
  void println(float, int) {}
  void println() {}
};

template <typename T>
static inline T min(T a, T b)
{
  return (a < b) ? a : b;
}

template <typename T>
static inline T max(T a, T b)
{
  return (a > b) ? a : b;
}

#endif /* ARDUINO_H */
