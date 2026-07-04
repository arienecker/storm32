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
