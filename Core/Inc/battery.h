#ifndef BATTERY_H
#define BATTERY_H

#include "main.h"

uint16_t Battery_ReadRaw(void);
uint16_t Battery_RawToMillivolts(uint16_t raw);

#endif /* BATTERY_H */
