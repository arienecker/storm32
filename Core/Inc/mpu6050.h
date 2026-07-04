#ifndef MPU6050_H
#define MPU6050_H

#include "main.h"

#define MPU6050_ADDR_LOW  0x68U
#define MPU6050_ADDR_HIGH 0x69U

uint8_t Mpu6050_Probe(void);
HAL_StatusTypeDef Mpu6050_ReadWhoAmI(uint8_t address, uint8_t *who_am_i);

#endif /* MPU6050_H */
