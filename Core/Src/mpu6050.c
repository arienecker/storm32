#include "mpu6050.h"

#include <stddef.h>

extern I2C_HandleTypeDef hi2c2;

#define MPU6050_WHO_AM_I_REG 0x75U
#define MPU6050_I2C_TIMEOUT_MS 20U

uint8_t Mpu6050_Probe(void)
{
  if (HAL_I2C_IsDeviceReady(&hi2c2, MPU6050_ADDR_LOW << 1, 2U, MPU6050_I2C_TIMEOUT_MS) == HAL_OK)
  {
    return MPU6050_ADDR_LOW;
  }

  if (HAL_I2C_IsDeviceReady(&hi2c2, MPU6050_ADDR_HIGH << 1, 2U, MPU6050_I2C_TIMEOUT_MS) == HAL_OK)
  {
    return MPU6050_ADDR_HIGH;
  }

  return 0U;
}

HAL_StatusTypeDef Mpu6050_ReadWhoAmI(uint8_t address, uint8_t *who_am_i)
{
  if (who_am_i == NULL)
  {
    return HAL_ERROR;
  }

  return HAL_I2C_Mem_Read(&hi2c2,
                          address << 1,
                          MPU6050_WHO_AM_I_REG,
                          I2C_MEMADD_SIZE_8BIT,
                          who_am_i,
                          1U,
                          MPU6050_I2C_TIMEOUT_MS);
}
