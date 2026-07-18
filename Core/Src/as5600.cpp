#include "as5600.h"

#include "common/foc_utils.h"

#define AS5600_I2C_ADDR_7BIT 0x36U
#define AS5600_REG_STATUS 0x0BU
#define AS5600_REG_ANGLE_MSB 0x0EU
#define AS5600_ANGLE_MASK 0x0FFFU
#define AS5600_STATUS_MAGNET_HIGH 0x08U
#define AS5600_STATUS_MAGNET_LOW 0x10U
#define AS5600_STATUS_MAGNET_DETECTED 0x20U
#define AS5600_STATUS_POLL_MS 20U
#define AS5600_I2C_TIMEOUT_MS 5U

static float AS5600_RawToRadians(uint16_t raw)
{
  return ((float)raw * _2PI) / 4096.0f;
}

static uint8_t AS5600_StatusIsGood(uint8_t status_value)
{
  uint8_t magnet_detected = (status_value & AS5600_STATUS_MAGNET_DETECTED) ? 1U : 0U;
  uint8_t magnet_out_of_range = status_value
                              & (AS5600_STATUS_MAGNET_HIGH
                                 | AS5600_STATUS_MAGNET_LOW);

  return ((magnet_detected != 0U) && (magnet_out_of_range == 0U)) ? 1U : 0U;
}

Storm32AS5600::Storm32AS5600(I2C_HandleTypeDef *i2c)
    : bus(i2c),
      last_raw(0U),
      last_status(0U),
      present(0U),
      magnet_ok(0U),
      last_ok_ms(0U),
      last_status_ms(0U),
      error_count(0U)
{
}

uint8_t Storm32AS5600::begin()
{
  present = 0U;
  magnet_ok = 0U;
  last_ok_ms = 0U;
  last_status_ms = 0U;
  error_count = 0U;

  if (HAL_I2C_IsDeviceReady(bus,
                            AS5600_I2C_ADDR_7BIT << 1U,
                            2U,
                            AS5600_I2C_TIMEOUT_MS) != HAL_OK)
  {
    error_count++;
    return 0U;
  }

  if (readStatus(&last_status) == 0U)
  {
    return 0U;
  }

  if (magnet_ok == 0U)
  {
    return 0U;
  }

  uint16_t raw = 0U;
  if (readAngle(&raw) == 0U)
  {
    return 0U;
  }

  present = 1U;
  Sensor::init();
  return 1U;
}

uint8_t Storm32AS5600::isPresent()
{
  return present;
}

uint8_t Storm32AS5600::isFresh(uint32_t max_age_ms)
{
  if ((present == 0U) || (magnet_ok == 0U))
  {
    return 0U;
  }

  return ((HAL_GetTick() - last_ok_ms) <= max_age_ms) ? 1U : 0U;
}

uint8_t Storm32AS5600::status()
{
  uint8_t status_value = 0U;
  if (readStatus(&status_value) != 0U)
  {
    last_status = status_value;
  }

  return last_status;
}

uint16_t Storm32AS5600::rawAngle()
{
  return last_raw;
}

uint32_t Storm32AS5600::lastOkMs()
{
  return last_ok_ms;
}

uint32_t Storm32AS5600::errorCount()
{
  return error_count;
}

float Storm32AS5600::getSensorAngle()
{
  uint16_t raw = 0U;
  if (readAngle(&raw) == 0U)
  {
    return AS5600_RawToRadians(last_raw);
  }

  return AS5600_RawToRadians(raw);
}

uint8_t Storm32AS5600::readAngle(uint16_t *raw)
{
  uint32_t now_ms = HAL_GetTick();
  if (((now_ms - last_status_ms) >= AS5600_STATUS_POLL_MS)
      && (readStatus(&last_status) == 0U))
  {
    return 0U;
  }

  if (magnet_ok == 0U)
  {
    return 0U;
  }

  uint8_t buffer[2] = {0U, 0U};

  if (HAL_I2C_Mem_Read(bus,
                       AS5600_I2C_ADDR_7BIT << 1U,
                       AS5600_REG_ANGLE_MSB,
                       I2C_MEMADD_SIZE_8BIT,
                       buffer,
                       sizeof(buffer),
                       AS5600_I2C_TIMEOUT_MS) != HAL_OK)
  {
    error_count++;
    present = 0U;
    return 0U;
  }

  last_raw = (uint16_t)((((uint16_t)buffer[0] << 8U) | buffer[1])
                        & AS5600_ANGLE_MASK);
  last_ok_ms = HAL_GetTick();
  present = 1U;
  *raw = last_raw;
  return 1U;
}

uint8_t Storm32AS5600::readStatus(uint8_t *status_value)
{
  uint8_t value = 0U;

  if (HAL_I2C_Mem_Read(bus,
                       AS5600_I2C_ADDR_7BIT << 1U,
                       AS5600_REG_STATUS,
                       I2C_MEMADD_SIZE_8BIT,
                       &value,
                       sizeof(value),
                       AS5600_I2C_TIMEOUT_MS) != HAL_OK)
  {
    error_count++;
    present = 0U;
    magnet_ok = 0U;
    return 0U;
  }

  *status_value = value;
  last_status = value;
  last_status_ms = HAL_GetTick();
  magnet_ok = AS5600_StatusIsGood(value);
  return 1U;
}
