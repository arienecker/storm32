#ifndef AS5600_H
#define AS5600_H

#include "main.h"

#include "common/base_classes/Sensor.h"

class Storm32AS5600 : public Sensor
{
public:
  explicit Storm32AS5600(I2C_HandleTypeDef *i2c);

  uint8_t begin();
  uint8_t isPresent();
  uint8_t isFresh(uint32_t max_age_ms);
  uint8_t status();
  uint16_t rawAngle();
  uint32_t lastOkMs();
  uint32_t errorCount();

protected:
  float getSensorAngle() override;

private:
  uint8_t readAngle(uint16_t *raw);
  uint8_t readStatus(uint8_t *status);

  I2C_HandleTypeDef *bus;
  uint16_t last_raw;
  uint8_t last_status;
  uint8_t present;
  uint8_t magnet_ok;
  uint32_t last_ok_ms;
  uint32_t last_status_ms;
  uint32_t error_count;
};

#endif /* AS5600_H */
