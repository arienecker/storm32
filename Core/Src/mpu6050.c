#include "mpu6050.h"

#include <math.h>
#include <stddef.h>

extern I2C_HandleTypeDef hi2c2;

#define MPU6050_I2C_TIMEOUT_MS   20U
#define MPU6050_I2C_PROBE_TRIES  2U

/* Per-range scale factors (LSB per unit). */
static const float kAccelLsbPerG[4] = { 16384.0f, 8192.0f, 4096.0f, 2048.0f };
static const float kGyroLsbPerDps[4] = { 131.0f,  65.5f,  32.8f,  16.4f  };

/* Cached scales set by Mpu6050_Init and used by the read path. */
static float s_accel_lsb_per_g = 16384.0f;
static float s_gyro_lsb_per_dps = 131.0f;

static HAL_StatusTypeDef Mpu6050_WriteReg(uint8_t address, uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(&hi2c2,
                           address << 1U,
                           reg,
                           I2C_MEMADD_SIZE_8BIT,
                           &value,
                           1U,
                           MPU6050_I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef Mpu6050_Init(uint8_t address,
                               mpu6050_gyro_fs_t gyro_fs,
                               mpu6050_accel_fs_t accel_fs,
                               mpu6050_dlpf_bw_t dlpf_bw)
{
  uint8_t gyro_index = ((uint8_t)gyro_fs >> 3U) & 0x03U;
  uint8_t accel_index = ((uint8_t)accel_fs >> 3U) & 0x03U;
  if ((address != MPU6050_ADDR_LOW) && (address != MPU6050_ADDR_HIGH))
  {
    return HAL_ERROR;
  }
  if (((uint8_t)gyro_fs != (gyro_index << 3U))
      || ((uint8_t)accel_fs != (accel_index << 3U))
      || ((uint8_t)dlpf_bw > (uint8_t)MPU6050_DLPF_BW_5))
  {
    return HAL_ERROR;
  }

  uint8_t who_am_i = 0U;
  if ((Mpu6050_ReadWhoAmI(address, &who_am_i) != HAL_OK)
      || (who_am_i != MPU6050_WHO_AM_I_VAL))
  {
    return HAL_ERROR;
  }

  /* Wake the device and use the X-axis gyro PLL as its clock source. */
  HAL_StatusTypeDef status = Mpu6050_WriteReg(address, MPU6050_REG_PWR_MGMT_1, 0x01U);
  if (status != HAL_OK)
  {
    return status;
  }

  /* Sample rate = 1 kHz when DLPF is enabled and SMPLRT_DIV = 0. */
  status = Mpu6050_WriteReg(address, MPU6050_REG_SMPLRT_DIV, 0x00U);
  if (status != HAL_OK)
  {
    return status;
  }

  status = Mpu6050_WriteReg(address, MPU6050_REG_CONFIG, (uint8_t)dlpf_bw);
  if (status != HAL_OK)
  {
    return status;
  }

  status = Mpu6050_WriteReg(address, MPU6050_REG_GYRO_CONFIG, (uint8_t)gyro_fs);
  if (status != HAL_OK)
  {
    return status;
  }

  status = Mpu6050_WriteReg(address, MPU6050_REG_ACCEL_CONFIG, (uint8_t)accel_fs);
  if (status != HAL_OK)
  {
    return status;
  }

  s_accel_lsb_per_g = kAccelLsbPerG[accel_index];
  s_gyro_lsb_per_dps = kGyroLsbPerDps[gyro_index];

  return HAL_OK;
}

HAL_StatusTypeDef Mpu6050_ReadSensorData(uint8_t address,
                                         mpu6050_sensor_data_t *data)
{
  if (data == NULL)
  {
    return HAL_ERROR;
  }

  /* Burst-read 14 bytes: accel (6) + temp (2) + gyro (6). */
  uint8_t buffer[14] = { 0U };
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c2,
                                               address << 1U,
                                               MPU6050_REG_ACCEL_XOUT_H,
                                               I2C_MEMADD_SIZE_8BIT,
                                               buffer,
                                               sizeof(buffer),
                                               MPU6050_I2C_TIMEOUT_MS);
  if (status != HAL_OK)
  {
    return status;
  }

  data->accel_x_raw = (int16_t)(((uint16_t)buffer[0]  << 8U) | buffer[1]);
  data->accel_y_raw = (int16_t)(((uint16_t)buffer[2]  << 8U) | buffer[3]);
  data->accel_z_raw = (int16_t)(((uint16_t)buffer[4]  << 8U) | buffer[5]);
  data->temp_raw    = (int16_t)(((uint16_t)buffer[6]  << 8U) | buffer[7]);
  data->gyro_x_raw  = (int16_t)(((uint16_t)buffer[8]  << 8U) | buffer[9]);
  data->gyro_y_raw  = (int16_t)(((uint16_t)buffer[10] << 8U) | buffer[11]);
  data->gyro_z_raw  = (int16_t)(((uint16_t)buffer[12] << 8U) | buffer[13]);

  const float inv_accel = 1.0f / s_accel_lsb_per_g;
  const float inv_gyro  = 1.0f / s_gyro_lsb_per_dps;
  data->accel_x_g  = (float)data->accel_x_raw * inv_accel;
  data->accel_y_g  = (float)data->accel_y_raw * inv_accel;
  data->accel_z_g  = (float)data->accel_z_raw * inv_accel;
  data->gyro_x_dps = (float)data->gyro_x_raw  * inv_gyro;
  data->gyro_y_dps = (float)data->gyro_y_raw  * inv_gyro;
  data->gyro_z_dps = (float)data->gyro_z_raw  * inv_gyro;
  /* Per datasheet: temp_c = temp_raw / 340.0 + 36.53. */
  data->temp_c     = ((float)data->temp_raw / 340.0f) + 36.53f;

  return HAL_OK;
}

void Mpu6050_ComputeAngles(const mpu6050_sensor_data_t *sensor,
                           mpu6050_angles_t *angles)
{
  if ((sensor == NULL) || (angles == NULL))
  {
    return;
  }

  /* Roll  = atan2(ay, az)
   * Pitch = atan2(-ax, sqrt(ay^2 + az^2))
   * Result in degrees. */
  const float ax = sensor->accel_x_g;
  const float ay = sensor->accel_y_g;
  const float az = sensor->accel_z_g;

  const float rad_to_deg = 57.29577951308232f; /* 180 / pi */
  angles->roll_deg  = atan2f(ay, az) * rad_to_deg;
  angles->pitch_deg = atan2f(-ax, sqrtf((ay * ay) + (az * az))) * rad_to_deg;
}

void Mpu6050_FilterStep(const mpu6050_sensor_data_t *sensor,
                        float dt_sec,
                        mpu6050_filtered_angles_t *angles)
{
  if ((sensor == NULL) || (angles == NULL) || (dt_sec <= 0.0f))
  {
    return;
  }

  mpu6050_angles_t accel_angles;
  Mpu6050_ComputeAngles(sensor, &accel_angles);

  /* A 0.5 s time constant gives alpha ~= 0.98 at the nominal 100 Hz rate. */
  const float time_constant_sec = 0.5f;
  const float alpha = time_constant_sec / (time_constant_sec + dt_sec);
  angles->roll_deg  = alpha * (angles->roll_deg  + sensor->gyro_x_dps * dt_sec)
                    + (1.0f - alpha) * accel_angles.roll_deg;
  angles->pitch_deg = alpha * (angles->pitch_deg + sensor->gyro_y_dps * dt_sec)
                    + (1.0f - alpha) * accel_angles.pitch_deg;
}

uint8_t Mpu6050_Probe(void)
{
  uint8_t who_am_i = 0U;
  if (HAL_I2C_IsDeviceReady(&hi2c2,
                            MPU6050_ADDR_LOW << 1U,
                            MPU6050_I2C_PROBE_TRIES,
                            MPU6050_I2C_TIMEOUT_MS) == HAL_OK
      && Mpu6050_ReadWhoAmI(MPU6050_ADDR_LOW, &who_am_i) == HAL_OK
      && who_am_i == MPU6050_WHO_AM_I_VAL)
  {
    return MPU6050_ADDR_LOW;
  }

  who_am_i = 0U;
  if (HAL_I2C_IsDeviceReady(&hi2c2,
                            MPU6050_ADDR_HIGH << 1U,
                            MPU6050_I2C_PROBE_TRIES,
                            MPU6050_I2C_TIMEOUT_MS) == HAL_OK
      && Mpu6050_ReadWhoAmI(MPU6050_ADDR_HIGH, &who_am_i) == HAL_OK
      && who_am_i == MPU6050_WHO_AM_I_VAL)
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
                          address << 1U,
                          MPU6050_REG_WHO_AM_I,
                          I2C_MEMADD_SIZE_8BIT,
                          who_am_i,
                          1U,
                          MPU6050_I2C_TIMEOUT_MS);
}
