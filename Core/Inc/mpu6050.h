#ifndef MPU6050_H
#define MPU6050_H

#include "main.h"
#include <stdint.h>

/* I2C address selected via AD0 pin (0 = low, 1 = high). */
#define MPU6050_ADDR_LOW  0x68U
#define MPU6050_ADDR_HIGH 0x69U
#define MPU6050_WHO_AM_I_VAL 0x68U

/* Register map (subset used here). */
#define MPU6050_REG_SMPLRT_DIV   0x19U
#define MPU6050_REG_CONFIG       0x1AU
#define MPU6050_REG_GYRO_CONFIG  0x1BU
#define MPU6050_REG_ACCEL_CONFIG 0x1CU
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU
#define MPU6050_REG_TEMP_OUT_H   0x41U
#define MPU6050_REG_GYRO_XOUT_H  0x43U
#define MPU6050_REG_PWR_MGMT_1   0x6BU
#define MPU6050_REG_WHO_AM_I     0x75U

/* Gyroscope full-scale range. */
typedef enum {
  MPU6050_GYRO_FS_250  = 0x00U, /* +/-250  dps -> 131.0  LSB/(dps) */
  MPU6050_GYRO_FS_500  = 0x08U, /* +/-500  dps ->  65.5  LSB/(dps) */
  MPU6050_GYRO_FS_1000 = 0x10U, /* +/-1000 dps ->  32.8  LSB/(dps) */
  MPU6050_GYRO_FS_2000 = 0x18U  /* +/-2000 dps ->  16.4  LSB/(dps) */
} mpu6050_gyro_fs_t;

/* Accelerometer full-scale range. */
typedef enum {
  MPU6050_ACCEL_FS_2  = 0x00U, /* +/-2g  -> 16384 LSB/g */
  MPU6050_ACCEL_FS_4  = 0x08U, /* +/-4g  ->  8192 LSB/g */
  MPU6050_ACCEL_FS_8  = 0x10U, /* +/-8g  ->  4096 LSB/g */
  MPU6050_ACCEL_FS_16 = 0x18U  /* +/-16g ->  2048 LSB/g */
} mpu6050_accel_fs_t;

/* DLPF bandwidth selection (CONFIG register bits [2:0]). */
typedef enum {
  MPU6050_DLPF_BW_260 = 0x00U,
  MPU6050_DLPF_BW_184 = 0x01U,
  MPU6050_DLPF_BW_94  = 0x02U,
  MPU6050_DLPF_BW_44  = 0x03U,
  MPU6050_DLPF_BW_21  = 0x04U,
  MPU6050_DLPF_BW_10  = 0x05U,
  MPU6050_DLPF_BW_5   = 0x06U
} mpu6050_dlpf_bw_t;

/* Raw and converted sensor readings from a single sample. */
typedef struct {
  int16_t accel_x_raw;
  int16_t accel_y_raw;
  int16_t accel_z_raw;
  int16_t temp_raw;
  int16_t gyro_x_raw;
  int16_t gyro_y_raw;
  int16_t gyro_z_raw;
  float   accel_x_g;
  float   accel_y_g;
  float   accel_z_g;
  float   gyro_x_dps;
  float   gyro_y_dps;
  float   gyro_z_dps;
  float   temp_c;
} mpu6050_sensor_data_t;

/* Tilt angles derived from the accelerometer (degrees). */
typedef struct {
  float roll_deg;
  float pitch_deg;
} mpu6050_angles_t;

/* Complementary-filter angles (degrees). */
typedef struct {
  float roll_deg;
  float pitch_deg;
} mpu6050_filtered_angles_t;

HAL_StatusTypeDef Mpu6050_Init(uint8_t address,
                               mpu6050_gyro_fs_t gyro_fs,
                               mpu6050_accel_fs_t accel_fs,
                               mpu6050_dlpf_bw_t dlpf_bw);

HAL_StatusTypeDef Mpu6050_ReadSensorData(uint8_t address,
                                         mpu6050_sensor_data_t *data);

void Mpu6050_ComputeAngles(const mpu6050_sensor_data_t *sensor,
                           mpu6050_angles_t *angles);

void Mpu6050_FilterStep(const mpu6050_sensor_data_t *sensor,
                        float dt_sec,
                        mpu6050_filtered_angles_t *angles);

uint8_t Mpu6050_Probe(void);
HAL_StatusTypeDef Mpu6050_ReadWhoAmI(uint8_t address, uint8_t *who_am_i);

#endif /* MPU6050_H */
