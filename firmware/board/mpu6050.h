/* MPU6050 sürücüsü: her IMU kendi I2C hattında olduğu için adres hep 0x68'dir. */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>

#include "stm32f4xx_hal.h"

typedef struct {
    float accel_g[3];
    float gyro_dps[3];
} mpu6050_sample_t;

/* Sensörü sıfırlar ve yapılandırır; 100 ms bekler, yalnızca açılışta çağrılmalıdır. */
bool mpu6050_init(I2C_HandleTypeDef *i2c);

/* Sıfırlama beklemesi olmadan ayarları yeniden yazar; hata sonrası toparlanma için. */
bool mpu6050_configure(I2C_HandleTypeDef *i2c);

bool mpu6050_read(I2C_HandleTypeDef *i2c, mpu6050_sample_t *out);

#endif
