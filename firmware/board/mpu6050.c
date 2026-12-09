#include "mpu6050.h"

#define MPU_ADDRESS (0x68u << 1)
#define REG_SMPLRT_DIV 0x19u
#define REG_CONFIG 0x1Au
#define REG_GYRO_CONFIG 0x1Bu
#define REG_ACCEL_CONFIG 0x1Cu
#define REG_ACCEL_XOUT_H 0x3Bu
#define REG_PWR_MGMT_1 0x6Bu

#define PWR_RESET 0x80u
#define PWR_CLOCK_PLL_GYRO_X 0x01u
#define DLPF_98HZ 0x02u
#define GYRO_500DPS (1u << 3)
#define ACCEL_4G (1u << 3)
#define GYRO_LSB_PER_DPS 65.5f
#define ACCEL_LSB_PER_G 8192.0f

#define I2C_TIMEOUT_MS 2u

static bool write_register(I2C_HandleTypeDef *i2c, uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(i2c, MPU_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS) == HAL_OK;
}

bool mpu6050_configure(I2C_HandleTypeDef *i2c)
{
    return write_register(i2c, REG_PWR_MGMT_1, PWR_CLOCK_PLL_GYRO_X) &&
           write_register(i2c, REG_SMPLRT_DIV, 0u) && /* DLPF açıkken 1 kHz */
           write_register(i2c, REG_CONFIG, DLPF_98HZ) &&
           write_register(i2c, REG_GYRO_CONFIG, GYRO_500DPS) &&
           write_register(i2c, REG_ACCEL_CONFIG, ACCEL_4G);
}

bool mpu6050_init(I2C_HandleTypeDef *i2c)
{
    if (!write_register(i2c, REG_PWR_MGMT_1, PWR_RESET)) {
        return false;
    }
    HAL_Delay(100);
    return mpu6050_configure(i2c);
}

static int16_t be16(const uint8_t *in)
{
    return (int16_t)(((uint16_t)in[0] << 8) | in[1]);
}

bool mpu6050_read(I2C_HandleTypeDef *i2c, mpu6050_sample_t *out)
{
    uint8_t raw[14]; /* ivme (6) + sıcaklık (2) + jiroskop (6) */

    if (HAL_I2C_Mem_Read(i2c, MPU_ADDRESS, REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT, raw, sizeof(raw),
                         I2C_TIMEOUT_MS) != HAL_OK) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        out->accel_g[i] = (float)be16(&raw[i * 2]) / ACCEL_LSB_PER_G;
        out->gyro_dps[i] = (float)be16(&raw[8 + i * 2]) / GYRO_LSB_PER_DPS;
    }
    return true;
}
