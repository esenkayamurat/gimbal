#include "board_imu.h"

#include "board_config.h"
#include "mpu6050.h"
#include "stm32f4xx_hal.h"

#define I2C_RECOVERY_PULSES 9

typedef struct {
    I2C_HandleTypeDef handle;
    GPIO_TypeDef *scl_port;
    uint16_t scl_pin;
    GPIO_TypeDef *sda_port;
    uint16_t sda_pin;
    bool healthy;
} imu_bus_t;

static imu_bus_t imu_bus[APP_IMU_COUNT] = {
    [APP_IMU_PLATFORM] = {.scl_port = GPIOB, .scl_pin = GPIO_PIN_6, .sda_port = GPIOB, .sda_pin = GPIO_PIN_9},
    [APP_IMU_BASE] = {.scl_port = GPIOA, .scl_pin = GPIO_PIN_8, .sda_port = GPIOC, .sda_pin = GPIO_PIN_9},
};
static const board_imu_mount_t imu_mount[APP_IMU_COUNT] = {
    [APP_IMU_PLATFORM] = BOARD_MOUNT_PLATFORM,
    [APP_IMU_BASE] = BOARD_MOUNT_BASE,
};

static void i2c_pins_as_af(const imu_bus_t *bus)
{
    GPIO_InitTypeDef pins = {0};
    const bool is_i2c1 = bus->handle.Instance == I2C1;

    pins.Mode = GPIO_MODE_AF_OD;
    pins.Pull = GPIO_PULLUP;
    pins.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pins.Alternate = is_i2c1 ? GPIO_AF4_I2C1 : GPIO_AF4_I2C3;
    pins.Pin = bus->scl_pin;
    HAL_GPIO_Init(bus->scl_port, &pins);
    pins.Pin = bus->sda_pin;
    HAL_GPIO_Init(bus->sda_port, &pins);
}

/* Yarıda kesilen aktarımda SDA'yı düşük tutan sensörü saat darbeleriyle serbest bırakır. */
static void i2c_release_bus(const imu_bus_t *bus)
{
    GPIO_InitTypeDef pin = {0};

    pin.Mode = GPIO_MODE_OUTPUT_OD;
    pin.Pull = GPIO_PULLUP;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    pin.Pin = bus->scl_pin;
    HAL_GPIO_WritePin(bus->scl_port, bus->scl_pin, GPIO_PIN_SET);
    HAL_GPIO_Init(bus->scl_port, &pin);
    for (int i = 0; i < I2C_RECOVERY_PULSES; i++) {
        HAL_GPIO_WritePin(bus->scl_port, bus->scl_pin, GPIO_PIN_RESET);
        for (volatile int wait = 0; wait < 200; wait++) {
        }
        HAL_GPIO_WritePin(bus->scl_port, bus->scl_pin, GPIO_PIN_SET);
        for (volatile int wait = 0; wait < 200; wait++) {
        }
    }
}

static bool i2c_start(imu_bus_t *bus)
{
    I2C_HandleTypeDef *i2c = &bus->handle;

    HAL_I2C_DeInit(i2c);
    i2c_release_bus(bus);
    i2c_pins_as_af(bus);
    i2c->Init.ClockSpeed = 400000u;
    i2c->Init.DutyCycle = I2C_DUTYCYCLE_2;
    i2c->Init.OwnAddress1 = 0;
    i2c->Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    i2c->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    i2c->Init.OwnAddress2 = 0;
    i2c->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    i2c->Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    return HAL_I2C_Init(i2c) == HAL_OK;
}

void board_imu_init(void)
{
    HAL_Delay(100); /* sensörler kartla aynı anda beslenir; açılış süresini bekle */
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C3_CLK_ENABLE();
    imu_bus[APP_IMU_PLATFORM].handle.Instance = I2C1;
    imu_bus[APP_IMU_BASE].handle.Instance = I2C3;
    for (int i = 0; i < APP_IMU_COUNT; i++) {
        imu_bus[i].healthy = i2c_start(&imu_bus[i]) && mpu6050_init(&imu_bus[i].handle);
    }
}

bool board_imu_healthy(int index)
{
    return imu_bus[index].healthy;
}

void board_imu_read(int index, uint32_t step, uint32_t retry_every, app_imu_t *out)
{
    imu_bus_t *bus = &imu_bus[index];
    const board_imu_mount_t *mount = &imu_mount[index];
    mpu6050_sample_t sample;

    out->valid = false;
    if (!bus->healthy) {
        /* Arızalı hatta her adımda beklenmez, yoksa döngü süresi aşılır. */
        if (step % retry_every == (uint32_t)index) {
            bus->healthy = i2c_start(bus) && mpu6050_configure(&bus->handle);
        }
        return;
    }
    if (!mpu6050_read(&bus->handle, &sample)) {
        bus->healthy = false;
        return;
    }
    out->ax_g = sample.accel_g[mount->axis[0]] * mount->sign[0];
    out->ay_g = sample.accel_g[mount->axis[1]] * mount->sign[1];
    out->az_g = sample.accel_g[mount->axis[2]] * mount->sign[2];
    out->gx_dps = sample.gyro_dps[mount->axis[0]] * mount->sign[0];
    out->gy_dps = sample.gyro_dps[mount->axis[1]] * mount->sign[1];
    out->gz_dps = sample.gyro_dps[mount->axis[2]] * mount->sign[2];
    out->valid = true;
}
