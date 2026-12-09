/* İki MPU6050: platform IMU'su I2C1'de (PB6 SCL, PB9 SDA), taban IMU'su I2C3'te (PA8 SCL, PC9 SDA).
 * Ana yazılım ve IMU test yazılımı ortak kullanır. */
#ifndef BOARD_IMU_H
#define BOARD_IMU_H

#include <stdbool.h>
#include <stdint.h>

#include "../app/app.h"

/* İki hattı ve sensörleri başlatır; açılışta bir kez çağrılır (yaklaşık 300 ms sürer). */
void board_imu_init(void);

bool board_imu_healthy(int index);

/* Bir örnek okur; okunamazsa out->valid false olur. Arızalı hat her retry_every
 * çağrıda bir yeniden denenir, böylece arıza döngüyü yavaşlatmaz. */
void board_imu_read(int index, uint32_t step, uint32_t retry_every, app_imu_t *out);

#endif
