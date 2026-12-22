#ifndef IMU_H
#define IMU_H

#include "main.h"
#include "FreeRTOS.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  int16_t gx_raw;
  int16_t gy_raw;
  int16_t gz_raw;
  int16_t ax_raw;
  int16_t ay_raw;
  int16_t az_raw;

  float gx_rad_s;
  float gy_rad_s;
  float gz_rad_s;
  float ax_m_s2;
  float ay_m_s2;
  float az_m_s2;
} imu_sample_t;

/* Raw data sensitivity at the configured full scales. */
#define IMU_GYRO_DPS_PER_LSB  0.070f
#define IMU_ACCEL_G_PER_LSB   0.000122f
#define IMU_GYRO_RAD_S_PER_LSB  0.0012217305f
#define IMU_ACCEL_M_S2_PER_LSB  0.0011964113f

/* Call once after GPIO, DMA and SPI2 initialization, before starting the RTOS. */
HAL_StatusTypeDef imu_init(void);

struct active_object;

/* Initialize and run the IMU active object. The object owns its queue, state
   machine and 1 kHz schedule. */
BaseType_t imu_active_object_init(const struct active_object *state_estimator);
const struct active_object *imu_active_object(void);
void imu_active_object_run(void);
void imu_active_object_timer_tick_from_isr(void);

/* Number of polling transfer errors. */
extern volatile uint32_t imu_drop_count;
extern volatile uint32_t imu_error_count;

#ifdef __cplusplus
}
#endif

#endif /* IMU_H */
