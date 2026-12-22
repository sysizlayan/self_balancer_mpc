#ifndef MOTOR_POSITION_ENCODER_H
#define MOTOR_POSITION_ENCODER_H

#include "main.h"
#include <stdint.h>

typedef struct
{
  int64_t left_position_counts;
  int64_t right_position_counts;
  int32_t left_delta_counts;
  int32_t right_delta_counts;
} motor_position_sample_t;

/* Owned by the State Estimator. TIM3 is left and TIM4 is right. */
typedef struct
{
  uint16_t previous_left;
  uint16_t previous_right;
  int64_t left_position_counts;
  int64_t right_position_counts;
} motor_position_encoder_t;

HAL_StatusTypeDef motor_position_encoder_init(motor_position_encoder_t *encoder);

/* Read both hardware counters and extend their 16-bit positions across wraps. */
motor_position_sample_t motor_position_encoder_read(motor_position_encoder_t *encoder);

#endif /* MOTOR_POSITION_ENCODER_H */
