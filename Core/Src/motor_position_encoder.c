#include "motor_position_encoder.h"
#include "tim.h"

HAL_StatusTypeDef motor_position_encoder_init(motor_position_encoder_t *encoder)
{
  *encoder = (motor_position_encoder_t){0};

  __HAL_TIM_SET_COUNTER(&htim3, 0U);
  __HAL_TIM_SET_COUNTER(&htim4, 0U);

  HAL_StatusTypeDef status = HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  if (status != HAL_OK)
  {
    return status;
  }

  status = HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
  if (status != HAL_OK)
  {
    (void)HAL_TIM_Encoder_Stop(&htim3, TIM_CHANNEL_ALL);
  }

  return status;
}

/* Counter differences are unambiguous when movement between reads is less
   than half the 16-bit counter range in either direction. */
static int32_t encoder_delta(uint16_t current, uint16_t previous)
{
  uint16_t difference = (uint16_t)(current - previous);
  return difference <= INT16_MAX ? (int32_t)difference : (int32_t)difference - 65536;
}

motor_position_sample_t motor_position_encoder_read(motor_position_encoder_t *encoder)
{
  uint16_t left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  uint16_t right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);

  int32_t left_delta = encoder_delta(left, encoder->previous_left);
  int32_t right_delta = encoder_delta(right, encoder->previous_right);

  encoder->previous_left = left;
  encoder->previous_right = right;
  encoder->left_position_counts += left_delta;
  encoder->right_position_counts += right_delta;

  return (motor_position_sample_t){
    .left_position_counts = encoder->left_position_counts,
    .right_position_counts = encoder->right_position_counts,
    .left_delta_counts = left_delta,
    .right_delta_counts = right_delta,
  };
}
