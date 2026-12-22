#include "state_estimator.h"

/* State estimator ---------------------------------------------------------- */

typedef enum
{
  ESTIMATOR_IDLE,
  ESTIMATOR_ESTIMATING,
  ESTIMATOR_FAULT
} estimator_state_t;

typedef struct
{
  active_object_t active_object;
  const active_object_t *balance_controller;
  estimator_state_t state;
  motor_position_encoder_t encoder;
  motor_position_sample_t motor_position;
} state_estimator_t;

static state_estimator_t estimator;

BaseType_t state_estimator_init(const active_object_t *balance_controller)
{
  if (balance_controller == NULL || balance_controller->queue == NULL ||
      active_object_init(&estimator.active_object, "EstimatorQueue") != pdPASS)
  {
    return pdFAIL;
  }

  estimator.balance_controller = balance_controller;
  estimator.state = ESTIMATOR_IDLE;
  return pdPASS;
}

const active_object_t *state_estimator_active_object(void)
{
  return &estimator.active_object;
}

static void publish_estimate(const imu_sample_t *sample, const motor_position_sample_t *position)
{
  app_event_t event = {
    .signal = APP_EVENT_STATE_ESTIMATE,
    .payload.state_estimate = {
      .raw_imu = *sample,
      .motor_position = *position,
      .valid = false, /* State estimation algorithm is a placeholder. */
    },
  };

  /* Drop this update if the destination is full. The next sample follows. */
  (void)active_object_post(estimator.balance_controller, &event);
}

static void update_motor_position(void)
{
  estimator.motor_position = motor_position_encoder_read(&estimator.encoder);
}

static void state_estimator_handle_event(const app_event_t *event)
{
  switch (estimator.state)
  {
    case ESTIMATOR_IDLE:
      switch (event->signal)
      {
        case APP_EVENT_START: estimator.state = ESTIMATOR_ESTIMATING; break;
        case APP_EVENT_FAULT: estimator.state = ESTIMATOR_FAULT; break;
        case APP_EVENT_IMU_IS_READ: update_motor_position(); break;
        default: break;
      }
      break;

    case ESTIMATOR_ESTIMATING:
      switch (event->signal)
      {
        case APP_EVENT_IMU_IS_READ:
          update_motor_position();
          publish_estimate(&event->payload.imu_sample, &estimator.motor_position);
          break;
        case APP_EVENT_STOP: estimator.state = ESTIMATOR_IDLE; break;
        case APP_EVENT_FAULT: estimator.state = ESTIMATOR_FAULT; break;
        default: break;
      }
      break;

    case ESTIMATOR_FAULT:
      switch (event->signal)
      {
        case APP_EVENT_IMU_IS_READ:
          update_motor_position();
          break;

        case APP_EVENT_RESET:
          estimator.state = ESTIMATOR_IDLE;
          break;

        default:
          break;
      }
      break;
  }
}

void state_estimator_run(void)
{
  if (motor_position_encoder_init(&estimator.encoder) != HAL_OK)
  {
    Error_Handler();
  }

  for (;;)
  {
    app_event_t event;
    active_object_receive(&estimator.active_object, &event);
    state_estimator_handle_event(&event);
  }
}
