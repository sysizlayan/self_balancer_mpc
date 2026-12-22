#include "balance_controller.h"

/* Balance controller ------------------------------------------------------- */

typedef enum
{
  BALANCE_IDLE,
  BALANCE_BALANCING,
  BALANCE_FAULT
} balance_state_t;

typedef struct
{
  active_object_t active_object;
  const active_object_t *motor_controller;
  balance_state_t state;
  teleop_command_t setpoint;
} balance_controller_t;

static balance_controller_t controller;

BaseType_t balance_controller_init(const active_object_t *motor_controller)
{
  if (motor_controller == NULL || motor_controller->queue == NULL ||
      active_object_init(&controller.active_object, "BalanceQueue") != pdPASS)
  {
    return pdFAIL;
  }

  controller.motor_controller = motor_controller;
  controller.state = BALANCE_IDLE;
  return pdPASS;
}

const active_object_t *balance_controller_active_object(void)
{
  return &controller.active_object;
}

static motor_command_t compute_motor_command(const state_estimate_t *estimate,
                                             const teleop_command_t *setpoint)
{
  /* Replace with the balance control algorithm. */
  (void)estimate;
  (void)setpoint;
  return (motor_command_t){0};
}

static void publish_motor_command(motor_command_t command)
{
  const app_event_t event = {
    .signal = APP_EVENT_MOTOR_COMMAND,
    .payload.motor_command = command,
  };
  /* Dummy control updates use non-blocking, best-effort delivery. */
  (void)active_object_post(controller.motor_controller, &event);
}

void balance_controller_run(void)
{
  for (;;)
  {
    app_event_t event;
    active_object_receive(&controller.active_object, &event);

    switch (controller.state)
    {
      case BALANCE_IDLE:
        switch (event.signal)
        {
          case APP_EVENT_START: controller.state = BALANCE_BALANCING; break;
          case APP_EVENT_FAULT: controller.state = BALANCE_FAULT; break;
          default: break;
        }
        break;

      case BALANCE_BALANCING:
        switch (event.signal)
        {
          case APP_EVENT_TELEOP_COMMAND:
            controller.setpoint = event.payload.teleop_command;
            break;
          case APP_EVENT_STATE_ESTIMATE:
            publish_motor_command(compute_motor_command(&event.payload.state_estimate,
                                                        &controller.setpoint));
            break;
          case APP_EVENT_STOP:
            controller.setpoint = (teleop_command_t){0};
            publish_motor_command((motor_command_t){0});
            controller.state = BALANCE_IDLE;
            break;
          case APP_EVENT_FAULT:
            controller.setpoint = (teleop_command_t){0};
            publish_motor_command((motor_command_t){0});
            controller.state = BALANCE_FAULT;
            break;
          default: break;
        }
        break;

      case BALANCE_FAULT:
        switch (event.signal)
        {
          case APP_EVENT_RESET:
            controller.state = BALANCE_IDLE;
            break;

          default:
            break;
        }
        break;
    }
  }
}
