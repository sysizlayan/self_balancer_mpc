#include "motor_controller.h"

/* Motor controller --------------------------------------------------------- */

typedef enum
{
  MOTOR_DISABLED,
  MOTOR_ENABLED,
  MOTOR_FAULT
} motor_state_t;

typedef struct
{
  active_object_t active_object;
  motor_state_t state;
} motor_controller_t;

static motor_controller_t controller = {.state = MOTOR_DISABLED};

BaseType_t motor_controller_init(void)
{
  return active_object_init(&controller.active_object, "MotorQueue");
}

const active_object_t *motor_controller_active_object(void)
{
  return &controller.active_object;
}

static void apply_motor_command(const motor_command_t *command)
{
  /* Placeholder for the motor driver and PWM output. */
  (void)command;
}

void motor_controller_run(void)
{
  for (;;)
  {
    app_event_t event;
    active_object_receive(&controller.active_object, &event);

    switch (controller.state)
    {
      case MOTOR_DISABLED:
        switch (event.signal)
        {
          case APP_EVENT_START: controller.state = MOTOR_ENABLED; break;
          case APP_EVENT_FAULT: controller.state = MOTOR_FAULT; break;
          default: break;
        }
        break;

      case MOTOR_ENABLED:
        switch (event.signal)
        {
          case APP_EVENT_MOTOR_COMMAND:
            apply_motor_command(&event.payload.motor_command);
            break;
          case APP_EVENT_STOP:
            apply_motor_command(&(motor_command_t){0});
            controller.state = MOTOR_DISABLED;
            break;
          case APP_EVENT_FAULT:
            apply_motor_command(&(motor_command_t){0});
            controller.state = MOTOR_FAULT;
            break;
          default: break;
        }
        break;

      case MOTOR_FAULT:
        switch (event.signal)
        {
          case APP_EVENT_RESET:
            controller.state = MOTOR_DISABLED;
            break;

          default:
            break;
        }
        break;
    }
  }
}
