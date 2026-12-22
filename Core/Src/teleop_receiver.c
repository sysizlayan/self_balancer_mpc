#include "teleop_receiver.h"

/* Teleop receiver ---------------------------------------------------------- */

typedef enum
{
  TELEOP_DISCONNECTED,
  TELEOP_CONNECTED,
  TELEOP_FAULT
} teleop_state_t;

typedef struct
{
  active_object_t active_object;
  const active_object_t *balance_controller;
  teleop_state_t state;
} teleop_receiver_t;

static teleop_receiver_t receiver;

BaseType_t teleop_receiver_init(const active_object_t *balance_controller)
{
  if (balance_controller == NULL || balance_controller->queue == NULL ||
      active_object_init(&receiver.active_object, "TeleopQueue") != pdPASS)
  {
    return pdFAIL;
  }

  receiver.balance_controller = balance_controller;
  receiver.state = TELEOP_DISCONNECTED;
  return pdPASS;
}

const active_object_t *teleop_receiver_active_object(void)
{
  return &receiver.active_object;
}

static void publish_teleop_command(teleop_command_t command)
{
  const app_event_t event = {
    .signal = APP_EVENT_TELEOP_COMMAND,
    .payload.teleop_command = command,
  };
  /* Dummy teleop updates use non-blocking, best-effort delivery. */
  (void)active_object_post(receiver.balance_controller, &event);
}

void teleop_receiver_run(void)
{
  for (;;)
  {
    app_event_t event;
    active_object_receive(&receiver.active_object, &event);

    switch (receiver.state)
    {
      case TELEOP_DISCONNECTED:
        switch (event.signal)
        {
          case APP_EVENT_START: receiver.state = TELEOP_CONNECTED; break;
          case APP_EVENT_FAULT: receiver.state = TELEOP_FAULT; break;
          default: break;
        }
        break;

      case TELEOP_CONNECTED:
        switch (event.signal)
        {
          case APP_EVENT_TELEOP_INPUT:
            /* A future UART decoder can post this event with a decoded command. */
            publish_teleop_command(event.payload.teleop_command);
            break;
          case APP_EVENT_STOP:
            publish_teleop_command((teleop_command_t){0});
            receiver.state = TELEOP_DISCONNECTED;
            break;
          case APP_EVENT_FAULT:
            publish_teleop_command((teleop_command_t){0});
            receiver.state = TELEOP_FAULT;
            break;
          default: break;
        }
        break;

      case TELEOP_FAULT:
        switch (event.signal)
        {
          case APP_EVENT_RESET:
            receiver.state = TELEOP_DISCONNECTED;
            break;

          default:
            break;
        }
        break;
    }
  }
}
