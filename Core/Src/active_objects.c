#include "active_objects.h"

#define EVENT_QUEUE_DEPTH 8U

BaseType_t active_object_init(active_object_t *object, const char *queue_name)
{
  if (object == NULL || object->queue != NULL)
  {
    return pdFAIL;
  }

  object->queue = xQueueCreate(EVENT_QUEUE_DEPTH, sizeof(app_event_t));
  if (object->queue == NULL)
  {
    return pdFAIL;
  }
  vQueueAddToRegistry(object->queue, queue_name);

  /* Each state machine begins in its idle state and starts via an event. */
  const app_event_t start = {.signal = APP_EVENT_START};
  if (active_object_post(object, &start) != pdPASS)
  {
    vQueueDelete(object->queue);
    object->queue = NULL;
    return pdFAIL;
  }
  return pdPASS;
}

BaseType_t active_object_post(const active_object_t *destination, const app_event_t *event)
{
  if (destination == NULL || destination->queue == NULL || event == NULL ||
      (unsigned int)event->signal >= APP_EVENT_COUNT)
  {
    return pdFAIL;
  }

  return xQueueSend(destination->queue, event, 0U);
}

BaseType_t active_object_post_from_isr(const active_object_t *destination, const app_event_t *event,
                                       BaseType_t *higher_priority_task_woken)
{
  if (destination == NULL || destination->queue == NULL || event == NULL ||
      (unsigned int)event->signal >= APP_EVENT_COUNT)
  {
    return pdFAIL;
  }

  return xQueueSendFromISR(destination->queue, event, higher_priority_task_woken);
}

void active_object_receive(active_object_t *object, app_event_t *event)
{
  if (xQueueReceive(object->queue, event, portMAX_DELAY) != pdPASS)
  {
    Error_Handler();
  }
}

