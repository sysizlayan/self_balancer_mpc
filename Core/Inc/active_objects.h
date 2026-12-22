#ifndef ACTIVE_OBJECTS_H
#define ACTIVE_OBJECTS_H

#include "app_events.h"
#include "FreeRTOS.h"
#include "queue.h"

/* Embed one of these in each application object. */
typedef struct active_object
{
  QueueHandle_t queue;
} active_object_t;

/* Initialize a zero-initialized object before starting its task. */
BaseType_t active_object_init(active_object_t *object, const char *queue_name);

/* Non-blocking FIFO post from task context. The event is copied by value.
   Returns pdPASS on delivery or pdFAIL if the post fails. */
BaseType_t active_object_post(const active_object_t *destination, const app_event_t *event);

/* Post from an RTOS-capable ISR after the scheduler has started. The caller
   initializes higher_priority_task_woken to pdFALSE and yields at ISR exit. */
BaseType_t active_object_post_from_isr(const active_object_t *destination, const app_event_t *event,
                                       BaseType_t *higher_priority_task_woken);

/* Block until an event arrives in the calling active object's queue. */
void active_object_receive(active_object_t *object, app_event_t *event);

#endif /* ACTIVE_OBJECTS_H */
