#ifndef TELEOP_RECEIVER_H
#define TELEOP_RECEIVER_H

#include "active_objects.h"

BaseType_t teleop_receiver_init(const active_object_t *balance_controller);
const active_object_t *teleop_receiver_active_object(void);
void teleop_receiver_run(void);

#endif /* TELEOP_RECEIVER_H */
