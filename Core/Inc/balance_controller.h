#ifndef BALANCE_CONTROLLER_H
#define BALANCE_CONTROLLER_H

#include "active_objects.h"

BaseType_t balance_controller_init(const active_object_t *motor_controller);
const active_object_t *balance_controller_active_object(void);
void balance_controller_run(void);

#endif /* BALANCE_CONTROLLER_H */
