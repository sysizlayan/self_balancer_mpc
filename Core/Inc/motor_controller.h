#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include "active_objects.h"

BaseType_t motor_controller_init(void);
const active_object_t *motor_controller_active_object(void);
void motor_controller_run(void);

#endif /* MOTOR_CONTROLLER_H */
