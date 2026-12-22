#ifndef STATE_ESTIMATOR_H
#define STATE_ESTIMATOR_H

#include "active_objects.h"

BaseType_t state_estimator_init(const active_object_t *balance_controller);
const active_object_t *state_estimator_active_object(void);
void state_estimator_run(void);

#endif /* STATE_ESTIMATOR_H */
