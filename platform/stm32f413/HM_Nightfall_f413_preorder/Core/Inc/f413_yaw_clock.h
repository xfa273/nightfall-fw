#ifndef F413_YAW_CLOCK_H_
#define F413_YAW_CLOCK_H_

#include <stdbool.h>
#include "nvm_trace_log.h"

/* Install before ctrl_init. Zero scale leaves fixed integration untouched. */
void f413_yaw_clock_install(float scale);
void f413_yaw_clock_fill(nvm_trace_log_record_t *out);

#endif
