#ifndef F413_YAW_CLOCK_H_
#define F413_YAW_CLOCK_H_

#include <stdbool.h>
#include "nvm_trace_log.h"

/* Observe only. Never feed the measured period into motion control. */
void f413_yaw_clock_begin(void);
void f413_yaw_clock_end(bool report_boot);
void f413_yaw_clock_fill(nvm_trace_log_record_t *out);

#endif
