#ifndef F413_YAW_TEST_H_
#define F413_YAW_TEST_H_

#include <stdint.h>

#define F413_YAW_DRIFT_STRIDE 10U
#define F413_YAW_SPIN_STRIDE 5U
#define F413_YAW_DRIFT_ID ((uint8_t)'D')
#define F413_YAW_SPIN_ID ((uint8_t)'Y')

/* OP mode 8 only. Case 5 never enables PWM. Case 6 drives both wheels. */
void f413_yaw_test_run(uint8_t op_case);

#endif
