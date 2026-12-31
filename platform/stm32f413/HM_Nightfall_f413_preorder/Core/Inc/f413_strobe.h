#ifndef F413_STROBE_H_
#define F413_STROBE_H_

#include <stdbool.h>

/* Common run hooks. Keep legacy optical tokens on other enabled profiles. */
void f413_video_begin(void);
void f413_video_end(void);

bool f413_strobe_selected(void);
bool f413_strobe_active(void);
void f413_strobe_start(void);
void f413_strobe_sync(void);
void f413_strobe_stop(void);
void f413_strobe_tick_1ms(void);
void f413_strobe_test(void);
void f413_strobe_dump(void);

#endif
