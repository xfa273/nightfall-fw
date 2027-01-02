#include "f413_strobe.h"
#include "f413_control.h"
#include "f413_hw.h"
#include "params.h"
#include "trace.h"

void f413_video_begin(void)
{
  if (ENABLE_AUTO_VIDEO_CAPTURE == 0U) return;

  /* Preserve driver standby through preparation, including the legacy token. */
  f413_ctrl_stop();
  if (f413_strobe_selected())
  {
    f413_strobe_start();
    return;
  }
  trace_printf("[RUN-START] control stopped, motor standby during optical START\r\n");
  trace_printf("[VIDEO-SYNC] optical START fixed-slot SHORT token\r\n");
  f413_hw_emit_video_sync_start_pattern();
  HAL_Delay(F413_HW_VIDEO_SYNC_START_GUARD_MS);
}

void f413_video_end(void)
{
  if (ENABLE_AUTO_VIDEO_CAPTURE == 0U) return;
  if (f413_strobe_selected())
  {
    f413_strobe_stop();
    return;
  }
  trace_printf("[VIDEO-SYNC] optical STOP fixed-slot LONG token\r\n");
  f413_hw_emit_video_sync_stop_pattern();
}
