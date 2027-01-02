#include "f413_yaw_test.h"
#include "f413_yaw_clock.h"

#include <math.h>
#include "f413_control.h"
#include "f413_hw.h"
#include "f413_run_session.h"
#include "f413_strobe.h"
#include "f413_trace_flags.h"
#include "f413_trace_log.h"
#include "f413_trace_sample.h"
#include "trace.h"

/* Each raised-cosine ramp contributes half its duration at peak rate.
 * 450 deg/s * (3.7 + 0.3) s = 1800 deg. Keep the integrator continuous. */
#define YAW_PEAK_DPS 450.0f
#define YAW_RAMP_MS 300U
#define YAW_CRUISE_MS 3700U
#define YAW_SPIN_MS (2U * YAW_RAMP_MS + YAW_CRUISE_MS)
#define YAW_HOLD_MS 1000U

static f413_run_session_abort_reason_t monitor(f413_run_session_guard_t *guard,
                                               uint32_t duration_ms, bool powered)
{
  uint32_t start = HAL_GetTick();
  do
  {
    f413_run_session_abort_reason_t reason =
        f413_run_session_wait_with_auto_step_guarded(1U, guard);
    if (reason != F413_RUN_SESSION_ABORT_NONE) return reason;
    if (!f413_ctrl_is_running() || !f413_trace_log_auto_is_enabled() ||
        !isfinite(f413_ctrl_get_angle()) || !isfinite(f413_ctrl_get_real_omega()) ||
        fabsf(f413_ctrl_get_real_omega()) > 750.0f)
      return F413_RUN_SESSION_ABORT_IMU_FAULT;
    if (powered)
    {
      float error = f413_ctrl_get_target_angle() - f413_ctrl_get_angle();
      if (!isfinite(error) || fabsf(error) > 30.0f)
        return F413_RUN_SESSION_ABORT_IMU_FAULT;
      if (!(fabsf(f413_ctrl_get_distance()) < 12.0f))
        return F413_RUN_SESSION_ABORT_ENCODER_FAULT;
    }
  } while (HAL_GetTick() - start < duration_ms);
  return F413_RUN_SESSION_ABORT_NONE;
}

static f413_run_session_abort_reason_t hold(f413_run_session_guard_t *guard, float target)
{
  f413_trace_log_set_mode_flags(NIGHTFALL_F413_TRACE_MODE_MOTOR_COAST_FLAG);
  f413_ctrl_set_angle_target(target);
  f413_run_session_abort_reason_t reason = monitor(guard, YAW_HOLD_MS, true);
  if (reason != F413_RUN_SESSION_ABORT_NONE) return reason;
  if (fabsf(f413_ctrl_get_angle() - target) > 3.0f ||
      fabsf(f413_ctrl_get_real_omega()) > 15.0f)
    return F413_RUN_SESSION_ABORT_TIMEOUT;
  return F413_RUN_SESSION_ABORT_NONE;
}

static f413_run_session_abort_reason_t spin(f413_run_session_guard_t *guard, bool right)
{
  f413_ctrl_set_velocity_and_reset_integral(0.0f);
  f413_ctrl_clear_angle_target();
  f413_trace_log_set_mode_flags(right ? NIGHTFALL_F413_TRACE_MODE_MOTOR_REV_FLAG :
                                        NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG);
  f413_ctrl_start_omega_profile(right ? -YAW_PEAK_DPS : YAW_PEAK_DPS,
                               YAW_RAMP_MS * 0.001f, YAW_CRUISE_MS * 0.001f);
  /* Allow the TIM5 profile to finish even with SysTick quantisation. */
  f413_run_session_abort_reason_t reason = monitor(guard, YAW_SPIN_MS + 20U, true);
  f413_ctrl_stop_omega_profile();
  if (reason != F413_RUN_SESSION_ABORT_NONE) return reason;
  const float target = right ? -1800.0f : 0.0f;
  if (fabsf(f413_ctrl_get_angle() - target) > 15.0f)
    return F413_RUN_SESSION_ABORT_TIMEOUT;
  return hold(guard, target);
}

void f413_yaw_test_run(uint8_t op_case)
{
  const bool powered = op_case == 6U;
  const uint8_t id = powered ? F413_YAW_SPIN_ID : F413_YAW_DRIFT_ID;
  f413_run_session_guard_t guard;
  if ((!powered && op_case != 5U) || !f413_strobe_selected() || f413_strobe_active() ||
      f413_hw_fan_is_running() || f413_ctrl_is_running() || !f413_ctrl_imu_ready() ||
      f413_trace_log_auto_is_enabled() || !f413_run_session_guard_prepare(&guard))
    return;

  f413_run_session_abort_reason_t reason = f413_run_session_guard_check(&guard);
  if (reason != F413_RUN_SESSION_ABORT_NONE) goto done;
  f413_trace_sample_set_context(8U, op_case, 0xFFU, id);
  f413_yaw_clock_begin();
  f413_strobe_start();
  f413_trace_log_sampled_start(powered ? F413_YAW_SPIN_STRIDE : F413_YAW_DRIFT_STRIDE);
  if (!f413_trace_log_auto_is_enabled() || !f413_strobe_active())
  {
    f413_yaw_clock_end(false);
    f413_strobe_stop();
    if (f413_trace_log_auto_is_enabled()) f413_trace_log_auto_abort();
    f413_run_session_guard_cleanup(&guard);
    trace_printf("[YAW] capture unavailable\r\n");
    return;
  }

  if (powered)
  {
    f413_ctrl_start();
    if (!f413_ctrl_is_running()) reason = F413_RUN_SESSION_ABORT_IMU_FAULT;
    else
    {
      f413_ctrl_set_velocity(0.0f);
      reason = hold(&guard, 0.0f);
      if (reason == F413_RUN_SESSION_ABORT_NONE) reason = spin(&guard, true);
      if (reason == F413_RUN_SESSION_ABORT_NONE) reason = spin(&guard, false);
    }
  }
  else if (f413_ctrl_observe_yaw())
  {
    f413_trace_log_set_mode_flags(NIGHTFALL_F413_TRACE_MODE_IDLE_FLAG);
    reason = monitor(&guard, 30000U, false);
  }
  else reason = F413_RUN_SESSION_ABORT_IMU_FAULT;

  f413_ctrl_stop();
  f413_yaw_clock_end(false);
  f413_trace_log_set_mode_flags(f413_run_session_abort_reason_to_trace_flag(reason));
  f413_trace_sample_record_result(id, reason, f413_ctrl_get_distance(), f413_ctrl_get_angle());
  HAL_Delay(30U); /* Include stop/abort in persistent rows before power-off. */
  f413_strobe_stop();
  f413_trace_log_auto_stop();
done:
  f413_run_session_guard_cleanup(&guard);
  trace_printf("[YAW] case=%u result=%s\r\n", (unsigned)op_case,
               f413_run_session_abort_reason_to_text(reason));
}
