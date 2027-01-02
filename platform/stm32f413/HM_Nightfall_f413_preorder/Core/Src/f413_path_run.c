#include "f413_path_run.h"

#if (NIGHTFALL_F413_REAL_RUN_PATH_ENABLED != 0U)

#include <math.h>

#include "legacy_path_codec.h"
#include "motion_time.h"
#include "params.h"
#include "shortest_run_params.h"
#include "f413_trace_flags.h"

typedef enum
{
  F413_PATH_RUN_PREFLIGHT_OK = 0,
  F413_PATH_RUN_PREFLIGHT_INVALID_ARGUMENT,
  F413_PATH_RUN_PREFLIGHT_INVALID_LEGACY_PATH,
  F413_PATH_RUN_PREFLIGHT_INFEASIBLE_LINEAR,
  F413_PATH_RUN_PREFLIGHT_SPEED_DISCONTINUITY,
  F413_PATH_RUN_PREFLIGHT_PREPARED_CAPACITY,
} f413_path_run_preflight_status_t;

typedef struct
{
  f413_path_run_preflight_status_t status;
  NfLegacyPathStatus legacy_status;
  size_t index;
  uint16_t code;
} f413_path_run_preflight_result_t;

/*
 * A 16x16 shortest path cannot contain more than 256 distinct linear runs.
 * Keep only the controller inputs needed at execution time instead of the
 * double-precision host plan.  Building nf_motion_linear_plan() while the
 * motors are already running otherwise leaves the preceding velocity command
 * active for several milliseconds on the F413 and changes the physical path.
 */
#define F413_PATH_RUN_MAX_PREPARED_LINEAR_ACTIONS (256U)
#define F413_PATH_180_RESERVE_MM (3.0f)

typedef enum
{
  F413_PATH_WALL_OFF = 0,
  F413_PATH_WALL_LEGACY = 1,
  F413_PATH_WALL_BOUNDED
} f413_path_wall_policy_t;

typedef struct
{
  uint16_t path_index;
  uint8_t phase_count;
  bool execute_plan : 1;
  bool reserve_180 : 1;
  float entry_velocity_mm_s;
  float exit_velocity_mm_s;
  float phase_distance_mm[NF_MOTION_LINEAR_MAX_PHASES];
  float phase_exit_velocity_mm_s[NF_MOTION_LINEAR_MAX_PHASES];
} f413_path_run_prepared_linear_t;

typedef struct
{
  f413_path_run_prepared_linear_t actions[F413_PATH_RUN_MAX_PREPARED_LINEAR_ACTIONS];
  size_t count;
  float stop_distance_mm;
  float slow_approach_mm;
} f413_path_run_prepared_path_t;

#if !defined(NIGHTFALL_F413_PATH_LINEAR_PLAN_HOST_TEST) || \
    defined(NIGHTFALL_F413_PATH_DISTANCE_CURSOR_HOST_TEST)
/*
 * The distance controller keeps the preceding velocity active while the main
 * loop changes from one path action to the next.  Starting every following
 * action from the then-current encoder position makes that transition travel
 * additive: several individually small gaps can move a complete path by more
 * than one centimetre.  Keep an absolute endpoint for consecutive straight
 * portions instead.  Any forward travel between calls therefore consumes the
 * following portion rather than extending the path.
 *
 * A timed turn core is intentionally an empirical primitive.  Its measured
 * end position becomes the next cursor origin; only the straight in/out and
 * path-code transition gaps are compensated here.
 */
typedef struct
{
  float endpoint_mm;
  bool active;
} f413_path_run_distance_cursor_t;

static void f413_path_run_distance_cursor_reset(
    f413_path_run_distance_cursor_t* cursor,
    float position_mm)
{
  if (cursor == NULL)
  {
    return;
  }
  cursor->endpoint_mm = position_mm;
  cursor->active = isfinite(position_mm);
}

static void f413_path_run_distance_cursor_invalidate(
    f413_path_run_distance_cursor_t* cursor)
{
  if (cursor != NULL)
  {
    cursor->endpoint_mm = 0.0f;
    cursor->active = false;
  }
}

static bool f413_path_run_distance_cursor_advance(
    f413_path_run_distance_cursor_t* cursor,
    float current_position_mm,
    float requested_distance_mm,
    float* target_position_mm,
    float* remaining_distance_mm)
{
  float remaining;

  if ((cursor == NULL) || !cursor->active ||
      !isfinite(cursor->endpoint_mm) ||
      !isfinite(current_position_mm) ||
      !isfinite(requested_distance_mm) ||
      (requested_distance_mm < 0.0f) ||
      (target_position_mm == NULL) || (remaining_distance_mm == NULL))
  {
    return false;
  }

  cursor->endpoint_mm += requested_distance_mm;
  remaining = cursor->endpoint_mm - current_position_mm;
  *target_position_mm = cursor->endpoint_mm;
  *remaining_distance_mm = (remaining > 0.0f) ? remaining : 0.0f;
  return isfinite(cursor->endpoint_mm) && isfinite(*remaining_distance_mm);
}
#endif

static bool f413_path_run_store_prepared_linear(
    f413_path_run_prepared_path_t* prepared,
    size_t path_index,
    float entry_velocity_mm_s,
    float exit_velocity_mm_s,
    const NfLinearPlan* plan,
    bool execute_plan,
    bool reserve_180)
{
  f413_path_run_prepared_linear_t* action;
  size_t phase_index;

  if (prepared == NULL)
  {
    return true;
  }
  if ((prepared->count >= F413_PATH_RUN_MAX_PREPARED_LINEAR_ACTIONS) ||
      (path_index > UINT16_MAX) || !isfinite(entry_velocity_mm_s) ||
      !isfinite(exit_velocity_mm_s) ||
      (execute_plan && ((plan == NULL) ||
                        (plan->phase_count > NF_MOTION_LINEAR_MAX_PHASES))))
  {
    return false;
  }

  action = &prepared->actions[prepared->count];
  action->path_index = (uint16_t)path_index;
  action->phase_count = execute_plan ? (uint8_t)plan->phase_count : 0U;
  action->execute_plan = execute_plan;
  action->reserve_180 = reserve_180;
  action->entry_velocity_mm_s = entry_velocity_mm_s;
  action->exit_velocity_mm_s = exit_velocity_mm_s;
  for (phase_index = 0U; phase_index < NF_MOTION_LINEAR_MAX_PHASES; phase_index++)
  {
    action->phase_distance_mm[phase_index] = 0.0f;
    action->phase_exit_velocity_mm_s[phase_index] = 0.0f;
  }
  for (phase_index = 0U; phase_index < action->phase_count; phase_index++)
  {
    const double distance_mm = plan->phases[phase_index].distance_mm;
    const double phase_exit_velocity_mm_s =
        plan->phases[phase_index].exit_velocity_mm_s;
    if (!isfinite(distance_mm) || (distance_mm < 0.0) ||
        !isfinite(phase_exit_velocity_mm_s) ||
        (phase_exit_velocity_mm_s < 0.0))
    {
      return false;
    }
    action->phase_distance_mm[phase_index] = (float)distance_mm;
    action->phase_exit_velocity_mm_s[phase_index] =
        (float)phase_exit_velocity_mm_s;
  }
  prepared->count++;
  return true;
}

static bool f413_path_run_make_linear_plan(float distance_mm,
                                            float entry_velocity_mm_s,
                                            float exit_velocity_mm_s,
                                            const NfLinearLimits* limits,
                                            NfLinearPlan* out)
{
  if ((limits == NULL) || (out == NULL) ||
      !isfinite(distance_mm) || (distance_mm <= 0.0f) ||
      !isfinite(entry_velocity_mm_s) || (entry_velocity_mm_s < 0.0f) ||
      !isfinite(exit_velocity_mm_s) || (exit_velocity_mm_s < 0.0f))
  {
    return false;
  }

  return nf_motion_linear_plan(limits,
                               (double)distance_mm,
                               (double)entry_velocity_mm_s,
                               (double)exit_velocity_mm_s,
                               out) == NF_MOTION_OK;
}

/* August r2 limits are part of the motion baseline, not r3 experiments. */
static float f413_path_run_profile_limit(float value, float august_cap)
{
  if (F413_MOTION_ENABLED(F413_MOTION_PARAMETER_LIMITS)) return value;
  if (value < 0.0f) value = -value;
  return value > august_cap ? august_cap : value;
}

static bool f413_path_run_is_straight_code(uint16_t code)
{
  return (code > NF_LEGACY_PATH_STRAIGHT_BASE) &&
         (code <= NF_LEGACY_PATH_STRAIGHT_MAX);
}

static bool f413_path_run_is_diagonal_code(uint16_t code)
{
  return (code > NF_LEGACY_PATH_DIAGONAL_STRAIGHT_BASE) &&
         (code <= NF_LEGACY_PATH_DIAGONAL_STRAIGHT_MAX);
}

static bool f413_path_run_is_small_turn_code(uint16_t code)
{
  return (code == NF_LEGACY_PATH_SMALL_RIGHT_90) ||
         (code == NF_LEGACY_PATH_SMALL_LEFT_90);
}

static bool f413_path_run_is_half_turn(uint16_t code)
{
  return code == NF_LEGACY_PATH_LARGE_RIGHT_180 ||
         code == NF_LEGACY_PATH_LARGE_LEFT_180;
}

static bool f413_path_run_is_large_turn_code(uint16_t code)
{
  return (code == NF_LEGACY_PATH_LARGE_RIGHT_90) ||
         (code == NF_LEGACY_PATH_LARGE_LEFT_90) ||
         f413_path_run_is_half_turn(code);
}

static bool f413_path_run_turn_velocity_from_code(
    uint16_t code,
    const ShortestRunModeParams_t* params,
    float* out_velocity_mm_s)
{
  float velocity;

  if ((params == NULL) || (out_velocity_mm_s == NULL))
  {
    return false;
  }
  switch (code)
  {
    case NF_LEGACY_PATH_SMALL_RIGHT_90:
    case NF_LEGACY_PATH_SMALL_LEFT_90:
      velocity = params->velocity_turn90;
      break;
    case NF_LEGACY_PATH_LARGE_RIGHT_90:
    case NF_LEGACY_PATH_LARGE_LEFT_90:
      velocity = params->velocity_l_turn_90;
      break;
    case NF_LEGACY_PATH_LARGE_RIGHT_180:
    case NF_LEGACY_PATH_LARGE_LEFT_180:
      velocity = params->velocity_l_turn_180;
      break;
    case NF_LEGACY_PATH_RIGHT_45_IN:
    case NF_LEGACY_PATH_LEFT_45_IN:
      velocity = params->velocity_turn45in;
      break;
    case NF_LEGACY_PATH_RIGHT_45_OUT:
    case NF_LEGACY_PATH_LEFT_45_OUT:
      velocity = params->velocity_turn45out;
      break;
    case NF_LEGACY_PATH_RIGHT_V90:
    case NF_LEGACY_PATH_LEFT_V90:
      velocity = params->velocity_turnV90;
      break;
    case NF_LEGACY_PATH_RIGHT_135_IN:
    case NF_LEGACY_PATH_LEFT_135_IN:
      velocity = params->velocity_turn135in;
      break;
    case NF_LEGACY_PATH_RIGHT_135_OUT:
    case NF_LEGACY_PATH_LEFT_135_OUT:
      velocity = params->velocity_turn135out;
      break;
    default:
      return false;
  }
  *out_velocity_mm_s = f413_path_run_profile_limit(velocity, 500.0f);
  return isfinite(*out_velocity_mm_s) && (*out_velocity_mm_s > 0.0f);
}

/* Isolated turn tests approach and leave at the configured turn speed. A
 * mixed-turn test needs the fastest turn in its sequence. Ordinary shortest
 * paths and straight-only tests retain the case's full straight speeds.
 * Derive this once, before both preflight and execution; never mutate params.
 */
static inline ShortestRunCaseParams_t f413_path_run_session_case_params(
    const uint16_t* codes,
    size_t capacity,
    const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params,
    bool test_mode_run)
{
  ShortestRunCaseParams_t selected = *case_params;
  float turn_speed = 0.0f;
  if (F413_MOTION_ENABLED(F413_MOTION_CASE0_TURN_SPEED) && test_mode_run && (codes != NULL))
  {
    for (size_t i = 0U; (i < capacity) && (codes[i] != 0U); i++)
    {
      float velocity;
      if (f413_path_run_turn_velocity_from_code(codes[i], mode_params, &velocity) &&
          (velocity > turn_speed))
      {
        turn_speed = velocity;
      }
    }
  }
  if (turn_speed > 0.0f)
  {
    if (selected.velocity_straight > turn_speed)
    {
      selected.velocity_straight = turn_speed;
    }
    if (selected.velocity_d_straight > turn_speed)
    {
      selected.velocity_d_straight = turn_speed;
    }
  }
  return selected;
}

static bool f413_path_run_straight_limits(
    const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params,
    NfLinearLimits* out)
{
  if ((mode_params == NULL) || (case_params == NULL) || (out == NULL))
  {
    return false;
  }

  out->vmax_mm_s = f413_path_run_profile_limit(case_params->velocity_straight, 1500.0f);
  out->switch_velocity_mm_s = shortest_run_accel_switch_mm_s(mode_params, case_params);
  out->accel_low_mm_s2 = case_params->acceleration_straight;
  out->accel_high_mm_s2 = case_params->acceleration_straight_dash;
  return (out->vmax_mm_s > 0.0) && (out->accel_low_mm_s2 > 0.0) &&
         (out->accel_high_mm_s2 > 0.0);
}

static bool f413_path_run_diagonal_limits(
    const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params,
    NfLinearLimits* out)
{
  if ((mode_params == NULL) || (case_params == NULL) || (out == NULL))
  {
    return false;
  }

  out->vmax_mm_s = f413_path_run_profile_limit(case_params->velocity_d_straight, 1000.0f);
  out->switch_velocity_mm_s = case_params->accel_switch_mm_s;
  out->accel_low_mm_s2 = case_params->acceleration_d_straight;
  out->accel_high_mm_s2 = case_params->acceleration_d_straight_dash;
  return (out->vmax_mm_s > 0.0) && (out->accel_high_mm_s2 > 0.0);
}

/* Start and final half-cell use one constant-acceleration controller command.
 * Honour vmax and every acceleration regime that command crosses. */
static float f413_path_run_boundary_speed(
    const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params, float distance_mm)
{
  if (!F413_MOTION_ENABLED(F413_MOTION_PARAMETER_LIMITS))
  {
    if (case_params == NULL) return 0.0f;
    return fminf(sqrtf(fmaxf(0.0f, 2.0f * case_params->acceleration_straight * distance_mm)),
        f413_path_run_profile_limit(case_params->velocity_straight, 1500.0f));
  }
  NfLinearLimits limits;
  if (!f413_path_run_straight_limits(mode_params, case_params, &limits) ||
      !isfinite(limits.vmax_mm_s) || !isfinite(limits.switch_velocity_mm_s) ||
      !isfinite(limits.accel_low_mm_s2) || !isfinite(limits.accel_high_mm_s2) ||
      !isfinite(distance_mm) || distance_mm <= 0.0f)
  {
    return NAN;
  }
  const float switch_speed = (float)limits.switch_velocity_mm_s;
  const float accel = (float)(switch_speed <= 0.0f
      ? limits.accel_high_mm_s2 : limits.accel_low_mm_s2);
  float speed = fminf((float)limits.vmax_mm_s, sqrtf(2.0f * distance_mm * accel));
  if (switch_speed > 0.0f && speed > switch_speed)
  {
    const float shared_accel = fminf(accel, (float)limits.accel_high_mm_s2);
    speed = fminf(speed, fmaxf(switch_speed, sqrtf(2.0f * distance_mm * shared_accel)));
  }
  return speed;
}

/* Reserve the end of the half-cell for a rolling approach. On r2.1 the
 * encoder crossed the goal at ~245 mm/s while the speed ramp was still
 * braking. Keep the geometric endpoint and the normal launch speeds. */
#define F413_PATH_SLOW_APPROACH_MM       (12.0f)
#define F413_PATH_SLOW_APPROACH_MM_S     (80.0f)
#define F413_PATH_BRAKE_ENTRY_MAX_MM_S   (500.0f)

static float f413_path_run_goal_entry_speed(
    const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params)
{
  const float speed = f413_path_run_boundary_speed(mode_params, case_params,
      (float)DIST_HALF_SEC - F413_PATH_SLOW_APPROACH_MM);
  return fminf(F413_PATH_BRAKE_ENTRY_MAX_MM_S, speed);
}

static float f413_path_run_next_straight_exit_velocity(
    uint16_t next_code,
    const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params)
{
  float turn_velocity;

  if (f413_path_run_turn_velocity_from_code(
          next_code, mode_params, &turn_velocity))
  {
    return turn_velocity;
  }
  if (next_code == 0U)
  {
    return f413_path_run_boundary_speed(mode_params, case_params, (float)DIST_HALF_SEC);
  }
  if (f413_path_run_is_straight_code(next_code) && (case_params != NULL))
  {
    return f413_path_run_profile_limit(case_params->velocity_straight, 1500.0f);
  }
  return 0.0f;
}

static float f413_path_run_next_diagonal_exit_velocity(
    uint16_t next_code,
    const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params,
    float test_terminal_velocity_mm_s)
{
  float turn_velocity;

  if (f413_path_run_turn_velocity_from_code(
          next_code, mode_params, &turn_velocity))
  {
    return turn_velocity;
  }
  if (f413_path_run_is_diagonal_code(next_code) && (case_params != NULL))
  {
    return f413_path_run_profile_limit(case_params->velocity_d_straight, 1000.0f);
  }
  if ((next_code == 0U) && isfinite(test_terminal_velocity_mm_s) &&
      (test_terminal_velocity_mm_s > 0.0f))
  {
    /* Keep the primitive's exit speed. Case0 stopping distance is derived
     * from the selected case's acceleration limits during preflight. */
    return test_terminal_velocity_mm_s;
  }
  return 0.0f;
}

static bool f413_path_run_make_test_terminal_profile(
    float entry_velocity_mm_s,
    const NfLinearLimits* limits,
    NfConstantAccelProfile* out)
{
  double acceleration_limit;
  double distance_mm;
  if ((limits == NULL) || (out == NULL) || !isfinite(entry_velocity_mm_s) ||
      (entry_velocity_mm_s < 0.0f))
  {
    return false;
  }
  if (!F413_MOTION_ENABLED(F413_MOTION_PARAMETER_LIMITS))
  {
    NfLinearLimits terminal = *limits;
    const double a = fmax(3000.0, fmax(limits->accel_low_mm_s2, limits->accel_high_mm_s2));
    if (!isfinite(a) || a <= 0.0) return false;
    terminal.switch_velocity_mm_s = 0.0;
    terminal.accel_low_mm_s2 = terminal.accel_high_mm_s2 = a;
    return nf_motion_constant_accel_profile(&terminal, (double)DIST_HALF_SEC,
        entry_velocity_mm_s, 0.0, out) == NF_MOTION_OK;
  }
  /* A single monotonic stop must fit every acceleration regime it crosses.
   * Extend only the explicit case0 test's free-space tail, never raise the
   * configured acceleration to squeeze a stop into 45 mm. */
  acceleration_limit = limits->switch_velocity_mm_s <= 0.0
      ? limits->accel_high_mm_s2 : limits->accel_low_mm_s2;
  if (entry_velocity_mm_s > limits->switch_velocity_mm_s)
  {
    acceleration_limit = fmin(acceleration_limit, limits->accel_high_mm_s2);
  }
  if (!isfinite(acceleration_limit) || acceleration_limit <= 0.0)
  {
    return false;
  }
  distance_mm = fmax((double)DIST_HALF_SEC,
      (double)entry_velocity_mm_s * entry_velocity_mm_s / (2.0 * acceleration_limit));
  /* Round upward so the float sent to the controller cannot shorten braking. */
  distance_mm = ceil(distance_mm * 1000.0) / 1000.0;
  return nf_motion_constant_accel_profile(
      limits, distance_mm, entry_velocity_mm_s, 0.0, out) == NF_MOTION_OK;
}

static bool f413_path_run_make_wall_end_approach_plan(
    uint32_t straight_steps,
    float entry_velocity_mm_s,
    float turn_velocity_mm_s,
    const NfLinearLimits* limits,
    NfLinearPlan* out_plan,
    bool* out_execute_before_buffer)
{
  if ((straight_steps == 0U) || (out_plan == NULL) ||
      (out_execute_before_buffer == NULL))
  {
    return false;
  }

  /*
   * S1 is wholly owned by the wall-end segment, which performs the entry to
   * turn-speed profile.  S2+ reaches turn speed before reserving the final S1
   * for wall-end detection at constant speed.
   */
  *out_execute_before_buffer = straight_steps > 1U;
  if (!*out_execute_before_buffer)
  {
    NfConstantAccelProfile buffer_profile;
    return nf_motion_constant_accel_profile(
               limits,
               (double)DIST_HALF_SEC,
               (double)entry_velocity_mm_s,
               (double)turn_velocity_mm_s,
               &buffer_profile) == NF_MOTION_OK;
  }
  return f413_path_run_make_linear_plan(
      (float)(straight_steps - 1U) * (float)DIST_HALF_SEC,
      entry_velocity_mm_s,
      turn_velocity_mm_s,
      limits,
      out_plan);
}

static bool f413_path_run_turn_enters_diagonal(uint16_t code)
{
  return (code == NF_LEGACY_PATH_RIGHT_45_IN) ||
         (code == NF_LEGACY_PATH_LEFT_45_IN) ||
         (code == NF_LEGACY_PATH_RIGHT_135_IN) ||
         (code == NF_LEGACY_PATH_LEFT_135_IN);
}

static bool f413_path_run_turn_exits_diagonal(uint16_t code)
{
  return (code == NF_LEGACY_PATH_RIGHT_45_OUT) ||
         (code == NF_LEGACY_PATH_LEFT_45_OUT) ||
         (code == NF_LEGACY_PATH_RIGHT_135_OUT) ||
         (code == NF_LEGACY_PATH_LEFT_135_OUT);
}

#if !defined(NIGHTFALL_F413_PATH_LINEAR_PLAN_HOST_TEST) || \
    defined(NIGHTFALL_F413_PATH_DISTANCE_CURSOR_HOST_TEST)
static uint16_t f413_path_run_motor_phase_flags(uint16_t trace_flags,
                                                uint16_t motor_flag)
{
  const uint16_t motor_mask = (uint16_t)(NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG |
                                        NIGHTFALL_F413_TRACE_MODE_MOTOR_REV_FLAG |
                                        NIGHTFALL_F413_TRACE_MODE_MOTOR_COAST_FLAG);
  return (uint16_t)((trace_flags & (uint16_t)~motor_mask) | motor_flag);
}

static uint16_t f413_path_run_turn_offset_trace_flags(uint16_t trace_flags)
{
  /*
   * Every turn entry/exit offset is powered forward motion, including the
   * diagonal primitives that deliberately disable wall control.  Keep the
   * motor flag independent of that wall-control choice: the auto trace logger
   * uses this flag to defer blocking FRAM writes until the motors stop.
   */
  return f413_path_run_motor_phase_flags(
      trace_flags, NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG);
}
#endif

static f413_path_run_preflight_result_t f413_path_run_preflight_prepare(
    const uint16_t* codes,
    size_t capacity,
    const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params,
    float initial_velocity_mm_s,
    f413_path_wall_policy_t wall_policy,
    bool test_mode_run,
    f413_path_run_prepared_path_t* prepared)
{
  f413_path_run_preflight_result_t result = {
      F413_PATH_RUN_PREFLIGHT_OK, NF_LEGACY_PATH_OK, 0U, 0U};
  NfLegacyPathResult legacy;
  NfLinearLimits straight_limits;
  NfLinearLimits diagonal_limits;
  float speed_now = initial_velocity_mm_s;
  bool diagonal = false;
  size_t index = 0U;

  if (prepared != NULL)
  {
    prepared->count = 0U;
    prepared->stop_distance_mm = 0.0f;
    prepared->slow_approach_mm = 0.0f;
  }

  if ((codes == NULL) || (capacity == 0U) || (mode_params == NULL) ||
      (case_params == NULL) || !isfinite(initial_velocity_mm_s) ||
      (initial_velocity_mm_s < 0.0f) ||
      !f413_path_run_straight_limits(
          mode_params, case_params, &straight_limits))
  {
    result.status = F413_PATH_RUN_PREFLIGHT_INVALID_ARGUMENT;
    return result;
  }
  if (codes[0] == 0U)
  {
    result.status = F413_PATH_RUN_PREFLIGHT_INVALID_LEGACY_PATH;
    result.code = 0U;
    return result;
  }

  legacy = nf_legacy_path_validate(codes, capacity);
  if ((legacy.status != NF_LEGACY_PATH_OK) &&
      !(test_mode_run &&
        (legacy.status == NF_LEGACY_PATH_ENDS_DIAGONAL)))
  {
    result.status = F413_PATH_RUN_PREFLIGHT_INVALID_LEGACY_PATH;
    result.legacy_status = legacy.status;
    result.index = legacy.index;
    result.code = legacy.code;
    return result;
  }

  while (codes[index] != 0U)
  {
    const uint16_t code = codes[index];

    if (f413_path_run_is_straight_code(code))
    {
      uint32_t steps = 0U;
      size_t end = index;
      const uint16_t previous_code = (index > 0U) ? codes[index - 1U] : 0U;
      uint16_t next_code;
      float exit_velocity;
      NfLinearPlan plan;
      bool skip_wall_end;
      bool execute_plan = true;
      bool reserve_180 = false;

      while (f413_path_run_is_straight_code(codes[end]))
      {
        steps += (uint32_t)(codes[end] - NF_LEGACY_PATH_STRAIGHT_BASE);
        end++;
      }
      next_code = codes[end];
      exit_velocity = f413_path_run_next_straight_exit_velocity(
          next_code, mode_params, case_params);
      skip_wall_end =
          (steps == 1U) &&
          ((f413_path_run_is_large_turn_code(previous_code) &&
            f413_path_run_is_small_turn_code(next_code)) ||
           (f413_path_run_is_small_turn_code(previous_code) &&
            f413_path_run_is_large_turn_code(next_code)));
      if (wall_policy == F413_PATH_WALL_LEGACY && !skip_wall_end &&
          (f413_path_run_is_small_turn_code(next_code) ||
           f413_path_run_is_large_turn_code(next_code)))
      {
        bool execute_before_buffer;
        if (!f413_path_run_make_wall_end_approach_plan(
                steps, speed_now, exit_velocity, &straight_limits, &plan,
                &execute_before_buffer))
        {
          result.status = F413_PATH_RUN_PREFLIGHT_INFEASIBLE_LINEAR;
        }
        execute_plan = execute_before_buffer;
      }
      else
      {
        const float distance = (float)steps * (float)DIST_HALF_SEC;
        /* A very short straight at low acceleration may only be feasible
         * with its original exit velocity. Check this before starting. */
        if (next_code == 0U && !test_mode_run &&
            F413_MOTION_ENABLED(F413_MOTION_PATH_SLOW_APPROACH) &&
            f413_path_run_make_linear_plan(distance, speed_now,
                f413_path_run_goal_entry_speed(mode_params, case_params), &straight_limits, &plan))
        {
          exit_velocity = (float)plan.exit_velocity_mm_s;
        }
        /* Finish deceleration before the nominal boundary so a short
         * 180 entry can be advanced. Fall back to the full straight when
         * the two-stage speed limits need the entire distance. */
        else if (wall_policy == F413_PATH_WALL_BOUNDED && !test_mode_run &&
                 !skip_wall_end && f413_path_run_is_half_turn(next_code) &&
                 f413_path_run_make_linear_plan(distance - F413_PATH_180_RESERVE_MM,
                     speed_now, exit_velocity, &straight_limits, &plan))
        {
          reserve_180 = true;
        }
        else if (!f413_path_run_make_linear_plan(distance, speed_now, exit_velocity,
                                                  &straight_limits, &plan))
        {
          result.status = F413_PATH_RUN_PREFLIGHT_INFEASIBLE_LINEAR;
        }
      }
      if (result.status != F413_PATH_RUN_PREFLIGHT_OK)
      {
        result.index = index;
        result.code = code;
        return result;
      }
      if (!f413_path_run_store_prepared_linear(
              prepared, index, speed_now, exit_velocity,
              execute_plan ? &plan : NULL, execute_plan, reserve_180))
      {
        result.status = F413_PATH_RUN_PREFLIGHT_PREPARED_CAPACITY;
        result.index = index;
        result.code = code;
        return result;
      }
      speed_now = exit_velocity;
      index = end;
      continue;
    }

    if (f413_path_run_is_diagonal_code(code))
    {
      uint32_t steps = 0U;
      size_t end = index;
      float exit_velocity;
      NfLinearPlan plan;

      if (!f413_path_run_diagonal_limits(mode_params, case_params, &diagonal_limits))
      {
        result.status = F413_PATH_RUN_PREFLIGHT_INVALID_ARGUMENT;
        result.index = index;
        result.code = code;
        return result;
      }
      while (f413_path_run_is_diagonal_code(codes[end]))
      {
        steps +=
            (uint32_t)(codes[end] - NF_LEGACY_PATH_DIAGONAL_STRAIGHT_BASE);
        end++;
      }
      exit_velocity = f413_path_run_next_diagonal_exit_velocity(
          codes[end], mode_params, case_params,
          (test_mode_run && (codes[end] == 0U)) ? speed_now : 0.0f);
      if (!f413_path_run_make_linear_plan(
              (float)steps * (float)DIST_D_HALF_SEC,
              speed_now, exit_velocity, &diagonal_limits, &plan))
      {
        result.status = F413_PATH_RUN_PREFLIGHT_INFEASIBLE_LINEAR;
        result.index = index;
        result.code = code;
        return result;
      }
      if (!f413_path_run_store_prepared_linear(
              prepared, index, speed_now, exit_velocity, &plan, true, false))
      {
        result.status = F413_PATH_RUN_PREFLIGHT_PREPARED_CAPACITY;
        result.index = index;
        result.code = code;
        return result;
      }
      speed_now = exit_velocity;
      index = end;
      continue;
    }

    {
      float turn_velocity;
      if (!f413_path_run_turn_velocity_from_code(
              code, mode_params, &turn_velocity))
      {
        result.status = F413_PATH_RUN_PREFLIGHT_INVALID_LEGACY_PATH;
        result.index = index;
        result.code = code;
        return result;
      }
      if (fabsf(speed_now - turn_velocity) > 0.5f)
      {
        result.status = F413_PATH_RUN_PREFLIGHT_SPEED_DISCONTINUITY;
        result.index = index;
        result.code = code;
        return result;
      }
      speed_now = turn_velocity;
      if (f413_path_run_turn_enters_diagonal(code))
      {
        diagonal = true;
      }
      else if (f413_path_run_turn_exits_diagonal(code))
      {
        diagonal = false;
      }
      index++;
    }
  }

  if (diagonal && !test_mode_run)
  {
    /* Normally caught by the shared grammar; keep the execution invariant. */
    result.status = F413_PATH_RUN_PREFLIGHT_INVALID_LEGACY_PATH;
    result.legacy_status = NF_LEGACY_PATH_ENDS_DIAGONAL;
    result.index = index;
    return result;
  }
  {
    NfConstantAccelProfile stop_profile;
    const bool valid_stop = test_mode_run
        ? f413_path_run_make_test_terminal_profile(
              speed_now, (F413_MOTION_ENABLED(F413_MOTION_PARAMETER_LIMITS) && diagonal)
                  ? &diagonal_limits : &straight_limits, &stop_profile)
        : (nf_motion_constant_accel_profile(
               &straight_limits, (double)DIST_HALF_SEC, (double)speed_now,
               0.0, &stop_profile) == NF_MOTION_OK);
    if (!valid_stop)
    {
      result.status = F413_PATH_RUN_PREFLIGHT_INFEASIBLE_LINEAR;
      result.index = index;
      result.code = 0U;
      return result;
    }
    if (prepared != NULL)
    {
      prepared->stop_distance_mm = (float)stop_profile.distance_mm;
      /* A turn immediately before the stop has a fixed exit speed. Retain
       * the validated full-distance stop if there is no braking margin. */
      if (F413_MOTION_ENABLED(F413_MOTION_PATH_SLOW_APPROACH) && !test_mode_run &&
          speed_now > F413_PATH_SLOW_APPROACH_MM_S &&
          nf_motion_constant_accel_profile(&straight_limits,
              stop_profile.distance_mm - F413_PATH_SLOW_APPROACH_MM,
              speed_now, F413_PATH_SLOW_APPROACH_MM_S, &stop_profile) == NF_MOTION_OK)
      {
        prepared->slow_approach_mm = F413_PATH_SLOW_APPROACH_MM;
      }
    }
  }
  return result;
}

#if defined(NIGHTFALL_F413_PATH_LINEAR_PLAN_HOST_TEST)
static f413_path_run_preflight_result_t f413_path_run_preflight(
    const uint16_t* codes,
    size_t capacity,
    const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params,
    float initial_velocity_mm_s,
    bool wall_end_correction_enabled,
    bool test_mode_run)
{
  return f413_path_run_preflight_prepare(
      codes, capacity, mode_params, case_params, initial_velocity_mm_s,
      wall_end_correction_enabled ? F413_PATH_WALL_LEGACY : F413_PATH_WALL_OFF,
      test_mode_run, NULL);
}
#endif

#if !defined(NIGHTFALL_F413_PATH_LINEAR_PLAN_HOST_TEST)

#include "f413_control.h"
#include "f413_hw.h"
#include "f413_strobe.h"
#include "f413_run_features.h"
#include "f413_path_edge.h"
#include "f413_run_session.h"
#include "f413_trace_flags.h"
#include "f413_trace_log.h"
#include "f413_trace_sample.h"
#include "f413_wall_distance.h"
#include "f413_wall_turn.h"
#include "f413_wall_runtime.h"
#include "main.h"
#include "params.h"
#include "search.h"
#include "shortest_run_params.h"
#include "trace.h"

typedef struct {
  float signed_angle_deg;
  float alpha_deg_s2;
  float omega_max_deg_s;
  float velocity_mm_s;
  float dist_in_mm;
  float dist_out_mm;
  bool front_wall_entry;
  bool wall_control_offsets;
  bool large_turn;
  bool after_straight;
  uint16_t front_wall_target_tenth_mm;
} f413_path_run_turn_t;

static float f413_path_run_front_target_mm(const f413_path_run_turn_t* turn)
{
  return f413_wall_path_turn_target_mm(turn->dist_in_mm, turn->front_wall_target_tenth_mm);
}

typedef struct {
  float omega_peak_deg_s;
  float t_acc_s;
  float t_cruise_s;
  float t_total_s;
} f413_path_run_smooth_turn_t;

extern uint16_t path[];

static f413_path_run_prepared_path_t g_f413_path_run_prepared_path;
static f413_path_run_distance_cursor_t g_f413_path_run_distance_cursor;

#if (NIGHTFALL_F413_PATH_MAX_CODES > ROUTE_MAX_LEN)
#error "F413 path execution limit exceeds path[] capacity"
#endif

static const ShortestRunModeParams_t* f413_path_run_mode_params(uint8_t mode)
{
  switch (mode)
  {
    case 2U: return &shortestRunModeParams2;
    case 3U: return &shortestRunModeParams3;
    case 4U: return &shortestRunModeParams4;
    case 5U: return &shortestRunModeParams5;
    case 6U: return &shortestRunModeParams6;
    case 7U: return &shortestRunModeParams7;
    default: return &shortestRunModeParams2;
  }
}

static const ShortestRunCaseParams_t* f413_path_run_case_params(uint8_t mode, uint8_t case_index)
{
  uint8_t idx = 0U;

  if ((case_index >= 1U) && (case_index <= 9U))
  {
    idx = (uint8_t)(case_index - 1U);
  }

  switch (mode)
  {
    case 2U: return &shortestRunCaseParamsMode2[idx];
    case 3U: return &shortestRunCaseParamsMode3[idx];
    case 4U: return &shortestRunCaseParamsMode4[idx];
    case 5U: return &shortestRunCaseParamsMode5[idx];
    case 6U: return &shortestRunCaseParamsMode6[idx];
    case 7U: return &shortestRunCaseParamsMode7[idx];
    default: return &shortestRunCaseParamsMode2[idx];
  }
}

static void f413_path_run_prepare_straight_angle_control(void)
{
  if (!f413_run_features_angle_accum_mode())
  {
    f413_ctrl_reset_angle();
  }
  f413_ctrl_clear_angle_target();
}

static void f413_path_run_prepare_turn_angle_control(void)
{
  if (!f413_run_features_angle_accum_mode())
  {
    f413_ctrl_reset_angle();
  }
  f413_ctrl_clear_angle_target();
  f413_wall_runtime_control_clear();
}

static bool f413_path_run_turn_from_code(uint16_t code,
                                         const ShortestRunModeParams_t* params,
                                         f413_path_run_turn_t* turn)
{
  float angle = 0.0f;
  float accum_angle = 0.0f;
  float alpha = 0.0f;
  float velocity;
  bool right = false;

  if ((params == NULL) || (turn == NULL))
  {
    return false;
  }
  turn->front_wall_entry = false;
  turn->wall_control_offsets = false;
  turn->large_turn = false;
  turn->after_straight = false;
  turn->front_wall_target_tenth_mm = params->front_wall_target_tenth_mm;

  switch (code)
  {
    case 300U:
      angle = params->angle_turn_90; alpha = params->alpha_turn90;
      accum_angle = 90.0f;
      turn->dist_in_mm = params->dist_offset_in;
      turn->dist_out_mm = params->dist_offset_out;
      turn->front_wall_entry = true;
      turn->wall_control_offsets = true;
      right = true; break;
    case 400U:
      angle = params->angle_turn_90; alpha = params->alpha_turn90;
      accum_angle = 90.0f;
      turn->dist_in_mm = params->dist_offset_in;
      turn->dist_out_mm = params->dist_offset_out;
      turn->front_wall_entry = true;
      turn->wall_control_offsets = true;
      right = false; break;
    case 501U:
      angle = params->angle_l_turn_90; alpha = params->alpha_l_turn_90;
      accum_angle = 90.0f;
      turn->dist_in_mm = params->dist_l_turn_in_90;
      turn->dist_out_mm = params->dist_l_turn_out_90;
      turn->front_wall_entry = false;
      turn->wall_control_offsets = true;
      turn->large_turn = true;
      right = true; break;
    case 601U:
      angle = params->angle_l_turn_90; alpha = params->alpha_l_turn_90;
      accum_angle = 90.0f;
      turn->dist_in_mm = params->dist_l_turn_in_90;
      turn->dist_out_mm = params->dist_l_turn_out_90;
      turn->front_wall_entry = false;
      turn->wall_control_offsets = true;
      turn->large_turn = true;
      right = false; break;
    case 502U:
      angle = params->angle_l_turn_180; alpha = params->alpha_l_turn_180;
      accum_angle = 180.0f;
      turn->dist_in_mm = params->dist_l_turn_in_180;
      turn->dist_out_mm = params->dist_l_turn_out_180;
      turn->front_wall_entry = false;
      turn->wall_control_offsets = true;
      turn->large_turn = true;
      right = true; break;
    case 602U:
      angle = params->angle_l_turn_180; alpha = params->alpha_l_turn_180;
      accum_angle = 180.0f;
      turn->dist_in_mm = params->dist_l_turn_in_180;
      turn->dist_out_mm = params->dist_l_turn_out_180;
      turn->front_wall_entry = false;
      turn->wall_control_offsets = true;
      turn->large_turn = true;
      right = false; break;
    case 701U:
      angle = params->angle_turn45in; alpha = params->alpha_turn45in;
      accum_angle = 45.0f;
      turn->dist_in_mm = params->dist_turn45in_in;
      turn->dist_out_mm = params->dist_turn45in_out;
      turn->front_wall_entry = false;
      right = true; break;
    case 702U:
      angle = params->angle_turn45in; alpha = params->alpha_turn45in;
      accum_angle = 45.0f;
      turn->dist_in_mm = params->dist_turn45in_in;
      turn->dist_out_mm = params->dist_turn45in_out;
      turn->front_wall_entry = false;
      right = false; break;
    case 703U:
      angle = params->angle_turn45out; alpha = params->alpha_turn45out;
      accum_angle = 45.0f;
      turn->dist_in_mm = params->dist_turn45out_in;
      turn->dist_out_mm = params->dist_turn45out_out;
      turn->front_wall_entry = false;
      right = true; break;
    case 704U:
      angle = params->angle_turn45out; alpha = params->alpha_turn45out;
      accum_angle = 45.0f;
      turn->dist_in_mm = params->dist_turn45out_in;
      turn->dist_out_mm = params->dist_turn45out_out;
      turn->front_wall_entry = false;
      right = false; break;
    case 801U:
      angle = params->angle_turnV90; alpha = params->alpha_turnV90;
      accum_angle = 90.0f;
      turn->dist_in_mm = params->dist_turnV90_in;
      turn->dist_out_mm = params->dist_turnV90_out;
      turn->front_wall_entry = false;
      right = true; break;
    case 802U:
      angle = params->angle_turnV90; alpha = params->alpha_turnV90;
      accum_angle = 90.0f;
      turn->dist_in_mm = params->dist_turnV90_in;
      turn->dist_out_mm = params->dist_turnV90_out;
      turn->front_wall_entry = false;
      right = false; break;
    case 901U:
      angle = params->angle_turn135in; alpha = params->alpha_turn135in;
      accum_angle = 135.0f;
      turn->dist_in_mm = params->dist_turn135in_in;
      turn->dist_out_mm = params->dist_turn135in_out;
      turn->front_wall_entry = false;
      right = true; break;
    case 902U:
      angle = params->angle_turn135in; alpha = params->alpha_turn135in;
      accum_angle = 135.0f;
      turn->dist_in_mm = params->dist_turn135in_in;
      turn->dist_out_mm = params->dist_turn135in_out;
      turn->front_wall_entry = false;
      right = false; break;
    case 903U:
      angle = params->angle_turn135out; alpha = params->alpha_turn135out;
      accum_angle = 135.0f;
      turn->dist_in_mm = params->dist_turn135out_in;
      turn->dist_out_mm = params->dist_turn135out_out;
      turn->front_wall_entry = false;
      right = true; break;
    case 904U:
      angle = params->angle_turn135out; alpha = params->alpha_turn135out;
      accum_angle = 135.0f;
      turn->dist_in_mm = params->dist_turn135out_in;
      turn->dist_out_mm = params->dist_turn135out_out;
      turn->front_wall_entry = false;
      right = false; break;
    default: return false;
  }

  if (f413_run_features_angle_accum_mode() && (accum_angle > 0.0f))
  {
    angle = accum_angle;
  }
  if (!isfinite(angle) || angle <= 0.0f || !isfinite(alpha) || alpha <= 0.0f ||
      !isfinite(params->turn_omega_max) || params->turn_omega_max < 0.0f ||
      !isfinite(turn->dist_in_mm) || turn->dist_in_mm < 0.0f ||
      !isfinite(turn->dist_out_mm) || turn->dist_out_mm < 0.0f)
  {
    return false;
  }

  if (!f413_path_run_turn_velocity_from_code(code, params, &velocity))
  {
    return false;
  }
  turn->signed_angle_deg = right ? -fabsf(angle) : fabsf(angle);
  turn->alpha_deg_s2 = alpha;
  turn->omega_max_deg_s = F413_MOTION_ENABLED(F413_MOTION_PARAMETER_LIMITS)
      ? params->turn_omega_max : 2200.0f;
  turn->velocity_mm_s = velocity;
  return true;
}

static f413_path_run_smooth_turn_t f413_path_run_build_smooth_turn(float angle_deg,
                                                                   float alpha_deg_s2,
                                                                   float omega_cap_deg_s)
{
  f413_path_run_smooth_turn_t profile = {0.0f, 0.0f, 0.0f, 0.0f};
  const float angle_abs = fabsf(angle_deg);
  float rounding_scale = TURN_OMEGA_PROFILE_ROUNDING_SCALE;

  if ((angle_abs <= 0.0f) || (alpha_deg_s2 <= 0.0f))
  {
    return profile;
  }

  profile.omega_peak_deg_s = sqrtf((2.0f * alpha_deg_s2 * angle_abs) / 3.0f);
  if (omega_cap_deg_s > 0.0f)
  {
    profile.omega_peak_deg_s = fminf(profile.omega_peak_deg_s, omega_cap_deg_s);
  }
  if (profile.omega_peak_deg_s <= 0.0f)
  {
    return profile;
  }

  if (rounding_scale < 0.1f)
  {
    rounding_scale = 0.1f;
  }

  profile.t_acc_s = (profile.omega_peak_deg_s / alpha_deg_s2) * rounding_scale;
  profile.t_cruise_s = (angle_abs / profile.omega_peak_deg_s) - profile.t_acc_s;
  if (profile.t_cruise_s < 0.0f)
  {
    profile.t_cruise_s = 0.0f;
    profile.omega_peak_deg_s = angle_abs / profile.t_acc_s;
    if (omega_cap_deg_s > 0.0f)
    {
      profile.omega_peak_deg_s = fminf(profile.omega_peak_deg_s, omega_cap_deg_s);
    }
    profile.t_cruise_s = (angle_abs / profile.omega_peak_deg_s) - profile.t_acc_s;
    if (profile.t_cruise_s < 0.0f)
    {
      profile.t_cruise_s = 0.0f;
    }
  }
  profile.t_total_s = (2.0f * profile.t_acc_s) + profile.t_cruise_s;
  return profile;
}

static bool f413_path_run_print_turn_profiles_before_run(
    const ShortestRunModeParams_t* mode_params, const uint16_t* codes)
{
  uint16_t index;

  for (index = 0U; index < NIGHTFALL_F413_PATH_MAX_CODES; index++)
  {
    const uint16_t code = codes[index];
    f413_path_run_turn_t turn;
    f413_path_run_smooth_turn_t profile;

    if (code == 0U)
    {
      return true;
    }
    if (f413_path_run_is_straight_code(code) ||
        f413_path_run_is_diagonal_code(code))
    {
      continue;
    }
    if (!f413_path_run_turn_from_code(code, mode_params, &turn))
    {
      return false;
    }
    profile = f413_path_run_build_smooth_turn(turn.signed_angle_deg,
                                              turn.alpha_deg_s2,
                                              turn.omega_max_deg_s);
    if (profile.t_total_s <= 0.0f)
    {
      return false;
    }
    /*
     * Float formatting is intentionally completed while motor standby is
     * still off.  Printing this line at the live straight-to-turn boundary
     * previously extended the approach distance at the old velocity.
     */
    trace_printf(
        "[OP-UI][PATH-TEST] turn[%u] code=%u angle=%.1f alpha=%.0f omega=%.0f v=%.0f t=%.0fms\r\n",
        (unsigned int)index,
        (unsigned int)code,
        (double)turn.signed_angle_deg,
        (double)turn.alpha_deg_s2,
        (double)profile.omega_peak_deg_s,
        (double)turn.velocity_mm_s,
        (double)(profile.t_total_s * 1000.0f));
  }
  return false;
}

static void f413_path_run_trace_on_run_start(bool round_trip)
{
  f413_video_begin();
  trace_printf("[TRACE-LOG] run-hook: start\r\n");
  f413_trace_log_set_period_ms(F413_TRACE_LOG_PATH_PREPARE_PERIOD_MS);
  f413_trace_log_path_start(round_trip);
}

static void f413_path_run_trace_on_run_stop(void)
{
  trace_printf("[TRACE-LOG] run-hook: stop tail=%u ms\r\n",
               (unsigned int)F413_TRACE_LOG_STOP_TAIL_MS_DEFAULT);
  f413_trace_log_auto_stop_after_tail(F413_TRACE_LOG_STOP_TAIL_MS_DEFAULT);
  f413_video_end();
}

static f413_run_session_abort_reason_t f413_path_run_wait_ctrl_target(
    float target, bool is_angle,
    f413_run_session_guard_t* guard,
    uint16_t trace_flags,
    bool wall_control_gate,
    bool diagonal_control_gate,
    float approach_end_mm)
{
  f413_run_session_abort_reason_t reason = F413_RUN_SESSION_ABORT_NONE;
  uint32_t deadline = HAL_GetTick() + NIGHTFALL_F413_PATH_TIMEOUT_MS;

  while (1)
  {
    if (is_angle)
    {
      float current = f413_ctrl_get_angle();
      if (((target >= 0.0f) && (current >= target)) ||
          ((target < 0.0f) && (current <= target)))
      {
        break;
      }
    }
    else
    {
      /* A zero-speed test tail may settle just short of the exact endpoint.
       * Once its profile completes, let the bounded position/speed settle
       * check below the path loop decide completion instead of waiting for
       * an encoder crossing with an almost-zero correction command.
       */
      if (f413_run_features_test_mode_run() &&
          f413_ctrl_stop_profile_complete())
      {
        break;
      }
      float current = fabsf(f413_ctrl_get_distance());
      if (current >= fabsf(target))
      {
        break;
      }
    }

    if ((int32_t)(HAL_GetTick() - deadline) >= 0)
    {
      return F413_RUN_SESSION_ABORT_TIMEOUT;
    }

    f413_trace_log_set_mode_flags(trace_flags);
    reason = f413_run_session_wait_with_auto_step_guarded(1U, guard);
    if (!is_angle && diagonal_control_gate)
    {
      f413_wall_runtime_poll_diagonal(true);
    }
    else if (!is_angle && wall_control_gate &&
             ((trace_flags & NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG) != 0U))
    {
      if (approach_end_mm > 0.0f)
      {
        f413_wall_runtime_poll_approach(fmaxf(0.0f, approach_end_mm - f413_ctrl_get_distance()),
                                        f413_ctrl_get_target_angle());
      }
      else
      {
        f413_wall_runtime_poll_straight(true);
      }
    }
    else
    {
      f413_wall_runtime_control_apply(false);
    }
    if (reason != F413_RUN_SESSION_ABORT_NONE)
    {
      return reason;
    }
  }
  return F413_RUN_SESSION_ABORT_NONE;
}

#define F413_PATH_RUN_TEST_STOP_SETTLE_MAX_MS       (250U)
#define F413_PATH_RUN_TEST_STOP_VELOCITY_MM_S       (20.0f)
#define F413_PATH_RUN_TEST_STOP_POSITION_ERROR_MM   (0.75f)

static f413_run_session_abort_reason_t f413_path_run_settle_test_stop(
    f413_run_session_guard_t* guard,
    uint16_t trace_flags)
{
  const uint32_t deadline =
      HAL_GetTick() + F413_PATH_RUN_TEST_STOP_SETTLE_MAX_MS;

  while (1)
  {
    const float velocity_mm_s = f413_ctrl_get_real_velocity();
    const float position_error_mm =
        g_f413_path_run_distance_cursor.endpoint_mm - f413_ctrl_get_distance();
    f413_run_session_abort_reason_t reason;

    if (!g_f413_path_run_distance_cursor.active ||
        !isfinite(position_error_mm))
    {
      return F413_RUN_SESSION_ABORT_IMU_FAULT;
    }
    if ((fabsf(velocity_mm_s) <= F413_PATH_RUN_TEST_STOP_VELOCITY_MM_S) &&
        (fabsf(position_error_mm) <=
         F413_PATH_RUN_TEST_STOP_POSITION_ERROR_MM))
    {
      return F413_RUN_SESSION_ABORT_NONE;
    }
    if ((int32_t)(HAL_GetTick() - deadline) >= 0)
    {
      return F413_RUN_SESSION_ABORT_TIMEOUT;
    }
    f413_trace_log_set_mode_flags(trace_flags);
    reason = f413_run_session_wait_with_auto_step_guarded(1U, guard);
    f413_wall_runtime_control_apply(false);
    if (reason != F413_RUN_SESSION_ABORT_NONE)
    {
      return reason;
    }
  }
}

#define F413_PATH_RUN_GOAL_STOP_SETTLE_MAX_MS       (250U)
#define F413_PATH_RUN_GOAL_STOP_STABLE_MS           (20U)
#define F413_PATH_RUN_GOAL_STOP_VELOCITY_MM_S       (20.0f)
#define F413_PATH_RUN_GOAL_STOP_POSITION_ERROR_MM   (3.0f)

/* Only the final maze stop uses this tolerance. Intermediate path endpoints,
 * turn offsets and case0 position trials keep their own completion rules.
 * A profile finishing short of the endpoint must not spend five seconds
 * creeping against static friction. Nor may an early encoder crossing end
 * braking while the robot is still moving.
 */
static f413_run_session_abort_reason_t f413_path_run_wait_goal_stop(
    float target, bool profile_required,
    f413_run_session_guard_t* guard, uint16_t trace_flags,
    bool wall_control_gate, bool diagonal_control_gate)
{
  const uint32_t deadline = HAL_GetTick() + NIGHTFALL_F413_PATH_TIMEOUT_MS;
  uint32_t settle_start = 0U;
  uint32_t stable_start = 0U;
  bool settling = false;
  bool stable = false;

  while (1)
  {
    const uint32_t now = HAL_GetTick();
    const float position_error = target - f413_ctrl_get_distance();
    const float velocity = f413_ctrl_get_real_velocity();
    const bool profile_complete =
        !profile_required || f413_ctrl_stop_profile_complete();
    f413_run_session_abort_reason_t reason;

    if (!g_f413_path_run_distance_cursor.active ||
        !isfinite(position_error) || !isfinite(velocity))
    {
      return F413_RUN_SESSION_ABORT_IMU_FAULT;
    }
    if (profile_complete && !settling)
    {
      settling = true;
      settle_start = now;
    }
    if (profile_complete &&
        (fabsf(position_error) <= F413_PATH_RUN_GOAL_STOP_POSITION_ERROR_MM) &&
        (fabsf(velocity) <= F413_PATH_RUN_GOAL_STOP_VELOCITY_MM_S))
    {
      if (!stable)
      {
        stable = true;
        stable_start = now;
      }
      if ((uint32_t)(now - stable_start) >= F413_PATH_RUN_GOAL_STOP_STABLE_MS)
      {
        return F413_RUN_SESSION_ABORT_NONE;
      }
    }
    else
    {
      stable = false;
    }
    if (((int32_t)(now - deadline) >= 0) ||
        (settling && (uint32_t)(now - settle_start) >=
                     F413_PATH_RUN_GOAL_STOP_SETTLE_MAX_MS))
    {
      return F413_RUN_SESSION_ABORT_TIMEOUT;
    }
    f413_trace_log_set_mode_flags(trace_flags);
    reason = f413_run_session_wait_with_auto_step_guarded(1U, guard);
    if (!settling && diagonal_control_gate)
    {
      f413_wall_runtime_poll_diagonal(true);
    }
    else if (!settling && wall_control_gate)
    {
      f413_wall_runtime_poll_straight(true);
    }
    else
    {
      f413_wall_runtime_control_apply(false);
    }
    if (reason != F413_RUN_SESSION_ABORT_NONE)
    {
      return reason;
    }
  }
}

static f413_run_session_abort_reason_t f413_path_run_drive_segment_impl(float distance_mm,
                                                                      float target_velocity_mm_s,
                                                                      float* speed_now_mm_s,
                                                                      f413_run_session_guard_t* guard,
                                                                      uint16_t trace_flags,
                                                                      bool wall_control_gate,
                                                                      bool diagonal_control_gate,
                                                                      bool goal_stop,
                                                                      float approach_end_mm)
{
  float start_velocity;
  float profile_distance;
  float target_distance;
  f413_run_session_abort_reason_t reason;

  if (speed_now_mm_s == NULL)
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }
  if (distance_mm <= 0.0f)
  {
    *speed_now_mm_s = target_velocity_mm_s;
    return F413_RUN_SESSION_ABORT_NONE;
  }

  start_velocity = *speed_now_mm_s;
  if (!f413_path_run_distance_cursor_advance(
          &g_f413_path_run_distance_cursor,
          f413_ctrl_get_distance(),
          distance_mm,
          &target_distance,
          &profile_distance))
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }
  if (!wall_control_gate)
  {
    f413_wall_runtime_control_clear();
  }
  f413_path_run_prepare_straight_angle_control();
  if (profile_distance <= 0.001f)
  {
    f413_ctrl_set_velocity(target_velocity_mm_s);
    f413_ctrl_set_omega(0.0f);
    *speed_now_mm_s = target_velocity_mm_s;
    if (goal_stop)
    {
      return f413_path_run_wait_goal_stop(target_distance, false, guard,
          trace_flags, wall_control_gate, diagonal_control_gate);
    }
    return F413_RUN_SESSION_ABORT_NONE;
  }
  f413_ctrl_set_velocity_profile(start_velocity,
                                 target_velocity_mm_s,
                                 profile_distance);
  f413_ctrl_set_omega(0.0f);

  reason = goal_stop
      ? f413_path_run_wait_goal_stop(target_distance, true, guard, trace_flags,
                                    wall_control_gate, diagonal_control_gate)
      : f413_path_run_wait_ctrl_target(target_distance, false, guard, trace_flags,
                                      wall_control_gate, diagonal_control_gate, approach_end_mm);
  *speed_now_mm_s = target_velocity_mm_s;
  return reason;
}

static f413_run_session_abort_reason_t f413_path_run_drive_segment_ex(
    float distance_mm, float target_velocity_mm_s, float* speed_now_mm_s,
    f413_run_session_guard_t* guard, uint16_t trace_flags,
    bool wall_control_gate, bool diagonal_control_gate)
{
  return f413_path_run_drive_segment_impl(distance_mm, target_velocity_mm_s,
      speed_now_mm_s, guard, trace_flags, wall_control_gate,
      diagonal_control_gate, false, 0.0f);
}

static f413_run_session_abort_reason_t f413_path_run_drive_segment(float distance_mm,
                                                                   float target_velocity_mm_s,
                                                                   float* speed_now_mm_s,
                                                                   f413_run_session_guard_t* guard,
                                                                   uint16_t trace_flags)
{
  return f413_path_run_drive_segment_ex(distance_mm,
                                        target_velocity_mm_s,
                                        speed_now_mm_s,
                                        guard,
                                        trace_flags,
                                        true,
                                        false);
}

static f413_run_session_abort_reason_t f413_path_run_drive_segment_no_wall(float distance_mm,
                                                                           float target_velocity_mm_s,
                                                                           float* speed_now_mm_s,
                                                                           f413_run_session_guard_t* guard,
                                                                           uint16_t trace_flags)
{
  return f413_path_run_drive_segment_ex(distance_mm,
                                        target_velocity_mm_s,
                                        speed_now_mm_s,
                                        guard,
                                        trace_flags,
                                        false,
                                        false);
}

static f413_run_session_abort_reason_t f413_path_run_execute_prepared_linear(
    const f413_path_run_prepared_linear_t* action,
    float* speed_now_mm_s,
    f413_run_session_guard_t* guard,
    uint16_t trace_flags,
    bool wall_control_gate,
    bool diagonal_control_gate,
    bool before_turn)
{
  size_t phase_index;

  if ((action == NULL) || !action->execute_plan ||
      (speed_now_mm_s == NULL) ||
      !isfinite(action->entry_velocity_mm_s) ||
      !isfinite(action->exit_velocity_mm_s) ||
      (action->phase_count > NF_MOTION_LINEAR_MAX_PHASES) ||
      (fabsf(*speed_now_mm_s - action->entry_velocity_mm_s) > 0.5f))
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }

  /* Keep the nominal straight endpoint for heading priority even when
   * the final millimetres are reserved for the next turn's entry. */
  float approach_end_mm = 0.0f;
  if (F413_MOTION_ENABLED(F413_MOTION_PATH_HEADING_PRIORITY) && before_turn &&
      wall_control_gate && !diagonal_control_gate && f413_run_features_angle_accum_mode() &&
      f413_run_features_wall_control_enabled() && !f413_run_features_test_mode_run())
  {
    float length_mm = action->reserve_180 ? F413_PATH_180_RESERVE_MM : 0.0f;
    for (size_t i = 0; i < action->phase_count; ++i) length_mm += action->phase_distance_mm[i];
    if (length_mm >= 180.0f)
    {
      approach_end_mm = g_f413_path_run_distance_cursor.endpoint_mm + length_mm;
    }
  }

  for (phase_index = 0U; phase_index < action->phase_count; phase_index++)
  {
    const float phase_distance_mm = action->phase_distance_mm[phase_index];
    const float phase_exit_velocity_mm_s =
        action->phase_exit_velocity_mm_s[phase_index];
    f413_run_session_abort_reason_t reason;

    if (!isfinite(phase_distance_mm) || (phase_distance_mm < 0.0f) ||
        !isfinite(phase_exit_velocity_mm_s) ||
        (phase_exit_velocity_mm_s < 0.0f))
    {
      return F413_RUN_SESSION_ABORT_IMU_FAULT;
    }
    if (phase_distance_mm <= 0.0f)
    {
      *speed_now_mm_s = phase_exit_velocity_mm_s;
      continue;
    }
    reason = f413_path_run_drive_segment_impl(phase_distance_mm, phase_exit_velocity_mm_s,
        speed_now_mm_s, guard, trace_flags, wall_control_gate, diagonal_control_gate,
        false, approach_end_mm);
    if (reason != F413_RUN_SESSION_ABORT_NONE)
    {
      return reason;
    }
  }

  *speed_now_mm_s = action->exit_velocity_mm_s;
  if (action->reserve_180 && !f413_wall_runtime_path_edge_ready())
  {
    /* A late or missing edge must still get the original observation
     * window. Cover the reserve at turn speed with the same guard. */
    return f413_path_run_drive_segment_impl(F413_PATH_180_RESERVE_MM,
        action->exit_velocity_mm_s, speed_now_mm_s, guard, trace_flags,
        wall_control_gate, diagonal_control_gate, false, approach_end_mm);
  }
  return F413_RUN_SESSION_ABORT_NONE;
}

static f413_run_session_abort_reason_t f413_path_run_drive_front_wall_entry_segment(
    const f413_path_run_turn_t* turn,
    float* speed_now_mm_s,
    f413_run_session_guard_t* guard,
    uint16_t trace_flags)
{
  f413_run_session_abort_reason_t reason = F413_RUN_SESSION_ABORT_NONE;
  const float distance_mm = turn->dist_in_mm;
  const float target_velocity_mm_s = turn->velocity_mm_s;
  const float front_target_mm = f413_path_run_front_target_mm(turn);
  float front_distance_mm;
  float target_distance;
  float start_velocity;
  bool front_reached = false;
  const uint32_t deadline = HAL_GetTick() + NIGHTFALL_F413_PATH_TIMEOUT_MS;

  if (speed_now_mm_s == NULL)
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }
  if ((distance_mm <= 0.0f) || !f413_run_features_front_wall_correction_enabled() ||
      f413_run_features_test_mode_run() || (front_target_mm <= 0.0f) ||
      !f413_wall_distance_front_unwarped_mm(&front_distance_mm))
  {
    return f413_path_run_drive_segment(distance_mm, target_velocity_mm_s,
                                      speed_now_mm_s, guard, trace_flags);
  }

  start_velocity = *speed_now_mm_s;
  target_distance = f413_ctrl_get_distance() + distance_mm;
  f413_path_run_prepare_straight_angle_control();
  f413_ctrl_set_velocity_profile(start_velocity, target_velocity_mm_s, distance_mm);
  f413_ctrl_set_omega(0.0f);

  while (1)
  {
    if (f413_wall_distance_front_unwarped_mm(&front_distance_mm) &&
        (front_distance_mm <= front_target_mm))
    {
      front_reached = true;
      break;
    }
    if (fabsf(f413_ctrl_get_distance()) >= fabsf(target_distance))
    {
      break;
    }
    if ((int32_t)(HAL_GetTick() - deadline) >= 0)
    {
      *speed_now_mm_s = target_velocity_mm_s;
      f413_path_run_distance_cursor_reset(
          &g_f413_path_run_distance_cursor, f413_ctrl_get_distance());
      return F413_RUN_SESSION_ABORT_TIMEOUT;
    }
    f413_trace_log_set_mode_flags(trace_flags);
    reason = f413_run_session_wait_with_auto_step_guarded(1U, guard);
    f413_wall_runtime_poll_straight(
        (trace_flags & NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG) != 0U);
    if (reason != F413_RUN_SESSION_ABORT_NONE)
    {
      *speed_now_mm_s = target_velocity_mm_s;
      f413_path_run_distance_cursor_reset(
          &g_f413_path_run_distance_cursor, f413_ctrl_get_distance());
      return reason;
    }
  }

  if (!front_reached && (WALL_END_EXTEND_MAX_MM > 0.0F))
  {
    const float extend_target = f413_ctrl_get_distance() + WALL_END_EXTEND_MAX_MM;
    f413_ctrl_set_velocity(target_velocity_mm_s);
    while (fabsf(f413_ctrl_get_distance()) < fabsf(extend_target))
    {
      if (!f413_wall_distance_front_unwarped_mm(&front_distance_mm))
      {
        break;
      }
      if (front_distance_mm <= front_target_mm)
      {
        break;
      }
      if ((int32_t)(HAL_GetTick() - deadline) >= 0)
      {
        reason = F413_RUN_SESSION_ABORT_TIMEOUT;
        break;
      }
      f413_trace_log_set_mode_flags(trace_flags);
      reason = f413_run_session_wait_with_auto_step_guarded(1U, guard);
      f413_wall_runtime_poll_straight(
          (trace_flags & NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG) != 0U);
      if (reason != F413_RUN_SESSION_ABORT_NONE)
      {
        break;
      }
    }
  }

  *speed_now_mm_s = target_velocity_mm_s;
  f413_path_run_distance_cursor_reset(
      &g_f413_path_run_distance_cursor, f413_ctrl_get_distance());
  return reason;
}

static f413_run_session_abort_reason_t f413_path_run_drive_wallend_segment(
    float distance_mm,
    float target_velocity_mm_s,
    float* speed_now_mm_s,
    f413_run_session_guard_t* guard,
    uint16_t trace_flags,
    bool* wall_end_found)
{
  f413_run_session_abort_reason_t reason = F413_RUN_SESSION_ABORT_NONE;
  float target_distance;
  const uint32_t deadline = HAL_GetTick() + NIGHTFALL_F413_PATH_TIMEOUT_MS;

  if (wall_end_found != NULL)
  {
    *wall_end_found = false;
  }
  if (speed_now_mm_s == NULL)
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }
  if ((distance_mm <= 0.0f) || !f413_run_features_wall_end_correction_enabled())
  {
    return f413_path_run_drive_segment(distance_mm, target_velocity_mm_s,
                                      speed_now_mm_s, guard, trace_flags);
  }

  target_distance = f413_ctrl_get_distance() + distance_mm;
  f413_wall_runtime_end_begin();
  f413_path_run_prepare_straight_angle_control();
  f413_ctrl_set_velocity_profile(*speed_now_mm_s, target_velocity_mm_s, distance_mm);
  f413_ctrl_set_omega(0.0f);

  while (1)
  {
    if (f413_wall_runtime_poll_wall_end(true))
    {
      if (wall_end_found != NULL)
      {
        *wall_end_found = true;
      }
      break;
    }
    if (fabsf(f413_ctrl_get_distance()) >= fabsf(target_distance))
    {
      break;
    }
    if ((int32_t)(HAL_GetTick() - deadline) >= 0)
    {
      reason = F413_RUN_SESSION_ABORT_TIMEOUT;
      break;
    }
    f413_trace_log_set_mode_flags(trace_flags);
    reason = f413_run_session_wait_with_auto_step_guarded(1U, guard);
    if (reason != F413_RUN_SESSION_ABORT_NONE)
    {
      break;
    }
  }

  f413_wall_runtime_control_apply(false);
  *speed_now_mm_s = target_velocity_mm_s;
  f413_path_run_distance_cursor_reset(
      &g_f413_path_run_distance_cursor, f413_ctrl_get_distance());
  return reason;
}

/* Consecutive turns share one straight approach. Watch the following turn's
 * front target during this exit, without extending the exit if no wall is
 * found. A hit consumes both the remaining exit and the following entry. */
static f413_run_session_abort_reason_t f413_path_run_drive_chained_front_exit(
    const f413_path_run_turn_t* turn,
    float front_target_mm,
    float* speed_now_mm_s,
    f413_run_session_guard_t* guard,
    uint16_t trace_flags,
    bool* next_front_entry_reached)
{
  f413_run_session_abort_reason_t reason = F413_RUN_SESSION_ABORT_NONE;
  float target_distance;
  float profile_distance;
  const uint32_t deadline = HAL_GetTick() + NIGHTFALL_F413_PATH_TIMEOUT_MS;

  if ((speed_now_mm_s == NULL) ||
      !f413_path_run_distance_cursor_advance(&g_f413_path_run_distance_cursor,
          f413_ctrl_get_distance(), fmaxf(0.0f, turn->dist_out_mm),
          &target_distance, &profile_distance))
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }
  if (!turn->wall_control_offsets)
  {
    f413_wall_runtime_control_clear();
  }
  f413_path_run_prepare_straight_angle_control();

  /* Check even at a zero-length exit and before publishing a new straight
   * profile: the first observation may already be at the next turn's target. */
  while (1)
  {
    float front_distance_mm;
    if (f413_wall_distance_front_unwarped_mm(&front_distance_mm) &&
        (front_distance_mm <= front_target_mm))
    {
      *next_front_entry_reached = true;
      f413_path_run_distance_cursor_reset(
          &g_f413_path_run_distance_cursor, f413_ctrl_get_distance());
      break;
    }
    if (fabsf(f413_ctrl_get_distance()) >= fabsf(target_distance))
    {
      break;
    }
    if ((int32_t)(HAL_GetTick() - deadline) >= 0)
    {
      reason = F413_RUN_SESSION_ABORT_TIMEOUT;
      break;
    }
    if (profile_distance > 0.0f)
    {
      f413_ctrl_set_velocity_profile(*speed_now_mm_s, turn->velocity_mm_s,
                                      profile_distance);
      f413_ctrl_set_omega(0.0f);
      profile_distance = 0.0f;
    }
    f413_trace_log_set_mode_flags(trace_flags);
    reason = f413_run_session_wait_with_auto_step_guarded(1U, guard);
    if (turn->wall_control_offsets &&
        ((trace_flags & NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG) != 0U))
    {
      f413_wall_runtime_poll_straight(true);
    }
    else
    {
      f413_wall_runtime_control_apply(false);
    }
    if (reason != F413_RUN_SESSION_ABORT_NONE)
    {
      break;
    }
  }
  *speed_now_mm_s = turn->velocity_mm_s;
  return reason;
}

/* The exit and the immediately following entry are one physical straight.
 * Own both here, keep one derivative history, and consume the next entry even
 * when no correction fires. Never search past the nominal end for a side wall. */
static f413_run_session_abort_reason_t f413_path_run_drive_chained_offsets(
    const f413_path_run_turn_t* turn,
    const f413_path_run_turn_t* next_turn,
    float dist_wall_end_mm,
    float* speed_now_mm_s,
    f413_run_session_guard_t* guard,
    uint16_t trace_flags,
    bool* next_entry_consumed)
{
  f413_run_session_abort_reason_t reason = F413_RUN_SESSION_ABORT_NONE;
  const float start = f413_ctrl_get_distance();
  const float exit_end = start + fmaxf(0.0f, turn->dist_out_mm);
  const float nominal_end = exit_end + fmaxf(0.0f, next_turn->dist_in_mm);
  const float front_target = f413_path_run_front_target_mm(next_turn);
  const bool watch_front = next_turn->front_wall_entry &&
      (next_turn->dist_in_mm > 0.0f) && (front_target > 0.0f) &&
      f413_run_features_front_wall_correction_enabled();
  const uint32_t deadline = HAL_GetTick() + NIGHTFALL_F413_PATH_TIMEOUT_MS;
  float target = nominal_end;
  bool wall_found = false;
  bool front_extension = false;
  bool profile_started = false;
  const bool short_wall_end = F413_MOTION_ENABLED(F413_MOTION_CHAINED_SHORT_WALL_END);

  *next_entry_consumed = false;
  if (short_wall_end)
  {
    f413_wall_runtime_chained_monitor_begin();
  }
  else
  {
    f413_wall_runtime_end_clear();
  }
  f413_path_run_prepare_straight_angle_control();
  f413_ctrl_set_omega(0.0f);
  f413_trace_log_set_mode_flags(trace_flags);

  while (1)
  {
    float front_distance = 0.0f;
    const bool front_valid = watch_front &&
        f413_wall_distance_front_unwarped_mm(&front_distance);
    const float current = f413_ctrl_get_distance();
    const bool in_exit = current < exit_end;
    const bool wall_control = in_exit ? turn->wall_control_offsets :
                                       next_turn->wall_control_offsets;

    /* A front target has priority, including during wall-end follow-through. */
    if (front_valid && (front_distance <= front_target))
    {
      break;
    }
    if (!in_exit)
    {
      /* Preserve the previous 180's control scope through its own exit only. */
      f413_ctrl_set_mode4_180_turn(false);
    }
    if (!wall_found &&
        f413_wall_runtime_poll_wall_end_with_control(wall_control))
    {
      /* Same wall-edge reference as a preceding straight: small turns have
       * a half-cell run-up. Include the next entry once, and clamp the sum
       * so a negative correction never requests reverse motion. */
      const float follow = (next_turn->front_wall_entry ? (float)DIST_HALF_SEC : 0.0f) +
          dist_wall_end_mm + fmaxf(0.0f, next_turn->dist_in_mm);
      wall_found = true;
      target = current + fmaxf(0.0f, follow);
      f413_wall_runtime_control_apply(false);
      if (target > current)
      {
        f413_ctrl_set_velocity_profile(f413_ctrl_get_target_velocity(),
            next_turn->velocity_mm_s, target - current);
        profile_started = true;
      }
    }
    if (current >= target)
    {
      /* Preserve the bounded small-turn front approach, but never extend
       * solely to wait for a side-wall event or extend a corrected endpoint. */
      if (!wall_found && !front_extension && front_valid &&
          (WALL_END_EXTEND_MAX_MM > 0.0f))
      {
        front_extension = true;
        target = current + WALL_END_EXTEND_MAX_MM;
        f413_ctrl_set_velocity(next_turn->velocity_mm_s);
        profile_started = true;
      }
      else
      {
        break;
      }
    }
    if (front_extension && !front_valid)
    {
      break;
    }
    if ((int32_t)(HAL_GetTick() - deadline) >= 0)
    {
      reason = F413_RUN_SESSION_ABORT_TIMEOUT;
      break;
    }
    if (!profile_started)
    {
      f413_ctrl_set_velocity_profile(*speed_now_mm_s, next_turn->velocity_mm_s,
                                      target - current);
      profile_started = true;
    }
    reason = f413_run_session_wait_with_auto_step_guarded(1U, guard);
    if (reason != F413_RUN_SESSION_ABORT_NONE)
    {
      break;
    }
  }

  if (short_wall_end)
  {
    f413_wall_runtime_chained_monitor_end();
  }
  f413_wall_runtime_control_apply(false);
  f413_path_run_distance_cursor_reset(&g_f413_path_run_distance_cursor,
                                       f413_ctrl_get_distance());
  if (reason == F413_RUN_SESSION_ABORT_NONE)
  {
    *speed_now_mm_s = next_turn->velocity_mm_s;
    f413_ctrl_set_velocity(next_turn->velocity_mm_s);
    *next_entry_consumed = true;
  }
  return reason;
}

static f413_run_session_abort_reason_t f413_path_run_wait_smooth_turn_profile(
    const f413_path_run_turn_t* turn,
    const f413_path_run_turn_t* next_turn,
    bool mode4_large180,
    bool skip_entry,
    bool* next_entry_consumed,
    float dist_wall_end_mm,
    float* speed_now_mm_s,
    f413_run_session_guard_t* guard,
    uint16_t trace_flags)
{
  f413_run_session_abort_reason_t reason = F413_RUN_SESSION_ABORT_NONE;
  f413_path_run_smooth_turn_t profile;
  uint16_t straight_trace_flags;
  uint16_t turn_trace_flags;
  uint32_t start_ms;
  int8_t turn_sign;
  const bool short_wall_end = F413_MOTION_ENABLED(F413_MOTION_CHAINED_SHORT_WALL_END) &&
      F413_MOTION_ENABLED(F413_MOTION_CHAINED_OFFSET_WALL_END) &&
      (next_turn != NULL) && f413_run_features_wall_end_correction_enabled() &&
      !f413_run_features_test_mode_run();

  *next_entry_consumed = false;
  if (turn == NULL)
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }

  profile = f413_path_run_build_smooth_turn(turn->signed_angle_deg,
                                            turn->alpha_deg_s2,
                                            turn->omega_max_deg_s);
  if (profile.t_total_s <= 0.0f)
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }

  turn_sign = (turn->signed_angle_deg < 0.0f) ? -1 : 1;
  straight_trace_flags = f413_path_run_turn_offset_trace_flags(trace_flags);
  turn_trace_flags = f413_path_run_motor_phase_flags(trace_flags,
                                                     NIGHTFALL_F413_TRACE_MODE_MOTOR_REV_FLAG);

  if (skip_entry)
  {
    /* The preceding connector consumed this entry or reached its front
     * target. Do not read it again or execute any part of it twice. */
    *speed_now_mm_s = turn->velocity_mm_s;
  }
  else if (turn->front_wall_entry)
  {
    reason = f413_path_run_drive_front_wall_entry_segment(turn,
                                                          speed_now_mm_s,
                                                          guard,
                                                          straight_trace_flags);
  }
  else if (turn->wall_control_offsets)
  {
    reason = f413_path_run_drive_segment(turn->dist_in_mm,
                                         turn->velocity_mm_s,
                                         speed_now_mm_s,
                                         guard,
                                         straight_trace_flags);
  }
  else
  {
    reason = f413_path_run_drive_segment_no_wall(turn->dist_in_mm,
                                                 turn->velocity_mm_s,
                                                 speed_now_mm_s,
                                                 guard,
                                                 straight_trace_flags);
  }
  if (reason != F413_RUN_SESSION_ABORT_NONE)
  {
    return reason;
  }

  f413_path_run_prepare_turn_angle_control();
  /*
   * Keep the timed turn core at a constant velocity setpoint.  Enabling the
   * straight-line distance outer loop here made the 500 mm/s V90 setpoint
   * wander from 487 to 524 mm/s and the measured velocity swing from 379 to
   * 607 mm/s.  A timed omega profile needs repeatable speed more than it
   * needs to recover a few millimetres of cumulative straight-line distance;
   * the following segment starts a new distance contract from the measured
   * endpoint.
   */
  /* Discard braking effort after the entry offset, just before timed yaw. */
  if (F413_MOTION_ENABLED(F413_MOTION_TURN_RESET_VELOCITY_I) && turn->after_straight)
  {
    f413_ctrl_set_velocity_and_reset_integral(turn->velocity_mm_s);
  }
  else
  {
    f413_ctrl_set_velocity(turn->velocity_mm_s);
  }
  f413_ctrl_set_mode4_180_turn(mode4_large180);
  f413_ctrl_start_omega_profile((float)turn_sign * profile.omega_peak_deg_s,
                                profile.t_acc_s,
                                profile.t_cruise_s);
  start_ms = HAL_GetTick();
  if (short_wall_end)
  {
    f413_wall_runtime_chained_prepare_begin();
  }

  while (1)
  {
    const float t_s = (float)(HAL_GetTick() - start_ms) * 0.001f;

    if (t_s >= profile.t_total_s)
    {
      break;
    }
    if (short_wall_end &&
        (t_s + 0.001f * (float)F413_WALL_RUNTIME_CHAINED_PREPARE_MS >= profile.t_total_s))
    {
      f413_wall_runtime_chained_prepare_sample();
    }

    f413_trace_log_set_mode_flags(turn_trace_flags);
    reason = f413_run_session_wait_with_auto_step_guarded(1U, guard);
    if (reason != F413_RUN_SESSION_ABORT_NONE)
    {
      /* An interrupted profile is not its planned deceleration. Disable
       * trajectory FF before cancelling a potentially large planned rate. */
      f413_ctrl_set_mode4_180_turn(false);
      f413_ctrl_stop_omega_profile();
      goto restore_turn_control;
    }
  }

  f413_ctrl_stop_omega_profile();
  f413_path_run_distance_cursor_reset(
      &g_f413_path_run_distance_cursor, f413_ctrl_get_distance());
  if (F413_MOTION_ENABLED(F413_MOTION_CHAINED_OFFSET_WALL_END) &&
      (next_turn != NULL) && f413_run_features_wall_end_correction_enabled() &&
      !f413_run_features_test_mode_run())
  {
    reason = f413_path_run_drive_chained_offsets(turn, next_turn,
        dist_wall_end_mm, speed_now_mm_s, guard, straight_trace_flags,
        next_entry_consumed);
    goto restore_turn_control;
  }
  if (F413_MOTION_ENABLED(F413_MOTION_CHAINED_FRONT_ENTRY) &&
      (next_turn != NULL) && next_turn->front_wall_entry &&
      (next_turn->dist_in_mm > 0.0f) &&
      f413_run_features_front_wall_correction_enabled() &&
      !f413_run_features_test_mode_run())
  {
    const float front_target_mm =
        f413_path_run_front_target_mm(next_turn);
    if (front_target_mm > 0.0f)
    {
      reason = f413_path_run_drive_chained_front_exit(turn, front_target_mm,
          speed_now_mm_s, guard, straight_trace_flags, next_entry_consumed);
      goto restore_turn_control;
    }
  }
  /* A short connector cannot establish a new side-wall reference. */
  if (turn->large_turn && (next_turn != NULL) && next_turn->large_turn &&
      !f413_run_features_get().bounded_wall_end &&
      f413_run_features_wall_end_correction_enabled() &&
      (turn->dist_out_mm > 0.0f))
  {
    bool wall_end_found = false;

    reason = f413_path_run_drive_wallend_segment(turn->dist_out_mm,
                                                 turn->velocity_mm_s,
                                                 speed_now_mm_s,
                                                 guard,
                                                 straight_trace_flags,
                                                 &wall_end_found);
    if ((reason == F413_RUN_SESSION_ABORT_NONE) && wall_end_found &&
        (dist_wall_end_mm > 0.0f))
    {
      reason = f413_path_run_drive_segment_no_wall(dist_wall_end_mm,
                                                   turn->velocity_mm_s,
                                                   speed_now_mm_s,
                                                   guard,
                                                   straight_trace_flags);
    }
    goto restore_turn_control;
  }
  if (turn->wall_control_offsets)
  {
    reason = f413_path_run_drive_segment(turn->dist_out_mm,
                                       turn->velocity_mm_s,
                                       speed_now_mm_s,
                                       guard,
                                       straight_trace_flags);
  }
  else
  {
    reason = f413_path_run_drive_segment_no_wall(turn->dist_out_mm,
                                             turn->velocity_mm_s,
                                             speed_now_mm_s,
                                             guard,
                                             straight_trace_flags);
  }
restore_turn_control:
  if (short_wall_end)
  {
    f413_wall_runtime_chained_monitor_end();
  }
  f413_ctrl_set_mode4_180_turn(false);
  return reason;
}

static f413_path_wall_policy_t f413_path_run_wall_policy(void)
{
  if (!f413_run_features_wall_end_correction_enabled()) return F413_PATH_WALL_OFF;
  return f413_run_features_get().bounded_wall_end ?
      F413_PATH_WALL_BOUNDED : F413_PATH_WALL_LEGACY;
}

/* The edge reference is the distance still to travel at the optical
 * crossing, before the calibrated entry. A small turn has a further
 * half-cell already included in the straight. Never add it a second time. */
static f413_run_session_abort_reason_t f413_path_run_straight_with_edge(
    float straight_mm, uint16_t next_code, const ShortestRunModeParams_t* params,
    const f413_path_run_prepared_linear_t* prepared, float* speed_now_mm_s,
    f413_run_session_guard_t* guard, uint16_t trace_flags)
{
  const bool small = f413_path_run_is_small_turn_code(next_code);
  const bool right = next_code == NF_LEGACY_PATH_SMALL_RIGHT_90 ||
                     next_code == NF_LEGACY_PATH_LARGE_RIGHT_90 ||
                     next_code == NF_LEGACY_PATH_LARGE_RIGHT_180;
  const bool half_turn = f413_path_run_is_half_turn(next_code);
  float entry = small ? params->dist_offset_in :
      (half_turn ? params->dist_l_turn_in_180 : params->dist_l_turn_in_90);
  const f413_edge_kind_t kind = small ? F413_EDGE_SMALL_90 :
      (half_turn ? F413_EDGE_LARGE_180 : F413_EDGE_LARGE_90);
  const float boundary = g_f413_path_run_distance_cursor.endpoint_mm + straight_mm -
                         (small ? (float)DIST_HALF_SEC : 0.0f);
  f413_wall_runtime_path_edge_begin(right, boundary, kind);
  const f413_run_session_abort_reason_t reason = f413_path_run_execute_prepared_linear(
      prepared, speed_now_mm_s, guard, trace_flags, true, false, true);
  float crossing, reference;
  const f413_edge_result_t edge = f413_wall_runtime_path_edge_finish(&crossing, &reference);
  if (reason == F413_RUN_SESSION_ABORT_NONE && edge != F413_EDGE_MISS)
  {
    if (prepared->reserve_180)
    {
      /* Transfer only the unused reserve. The next entry still adds
       * its calibrated offset to the original (unshifted) boundary. */
      entry += boundary - g_f413_path_run_distance_cursor.endpoint_mm;
      g_f413_path_run_distance_cursor.endpoint_mm = boundary;
    }
    /* Consume once via the next entry. The turn core resets the cursor. */
    const float shift = f413_path_edge_shift(crossing, reference, entry);
    g_f413_path_run_distance_cursor.endpoint_mm += shift;
    f413_wall_runtime_path_edge_applied(shift);
  }
  return reason;
}

static f413_run_session_abort_reason_t f413_path_run_run_straight_steps(
    uint32_t straight_steps,
    uint16_t prev_code,
    uint16_t next_code,
    const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params,
    const f413_path_run_prepared_linear_t* prepared,
    float* speed_now_mm_s,
    f413_run_session_guard_t* guard,
    uint16_t trace_flags)
{
  const float straight_mm = (float)straight_steps * (float)DIST_HALF_SEC;
  float v_next =
      f413_path_run_next_straight_exit_velocity(next_code, mode_params, case_params);
  if (next_code == 0U && prepared != NULL && !f413_run_features_test_mode_run() &&
      F413_MOTION_ENABLED(F413_MOTION_PATH_SLOW_APPROACH) &&
      fabsf(prepared->exit_velocity_mm_s - v_next) > 0.5f)
  {
    v_next = f413_path_run_goal_entry_speed(mode_params, case_params);
  }
  f413_run_session_abort_reason_t reason;
  bool next_is_small_turn;
  bool next_is_large_turn;
  bool prev_is_small_turn;
  bool prev_is_large_turn;
  bool skip_wallend;

  if ((straight_mm <= 0.0f) || (speed_now_mm_s == NULL) ||
      (prepared == NULL) ||
      (fabsf(prepared->entry_velocity_mm_s - *speed_now_mm_s) > 0.5f) ||
      (fabsf(prepared->exit_velocity_mm_s - v_next) > 0.5f))
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }

  next_is_small_turn = f413_path_run_is_small_turn_code(next_code);
  next_is_large_turn = f413_path_run_is_large_turn_code(next_code);
  prev_is_small_turn = f413_path_run_is_small_turn_code(prev_code);
  prev_is_large_turn = f413_path_run_is_large_turn_code(prev_code);
  skip_wallend = (prev_is_large_turn && (straight_steps == 1U) &&
                  next_is_small_turn) ||
                 (prev_is_small_turn && (straight_steps == 1U) &&
                  next_is_large_turn) ||
                 !f413_run_features_wall_end_correction_enabled();

  if (f413_run_features_get().bounded_wall_end)
  {
    if (!skip_wallend && !f413_run_features_test_mode_run() &&
        (next_is_large_turn || (next_is_small_turn && straight_steps >= 2U &&
                                !f413_run_features_front_wall_correction_enabled())))
    {
      return f413_path_run_straight_with_edge(straight_mm, next_code, mode_params,
          prepared, speed_now_mm_s, guard, trace_flags);
    }
    skip_wallend = true;
  }

  if ((next_is_small_turn || next_is_large_turn) && !skip_wallend)
  {
    const float buffer_max_mm = (float)DIST_HALF_SEC;
    bool wall_end_found = false;

    if (prepared->execute_plan)
    {
      reason = f413_path_run_execute_prepared_linear(prepared,
                                                     speed_now_mm_s,
                                                     guard,
                                                     trace_flags,
                                                     true,
                                                     false, true);
      if (reason != F413_RUN_SESSION_ABORT_NONE)
      {
        return reason;
      }
    }
    reason = f413_path_run_drive_wallend_segment(buffer_max_mm,
                                                 v_next,
                                                 speed_now_mm_s,
                                                 guard,
                                                 trace_flags,
                                                 &wall_end_found);
    if (reason != F413_RUN_SESSION_ABORT_NONE)
    {
      return reason;
    }
    if (wall_end_found)
    {
      /* Only newly enabled straight-approach short hits need this offset.
       * Keep the already tuned chained turns and legacy fallback unchanged. */
      const float short_add = F413_MOTION_ENABLED(F413_MOTION_SHORT_WALL_END_ALL) &&
          f413_wall_runtime_wall_end_detected_by_short()
          ? mode_params->dist_wall_end_short_add : 0.0f;
      const float follow_dist = (next_is_small_turn ? (float)DIST_HALF_SEC : 0.0f) +
          mode_params->dist_wall_end + short_add;
      if (follow_dist > 0.0f)
      {
        /* A disappearing wall is not a reliable heading reference after detection. */
        return f413_path_run_drive_segment_no_wall(follow_dist,
                                                   v_next,
                                                   speed_now_mm_s,
                                                   guard,
                                                   trace_flags);
      }
    }
    return F413_RUN_SESSION_ABORT_NONE;
  }

  return f413_path_run_execute_prepared_linear(prepared,
                                               speed_now_mm_s,
                                               guard,
                                               trace_flags,
                                               true,
                                               false, next_code != 0U);
}

static f413_run_session_abort_reason_t f413_path_run_run_diagonal_steps(
    uint32_t diagonal_steps,
    uint16_t next_code,
    const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params,
    const f413_path_run_prepared_linear_t* prepared,
    float* speed_now_mm_s,
    f413_run_session_guard_t* guard,
    uint16_t trace_flags)
{
  const float straight_mm =
      (float)diagonal_steps * (float)DIST_D_HALF_SEC;
  float v_next;

  if ((straight_mm <= 0.0f) || (speed_now_mm_s == NULL) ||
      (prepared == NULL))
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }

  v_next = f413_path_run_next_diagonal_exit_velocity(
      next_code, mode_params, case_params,
      (f413_run_features_test_mode_run() && (next_code == 0U))
          ? *speed_now_mm_s
          : 0.0f);

  if ((fabsf(prepared->entry_velocity_mm_s - *speed_now_mm_s) > 0.5f) ||
      (fabsf(prepared->exit_velocity_mm_s - v_next) > 0.5f))
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }
  return f413_path_run_execute_prepared_linear(prepared,
                                               speed_now_mm_s,
                                               guard,
                                               trace_flags,
                                               false,
                                               true, false);
}

void f413_path_run_print_preview(void)
{
  uint16_t count = 0U;
  uint16_t limit;
  uint16_t i;

  while ((count < NIGHTFALL_F413_PATH_MAX_CODES) && (path[count] != 0U))
  {
    count++;
  }

  limit = (count > NIGHTFALL_F413_PATH_PREVIEW_MAX) ? NIGHTFALL_F413_PATH_PREVIEW_MAX : count;
  trace_printf("[RUN-TEST] solver-path codes(%u): ", (unsigned int)count);

  for (i = 0U; i < limit; i++)
  {
    uint16_t code = path[i];
    if ((code > 200U) && (code < 300U))
    {
      trace_printf("S%u", (unsigned int)(code - 200U));
    }
    else if (code == 300U)
    {
      trace_printf("s-R90");
    }
    else if (code == 400U)
    {
      trace_printf("s-L90");
    }
    else if (code == 501U || code == 502U)
    {
      trace_printf("L-R%s", (code == 501U) ? "90" : "180");
    }
    else if (code == 601U || code == 602U)
    {
      trace_printf("L-L%s", (code == 601U) ? "90" : "180");
    }
    else if ((code >= 701U) && (code <= 704U))
    {
      trace_printf("D45-%u", (unsigned int)(code - 700U));
    }
    else if ((code >= 801U) && (code <= 802U))
    {
      trace_printf("V90-%u", (unsigned int)(code - 800U));
    }
    else if ((code >= 901U) && (code <= 904U))
    {
      trace_printf("D135-%u", (unsigned int)(code - 900U));
    }
    else if (code > 1000U)
    {
      trace_printf("DS%u", (unsigned int)(code - 1000U));
    }
    else
    {
      trace_printf("%u", (unsigned int)code);
    }

    if ((i + 1U) < limit)
    {
      trace_printf(",");
    }
  }
  if (count > limit)
  {
    trace_printf(",...");
  }
  trace_printf("\r\n");
}

static f413_run_session_abort_reason_t f413_path_run_first_section(
    float first_speed_mm_s,
    float* speed_now_mm_s,
    f413_run_session_guard_t* guard,
    uint16_t trace_flags)
{
  trace_printf("[RUN-TEST] first-section distance=%.1fmm speed=0->%.1fmm/s\r\n",
               (double)DIST_FIRST_SEC,
               (double)first_speed_mm_s);
  return f413_path_run_drive_segment((float)DIST_FIRST_SEC,
                                     first_speed_mm_s,
                                     speed_now_mm_s,
                                     guard,
                                     trace_flags);
}

#define F413_PATH_RUN_SUCTION_CONTROL_LEAD_MS (20U)
#define F413_PATH_RUN_SUCTION_RAMP_FULL_SCALE_MS (1200U)
#define F413_PATH_RUN_SUCTION_RAMP_STEP_MS    (10U)

static uint32_t f413_path_run_suction_ramp_ms(uint16_t target_duty)
{
  /* Constant slew rate: 500/1000 takes 600 ms; 1000/1000 takes 1200 ms. */
  return ((uint32_t)target_duty * F413_PATH_RUN_SUCTION_RAMP_FULL_SCALE_MS + 999U) / 1000U;
}

static f413_run_session_abort_reason_t f413_path_run_start_suction(
    uint16_t target_duty,
    f413_run_session_guard_t* guard)
{
  uint32_t start_ms;
  const uint32_t ramp_ms = f413_path_run_suction_ramp_ms(target_duty);

  if ((target_duty == 0U) || (target_duty > 1000U) || !f413_hw_fan_start(1U))
  {
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  }
  start_ms = HAL_GetTick();
  /* Spread the startup impulse while keeping the original pose under control.
   * Use elapsed time so guarded waits/HAL tick rounding cannot shorten the ramp.
   */
  while (1)
  {
    uint32_t elapsed_ms;
    uint16_t duty;
    const f413_run_session_abort_reason_t reason =
        f413_run_session_wait_with_auto_step_guarded(
            F413_PATH_RUN_SUCTION_RAMP_STEP_MS, guard);
    if (reason != F413_RUN_SESSION_ABORT_NONE)
    {
      return reason;
    }
    elapsed_ms = HAL_GetTick() - start_ms;
    if (elapsed_ms > ramp_ms)
    {
      elapsed_ms = ramp_ms;
    }
    duty = (uint16_t)(((uint32_t)target_duty * elapsed_ms +
                       ramp_ms - 1U) / ramp_ms);
    if (!f413_hw_fan_set_duty(duty))
    {
      return F413_RUN_SESSION_ABORT_IMU_FAULT;
    }
    if (elapsed_ms >= ramp_ms)
    {
      return F413_RUN_SESSION_ABORT_NONE;
    }
  }
}

/* A return leg starts at the goal centre. Keep the outbound codes intact,
 * including on cancellation, so a later preview never sees a reversed path. */
static uint16_t g_return_codes[NIGHTFALL_F413_PATH_MAX_CODES];
static f413_path_run_prepared_path_t g_return_plan;

static uint16_t f413_path_run_reverse_code(uint16_t code)
{
  if (f413_path_run_is_straight_code(code) || f413_path_run_is_diagonal_code(code))
  {
    return code;
  }
  switch (code)
  {
    case NF_LEGACY_PATH_SMALL_RIGHT_90: return NF_LEGACY_PATH_SMALL_LEFT_90;
    case NF_LEGACY_PATH_SMALL_LEFT_90: return NF_LEGACY_PATH_SMALL_RIGHT_90;
    case NF_LEGACY_PATH_LARGE_RIGHT_90: return NF_LEGACY_PATH_LARGE_LEFT_90;
    case NF_LEGACY_PATH_LARGE_LEFT_90: return NF_LEGACY_PATH_LARGE_RIGHT_90;
    case NF_LEGACY_PATH_LARGE_RIGHT_180: return NF_LEGACY_PATH_LARGE_LEFT_180;
    case NF_LEGACY_PATH_LARGE_LEFT_180: return NF_LEGACY_PATH_LARGE_RIGHT_180;
    case NF_LEGACY_PATH_RIGHT_45_IN: return NF_LEGACY_PATH_LEFT_45_OUT;
    case NF_LEGACY_PATH_LEFT_45_OUT: return NF_LEGACY_PATH_RIGHT_45_IN;
    case NF_LEGACY_PATH_LEFT_45_IN: return NF_LEGACY_PATH_RIGHT_45_OUT;
    case NF_LEGACY_PATH_RIGHT_45_OUT: return NF_LEGACY_PATH_LEFT_45_IN;
    case NF_LEGACY_PATH_RIGHT_V90: return NF_LEGACY_PATH_LEFT_V90;
    case NF_LEGACY_PATH_LEFT_V90: return NF_LEGACY_PATH_RIGHT_V90;
    case NF_LEGACY_PATH_RIGHT_135_IN: return NF_LEGACY_PATH_LEFT_135_OUT;
    case NF_LEGACY_PATH_LEFT_135_OUT: return NF_LEGACY_PATH_RIGHT_135_IN;
    case NF_LEGACY_PATH_LEFT_135_IN: return NF_LEGACY_PATH_RIGHT_135_OUT;
    case NF_LEGACY_PATH_RIGHT_135_OUT: return NF_LEGACY_PATH_LEFT_135_IN;
    default: return 0U;
  }
}

static bool f413_path_run_prepare_return(const ShortestRunModeParams_t* mode_params,
                                         const ShortestRunCaseParams_t* case_params,
                                         float* start_speed)
{
  const NfLegacyPathResult route =
      nf_legacy_path_validate(path, NIGHTFALL_F413_PATH_MAX_CODES);
  if (route.status != NF_LEGACY_PATH_OK || !f413_path_run_is_straight_code(path[0]))
  {
    return false;
  }
  size_t n = route.length;
  for (size_t i = 0; i < n; ++i)
  {
    g_return_codes[i] = f413_path_run_reverse_code(path[n - 1U - i]);
    if (g_return_codes[i] == 0U) return false;
  }
  /* The runner appends a half-cell stop. Take that half-cell from the
   * reversed initial straight. Never drive the rear-wall launch offset
   * backwards beyond the centre of the start cell. */
  if (--g_return_codes[n - 1U] == NF_LEGACY_PATH_STRAIGHT_BASE) --n;
  g_return_codes[n] = 0U;
  const float limit = f413_path_run_boundary_speed(mode_params, case_params, (float)DIST_HALF_SEC);
  *start_speed = limit;
  if (n && !f413_path_run_is_straight_code(g_return_codes[0]) &&
      (!f413_path_run_turn_velocity_from_code(g_return_codes[0], mode_params, start_speed) ||
       *start_speed > limit))
  {
    return false;
  }
  if (!n)
  {
    /* Just one straight half-cell in path[]: launch and brake directly. */
    g_return_plan.count = 0U;
    g_return_plan.stop_distance_mm = (float)DIST_HALF_SEC;
    g_return_plan.slow_approach_mm = 0.0f;
    if (F413_MOTION_ENABLED(F413_MOTION_PATH_SLOW_APPROACH))
    {
      *start_speed = f413_path_run_goal_entry_speed(mode_params, case_params);
      if (*start_speed > F413_PATH_SLOW_APPROACH_MM_S)
      {
        g_return_plan.slow_approach_mm = F413_PATH_SLOW_APPROACH_MM;
      }
    }
    return isfinite(*start_speed) && *start_speed > 0.0f;
  }
  const f413_path_run_preflight_result_t result = f413_path_run_preflight_prepare(
      g_return_codes, NIGHTFALL_F413_PATH_MAX_CODES, mode_params, case_params,
      *start_speed, f413_path_run_wall_policy(), false, &g_return_plan);
  if (result.status != F413_PATH_RUN_PREFLIGHT_OK)
  {
    trace_printf("[RUN-TEST] return preflight=%u index=%lu code=%u\r\n",
                 (unsigned)result.status, (unsigned long)result.index, (unsigned)result.code);
    return false;
  }
  return f413_path_run_print_turn_profiles_before_run(mode_params, g_return_codes);
}

/* At rest the low-resolution encoder velocity can alternate between zero
 * and one count/ms. Check pose change over a window instead. */
static f413_run_session_abort_reason_t f413_path_run_wait_stationary(
    f413_run_session_guard_t* guard, bool check_heading, float target)
{
  const uint32_t start = HAL_GetTick();
  uint32_t window = start;
  float distance = f413_ctrl_get_distance();
  float angle = f413_ctrl_get_angle();
  /* A relative half-turn inherits the arrival yaw. A light touch can leave
   * the robot better aligned with the corridor than with that target. Only
   * use this second reference with continuous yaw and a cardinal endpoint.
   * Keep it unwrapped, in the same revolution as the controller target. */
  const float axis = 90.0f * roundf(target / 90.0f);
  const bool allow_axis = check_heading && f413_run_features_angle_accum_mode();
  uint32_t axis_window = start;
  float axis_distance = distance;
  float axis_angle = angle;
  while ((uint32_t)(HAL_GetTick() - start) < 400U)
  {
    const f413_run_session_abort_reason_t reason =
        f413_run_session_wait_with_auto_step_guarded(1U, guard);
    if (reason != F413_RUN_SESSION_ABORT_NONE) return reason;
    const float d = f413_ctrl_get_distance();
    const float a = f413_ctrl_get_angle();
    const uint32_t now = HAL_GetTick();
    if (!isfinite(d) || !isfinite(a)) return F413_RUN_SESSION_ABORT_IMU_FAULT;
    if (fabsf(d - distance) > 0.65f || fabsf(a - angle) > 0.8f ||
        (check_heading && fabsf(a - target) > 1.5f))
    {
      distance = d;
      angle = a;
      window = now;
    }
    else if ((uint32_t)(now - window) >= 35U)
    {
      return F413_RUN_SESSION_ABORT_NONE;
    }
    if (allow_axis)
    {
      const float rate = f413_ctrl_get_real_omega();
      if (!isfinite(rate)) return F413_RUN_SESSION_ABORT_IMU_FAULT;
      if (fabsf(a - axis) > 1.5f || fabsf(a - target) > 3.0f ||
          fabsf(rate) > 10.0f || fabsf(d - axis_distance) > 0.65f ||
          fabsf(a - axis_angle) > 0.8f)
      {
        axis_distance = d;
        axis_angle = a;
        axis_window = now;
      }
      else if ((uint32_t)(now - axis_window) >= 35U)
      {
        /* clear_angle_target() preserves the reference for straight travel.
         * Do not steer back towards the biased arrival yaw on departure. */
        f413_ctrl_set_angle_target(axis);
        return F413_RUN_SESSION_ABORT_NONE;
      }
    }
  }
  return F413_RUN_SESSION_ABORT_TIMEOUT;
}

static f413_run_session_abort_reason_t f413_path_run_turn_around(
    f413_run_session_guard_t* guard, uint16_t flags, const f413_path_run_smooth_turn_t* spin)
{
  f413_wall_runtime_control_clear();
  f413_ctrl_clear_angle_target();
  f413_ctrl_set_velocity(0.0f);
  f413_ctrl_set_omega(0.0f);
  f413_trace_log_set_mode_flags(flags | NIGHTFALL_F413_TRACE_MODE_MOTOR_COAST_FLAG);
  f413_run_session_abort_reason_t reason = f413_path_run_wait_stationary(guard, false, 0.0f);
  if (reason != F413_RUN_SESSION_ABORT_NONE) return reason;

  /* Keep the braking effort until stationary. At zero-speed yaw start,
   * release only translation I, as for a rolling turn after a straight. */
  if (F413_MOTION_ENABLED(F413_MOTION_TURN_RESET_VELOCITY_I))
  {
    f413_ctrl_set_velocity_and_reset_integral(0.0f);
  }
  const float target = f413_ctrl_get_angle() + 180.0f;
  f413_trace_log_set_mode_flags(flags | NIGHTFALL_F413_TRACE_MODE_MOTOR_REV_FLAG);
  f413_ctrl_start_omega_profile(spin->omega_peak_deg_s, spin->t_acc_s, spin->t_cruise_s);
  reason = f413_run_session_wait_with_auto_step_guarded(
      (uint32_t)ceilf(1000.0f * spin->t_total_s), guard);
  f413_ctrl_stop_omega_profile();
  if (reason != F413_RUN_SESSION_ABORT_NONE) return reason;
  /* Never attempt a large corrective turn after a stalled or blocked pivot. */
  if (!isfinite(f413_ctrl_get_angle()) || fabsf(target - f413_ctrl_get_angle()) > 15.0f)
    return F413_RUN_SESSION_ABORT_IMU_FAULT;
  f413_trace_log_set_mode_flags(flags | NIGHTFALL_F413_TRACE_MODE_MOTOR_COAST_FLAG);
  f413_ctrl_set_angle_target(target);
  reason = f413_path_run_wait_stationary(guard, true, target);
  f413_ctrl_clear_angle_target();
  return reason;
}

static f413_run_session_abort_reason_t f413_path_run_leg(
    uint8_t mode, uint16_t base_trace_flag, const uint16_t* codes,
    const f413_path_run_prepared_path_t* plan, const ShortestRunModeParams_t* mode_params,
    const ShortestRunCaseParams_t* case_params, float first_speed, bool returning,
    f413_run_session_guard_t* guard, uint16_t* last_index)
{
  f413_run_session_abort_reason_t abort_reason;
  float speed_now = 0.0f;
  bool diagonal = false;
  bool next_entry_consumed = false;
  uint16_t pi = 0U;
  uint16_t code;
  size_t prepared_linear_index = 0U;

  f413_path_run_distance_cursor_reset(
      &g_f413_path_run_distance_cursor, f413_ctrl_get_distance());

  const uint16_t forward_flags = (uint16_t)(base_trace_flag |
      NIGHTFALL_F413_TRACE_MODE_SOLVER_PATH_FLAG | NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG);
  abort_reason = returning
      ? f413_path_run_drive_segment((float)DIST_HALF_SEC, first_speed, &speed_now, guard, forward_flags)
      : f413_path_run_first_section(first_speed,
                                    &speed_now, guard, forward_flags);

  for (pi = 0U; pi < NIGHTFALL_F413_PATH_MAX_CODES; pi++)
  {
    uint16_t next_code;
    const bool skip_entry = next_entry_consumed;
    next_entry_consumed = false;

    if (abort_reason != F413_RUN_SESSION_ABORT_NONE)
    {
      break;
    }

    code = codes[pi];
    if (code == 0U)
    {
      break;
    }
    next_code = ((pi + 1U) < NIGHTFALL_F413_PATH_MAX_CODES) ? codes[pi + 1U] : 0U;

    if (f413_path_run_is_straight_code(code))
    {
      const f413_path_run_prepared_linear_t* prepared;
      uint32_t straight_steps = 0U;
      uint16_t end = pi;

      if ((prepared_linear_index >= plan->count) ||
          (plan->actions[prepared_linear_index].path_index != pi))
      {
        abort_reason = F413_RUN_SESSION_ABORT_IMU_FAULT;
        break;
      }
      prepared =
          &plan->actions[prepared_linear_index++];

      while ((end < NIGHTFALL_F413_PATH_MAX_CODES) &&
             f413_path_run_is_straight_code(codes[end]))
      {
        straight_steps +=
            (uint32_t)(codes[end] - NF_LEGACY_PATH_STRAIGHT_BASE);
        end++;
      }
      next_code = (end < NIGHTFALL_F413_PATH_MAX_CODES) ? codes[end] : 0U;
      abort_reason = f413_path_run_run_straight_steps(
          straight_steps,
          (pi > 0U) ? codes[pi - 1U] : 0U,
          next_code,
          mode_params,
          case_params,
          prepared,
          &speed_now,
          guard,
          (uint16_t)(base_trace_flag | NIGHTFALL_F413_TRACE_MODE_SOLVER_PATH_FLAG |
                     NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG));
      pi = (uint16_t)(end - 1U);
    }
    else if (f413_path_run_is_diagonal_code(code))
    {
      const f413_path_run_prepared_linear_t* prepared;
      uint32_t diagonal_steps = 0U;
      uint16_t end = pi;

      if ((prepared_linear_index >= plan->count) ||
          (plan->actions[prepared_linear_index].path_index != pi))
      {
        abort_reason = F413_RUN_SESSION_ABORT_IMU_FAULT;
        break;
      }
      prepared =
          &plan->actions[prepared_linear_index++];

      while ((end < NIGHTFALL_F413_PATH_MAX_CODES) &&
             f413_path_run_is_diagonal_code(codes[end]))
      {
        diagonal_steps +=
            (uint32_t)(codes[end] - NF_LEGACY_PATH_DIAGONAL_STRAIGHT_BASE);
        end++;
      }
      next_code = (end < NIGHTFALL_F413_PATH_MAX_CODES) ? codes[end] : 0U;
      abort_reason = f413_path_run_run_diagonal_steps(
          diagonal_steps,
          next_code,
          mode_params,
          case_params,
          prepared,
          &speed_now,
          guard,
          (uint16_t)(base_trace_flag | NIGHTFALL_F413_TRACE_MODE_SOLVER_PATH_FLAG |
                     NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG));
      pi = (uint16_t)(end - 1U);
    }
    else
    {
      f413_path_run_turn_t turn;
      f413_path_run_turn_t next_turn;

      if (f413_path_run_turn_from_code(code, mode_params, &turn))
      {
        /* Entry/exit offsets alone do not form a straight between turns. */
        turn.after_straight = (pi > 0U) &&
            (f413_path_run_is_straight_code(codes[pi - 1U]) ||
             f413_path_run_is_diagonal_code(codes[pi - 1U]));
        /* Only the immediately adjacent code shares this exit. Never look
         * through an explicit straight or diagonal straight segment. */
        const bool next_is_turn =
            f413_path_run_turn_from_code(next_code, mode_params, &next_turn);
        abort_reason = f413_path_run_wait_smooth_turn_profile(&turn,
                                                              next_is_turn ? &next_turn : NULL,
                                                              mode == 4U &&
                                                                  (code == NF_LEGACY_PATH_LARGE_RIGHT_180 ||
                                                                   code == NF_LEGACY_PATH_LARGE_LEFT_180),
                                                              skip_entry,
                                                              &next_entry_consumed,
                                                              mode_params->dist_wall_end,
                                                              &speed_now,
                                                              guard,
            (uint16_t)(base_trace_flag | NIGHTFALL_F413_TRACE_MODE_SOLVER_PATH_FLAG |
                       NIGHTFALL_F413_TRACE_MODE_MOTOR_REV_FLAG));
        if (f413_path_run_turn_enters_diagonal(code))
        {
          diagonal = true;
        }
        else if (f413_path_run_turn_exits_diagonal(code))
        {
          diagonal = false;
        }
      }
      else
      {
        trace_printf("[RUN-TEST] unsupported path code %u at [%u]\r\n",
                     (unsigned int)code, (unsigned int)pi);
        abort_reason = F413_RUN_SESSION_ABORT_IMU_FAULT;
      }
    }

    if (abort_reason != F413_RUN_SESSION_ABORT_NONE)
    {
      break;
    }

    f413_ctrl_clear_angle_target();
  }

  if ((abort_reason == F413_RUN_SESSION_ABORT_NONE) &&
      (pi >= NIGHTFALL_F413_PATH_MAX_CODES))
  {
    trace_printf("[RUN-TEST] path aborted(unterminated path)\r\n");
    abort_reason = F413_RUN_SESSION_ABORT_TIMEOUT;
  }

  if ((abort_reason == F413_RUN_SESSION_ABORT_NONE) &&
      (prepared_linear_index != plan->count))
  {
    trace_printf("[RUN-TEST] path aborted(prepared linear mismatch %lu/%lu)\r\n",
                 (unsigned long)prepared_linear_index,
                 (unsigned long)plan->count);
    abort_reason = F413_RUN_SESSION_ABORT_IMU_FAULT;
  }

  if (abort_reason == F413_RUN_SESSION_ABORT_NONE && plan->slow_approach_mm > 0.0f)
  {
    /* Same absolute distance cursor and guarded wall updates for both phases.
     * A nonzero approach avoids waiting for a stopped encoder just short of
     * the endpoint. Always release the drive command before pivot/cleanup. */
    abort_reason = f413_path_run_drive_segment(
        plan->stop_distance_mm - plan->slow_approach_mm, F413_PATH_SLOW_APPROACH_MM_S,
        &speed_now, guard, forward_flags);
    if (abort_reason == F413_RUN_SESSION_ABORT_NONE)
    {
      abort_reason = f413_path_run_drive_segment(plan->slow_approach_mm,
          F413_PATH_SLOW_APPROACH_MM_S, &speed_now, guard, forward_flags);
    }
    f413_ctrl_set_velocity(0.0f);
  }
  else if (abort_reason == F413_RUN_SESSION_ABORT_NONE)
  {
    abort_reason = f413_path_run_drive_segment_impl(
        plan->stop_distance_mm,
        0.0f,
        &speed_now,
        guard,
        (uint16_t)(base_trace_flag |
                   NIGHTFALL_F413_TRACE_MODE_SOLVER_PATH_FLAG |
                   NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG),
        !diagonal,
        diagonal,
        F413_MOTION_ENABLED(F413_MOTION_PATH_GOAL_STOP) &&
            !f413_run_features_test_mode_run(), 0.0f);
  }

  if ((abort_reason == F413_RUN_SESSION_ABORT_NONE) &&
      f413_run_features_test_mode_run())
  {
    abort_reason = f413_path_run_settle_test_stop(
        guard,
        (uint16_t)(base_trace_flag |
                   NIGHTFALL_F413_TRACE_MODE_SOLVER_PATH_FLAG |
                   NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG));
  }

  *last_index = pi;
  return abort_reason;
}

void f413_path_run_session_once(uint8_t mode,
                                uint8_t case_index,
                                uint16_t base_trace_flag,
                                const char* label)
{
  f413_run_session_abort_reason_t abort_reason = F413_RUN_SESSION_ABORT_NONE;
  f413_run_session_guard_t guard = {0};
  const ShortestRunModeParams_t* mode_params = f413_path_run_mode_params(mode);
  const ShortestRunCaseParams_t selected_case_params = f413_path_run_session_case_params(
      path, NIGHTFALL_F413_PATH_MAX_CODES, mode_params,
      f413_path_run_case_params(mode, case_index), f413_run_features_test_mode_run());
  const ShortestRunCaseParams_t* case_params = &selected_case_params;
  const float straight_velocity = f413_path_run_profile_limit(case_params->velocity_straight, 1500.0f);
  const float diagonal_velocity = f413_path_run_profile_limit(case_params->velocity_d_straight, 1000.0f);
  const float first_speed = F413_MOTION_ENABLED(F413_MOTION_PARAMETER_LIMITS)
      ? f413_path_run_boundary_speed(mode_params, case_params, (float)DIST_FIRST_SEC)
      : fminf(sqrtf(fmaxf(0.0f, 2.0f * case_params->acceleration_straight * (float)DIST_FIRST_SEC)), 1500.0f);
  f413_path_run_preflight_result_t preflight;
  uint16_t pi = 0U;
  const bool round_trip = f413_run_features_get().round_trip && !f413_run_features_test_mode_run();
  float return_speed = 0.0f;
  f413_path_run_smooth_turn_t spin = {0};

  if (f413_trace_log_auto_is_enabled())
  {
    trace_printf("[RUN-TEST] busy(auto already running)\r\n");
    return;
  }
  if (f413_hw_stop_switch_pressed())
  {
    trace_printf("[RUN-TEST] path canceled(start switch pressed)\r\n");
    return;
  }
  if (path[0] == 0U)
  {
    trace_printf("[RUN-TEST] path canceled(empty path)\r\n");
    f413_hw_show_run_failure();
    return;
  }
  preflight = f413_path_run_preflight_prepare(
      path, NIGHTFALL_F413_PATH_MAX_CODES, mode_params, case_params,
      first_speed, f413_path_run_wall_policy(),
      f413_run_features_test_mode_run(), &g_f413_path_run_prepared_path);
  if (preflight.status != F413_PATH_RUN_PREFLIGHT_OK)
  {
    trace_printf(
        "[RUN-TEST] path canceled(preflight=%u legacy=%s index=%lu code=%u)\r\n",
        (unsigned int)preflight.status,
        nf_legacy_path_status_name(preflight.legacy_status),
        (unsigned long)preflight.index,
        (unsigned int)preflight.code);
    f413_hw_show_run_failure();
    return;
  }
  trace_printf("[RUN-TEST] path session start %s mode=%u case=%u v=%.0f diag_v=%.0f omega_max=%.0f stop_mm=%.3f, press switch to abort\r\n",
               (label != NULL) ? label : "path",
               (unsigned int)mode,
               (unsigned int)case_index,
               (double)straight_velocity,
               (double)diagonal_velocity,
               (double)mode_params->turn_omega_max,
               (double)g_f413_path_run_prepared_path.stop_distance_mm);

  if (!f413_path_run_print_turn_profiles_before_run(mode_params, path))
  {
    trace_printf("[RUN-TEST] path canceled(turn profile preparation failed)\r\n");
    f413_hw_show_run_failure();
    return;
  }

  if (round_trip)
  {
    spin = f413_path_run_build_smooth_turn(180.0f, (float)ALPHA_ROTATE_90, 0.0f);
    if (!isfinite(spin.t_total_s) || spin.t_total_s <= 0.0f || spin.t_total_s > 3.0f ||
        !f413_path_run_prepare_return(mode_params, case_params, &return_speed))
    {
      trace_printf("[RUN-TEST] path canceled(return preparation failed)\r\n");
      f413_hw_show_run_failure();
      return;
    }
  }

  if (!f413_run_session_guard_prepare(&guard))
  {
    trace_printf("[RUN-TEST] path canceled(guard init fail)\r\n");
    return;
  }

  f413_wall_runtime_set_control_gains(case_params->kp_wall, case_params->kp_diagonal);
  f413_wall_runtime_set_wall_end_thresholds(mode_params->wall_end_thr_r_high,
                                            mode_params->wall_end_thr_r_low,
                                            mode_params->wall_end_thr_l_high,
                                            mode_params->wall_end_thr_l_low);
  f413_path_run_trace_on_run_start(round_trip);
  if (mode_params->fan_power > 0)
  {
    trace_printf("[RUN-TEST] suction duty=%u/1000 gains=FAN_ON hold-before-fan ramp=%lums wait=%lums\r\n",
                 (unsigned int)mode_params->fan_power,
                 (unsigned long)f413_path_run_suction_ramp_ms((uint16_t)mode_params->fan_power),
                 (unsigned long)SUCTION_FAN_STABILIZE_DELAY_MS);
    /* Defer NVM/SPI trace flushes throughout powered stationary holding. */
    f413_trace_log_set_mode_flags((uint16_t)(base_trace_flag |
                                             NIGHTFALL_F413_TRACE_MODE_SOLVER_PATH_FLAG |
                                             NIGHTFALL_F413_TRACE_MODE_MOTOR_COAST_FLAG));
    /* Calibrate with the fan off, then hold distance=0 and angle=0 at 1 kHz.
     * Do not call set_velocity(0): that would disable distance feedback.
     * Do not restart control after spinup: it would discard the starting yaw.
     */
    f413_ctrl_start();
    f413_ctrl_set_angle_target(0.0f);
    abort_reason = f413_run_session_wait_with_auto_step_guarded(
        F413_PATH_RUN_SUCTION_CONTROL_LEAD_MS, &guard);
    if (abort_reason != F413_RUN_SESSION_ABORT_NONE)
    {
      goto cleanup;
    }
    abort_reason = f413_path_run_start_suction((uint16_t)mode_params->fan_power, &guard);
    if (abort_reason != F413_RUN_SESSION_ABORT_NONE)
    {
      goto cleanup;
    }
    abort_reason = f413_run_session_wait_with_auto_step_guarded(
        (uint32_t)SUCTION_FAN_STABILIZE_DELAY_MS, &guard);
    if (abort_reason != F413_RUN_SESSION_ABORT_NONE)
    {
      goto cleanup;
    }
    /* The t0.13 angle/velocity settling gate timed out on observed startup
     * oscillation before the first section. Continue after the fixed spinup
     * wait; retain pose feedback, its original reference, and all run guards.
     */
  }
  else
  {
    f413_ctrl_start();
  }
  /* Legacy profiles switch from preparation to full rate here. */
  f413_trace_log_set_period_ms(F413_TRACE_LOG_PATH_MOTION_PERIOD_MS);
  abort_reason = f413_path_run_leg(mode, base_trace_flag, path, &g_f413_path_run_prepared_path,
                                    mode_params, case_params, first_speed, false, &guard, &pi);
  if (round_trip && abort_reason == F413_RUN_SESSION_ABORT_NONE)
  {
    abort_reason = f413_path_run_turn_around(
        &guard, base_trace_flag | NIGHTFALL_F413_TRACE_MODE_SOLVER_PATH_FLAG, &spin);
    if (abort_reason == F413_RUN_SESSION_ABORT_NONE)
    {
      abort_reason = f413_path_run_leg(mode, base_trace_flag, g_return_codes, &g_return_plan,
                                        mode_params, case_params, return_speed, true, &guard, &pi);
    }
  }

cleanup:
  /* Also restore the default after any abort during preparation. */
  f413_trace_log_set_period_ms(F413_TRACE_LOG_PATH_MOTION_PERIOD_MS);
  f413_ctrl_clear_angle_target();
  f413_ctrl_set_velocity(0.0f);
  f413_ctrl_set_omega(0.0f);
  f413_trace_log_set_mode_flags((uint16_t)(base_trace_flag |
                                           NIGHTFALL_F413_TRACE_MODE_SOLVER_PATH_FLAG |
                                           NIGHTFALL_F413_TRACE_MODE_MOTOR_COAST_FLAG));
  (void)f413_run_session_wait_with_auto_step_guarded(NIGHTFALL_F413_PATH_COAST_MS, &guard);
  f413_ctrl_stop();
  if (mode_params->fan_power > 0)
  {
    f413_hw_fan_stop();
  }
  f413_path_run_distance_cursor_invalidate(
      &g_f413_path_run_distance_cursor);
  f413_wall_runtime_reset_wall_end_thresholds();

  if (abort_reason != F413_RUN_SESSION_ABORT_NONE)
  {
    f413_trace_log_set_mode_flags((uint16_t)(base_trace_flag |
                                             NIGHTFALL_F413_TRACE_MODE_SOLVER_PATH_FLAG |
                                             f413_run_session_abort_reason_to_trace_flag(abort_reason)));
    f413_trace_log_auto_step();
  }

  f413_trace_log_set_mode_flags(0U);
  f413_path_run_trace_on_run_stop();
  f413_run_session_guard_cleanup(&guard);

  if (abort_reason != F413_RUN_SESSION_ABORT_NONE)
  {
    f413_hw_show_run_failure();
  }

  if (abort_reason == F413_RUN_SESSION_ABORT_SWITCH)
  {
    trace_printf("[RUN-TEST] path aborted by switch at code[%u]\r\n", (unsigned int)pi);
  }
  else if (abort_reason != F413_RUN_SESSION_ABORT_NONE)
  {
    trace_printf("[RUN-TEST] path aborted(%s) at code[%u]\r\n",
                 f413_run_session_abort_reason_to_text(abort_reason),
                 (unsigned int)pi);
  }
  else
  {
    trace_printf("[RUN-TEST] path end (%u codes, dist=%.0fmm, angle=%.0fdeg)\r\n",
                 (unsigned int)pi,
                 (double)f413_ctrl_get_distance(),
                 (double)f413_ctrl_get_angle());
  }
}

void f413_path_run_solver_session_once(uint16_t base_trace_flag)
{
  f413_path_run_session_once(NIGHTFALL_F413_SOLVER_MODE,
                             NIGHTFALL_F413_SOLVER_CASE,
                             base_trace_flag,
                             "solver-path");
}

void f413_path_run_custom_path_session_once(const char* label,
                                            uint8_t mode,
                                            uint8_t case_index,
                                            const uint16_t* codes,
                                            uint16_t code_count,
                                            uint16_t base_trace_flag)
{
  uint16_t i;

  if ((codes == NULL) || (code_count == 0U))
  {
    trace_printf("[OP-UI][PATH-TEST] no sequence\r\n");
    f413_hw_show_run_failure();
    return;
  }
  if (code_count >= NIGHTFALL_F413_PATH_MAX_CODES)
  {
    trace_printf("[OP-UI][PATH-TEST] too many codes(%u)\r\n", (unsigned int)code_count);
    f413_hw_show_run_failure();
    return;
  }

  trace_printf("[OP-UI][PATH-TEST] set path %s mode=%u case=%u codes=",
               label,
               (unsigned int)mode,
               (unsigned int)case_index);
  for (i = 0U; i < code_count; i++)
  {
    trace_printf("%u%s", (unsigned int)codes[i], ((i + 1U) < code_count) ? "," : "");
    path[i] = codes[i];
  }
  path[code_count] = 0U;
  trace_printf("\r\n");

  for (i = (uint16_t)(code_count + 1U); i < NIGHTFALL_F413_PATH_MAX_CODES; i++)
  {
    path[i] = 0U;
  }

  f413_path_run_session_once(mode, case_index, base_trace_flag, label);
}

#endif /* !NIGHTFALL_F413_PATH_LINEAR_PLAN_HOST_TEST */

#endif
