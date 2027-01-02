#include "f413_wall_runtime.h"

#include <math.h>
#include <string.h>

#include "f413_control.h"
#include "f413_wall_damping.h"
#include "f413_path_edge.h"
#include "f413_run_features.h"
#include "params.h"
#include "trace.h"

#define F413_WALL_RUNTIME_END_MONITOR_MS        (4000U)
#define F413_WALL_RUNTIME_END_MONITOR_SAMPLE_MS (50U)

#define F413_WALL_RUNTIME_TRACE_FRONT_FLAG      (0x0001U)
#define F413_WALL_RUNTIME_TRACE_RIGHT_FLAG      (0x0002U)
#define F413_WALL_RUNTIME_TRACE_LEFT_FLAG       (0x0004U)
#define F413_WALL_RUNTIME_TRACE_SAT_FLAG        (0x0008U)
#define F413_WALL_RUNTIME_TRACE_END_WALL_R_FLAG (0x0010U)
#define F413_WALL_RUNTIME_TRACE_END_WALL_L_FLAG (0x0020U)
#define F413_WALL_RUNTIME_TRACE_END_R_FLAG      (0x0040U)
#define F413_WALL_RUNTIME_TRACE_END_L_FLAG      (0x0080U)
#define F413_WALL_RUNTIME_TRACE_GATE_FLAG       (0x0100U)
#define F413_WALL_RUNTIME_TRACE_CTRL_FLAG       (0x0200U)
#define F413_WALL_RUNTIME_TRACE_DERIV_V2_FLAG   (0x0400U)
#define F413_WALL_RUNTIME_TRACE_SHORT_GATE_FLAG (0x0800U)
#define F413_WALL_RUNTIME_TRACE_SHORT_R_FLAG    (0x1000U)
#define F413_WALL_RUNTIME_TRACE_SHORT_L_FLAG    (0x2000U)
#define F413_WALL_RUNTIME_TRACE_ENABLED_FLAG    (0x8000U)

#ifndef NIGHTFALL_F413_DISABLE_WALL_CONTROL
#define NIGHTFALL_F413_DISABLE_WALL_CONTROL (0U)
#endif

#define F413_WALL_RUNTIME_CTRL_MAX_DEG        (WALL_CTRL_MAX)
#define F413_WALL_RUNTIME_CTRL_LPF_ALPHA      (F413_WALL_CTRL_LPF_ALPHA)
#define F413_WALL_RUNTIME_CTRL_SLEW_DEG       (WALL_CTRL_SLEW_MAX)
#define F413_WALL_RUNTIME_CTRL_MIN_VEL_MM_S   (20.0f)
#define F413_WALL_RUNTIME_CTRL_DERIV_FALL_THR (WALL_CTRL_DERIV_FALL_THR)
#define F413_WALL_RUNTIME_CTRL_DIFF_MARGIN    (WALL_CTRL_DIFF_MARGIN)
#ifndef F413_WALL_RUNTIME_DIAGONAL_THR
#define F413_WALL_RUNTIME_DIAGONAL_THR        (WALL_DIAGONAL_THR)
#endif

typedef struct
{
  bool right_wall;
  bool left_wall;
  bool prev_right_wall;
  bool prev_left_wall;
  bool detected_r;
  bool detected_l;
  bool short_detected_r;
  bool short_detected_l;
  volatile uint16_t path_edge_trace;
  volatile uint16_t path_edge_source;
  float dist_r_mm;
  float dist_l_mm;
  int32_t deriv_r;
  int32_t deriv_l;
  int32_t detected_deriv_r;
  int32_t detected_deriv_l;
  uint16_t deriv_buf_r[F413_WALL_RUNTIME_END_DERIV_BUFFER_SAMPLES];
  uint16_t deriv_buf_l[F413_WALL_RUNTIME_END_DERIV_BUFFER_SAMPLES];
  uint32_t deriv_sum_old_r;
  uint32_t deriv_sum_new_r;
  uint32_t deriv_sum_old_l;
  uint32_t deriv_sum_new_l;
  uint32_t deriv_last_sample_sequence;
  uint8_t deriv_index;
  uint8_t deriv_fall_count_r;
  uint8_t deriv_fall_count_l;
  bool initialized;
} f413_wall_runtime_end_state_t;

#define F413_WALL_RUNTIME_SHORT_HISTORY_SIZE (8U)
typedef struct
{
  uint32_t ms;
  uint16_t r;
  uint16_t l;
} f413_wall_runtime_short_sample_t;

static struct
{
  f413_wall_runtime_short_sample_t history[F413_WALL_RUNTIME_SHORT_HISTORY_SIZE];
  uint32_t last_sequence;
  uint32_t last_ms;
  uint8_t count;
  uint8_t confirm_r;
  uint8_t confirm_l;
  bool have_sample;
  bool active;
} g_short_end;

static f413_wall_runtime_config_t g_config;
static f413_wall_runtime_end_state_t g_wall_end;
static float g_wall_ctrl_angle_deg = 0.0f;
static float g_wall_ctrl_error_lpf = 0.0f;
static float g_wall_ctrl_latest_error = 0.0f;
static bool g_wall_ctrl_active = false;
static float g_wall_ctrl_kp_deg_per_adc;
static f413_wall_damping_t g_wall_damping;
static float g_diagonal_ctrl_omega_deg_s = 0.0f;
static float g_diagonal_ctrl_kp_deg_per_adc = 0.0f;
static float g_diagonal_ctrl_thr; /* Set with the per-case gains. */
static bool g_diagonal_ctrl_active = false;
static bool g_wall_end_gate_active = false;
static struct {
  f413_path_edge_t samples;
  float boundary_mm;
  bool right, active;
  f413_edge_kind_t kind;
} g_path_edge;
static uint16_t g_wall_end_thr_r_high;
static uint16_t g_wall_end_thr_r_low;
static uint16_t g_wall_end_thr_l_high;
static uint16_t g_wall_end_thr_l_low;

static bool f413_wall_runtime_read_snapshot(f413_wall_sensor_snapshot_t* wall)
{
  return (g_config.read_wall_snapshot != NULL) && g_config.read_wall_snapshot(wall);
}

static void f413_wall_runtime_delay(uint32_t ms)
{
  if (g_config.delay_ms != NULL)
  {
    g_config.delay_ms(ms);
  }
}

static uint32_t f413_wall_runtime_tick(void)
{
  if (g_config.get_tick_ms != NULL)
  {
    return g_config.get_tick_ms();
  }
  return 0U;
}

static uint32_t f413_wall_runtime_monitor_ms(void)
{
  return (g_config.monitor_ms != 0U) ? g_config.monitor_ms : F413_WALL_RUNTIME_END_MONITOR_MS;
}

static uint32_t f413_wall_runtime_monitor_sample_ms(void)
{
  return (g_config.monitor_sample_ms != 0U)
             ? g_config.monitor_sample_ms
             : F413_WALL_RUNTIME_END_MONITOR_SAMPLE_MS;
}

static int32_t f413_wall_runtime_scale_float(float value, float scale)
{
  float scaled;

  if (scale == 0.0f)
  {
    return 0;
  }
  scaled = value / scale;
  if (scaled > 2147483000.0f)
  {
    return 2147483000L;
  }
  if (scaled < -2147483000.0f)
  {
    return -2147483000L;
  }
  return (int32_t)lrintf(scaled);
}

static bool f413_wall_runtime_gate_on(uint16_t mode_flags)
{
  (void)mode_flags;
  return g_wall_end_gate_active;
}

static uint16_t f413_wall_runtime_end_sample_value(int32_t value)
{
  if (value <= 0)
  {
    return 0U;
  }
  if (value >= 65535)
  {
    return 65535U;
  }
  return (uint16_t)value;
}

static void f413_wall_runtime_short_history_invalidate(void)
{
  g_short_end.count = 0U;
  g_short_end.confirm_r = 0U;
  g_short_end.confirm_l = 0U;
}

/* A poll is not a sensor update. Use distinct sample sequences and elapsed
 * time, not a fixed number of foreground calls, for the four-ms baseline. */
static void f413_wall_runtime_short_update(const f413_wall_sensor_snapshot_t* wall)
{
  const uint32_t now = f413_wall_runtime_tick();
  const uint32_t gap = now - g_short_end.last_ms;
  float past_r = 0.0f;
  float past_l = 0.0f;
  bool have_past = false;

  if ((wall == NULL) || wall->saturated || (g_config.get_tick_ms == NULL))
  {
    f413_wall_runtime_short_history_invalidate();
    return;
  }
  if (g_short_end.have_sample)
  {
    if (gap > F413_WALL_RUNTIME_SHORT_MAX_SAMPLE_GAP_MS)
    {
      f413_wall_runtime_short_history_invalidate();
    }
    if ((wall->sample_sequence == g_short_end.last_sequence) || (gap == 0U))
    {
      return;
    }
  }
  g_short_end.have_sample = true;
  g_short_end.last_sequence = wall->sample_sequence;
  g_short_end.last_ms = now;
  if (g_short_end.count == F413_WALL_RUNTIME_SHORT_HISTORY_SIZE)
  {
    memmove(&g_short_end.history[0], &g_short_end.history[1],
            (F413_WALL_RUNTIME_SHORT_HISTORY_SIZE - 1U) * sizeof(g_short_end.history[0]));
    g_short_end.count--;
  }
  g_short_end.history[g_short_end.count++] = (f413_wall_runtime_short_sample_t){
      now, f413_wall_runtime_end_sample_value(wall->r_delta),
      f413_wall_runtime_end_sample_value(wall->l_delta)};

  for (uint8_t i = 1U; i < g_short_end.count; i++)
  {
    const f413_wall_runtime_short_sample_t* old = &g_short_end.history[i - 1U];
    const f413_wall_runtime_short_sample_t* recent = &g_short_end.history[i];
    const uint32_t old_age = now - old->ms;
    const uint32_t recent_age = now - recent->ms;
    if ((old_age >= F413_WALL_RUNTIME_SHORT_WINDOW_MS) &&
        (recent_age <= F413_WALL_RUNTIME_SHORT_WINDOW_MS))
    {
      /* Interpolate only between fresh adjacent observations; no extrapolation
       * across missing updates. Unsigned ages also handle HAL tick wrap. */
      const float fraction = (float)(old_age - F413_WALL_RUNTIME_SHORT_WINDOW_MS) /
                             (float)(old_age - recent_age);
      past_r = (float)old->r + fraction * ((float)recent->r - (float)old->r);
      past_l = (float)old->l + fraction * ((float)recent->l - (float)old->l);
      have_past = true;
      break;
    }
  }
  if (!g_short_end.active || !have_past)
  {
    g_short_end.confirm_r = 0U;
    g_short_end.confirm_l = 0U;
    return;
  }

  const bool fall_r = (past_r >= F413_WALL_RUNTIME_SHORT_PRESENT_ADC) &&
      (past_r - (float)wall->r_delta > F413_WALL_RUNTIME_SHORT_DROP_ADC);
  const bool fall_l = (past_l >= F413_WALL_RUNTIME_SHORT_PRESENT_ADC) &&
      (past_l - (float)wall->l_delta > F413_WALL_RUNTIME_SHORT_DROP_ADC);
  g_short_end.confirm_r = fall_r ? (uint8_t)(g_short_end.confirm_r + 1U) : 0U;
  g_short_end.confirm_l = fall_l ? (uint8_t)(g_short_end.confirm_l + 1U) : 0U;
  if (g_short_end.confirm_r >= F413_WALL_RUNTIME_SHORT_CONFIRM_SAMPLES)
  {
    g_short_end.confirm_r = F413_WALL_RUNTIME_SHORT_CONFIRM_SAMPLES;
    if (!g_wall_end.detected_r)
    {
      g_wall_end.detected_r = g_wall_end.short_detected_r = true;
      g_wall_end.right_wall = g_wall_end.prev_right_wall = false;
      g_wall_end.dist_r_mm = f413_ctrl_get_distance();
      /* Retain the existing long-window field meaning; method has its own bit. */
      g_wall_end.detected_deriv_r = g_wall_end.deriv_r;
    }
  }
  if (g_short_end.confirm_l >= F413_WALL_RUNTIME_SHORT_CONFIRM_SAMPLES)
  {
    g_short_end.confirm_l = F413_WALL_RUNTIME_SHORT_CONFIRM_SAMPLES;
    if (!g_wall_end.detected_l)
    {
      g_wall_end.detected_l = g_wall_end.short_detected_l = true;
      g_wall_end.left_wall = g_wall_end.prev_left_wall = false;
      g_wall_end.dist_l_mm = f413_ctrl_get_distance();
      g_wall_end.detected_deriv_l = g_wall_end.deriv_l;
    }
  }
}

void f413_wall_runtime_chained_prepare_begin(void)
{
  memset(&g_short_end, 0, sizeof(g_short_end));
}

void f413_wall_runtime_chained_prepare_sample(void)
{
  f413_wall_sensor_snapshot_t wall;
  if (!f413_wall_runtime_read_snapshot(&wall))
  {
    f413_wall_runtime_short_history_invalidate();
    return;
  }
  f413_wall_runtime_short_update(&wall);
}

void f413_wall_runtime_chained_monitor_begin(void)
{
  /* Clear the preceding event, not the short history prepared in the turn.
   * No confirmation observed with correction disabled may count in this gate. */
  memset(&g_wall_end, 0, sizeof(g_wall_end));
  g_wall_end_gate_active = false;
  g_short_end.confirm_r = g_short_end.confirm_l = 0U;
  g_short_end.active = true;
}

void f413_wall_runtime_chained_monitor_end(void)
{
  g_short_end.active = false;
  f413_wall_runtime_short_history_invalidate();
}

static void f413_wall_runtime_end_deriv_reset(const f413_wall_sensor_snapshot_t* wall)
{
  uint16_t r;
  uint16_t l;
  uint32_t i;

  if (wall == NULL)
  {
    return;
  }

  r = f413_wall_runtime_end_sample_value(wall->r_delta);
  l = f413_wall_runtime_end_sample_value(wall->l_delta);
  for (i = 0U; i < F413_WALL_RUNTIME_END_DERIV_BUFFER_SAMPLES; i++)
  {
    g_wall_end.deriv_buf_r[i] = r;
    g_wall_end.deriv_buf_l[i] = l;
  }
  g_wall_end.deriv_sum_old_r =
      F413_WALL_RUNTIME_END_DERIV_WINDOW_SAMPLES * (uint32_t)r;
  g_wall_end.deriv_sum_new_r =
      F413_WALL_RUNTIME_END_DERIV_WINDOW_SAMPLES * (uint32_t)r;
  g_wall_end.deriv_sum_old_l =
      F413_WALL_RUNTIME_END_DERIV_WINDOW_SAMPLES * (uint32_t)l;
  g_wall_end.deriv_sum_new_l =
      F413_WALL_RUNTIME_END_DERIV_WINDOW_SAMPLES * (uint32_t)l;
  g_wall_end.deriv_last_sample_sequence = wall->sample_sequence;
  g_wall_end.deriv_index = 0U;
  g_wall_end.deriv_r = 0;
  g_wall_end.deriv_l = 0;
}

static bool f413_wall_runtime_end_deriv_update(const f413_wall_sensor_snapshot_t* wall)
{
  uint8_t index;
  uint8_t move_index;
  uint16_t r;
  uint16_t l;
  uint16_t drop_r;
  uint16_t move_r;
  uint16_t drop_l;
  uint16_t move_l;
  int32_t diff_r;
  int32_t diff_l;

  if ((wall == NULL) ||
      (wall->sample_sequence == g_wall_end.deriv_last_sample_sequence))
  {
    return false;
  }

  index = g_wall_end.deriv_index;
  move_index = (uint8_t)(((uint32_t)index +
                          F413_WALL_RUNTIME_END_DERIV_WINDOW_SAMPLES) %
                         F413_WALL_RUNTIME_END_DERIV_BUFFER_SAMPLES);
  r = f413_wall_runtime_end_sample_value(wall->r_delta);
  l = f413_wall_runtime_end_sample_value(wall->l_delta);

  drop_r = g_wall_end.deriv_buf_r[index];
  move_r = g_wall_end.deriv_buf_r[move_index];
  g_wall_end.deriv_sum_old_r =
      g_wall_end.deriv_sum_old_r - (uint32_t)drop_r + (uint32_t)move_r;
  g_wall_end.deriv_sum_new_r =
      g_wall_end.deriv_sum_new_r - (uint32_t)move_r + (uint32_t)r;

  drop_l = g_wall_end.deriv_buf_l[index];
  move_l = g_wall_end.deriv_buf_l[move_index];
  g_wall_end.deriv_sum_old_l =
      g_wall_end.deriv_sum_old_l - (uint32_t)drop_l + (uint32_t)move_l;
  g_wall_end.deriv_sum_new_l =
      g_wall_end.deriv_sum_new_l - (uint32_t)move_l + (uint32_t)l;

  g_wall_end.deriv_buf_r[index] = r;
  g_wall_end.deriv_buf_l[index] = l;
  g_wall_end.deriv_index =
      (uint8_t)(((uint32_t)index + 1U) %
                F413_WALL_RUNTIME_END_DERIV_BUFFER_SAMPLES);
  g_wall_end.deriv_last_sample_sequence = wall->sample_sequence;

  diff_r = (int32_t)g_wall_end.deriv_sum_new_r -
           (int32_t)g_wall_end.deriv_sum_old_r;
  diff_l = (int32_t)g_wall_end.deriv_sum_new_l -
           (int32_t)g_wall_end.deriv_sum_old_l;
  g_wall_end.deriv_r = diff_r / F413_WALL_RUNTIME_END_DERIV_DIVISOR;
  g_wall_end.deriv_l = diff_l / F413_WALL_RUNTIME_END_DERIV_DIVISOR;
  return true;
}

static void f413_wall_runtime_end_reset_from_snapshot(const f413_wall_sensor_snapshot_t* wall)
{
  memset(&g_wall_end, 0, sizeof(g_wall_end));
  if (wall == NULL)
  {
    return;
  }

  g_wall_end.right_wall = wall->r_delta > g_wall_end_thr_r_high;
  g_wall_end.left_wall = wall->l_delta > g_wall_end_thr_l_high;
  g_wall_end.prev_right_wall = g_wall_end.right_wall;
  g_wall_end.prev_left_wall = g_wall_end.left_wall;
  f413_wall_runtime_end_deriv_reset(wall);
  g_wall_end.initialized = true;
}

static void f413_wall_runtime_end_update(const f413_wall_sensor_snapshot_t* wall, bool gate_on)
{
  bool right_wall;
  bool left_wall;
  bool deriv_updated;

  if (wall == NULL)
  {
    return;
  }
  if (!g_wall_end.initialized)
  {
    f413_wall_runtime_end_reset_from_snapshot(wall);
  }

  deriv_updated = f413_wall_runtime_end_deriv_update(wall);

  right_wall = g_wall_end.right_wall;
  left_wall = g_wall_end.left_wall;

  if (right_wall)
  {
    if (wall->r_delta < g_wall_end_thr_r_low)
    {
      right_wall = false;
    }
  }
  else if (wall->r_delta > g_wall_end_thr_r_high)
  {
    right_wall = true;
  }

  if (left_wall)
  {
    if (wall->l_delta < g_wall_end_thr_l_low)
    {
      left_wall = false;
    }
  }
  else if (wall->l_delta > g_wall_end_thr_l_high)
  {
    left_wall = true;
  }

  if (deriv_updated &&
      right_wall &&
      (g_wall_end.deriv_r < -(int32_t)WALL_END_DERIV_FALL_THR))
  {
    if (g_wall_end.deriv_fall_count_r < 255U)
    {
      g_wall_end.deriv_fall_count_r++;
    }
  }
  else if (deriv_updated)
  {
    g_wall_end.deriv_fall_count_r = 0U;
  }

  if (deriv_updated &&
      left_wall &&
      (g_wall_end.deriv_l < -(int32_t)WALL_END_DERIV_FALL_THR))
  {
    if (g_wall_end.deriv_fall_count_l < 255U)
    {
      g_wall_end.deriv_fall_count_l++;
    }
  }
  else if (deriv_updated)
  {
    g_wall_end.deriv_fall_count_l = 0U;
  }

  if (g_wall_end.deriv_fall_count_r >=
      F413_WALL_RUNTIME_END_DERIV_CONFIRM_SAMPLES)
  {
    right_wall = false;
    g_wall_end.deriv_fall_count_r = 0U;
  }
  if (g_wall_end.deriv_fall_count_l >=
      F413_WALL_RUNTIME_END_DERIV_CONFIRM_SAMPLES)
  {
    left_wall = false;
    g_wall_end.deriv_fall_count_l = 0U;
  }

  if (g_wall_end.prev_right_wall && !right_wall && gate_on && !g_wall_end.detected_r)
  {
    g_wall_end.detected_r = true;
    g_wall_end.dist_r_mm = f413_ctrl_get_distance();
    g_wall_end.detected_deriv_r = g_wall_end.deriv_r;
  }
  if (g_wall_end.prev_left_wall && !left_wall && gate_on && !g_wall_end.detected_l)
  {
    g_wall_end.detected_l = true;
    g_wall_end.dist_l_mm = f413_ctrl_get_distance();
    g_wall_end.detected_deriv_l = g_wall_end.deriv_l;
  }

  g_wall_end.right_wall = right_wall;
  g_wall_end.left_wall = left_wall;
  g_wall_end.prev_right_wall = right_wall;
  g_wall_end.prev_left_wall = left_wall;
}

/* Every existing wall-end gate uses the same detector. Merely polling wall
 * control must not arm correction, or carry confirmations into a later gate. */
static void f413_wall_runtime_update_wall_end(const f413_wall_sensor_snapshot_t* wall,
                                              bool gate_on)
{
  const bool opening_gate = gate_on && !g_wall_end_gate_active;
  g_wall_end_gate_active = gate_on;
  f413_wall_runtime_end_update(wall, gate_on);
  if (F413_MOTION_ENABLED(F413_MOTION_SHORT_WALL_END_ALL))
  {
    if (!f413_run_features_wall_end_correction_enabled() ||
        f413_run_features_test_mode_run())
    {
      f413_wall_runtime_chained_monitor_end();
      return;
    }
    if (opening_gate || !gate_on)
    {
      g_short_end.confirm_r = g_short_end.confirm_l = 0U;
    }
    g_short_end.active = gate_on;
    /* Unarmed straight observations prepare the baseline, never a hit. */
    f413_wall_runtime_short_update(wall);
    return;
  }
  if (g_short_end.active && gate_on)
  {
    f413_wall_runtime_short_update(wall);
  }
}

static void f413_wall_runtime_control_reset(void)
{
  g_wall_ctrl_angle_deg = 0.0f;
  g_wall_ctrl_error_lpf = 0.0f;
  g_wall_damping.valid = false;
  g_wall_ctrl_latest_error = 0.0f;
  g_wall_ctrl_active = false;
}

static void f413_wall_runtime_diagonal_reset(void)
{
  g_diagonal_ctrl_omega_deg_s = 0.0f;
  g_diagonal_ctrl_active = false;
}

static bool f413_wall_runtime_control_wall_present(int32_t delta,
                                                   uint16_t base,
                                                   int32_t deriv)
{
  int32_t threshold = (int32_t)base;

  if (deriv < -(int32_t)F413_WALL_RUNTIME_CTRL_DERIV_FALL_THR)
  {
    threshold += F413_WALL_RUNTIME_CTRL_DIFF_MARGIN;
  }
  return delta > threshold;
}

static void f413_wall_runtime_apply_heading_correction(bool straight_gate,
                                                       bool diagonal_gate)
{
  float control_deg_s = 0.0f;

  if (straight_gate && g_wall_ctrl_active &&
      f413_run_features_wall_control_enabled() &&
      !f413_run_features_test_mode_run())
  {
    control_deg_s += g_wall_ctrl_angle_deg;
  }
  if (diagonal_gate && g_diagonal_ctrl_active)
  {
    control_deg_s += g_diagonal_ctrl_omega_deg_s;
  }

  f413_ctrl_set_heading_omega_correction(-control_deg_s);
}

static void f413_wall_runtime_diagonal_update(const f413_wall_sensor_snapshot_t* wall,
                                              bool gate_on)
{
  float diag_control = 0.0f;

  if ((wall == NULL) || !gate_on || wall->saturated ||
      (fabsf(f413_ctrl_get_target_velocity()) < F413_WALL_RUNTIME_CTRL_MIN_VEL_MM_S) ||
      (g_diagonal_ctrl_kp_deg_per_adc == 0.0f))
  {
    f413_wall_runtime_diagonal_reset();
    return;
  }

  if ((wall->fr_delta > g_diagonal_ctrl_thr) && (wall->fl_delta > g_diagonal_ctrl_thr))
  {
    if (wall->fr_delta > wall->fl_delta)
    {
      diag_control = -g_diagonal_ctrl_kp_deg_per_adc *
                     (float)(wall->fr_delta - wall->fl_delta);
    }
    else
    {
      diag_control = g_diagonal_ctrl_kp_deg_per_adc *
                     (float)(wall->fl_delta - wall->fr_delta);
    }
  }
  else if (wall->fr_delta > g_diagonal_ctrl_thr)
  {
    diag_control = -g_diagonal_ctrl_kp_deg_per_adc * (float)wall->fr_delta;
  }
  else if (wall->fl_delta > g_diagonal_ctrl_thr)
  {
    diag_control = g_diagonal_ctrl_kp_deg_per_adc * (float)wall->fl_delta;
  }

  g_diagonal_ctrl_omega_deg_s = diag_control;
  g_diagonal_ctrl_active = (diag_control != 0.0f);
}

static void f413_wall_runtime_control_update(const f413_wall_sensor_snapshot_t* wall, bool gate_on,
                                             float remaining_mm, float target_angle_deg)
{
  float wall_error = 0.0f;
  float target_deg;
  float delta;
  bool right_wall;
  bool left_wall;

#if (NIGHTFALL_F413_DISABLE_WALL_CONTROL != 0U)
  (void)wall;
  (void)gate_on;
  (void)remaining_mm;
  (void)target_angle_deg;
  f413_wall_runtime_control_reset();
  return;
#else
  if ((wall == NULL) || !gate_on || wall->saturated ||
      (fabsf(f413_ctrl_get_target_velocity()) < F413_WALL_RUNTIME_CTRL_MIN_VEL_MM_S))
  {
    f413_wall_runtime_control_reset();
    return;
  }

  right_wall = f413_wall_runtime_control_wall_present(wall->r_delta,
                                                      WALL_BASE_R,
                                                      g_wall_end.deriv_r);
  left_wall = f413_wall_runtime_control_wall_present(wall->l_delta,
                                                     WALL_BASE_L,
                                                     g_wall_end.deriv_l);

  if (right_wall && left_wall)
  {
    uint16_t base_l;
    uint16_t base_r;

    f413_wall_sensor_get_control_base(&base_l, &base_r, NULL);
    wall_error = (float)(wall->l_delta - (int32_t)base_l) -
                 (float)(wall->r_delta - (int32_t)base_r);
    g_wall_ctrl_latest_error = wall_error;
  }
  else if (right_wall && !left_wall)
  {
    uint16_t base_r;

    f413_wall_sensor_get_control_base(NULL, &base_r, NULL);
    wall_error = -2.0f * (float)(wall->r_delta - (int32_t)base_r);
    g_wall_ctrl_latest_error = -1.0f * (float)(wall->r_delta - (int32_t)base_r);
  }
  else if (!right_wall && left_wall)
  {
    uint16_t base_l;

    f413_wall_sensor_get_control_base(&base_l, NULL, NULL);
    wall_error = 2.0f * (float)(wall->l_delta - (int32_t)base_l);
    g_wall_ctrl_latest_error = (float)(wall->l_delta - (int32_t)base_l);
  }
  else
  {
    wall_error = 0.0f;
    g_wall_ctrl_latest_error = 0.0f;
  }

  g_wall_ctrl_error_lpf += F413_WALL_RUNTIME_CTRL_LPF_ALPHA *
                           (wall_error - g_wall_ctrl_error_lpf);
  target_deg = g_wall_ctrl_error_lpf * g_wall_ctrl_kp_deg_per_adc;
  const float lookahead_mm = F413_WALL_CTRL_LOOKAHEAD_MM;
  if (lookahead_mm > 0.0f)
  {
    /* Require a margin on both sides before differentiating. The P path
     * still handles one wall, including the transition through a gap. */
    const float speed_mm_s = f413_ctrl_get_target_velocity();
    const bool stable_pair = right_wall && left_wall &&
        wall->l_delta > WALL_BASE_L + F413_WALL_RUNTIME_CTRL_DIFF_MARGIN &&
        wall->r_delta > WALL_BASE_R + F413_WALL_RUNTIME_CTRL_DIFF_MARGIN &&
        speed_mm_s > 0.0f && g_config.get_tick_ms != NULL;
    const float damping = f413_wall_damping_update(&g_wall_damping, f413_wall_runtime_tick(),
        wall->sample_sequence, wall->l_delta, wall->r_delta,
        stable_pair, g_wall_ctrl_kp_deg_per_adc, lookahead_mm, speed_mm_s);
    target_deg = remaining_mm >= 0.0f && (left_wall || right_wall) && g_wall_ctrl_kp_deg_per_adc > 0.0f
        ? f413_wall_approach_rate(target_deg, damping, remaining_mm, target_angle_deg, stable_pair)
        : target_deg + damping;
  }
  if (fabsf(target_deg) < WALL_CTRL_MIN)
  {
    target_deg = 0.0f;
  }
  if (target_deg > F413_WALL_RUNTIME_CTRL_MAX_DEG)
  {
    target_deg = F413_WALL_RUNTIME_CTRL_MAX_DEG;
  }
  else if (target_deg < -F413_WALL_RUNTIME_CTRL_MAX_DEG)
  {
    target_deg = -F413_WALL_RUNTIME_CTRL_MAX_DEG;
  }

  delta = target_deg - g_wall_ctrl_angle_deg;
  if (delta > F413_WALL_RUNTIME_CTRL_SLEW_DEG)
  {
    delta = F413_WALL_RUNTIME_CTRL_SLEW_DEG;
  }
  else if (delta < -F413_WALL_RUNTIME_CTRL_SLEW_DEG)
  {
    delta = -F413_WALL_RUNTIME_CTRL_SLEW_DEG;
  }

  g_wall_ctrl_angle_deg += delta;
  g_wall_ctrl_active = (target_deg != 0.0f) ||
                       (g_wall_ctrl_angle_deg != 0.0f) ||
                       (g_wall_ctrl_error_lpf != 0.0f);
#endif
}

static void f413_wall_runtime_fill_snapshot(nvm_trace_log_record_t* out,
                                            const f413_wall_sensor_snapshot_t* wall,
                                            bool gate_on)
{
  out->adc_fr = (uint16_t)wall->fr_delta;
  out->adc_r = (uint16_t)wall->r_delta;
  out->adc_fl = (uint16_t)wall->fl_delta;
  out->adc_l = (uint16_t)wall->l_delta;
  out->adc_vbat = wall->vbat_on;
  out->reserved_i32_0 = g_wall_end.deriv_r;
  out->reserved_i32_1 = g_wall_end.deriv_l;
  out->reserved_i32_2 = g_wall_end.detected_deriv_r;
  out->reserved_i32_3 = g_wall_end.detected_deriv_l;
  out->reserved_u16_0 = f413_wall_runtime_trace_flags_from_snapshot(wall, gate_on);
  const uint16_t trace = g_wall_end.path_edge_trace;
  if (trace != 0U && (g_wall_end.detected_r || g_wall_end.detected_l))
  {
    out->reserved_u16_0 |= F413_WALL_RUNTIME_TRACE_PATH_EDGE_FLAG |
                           F413_WALL_RUNTIME_TRACE_WIDE_SHIFT_FLAG;
    out->reserved_u16_0 |= g_wall_end.path_edge_source;
    out->reserved_u16_1 = trace;
  }
}

void f413_wall_runtime_config(const f413_wall_runtime_config_t* config)
{
  g_wall_damping.valid = false;
  g_wall_ctrl_kp_deg_per_adc = KP_DEFAULT;
  f413_wall_runtime_set_wall_end_thresholds(0U, 0U, 0U, 0U);
  if (config != NULL)
  {
    g_config = *config;
  }
}

void f413_wall_runtime_end_clear(void)
{
  g_path_edge.active = false;
  memset(&g_wall_end, 0, sizeof(g_wall_end));
  f413_wall_runtime_chained_prepare_begin();
  g_wall_end_gate_active = false;
}

void f413_wall_runtime_end_begin(void)
{
  if (F413_MOTION_ENABLED(F413_MOTION_SHORT_WALL_END_ALL))
  {
    f413_wall_runtime_chained_monitor_begin();
  }
  else
  {
    f413_wall_runtime_end_clear();
  }
}

void f413_wall_runtime_set_wall_end_thresholds(uint16_t right_high,
                                               uint16_t right_low,
                                               uint16_t left_high,
                                               uint16_t left_low)
{
  g_wall_end_thr_r_high = (right_high > 0U) ? right_high : WALL_END_THR_R_HIGH;
  g_wall_end_thr_r_low = (right_low > 0U) ? right_low : WALL_END_THR_R_LOW;
  g_wall_end_thr_l_high = (left_high > 0U) ? left_high : WALL_END_THR_L_HIGH;
  g_wall_end_thr_l_low = (left_low > 0U) ? left_low : WALL_END_THR_L_LOW;

  if (g_wall_end_thr_r_low > g_wall_end_thr_r_high)
  {
    g_wall_end_thr_r_low = g_wall_end_thr_r_high;
  }
  if (g_wall_end_thr_l_low > g_wall_end_thr_l_high)
  {
    g_wall_end_thr_l_low = g_wall_end_thr_l_high;
  }
  f413_wall_runtime_end_clear();
}

void f413_wall_runtime_reset_wall_end_thresholds(void)
{
  f413_wall_runtime_set_wall_end_thresholds(WALL_END_THR_R_HIGH,
                                            WALL_END_THR_R_LOW,
                                            WALL_END_THR_L_HIGH,
                                            WALL_END_THR_L_LOW);
}

void f413_wall_runtime_set_control_gains(float kp_wall, float kp_diagonal)
{
  g_wall_damping.valid = false;
  g_wall_ctrl_kp_deg_per_adc = kp_wall;
  g_diagonal_ctrl_kp_deg_per_adc = kp_diagonal;
  g_diagonal_ctrl_thr = F413_WALL_RUNTIME_DIAGONAL_THR;
}

void f413_wall_runtime_control_clear(void)
{
  g_wall_end_gate_active = false;
  f413_wall_runtime_control_reset();
  f413_wall_runtime_diagonal_reset();
  f413_wall_runtime_apply_heading_correction(false, false);
}

float f413_wall_runtime_latest_error(void)
{
  return g_wall_ctrl_latest_error;
}

void f413_wall_runtime_control_apply(bool straight_gate)
{
#if (NIGHTFALL_F413_DISABLE_WALL_CONTROL != 0U)
  (void)straight_gate;
  f413_wall_runtime_control_clear();
#else
  if (!straight_gate ||
      !f413_run_features_wall_control_enabled() ||
      f413_run_features_test_mode_run())
  {
    if (!straight_gate)
    {
      g_wall_end_gate_active = false;
    }
    f413_wall_runtime_control_reset();
    f413_wall_runtime_diagonal_reset();
  }
  else
  {
    f413_wall_runtime_diagonal_reset();
  }
  f413_wall_runtime_apply_heading_correction(straight_gate, false);
#endif
}

void f413_wall_runtime_path_edge_begin(bool right, float boundary_mm, f413_edge_kind_t kind)
{
  /* Keep the derivative samples used by steering across the phase boundary. */
  g_wall_end.path_edge_trace = 0U;
  g_wall_end.path_edge_source = 0U;
  g_wall_end.short_detected_r = g_wall_end.short_detected_l = false;
  g_wall_end.detected_r = g_wall_end.detected_l = false;
  g_wall_end.detected_deriv_r = g_wall_end.detected_deriv_l = 0;
  g_wall_end_gate_active = false;
  g_path_edge.samples = (f413_path_edge_t){0};
  g_path_edge.boundary_mm = boundary_mm;
  g_path_edge.right = right;
  g_path_edge.kind = kind;
  g_path_edge.active = isfinite(boundary_mm);
}

bool f413_wall_runtime_path_edge_ready(void)
{
  return g_path_edge.active && g_path_edge.samples.hit;
}

f413_edge_result_t f413_wall_runtime_path_edge_finish(float* crossing_mm, float* reference_mm)
{
  const bool hit = g_path_edge.active && g_path_edge.samples.hit && crossing_mm != NULL;
  if (hit)
  {
    *crossing_mm = g_path_edge.samples.crossing_mm;
    if (reference_mm != NULL)
    {
      uint16_t left, right;
      f413_wall_sensor_get_control_base(&left, &right, NULL);
      *reference_mm = f413_path_edge_reference(g_path_edge.kind, g_path_edge.right,
          g_path_edge.samples.pulse, g_path_edge.samples.peak, g_path_edge.right ? right : left);
    }
  }
  g_path_edge.active = false;
  g_wall_end_gate_active = false;
  if (!hit) return F413_EDGE_MISS;
  return g_path_edge.samples.pulse ? F413_EDGE_PULSE : F413_EDGE_WALL;
}

/* Publish the change actually made to the cursor, including a zero shift.
 * Keep it latched through the turn so the slower trace samples cannot miss it. */
void f413_wall_runtime_path_edge_applied(float shift_mm)
{
  const uint16_t trace = g_wall_end.path_edge_trace;
  if ((trace >> 8) == 255U && fabsf(shift_mm) <= F413_PATH_EDGE_LIMIT_MM)
  {
    const uint16_t shift = (uint16_t)lrintf((shift_mm + 10.0f) * 8.0f);
    g_wall_end.path_edge_trace = (uint16_t)((shift << 8) | (trace & 0xFFU));
  }
}

/* Use the steering snapshot, leaving the legacy derivative history and
 * the steering gate independent of position correction. */
static bool f413_wall_runtime_path_edge_poll(const f413_wall_sensor_snapshot_t* wall)
{
  const float remaining = g_path_edge.boundary_mm - f413_ctrl_get_distance();
  if (remaining > 45.0f || remaining < -8.0f || !isfinite(remaining)) return false;
  const bool right = g_path_edge.right;
  f413_path_edge_t* edge = &g_path_edge.samples;
  if (!edge->hit)
  {
    f413_path_edge_sample(edge, f413_wall_runtime_tick(), wall->sample_sequence,
        right ? wall->r_delta : wall->l_delta, remaining, !wall->saturated, g_path_edge.kind);
    if (edge->hit)
    {
      const float distance = g_path_edge.boundary_mm - edge->crossing_mm;
      if (edge->pulse)
        g_wall_end.path_edge_source = right ? F413_WALL_RUNTIME_TRACE_SHORT_R_FLAG :
                                              F413_WALL_RUNTIME_TRACE_SHORT_L_FLAG;
      /* Valid crossings are -6..20 mm, independent of cumulative odometry. */
      g_wall_end.path_edge_trace = (uint16_t)(0xFF00U |
          (uint16_t)lrintf((edge->crossing_mm + 8.0f) * 8.0f));
      if (right)
      {
        g_wall_end.detected_r = true;
        g_wall_end.dist_r_mm = distance;
        g_wall_end.detected_deriv_r = g_wall_end.deriv_r;
      }
      else
      {
        g_wall_end.detected_l = true;
        g_wall_end.dist_l_mm = distance;
        g_wall_end.detected_deriv_l = g_wall_end.deriv_l;
      }
    }
  }
  return true;
}

static bool f413_wall_runtime_poll_straight_internal(bool wall_control_gate,
                                                     bool wall_end_gate,
                                                     float remaining_mm, float target_angle_deg)
{
  f413_wall_sensor_snapshot_t wall;

  if (!f413_wall_runtime_read_snapshot(&wall))
  {
    g_wall_end_gate_active = false;
    if (g_path_edge.active && !g_path_edge.samples.hit)
      g_path_edge.samples = (f413_path_edge_t){0};
    f413_wall_runtime_short_history_invalidate();
    f413_wall_runtime_control_reset();
    f413_wall_runtime_apply_heading_correction(false, false);
    return false;
  }

  f413_wall_runtime_update_wall_end(&wall, wall_end_gate);
  f413_wall_runtime_control_update(&wall,
                                   wall_control_gate &&
                                   f413_run_features_wall_control_enabled() &&
                                   !f413_run_features_test_mode_run(),
                                   remaining_mm, target_angle_deg);
  f413_wall_runtime_control_apply(wall_control_gate);
  /* control_apply(false) also closes the legacy gate. Detection-only offset
   * monitoring must remain visible without enabling cardinal wall control. */
  g_wall_end_gate_active = wall_end_gate ||
      (g_path_edge.active && f413_wall_runtime_path_edge_poll(&wall));

  return wall_end_gate && (g_wall_end.detected_r || g_wall_end.detected_l);
}

void f413_wall_runtime_poll_straight(bool wall_control_gate)
{
  (void)f413_wall_runtime_poll_straight_internal(wall_control_gate, false, -1.0f, 0.0f);
}

void f413_wall_runtime_poll_approach(float remaining_mm, float target_angle_deg)
{
  (void)f413_wall_runtime_poll_straight_internal(true, false, remaining_mm, target_angle_deg);
}

bool f413_wall_runtime_poll_wall_end(bool straight_gate)
{
  return f413_wall_runtime_poll_straight_internal(straight_gate, straight_gate, -1.0f, 0.0f);
}

bool f413_wall_runtime_poll_wall_end_approach(float remaining_mm, float target_angle_deg)
{
  return f413_wall_runtime_poll_straight_internal(true, true, remaining_mm, target_angle_deg);
}

bool f413_wall_runtime_poll_wall_end_with_control(bool wall_control_gate)
{
  return f413_wall_runtime_poll_straight_internal(wall_control_gate, true, -1.0f, 0.0f);
}

void f413_wall_runtime_poll_diagonal(bool diagonal_gate)
{
  f413_wall_sensor_snapshot_t wall;

  if (diagonal_gate)
  {
    f413_wall_runtime_control_reset();
  }
  if (!f413_wall_runtime_read_snapshot(&wall))
  {
    f413_wall_runtime_diagonal_reset();
    f413_wall_runtime_apply_heading_correction(false, false);
    return;
  }

  f413_wall_runtime_diagonal_update(&wall, diagonal_gate);
  if (!diagonal_gate)
  {
    f413_wall_runtime_diagonal_reset();
  }
  f413_wall_runtime_apply_heading_correction(false, diagonal_gate);
}

bool f413_wall_runtime_wall_end_detected(float* right_dist_mm, float* left_dist_mm)
{
  if (right_dist_mm != NULL)
  {
    *right_dist_mm = g_wall_end.detected_r ? g_wall_end.dist_r_mm : -1.0f;
  }
  if (left_dist_mm != NULL)
  {
    *left_dist_mm = g_wall_end.detected_l ? g_wall_end.dist_l_mm : -1.0f;
  }
  return g_wall_end.detected_r || g_wall_end.detected_l;
}

bool f413_wall_runtime_wall_end_detected_by_short(void)
{
  return (g_wall_end.short_detected_r || g_wall_end.short_detected_l) &&
      (!g_wall_end.detected_r || g_wall_end.short_detected_r) &&
      (!g_wall_end.detected_l || g_wall_end.short_detected_l);
}

bool f413_wall_runtime_front_wall_reached(float ad_sum_threshold)
{
  f413_wall_sensor_snapshot_t wall;
  int32_t threshold;

  if (!f413_wall_runtime_read_snapshot(&wall))
  {
    return false;
  }
  if (ad_sum_threshold <= 0.0f)
  {
    threshold = WALL_BASE_FR + WALL_BASE_FL;
  }
  else
  {
    threshold = (int32_t)lrintf(ad_sum_threshold);
  }
  return wall.front_wall && ((wall.fr_delta + wall.fl_delta) >= threshold);
}

uint16_t f413_wall_runtime_trace_flags_from_snapshot(const f413_wall_sensor_snapshot_t* wall,
                                                     bool gate_on)
{
  uint16_t flags = F413_WALL_RUNTIME_TRACE_ENABLED_FLAG |
                   F413_WALL_RUNTIME_TRACE_DERIV_V2_FLAG;

  if (wall == NULL)
  {
    return flags;
  }
  if (wall->front_wall)
  {
    flags |= F413_WALL_RUNTIME_TRACE_FRONT_FLAG;
  }
  if (wall->right_wall)
  {
    flags |= F413_WALL_RUNTIME_TRACE_RIGHT_FLAG;
  }
  if (wall->left_wall)
  {
    flags |= F413_WALL_RUNTIME_TRACE_LEFT_FLAG;
  }
  if (wall->saturated)
  {
    flags |= F413_WALL_RUNTIME_TRACE_SAT_FLAG;
  }
  if (g_wall_end.right_wall)
  {
    flags |= F413_WALL_RUNTIME_TRACE_END_WALL_R_FLAG;
  }
  if (g_wall_end.left_wall)
  {
    flags |= F413_WALL_RUNTIME_TRACE_END_WALL_L_FLAG;
  }
  if (g_wall_end.detected_r)
  {
    flags |= F413_WALL_RUNTIME_TRACE_END_R_FLAG;
  }
  if (g_wall_end.detected_l)
  {
    flags |= F413_WALL_RUNTIME_TRACE_END_L_FLAG;
  }
  if (gate_on)
  {
    flags |= F413_WALL_RUNTIME_TRACE_GATE_FLAG;
  }
  if (gate_on && g_short_end.active)
  {
    flags |= F413_WALL_RUNTIME_TRACE_SHORT_GATE_FLAG;
  }
  if (g_wall_end.short_detected_r)
  {
    flags |= F413_WALL_RUNTIME_TRACE_SHORT_R_FLAG;
  }
  if (g_wall_end.short_detected_l)
  {
    flags |= F413_WALL_RUNTIME_TRACE_SHORT_L_FLAG;
  }

  if (g_wall_ctrl_active || g_diagonal_ctrl_active)
  {
    flags |= F413_WALL_RUNTIME_TRACE_CTRL_FLAG;
  }
  return flags;
}

bool f413_wall_runtime_fill_observe(nvm_trace_log_record_t* out, uint16_t mode_flags)
{
  f413_wall_sensor_snapshot_t wall;
  bool gate_on;
  int32_t dist_r_q4 = 0;
  int32_t dist_l_q4 = 0;

  if (out == NULL)
  {
    return false;
  }
  if (!f413_wall_runtime_read_snapshot(&wall))
  {
    return false;
  }

  gate_on = f413_wall_runtime_gate_on(mode_flags);

  f413_wall_runtime_fill_snapshot(out, &wall, gate_on);
  if ((out->reserved_u16_0 & F413_WALL_RUNTIME_TRACE_PATH_EDGE_FLAG) != 0U)
  {
    return true;
  }

  if (g_wall_end.detected_r)
  {
    dist_r_q4 = f413_wall_runtime_scale_float(g_wall_end.dist_r_mm, 0.25f);
  }
  if (g_wall_end.detected_l)
  {
    dist_l_q4 = f413_wall_runtime_scale_float(g_wall_end.dist_l_mm, 0.25f);
  }
  if (dist_r_q4 < 0)
  {
    dist_r_q4 = 0;
  }
  if (dist_l_q4 < 0)
  {
    dist_l_q4 = 0;
  }
  if (dist_r_q4 > 255)
  {
    dist_r_q4 = 255;
  }
  if (dist_l_q4 > 255)
  {
    dist_l_q4 = 255;
  }
  out->reserved_u16_1 = (uint16_t)(((uint16_t)dist_l_q4 << 8U) | (uint16_t)dist_r_q4);

  return true;
}

bool f413_wall_runtime_fill_snapshot_fields(nvm_trace_log_record_t* out, uint16_t mode_flags)
{
  f413_wall_sensor_snapshot_t wall;

  if (out == NULL)
  {
    return false;
  }
  if (!f413_wall_runtime_read_snapshot(&wall))
  {
    return false;
  }

  /* Drop a previous bounded observation when the slow cache predates begin. */
  if ((out->reserved_u16_0 & F413_WALL_RUNTIME_TRACE_PATH_EDGE_FLAG) != 0U)
  {
    out->reserved_u16_1 = 0U;
  }
  f413_wall_runtime_fill_snapshot(out, &wall, f413_wall_runtime_gate_on(mode_flags));
  return true;
}

void f413_wall_runtime_run_end_monitor_once(void)
{
  f413_wall_sensor_snapshot_t wall;
  uint32_t start_ms;
  uint32_t now;
  uint32_t last_print_ms;
  const uint32_t monitor_ms = f413_wall_runtime_monitor_ms();
  const uint32_t sample_ms = f413_wall_runtime_monitor_sample_ms();
  const uint32_t poll_ms = F413_MOTION_ENABLED(F413_MOTION_SHORT_WALL_END_ALL)
      ? 1U : sample_ms;

  f413_wall_runtime_end_clear();
  if (!f413_wall_runtime_read_snapshot(&wall))
  {
    trace_printf("[HW-TEST][WallEnd] FAIL(read initial)\r\n");
    return;
  }

  f413_wall_runtime_end_reset_from_snapshot(&wall);
  trace_printf("[HW-TEST][WallEnd] start %lums sample=%lums R=%ld L=%ld wallR=%u wallL=%u\r\n",
               (unsigned long)monitor_ms,
               (unsigned long)sample_ms,
               (long)wall.r_delta,
               (long)wall.l_delta,
               (unsigned int)g_wall_end.right_wall,
               (unsigned int)g_wall_end.left_wall);

  start_ms = f413_wall_runtime_tick();
  last_print_ms = start_ms;
  do
  {
    /* Keep human-readable output slow, but observe the same short window as
     * motion. The old 50ms diagnostic cadence cannot resolve a 4ms fall. */
    f413_wall_runtime_delay(poll_ms);
    now = f413_wall_runtime_tick();
    if (!f413_wall_runtime_read_snapshot(&wall))
    {
      g_wall_end_gate_active = false;
      f413_wall_runtime_chained_monitor_end();
      trace_printf("[HW-TEST][WallEnd] FAIL(read sample)\r\n");
      return;
    }

    f413_wall_runtime_update_wall_end(&wall, true);
    if (((now - last_print_ms) < sample_ms) && ((now - start_ms) < monitor_ms))
    {
      continue;
    }
    last_print_ms = now;
    trace_printf("[HW-TEST][WallEnd] t=%lu R=%ld L=%ld dR=%ld dL=%ld wallR=%u wallL=%u endR=%u endL=%u\r\n",
                 (unsigned long)(now - start_ms),
                 (long)wall.r_delta,
                 (long)wall.l_delta,
                 (long)g_wall_end.deriv_r,
                 (long)g_wall_end.deriv_l,
                 (unsigned int)g_wall_end.right_wall,
                 (unsigned int)g_wall_end.left_wall,
                 (unsigned int)g_wall_end.detected_r,
                 (unsigned int)g_wall_end.detected_l);
  } while ((now - start_ms) < monitor_ms);

  g_wall_end_gate_active = false;
  f413_wall_runtime_chained_monitor_end();
  trace_printf("[HW-TEST][WallEnd] done endR=%u distR=%.0f endL=%u distL=%.0f\r\n",
               (unsigned int)g_wall_end.detected_r,
               (double)g_wall_end.dist_r_mm,
               (unsigned int)g_wall_end.detected_l,
               (double)g_wall_end.dist_l_mm);
}
