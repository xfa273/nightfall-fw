/* Use the production r2.1 mode table in the runner with ideal odometry. */
#include "params.h"
#include "shortest_run_params.h"
#include "solver_params.h"
#define shortestRunModeParams2 r21_mode2
#define shortestRunCaseParamsMode2 r21_cases2
#include "mini_r2_1_mode2.inc"
#undef F413_MOTION_FEATURES
#define F413_MOTION_FEATURES (F413_MOTION_MODE2_CASE4_SIDE_ONLY | F413_MOTION_TURN_RESET_VELOCITY_I)
#include "../../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_mode2.c"
#define main chained_front_regression_main
#include "f413_chained_front_tests.c"
#undef main

static unsigned reset_mask;
static float reset_position[8];
void f413_ctrl_set_velocity_and_reset_integral(float v)
{
  assert(!in_core && cores < 8 && !(reset_mask & (1U << cores)));
  reset_mask |= 1U << cores;
  reset_position[cores] = position;
  f413_ctrl_set_velocity(v);
}

/* Capture dispatch before using the production executor with fake odometry. */
static f413_shortest_case_config_t selected;
void f413_mode_shortest_run_config(const f413_shortest_case_config_t* config)
{
  selected = *config;
}
void f413_mode_shortest_run_case(uint8_t m, uint8_t c)
{ (void)m; (void)c; assert(false); }
void f413_mode_shortest_run_case0_path(const char* label, uint8_t m, uint8_t c,
    const uint16_t* codes, uint16_t count)
{ (void)label; (void)m; (void)c; (void)codes; (void)count; assert(false); }
void f413_mode_shortest_run_path_config(const char* label, uint8_t m, uint8_t c,
    const uint16_t* codes, uint16_t count, const f413_run_features_t* features)
{ (void)label; (void)m; (void)c; (void)codes; (void)count; (void)features; assert(false); }

static void check_path(uint8_t selector, const uint16_t* codes, size_t count,
                       bool hit, bool test, unsigned expected_mask)
{
  reset();
  reset_mask = 0U;
  f413_mode2_run_case(selector);
  assert(selected.mode == 2 && selected.op_case == 4 && !selected.diagonal_time_plan);
  assert(selected.features.wall_control_enabled && selected.features.angle_accum_mode);
  assert(selected.features.wall_end_correction_enabled == (selector == 3));
  assert(selected.features.front_wall_correction_enabled == (selector == 3));
  selected.features.test_mode_run = test;
  f413_run_features_set(&selected.features);
  memcpy(path, codes, count * sizeof(*codes));
  wall_end_after = hit ? 10.0f : INFINITY;
  f413_path_run_session_once(selected.mode, selected.op_case, 0, selected.label);
  assert(completed == 1 && !aborted && cores == 5 && !running && !fan && !tracing);
  near(peak_profile_speed, 1100.0f);
  /* Only the first and (when preceded by 201) fifth turn follow straights. */
  assert(reset_mask == expected_mask);
  near(reset_position[0], core_start[0]);
  if (expected_mask & 0x10U) near(reset_position[4], core_start[4]);
  if (selector == 4) assert(wall_polls && !wall_end_polls && !front_reads);
  else assert(wall_end_polls);
  /* A real wall edge can end the exit early. The next entry stays 1.5 mm. */
  near(core_start[1] - core_end[0], (hit && selector == 3) ? 11.5f : 19.0f);
  near(core_start[2] - core_end[1], 2.5f);
  near(core_start[3] - core_end[2], 2.5f);
}

static void check_straight_profile(void)
{
  NfLinearLimits limits;
  NfLinearPlan plan;
  assert(f413_path_run_straight_limits(&r21_mode2, &r21_cases2[3], &limits));
  assert(f413_path_run_make_linear_plan(450, 500, 500, &limits, &plan));
  const float speed[] = {500, 700, 1100, 1100, 700, 500};
  const float accel[] = {4000, 3000, 0, -3000, -4000};
  const float distance[] = {30, 120, 150, 120, 30};
  assert(plan.phase_count == 5);
  for (size_t i = 0; i < plan.phase_count; ++i) {
    near(plan.phases[i].entry_velocity_mm_s, speed[i]);
    near(plan.phases[i].exit_velocity_mm_s, speed[i + 1]);
    near(plan.phases[i].acceleration_mm_s2, accel[i]);
    near(plan.phases[i].distance_mm, distance[i]);
  }
  /* A short straight stays in the low-speed regime. */
  assert(f413_path_run_make_linear_plan(45, 500, 500, &limits, &plan));
  assert(plan.phase_count == 2 && plan.peak_velocity_mm_s < 700);
  near(plan.phases[0].acceleration_mm_s2, 4000);
  near(plan.phases[1].acceleration_mm_s2, -4000);
}

int main(void)
{
  check_straight_profile();
  const uint16_t right[] = {202,501,602,502,602,201,300,210};
  const uint16_t left[] = {202,601,502,602,502,201,400,210};
  const uint16_t longer[] = {202,501,602,502,602,502,210};
  check_path(4, right, 8, true, false, 0x11U);
  /* Large 180 exit + half cell + small 90 entry, both directions. */
  assert(fabsf(core_start[4] - core_end[3] - 52.2f) < 0.6f);
  check_path(4, left, 8, false, false, 0x11U);
  assert(fabsf(core_start[4] - core_end[3] - 52.2f) < 0.6f);
  check_path(4, longer, 7, false, false, 0x01U);
  near(core_start[4] - core_end[3], 2.5f);
  check_path(4, right, 8, false, true, 0x11U);
  check_path(3, right, 8, false, false, 0x11U);
  check_path(3, left, 8, true, false, 0x11U);
  puts("r2.1 mode 2: shared L/R offsets, different paths, OP3 edge, OP4 side only and test PASS");
  return 0;
}
