/* Exercise the real session executor with the r2.1 overrides. Machine tests
 * independently check these values on the resolved r2.1 profile. */
#include "params.h"
#undef MODE2_CASE4_STRAIGHT_LIMIT_MM_S
#define MODE2_CASE4_STRAIGHT_LIMIT_MM_S 1100.0f
#undef MODE2_CASE4_CHAIN_180_ADVANCE_MM
#define MODE2_CASE4_CHAIN_180_ADVANCE_MM 3.0f
/* Fixed-distance triple 180: shift the first apex, then cancel the
 * shift after three reversals. Internal connectors use OUT + IN. */
#undef MODE2_CASE4_TRIPLE_SHIFT_MM
#define MODE2_CASE4_TRIPLE_SHIFT_MM 9.0f
#undef MODE2_CASE4_TRIPLE_IN_MM
#define MODE2_CASE4_TRIPLE_IN_MM 1.5f
#undef MODE2_CASE4_TRIPLE_OUT_MM
#define MODE2_CASE4_TRIPLE_OUT_MM 1.0f
#undef F413_MOTION_FEATURES
#include <stdint.h>
static uint32_t test_policy;
#define F413_MOTION_FEATURES test_policy
#include "../../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_mode2.c"
#define main chained_front_regression_main
#include "f413_chained_front_tests.c"
#undef main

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

static void check_selector(bool side_only)
{
  test_policy = side_only ? F413_MOTION_MODE2_CASE4_SIDE_ONLY : F413_MOTION_MODE2_CASE4_NO_WALL;
  reset();
  f413_mode2_run_case(4);
  assert(selected.mode == 2 && selected.op_case == 4 && !selected.diagonal_time_plan);
  assert(selected.features.wall_control_enabled == side_only &&
         !selected.features.wall_end_correction_enabled &&
         !selected.features.front_wall_correction_enabled);
  assert(selected.features.angle_accum_mode && !selected.features.test_mode_run);
  f413_run_features_set(&selected.features);
  const uint16_t codes[] = {202,501,602,502,602,201,300,300,400,300,210,0};
  memcpy(path, codes, sizeof(codes));
  wall_end_after = 1.0f;
  f413_path_run_session_once(selected.mode, selected.op_case, 0, selected.label);
  assert(completed == 1 && !aborted && cores == 8 && !running && !fan && !tracing);
  assert(wall_polls > 0 && !wall_end_polls && !front_reads);
  near(peak_profile_speed, 1100.0f);
  near(core_start[1] - core_end[0], side_only ? 18.0f : 27.0f);
  near(core_start[2] - core_end[1], side_only ? 2.5f : 26.5f);
  near(core_start[3] - core_end[2], side_only ? 2.5f : 26.5f);
  const float approach = core_start[4] - core_end[3];
  /* Ideal 1 ms odometry can run past the explicit straight by one tick. */
  assert(fabsf(approach - (side_only ? 63.2f : 72.2f)) < 0.6f);
  near(core_start[5] - core_end[4], core_start[6] - core_end[5]);
  f413_mode2_run_case(3);
  assert(selected.op_case == 4 && selected.features.wall_control_enabled &&
         selected.features.wall_end_correction_enabled &&
         selected.features.front_wall_correction_enabled && selected.features.angle_accum_mode);
  reset();
  f413_run_features_set(&selected.features);
  memcpy(path, codes, sizeof(codes));
  f413_path_run_session_once(selected.mode, selected.op_case, 0, selected.label);
  assert(completed && !aborted && wall_end_polls && front_reads);
  near(core_start[1] - core_end[0], 27.0f);
  near(core_start[2] - core_end[1], 26.5f);
  near(core_start[3] - core_end[2], 26.5f);
}

static void check_triple_bounds(void)
{
  reset();
  const uint16_t codes[] = {501,602,502,602,201,300};
  const uint16_t i = NIGHTFALL_F413_PATH_MAX_CODES - 6U;
  memcpy(&path[i], codes, sizeof(codes));
  assert(f413_path_run_triple_180_start(i));
  assert(!f413_path_run_triple_180_start(i + 1U));
  path[i + 5U] = 0U;
  assert(!f413_path_run_triple_180_start(i));
  path[i + 5U] = 300U;
  path[i + 2U] = 201U;
  assert(!f413_path_run_triple_180_start(i));
}

static void check_path(uint8_t row, bool hit, bool separate, bool test)
{
  reset();
  f413_run_features_t features = f413_run_features_get();
  features.test_mode_run = test;
  f413_run_features_set(&features);
  wall_end_after = hit ? 10.0f : INFINITY;
  unsigned i = 0;
  path[i++] = 203;
  path[i++] = 501;
  if (separate) path[i++] = 203;
  path[i++] = 602;
  path[i++] = 502;
  path[i++] = 602;
  path[i++] = 210;
  path[i++] = 501;
  path[i++] = 203;
  f413_path_run_session_once(2, row, 0, "r2.1 host");
  assert(completed == 1 && aborted == 0 && cores == 5);
  assert(!running && !fan && !tracing);
  const bool tuned = row == 4 && !test;
  if (tuned) near(peak_profile_speed, 1100.0f);
  else assert(peak_profile_speed > 1100.0f);
  for (unsigned k = 1; k <= 3; k++)
  {
    const float gap = core_start[k] - core_end[k - 1];
    if (k == 1 && separate)
    {
      assert(gap >= 20.5f + 90.0f + 6.5f - 0.01f);
      continue;
    }
    const float exit_mm = hit ? 10.0f : (k == 1 ? 20.5f : 20.0f);
    near(gap, exit_mm + (hit && tuned ? 3.5f : 6.5f));
  }
}

int main(void)
{
  check_triple_bounds();
  check_selector(false);
  check_selector(true);
  check_path(4, true, false, false);
  check_path(4, false, false, false);
  check_path(4, true, true, false);
  check_path(4, true, false, true);
  check_path(5, true, false, false);
  near(f413_path_run_chain_entry(6.5f, 3, 203, 602, true), 6.5f);
  near(f413_path_run_chain_entry(13, 3, 502, 601, true), 13);
  assert(!f413_path_run_mode2_case4(3, 4, false));
  puts("r2.1 path: no-wall and side-only OP4 triple 180, corrected OP3, chained L/R180, edge/fallback, separated, speed, test and case isolation PASS");
  return 0;
}
