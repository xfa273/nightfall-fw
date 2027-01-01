/* Exercise the real session executor with the r2.1 overrides. Machine tests
 * independently check these values on the resolved r2.1 profile. */
#include "params.h"
#undef MODE2_CASE4_STRAIGHT_LIMIT_MM_S
#define MODE2_CASE4_STRAIGHT_LIMIT_MM_S 1100.0f
#undef MODE2_CASE4_CHAIN_180_ADVANCE_MM
#define MODE2_CASE4_CHAIN_180_ADVANCE_MM 3.0f
#define main chained_front_regression_main
#include "f413_chained_front_tests.c"
#undef main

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
  check_path(4, true, false, false);
  check_path(4, false, false, false);
  check_path(4, true, true, false);
  check_path(4, true, false, true);
  check_path(5, true, false, false);
  near(f413_path_run_chain_entry(6.5f, 3, 203, 602, true), 6.5f);
  near(f413_path_run_chain_entry(13, 3, 502, 601, true), 13);
  assert(!f413_path_run_mode2_case4(3, 4, false));
  puts("r2.1 path: chained L/R180, edge/fallback, separated, speed, test and case isolation PASS");
  return 0;
}
