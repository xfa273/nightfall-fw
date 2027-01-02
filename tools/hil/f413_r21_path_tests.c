/* Use the production r2.1 mode table in the runner with ideal odometry. */
#include "params.h"
#include "shortest_run_params.h"
#include "solver_params.h"
#define shortestRunModeParams2 r21_mode2
#define shortestRunCaseParamsMode2 r21_cases2
#include "mini_r2_1_mode2.inc"
#undef DIST_D_HALF_SEC
#define DIST_D_HALF_SEC (DIST_HALF_SEC * 1.4142135623730951)
#undef F413_MOTION_FEATURES
#define F413_MOTION_FEATURES (F413_MOTION_TURN_RESET_VELOCITY_I | F413_MOTION_MODE2_CASE4_RETURN | F413_MOTION_PATH_SLOW_APPROACH | F413_MOTION_PATH_HEADING_PRIORITY | F413_MOTION_MODE2_BOUNDED_WALL_END | F413_MOTION_SHARED_TURNS | F413_MOTION_MODE2_CASE6_SAVED_MAZE | F413_MOTION_FULL_SPEED_FEEDBACK | F413_MOTION_SEARCH_DISTANCE | F413_MOTION_DRIVE_VOLTAGE)
#include "../../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_mode2.c"
#define main chained_front_regression_main
#include "f413_chained_front_tests.c"
#undef main

static unsigned reset_mask;
static float reset_position[32];
void f413_ctrl_set_velocity_and_reset_integral(float v)
{
  assert(!in_core && cores < 32 && !(reset_mask & (1U << cores)));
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
  assert(selected.mode == 2 && selected.op_case == selector && !selected.diagonal_time_plan);
  assert(selected.features.wall_control_enabled && selected.features.angle_accum_mode);
  assert(selected.features.wall_end_correction_enabled && selected.features.bounded_wall_end);
  assert(selected.features.front_wall_correction_enabled);
  assert(selected.features.round_trip == (selector == 4));
  /* Keep the single-leg offset and integral assertions isolated. */
  selected.features.round_trip = false;
  selected.features.test_mode_run = test;
  f413_run_features_set(&selected.features);
  memcpy(path, codes, count * sizeof(*codes));
  edge_mask = 0;
  wall_end_after = hit ? 10.0f : INFINITY;
  f413_path_run_session_once(selected.mode, selected.op_case, 0, selected.label);
  assert(completed == 1 && !aborted && cores == 5 && !running && !fan && !tracing);
  near(peak_profile_speed, selector == 3 ? 500.0f : 1100.0f);
  /* Only the first and (when preceded by 201) fifth turn follow straights. */
  assert(reset_mask == expected_mask);
  near(reset_position[0], core_start[0]);
  if (expected_mask & 0x10U) near(reset_position[4], core_start[4]);
  assert(!wall_end_polls && !edge_open && edge_mask == (test ? 0U : 1U));
  assert(wall_polls && front_reads == (!test && expected_mask == 0x11U ? 1U : 0U));
  /* The connector retains its calibrated length, even for a legacy hit. */
  near(core_start[1] - core_end[0], 19.0f);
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

static unsigned approach_phases;
static bool interrupt_approach;
static void check_approach(float start, float end, float distance)
{
  if (end != 80) return;
  const bool rolling = (approach_phases++ % 2U) != 0;
  near(start, rolling ? 80 : 500);
  assert(fabsf(distance - (rolling ? 12 : 33)) < 0.7f);
  if (rolling && interrupt_approach) abort_exit = cores;
}

static void goal_profiles(void)
{
  static f413_path_run_prepared_path_t plan;
  const uint16_t straight[] = {201, 0};
  const uint16_t two[] = {202, 0};
  const ShortestRunCaseParams_t* cp = &r21_cases2[3];
  reset();
  near(f413_path_run_boundary_speed(&r21_mode2, cp, 45), 600);
  assert(f413_path_run_preflight_prepare(straight, 2, &r21_mode2, cp,
      500, false, false, &plan).status == F413_PATH_RUN_PREFLIGHT_OK);
  near(plan.actions[0].exit_velocity_mm_s, 500);
  near(plan.stop_distance_mm, 45);
  near(plan.slow_approach_mm, 12);
  assert(f413_path_run_preflight_prepare(straight, 2, &r21_mode2, cp,
      500, false, true, &plan).status == F413_PATH_RUN_PREFLIGHT_OK);
  near(plan.actions[0].exit_velocity_mm_s, 600);
  near(plan.slow_approach_mm, 0);
  /* With 1000 mm/s², 90 mm permits 500 -> 300 but not 500 -> 257. */
  ShortestRunCaseParams_t slow = *cp;
  slow.acceleration_straight = 1000;
  assert(f413_path_run_preflight_prepare(two, 2, &r21_mode2, &slow,
      500, false, false, &plan).status == F413_PATH_RUN_PREFLIGHT_OK);
  near(plan.actions[0].exit_velocity_mm_s, 300);
  near(plan.slow_approach_mm, 0);
  float speed = 500;
  f413_run_session_guard_t guard = {0};
  assert(f413_path_run_run_straight_steps(2, 0, 0, &r21_mode2, &slow,
      &plan.actions[0], &speed, &guard, 4) == F413_RUN_SESSION_ABORT_NONE);
  near(speed, 300);
}

static void check_reserve(uint16_t straight, uint16_t turn, float speed,
                          f413_path_wall_policy_t policy, bool test,
                          bool reserved, float expected_mm)
{
  static f413_path_run_prepared_path_t plan;
  const uint16_t codes[] = {straight, turn, 208, 0};
  assert(f413_path_run_preflight_prepare(codes, 4, &r21_mode2, &r21_cases2[3],
      speed, policy, test, &plan).status == F413_PATH_RUN_PREFLIGHT_OK);
  assert(plan.count == 2 && plan.actions[0].reserve_180 == reserved);
  assert(!plan.actions[1].reserve_180);
  const f413_path_run_prepared_linear_t* a = &plan.actions[0];
  float length = 0;
  for (size_t i = 0; i < a->phase_count; ++i) length += a->phase_distance_mm[i];
  near(length, expected_mm);
  near(a->exit_velocity_mm_s, 500);
  near(a->phase_exit_velocity_mm_s[a->phase_count - 1], 500);
}

static void entry_profiles(void)
{
  check_reserve(208, 502, 500, F413_PATH_WALL_BOUNDED, false, true, 357);
  check_reserve(208, 602, 500, F413_PATH_WALL_BOUNDED, false, true, 357);
  check_reserve(208, 502, 500, F413_PATH_WALL_OFF, false, false, 360);
  check_reserve(208, 602, 500, F413_PATH_WALL_LEGACY, false, false, 315);
  check_reserve(208, 502, 500, F413_PATH_WALL_BOUNDED, true, false, 360);
  check_reserve(208, 501, 500, F413_PATH_WALL_BOUNDED, false, false, 360);
  /* 920 -> 700 -> 500 requires 59.4 + 30 mm, leaving < 3 mm. */
  check_reserve(202, 602, 920, F413_PATH_WALL_BOUNDED, false, false, 90);
}

static unsigned heading_mask;
static float last_endpoint;
static void observe_heading(float remaining)
{
  assert(!in_core && cores < 32 && remaining >= 0);
  if (heading_mask & (1U << cores))
  {
    assert(fabsf(position + remaining - last_endpoint) < 1.2f);
  }
  else
  {
    assert(remaining > 220);
    last_endpoint = position + remaining;
    heading_mask |= 1U << cores;
  }
}

typedef enum { FRONT_MISSING, FRONT_PRESENT, FRONT_OFF } front_test_t;

static void round_trip(unsigned stop_core, bool stall, front_test_t front)
{
  const uint16_t course[] = {202,501,602,502,602,201,300,300,400,300,205,501,210,502,208,602,208,501,201,0};
  const uint16_t back[] = {201,601,208,502,208,602,210,601,205,400,300,400,400,201,502,602,502,601,201,0};
  reset();
  reset_mask = 0;
  memset(applied, 0, sizeof(applied));
  f413_mode2_run_case(4);
  assert(selected.features.round_trip && selected.features.front_wall_correction_enabled);
  if (front == FRONT_OFF) selected.features.front_wall_correction_enabled = false;
  if (front == FRONT_PRESENT)
  {
    /* Distances from the previous turn end. Extend the outbound entry
     * and shorten the return entry, leaving chained entries on odometry. */
    front_target = 81.5f;
    hit_after[3] = 1 + 45 + 7.5f + 3;
    hit_after[16] = 17.5f + 225 + 7.5f - 3;
  }
  f413_run_features_set(&selected.features);
  memcpy(path, course, sizeof(course));
  approach_phases = 0;
  edge_mask = 0;
  heading_mask = 0;
  heading_observer = observe_heading;
  profile_observer = check_approach;
  abort_core = stop_core;
  injected_abort = F413_RUN_SESSION_ABORT_SWITCH;
  stalled_spin = stall;
  f413_path_run_session_once(2, 4, 0, selected.label);
  heading_observer = NULL;
  assert(!running && !fan && !tracing && !in_core && trace_round_trip);
  assert(!wall_end_polls && wall_polls && !edge_open);
  assert(memcmp(path, course, sizeof(course)) == 0);
  assert(memcmp(g_return_codes, back, sizeof(back)) == 0);
  if (interrupt_approach)
  {
    assert(approach_phases == 2 && aborted && !completed && cores == 12);
    assert(velocity == 0);
    return;
  }
  if (stop_core || stall)
  {
    assert(aborted == 1 && completed == 0 && cores == (stall ? 13 : stop_core));
    return;
  }
  assert(completed == 1 && aborted == 0 && cores == 25);
  assert(heading_mask == ((15U << 8) | (15U << 14)));
  const unsigned all_edges = heading_mask | 1U | (1U << 13);
  /* Front priority removes just the small 90 on the long return straight. */
  assert(edge_mask == (front == FRONT_OFF ? all_edges : all_edges & ~(1U << 17)));
  if (front == FRONT_PRESENT)
  {
    assert(front_reads > 8);
    assert(fabsf(core_start[4] - core_end[3] - hit_after[3]) < 0.31f);
    assert(fabsf(core_start[17] - core_end[16] - hit_after[16]) < 0.31f);
  }
  else
  {
    assert(front_reads == (front == FRONT_OFF ? 0U : 8U));
    if (front == FRONT_MISSING)
      assert(fabsf(core_start[17] - core_end[16] - 250.0f) < 0.31f);
  }
  assert(approach_phases == 4);
  assert(reset_mask & (1U << 12));
  near(reset_position[12], core_start[12]);
  near(core_yaw[12], 180);
  near(core_start[12], core_end[12]);
  for (unsigned i = 0; i < 12; ++i) near(core_yaw[i], -core_yaw[24 - i]);
  /* Consecutive small turns consume the shared exit + entry in either
   * direction. Allow a single 1 ms tick at 300 mm/s for the handover. */
  for (unsigned i = 0; i < 3; ++i) {
    assert(fabsf(core_start[5 + i] - core_end[4 + i] - 17.9f) < 0.31f);
    assert(fabsf(core_start[18 + i] - core_end[17 + i] - 17.9f) < 0.31f);
  }
  /* Unlike the outbound rear-wall launch, the return starts at cell centre.
   * Allow one 1 ms odometry step at each velocity boundary. */
  assert(fabsf(core_start[13] - core_end[12] - (45 + 45 + 13 - (edge_observer ? 7 : 0))) < 1.0f);
  assert(fabsf(position - core_end[24] - (17.5f + 90)) < 1.0f);
  near(peak_profile_speed, 1100);
  printf("round trip: %u cores, %.1f mm, %u ms, no fan, shared trace PASS\n",
         cores, (double)position, tick);
}

static void check_pivot_settle(float target_yaw, float yaw, float rate,
                               bool accum, bool moving, bool interrupted,
                               f413_run_session_abort_reason_t expected, float reference)
{
  reset();
  f413_run_features_t features = f413_run_features_get();
  features.angle_accum_mode = accum;
  f413_run_features_set(&features);
  simulated_angle = yaw;
  simulated_omega = rate;
  simulated_target = target_yaw;
  step_velocity = moving ? 50.0f : 0.0f;
  tick = UINT32_MAX - 12U;
  const uint32_t start = tick;
  if (interrupted)
  {
    abort_entry = 1;
    injected_abort = F413_RUN_SESSION_ABORT_SWITCH;
  }
  f413_run_session_guard_t guard = {0};
  assert(f413_path_run_wait_stationary(&guard, true, target_yaw) == expected);
  near(simulated_target, reference);
  assert(tick - start == (interrupted ? 1U : expected == F413_RUN_SESSION_ABORT_NONE ? 35U : 400U));
}

static void check_contact(void)
{
  /* Measured post-pivot plateaus with ~2 degrees of arrival yaw. */
  check_pivot_settle(-88.252f, -90.264f, -0.1f, true, false, false,
                     F413_RUN_SESSION_ABORT_NONE, -90);
  check_pivot_settle(-87.706f, -89.748f, 0.2f, true, false, false,
                     F413_RUN_SESSION_ABORT_NONE, -90);
  check_pivot_settle(452, 450, 0, true, false, false, F413_RUN_SESSION_ABORT_NONE, 450);
  check_pivot_settle(178, 178, 0, true, false, false, F413_RUN_SESSION_ABORT_NONE, 178);
  check_pivot_settle(2, 0, 0, false, false, false, F413_RUN_SESSION_ABORT_TIMEOUT, 2);
  check_pivot_settle(2, 0, 11, true, false, false, F413_RUN_SESSION_ABORT_TIMEOUT, 2);
  check_pivot_settle(2, 0, 0, true, true, false, F413_RUN_SESSION_ABORT_TIMEOUT, 2);
  check_pivot_settle(2, 0, 0, true, false, true, F413_RUN_SESSION_ABORT_SWITCH, 2);
  check_pivot_settle(4, 0, 0, true, false, false, F413_RUN_SESSION_ABORT_TIMEOUT, 4);
  check_pivot_settle(4, 2, 0, true, false, false, F413_RUN_SESSION_ABORT_TIMEOUT, 4);
  puts("return pivot: contact, heading, motion, timeout, switch and tick wrap PASS");
}

static bool inject_edge(unsigned index, bool right, float boundary, float* crossing)
{
  assert(right == (index == 0 || index == 8 || index == 9 || index == 11 || index == 14));
  /* A small turn already includes the half cell after the boundary. */
  const bool half = edge_kind == F413_EDGE_LARGE_180;
  const float offset = index == 17 ? 45.0f : half && !edge_delayed ? -3.0f : 0;
  assert(fabsf(position - boundary - offset) < 1.2f);
  *crossing = half && edge_delayed ? 2.0f :
      index == 11 ? 2.875f : index == 17 ? -3 :
      index == 10 ? 9.25f : index == 14 ? 10.625f :
      (index == 9 || index == 15) ? 4.5f : 15;
  return true;
}

static void check_edge_distances(bool late, front_test_t front)
{
  float before[25];
  for (int i = 0; i < 25; ++i)
    before[i] = core_start[i] - (i ? core_end[i-1] : 0);
  /* The no-hit run must retain exit + complete straight + entry. */
  assert(fabsf(before[9] - (17.5f + 450 + 1.5f)) < 0.6f);
  assert(fabsf(before[10] - (1 + 360 + 1.5f)) < 0.6f);
  assert(fabsf(before[14] - (17.5f + 360 + 1.5f)) < 0.6f);
  assert(fabsf(before[15] - (1 + 360 + 1.5f)) < 0.6f);
  edge_delayed = late;
  edge_observer = inject_edge;
  round_trip(0, false, front);
  edge_observer = NULL;
  edge_delayed = false;
  for (int i = 0; i < 25; ++i)
  {
    const float gap = core_start[i] - (i ? core_end[i-1] : 0);
    const bool half_turn = i == 9 || i == 10 || i == 14 || i == 15;
    const float delta = !(edge_mask & (1U << i)) ? 0 :
                        half_turn && late ? 4.5f :
                        i == 11 ? 8.125f : i == 17 ? 5.0f : (i == 9 || i == 15) ? 2.0f :
                        i == 10 ? -2.75f : i == 14 ? -4.0f :
                        (i == 0 || i == 8) ? -6.0f : -7.0f;
    near(applied[i], delta);
    assert(fabsf(gap - before[i] - delta) < 0.6f);
  }
  puts("PASS: bounded wall corrections consumed once on both legs");
}

static void return_edges(void)
{
  float v;
  reset();
  for (unsigned c = 1; c <= 1099; ++c)
  {
    const uint16_t inv = f413_path_run_reverse_code(c);
    if (inv) assert(f413_path_run_reverse_code(inv) == c);
  }
  assert(f413_path_run_reverse_code(701) == 704 && f413_path_run_reverse_code(904) == 901);
  assert(f413_path_run_reverse_code(802) == 801 && f413_path_run_reverse_code(700) == 0);
  path[0] = 201;
  assert(f413_path_run_prepare_return(&r21_mode2, &r21_cases2[3], &v));
  assert(!g_return_codes[0] && v == 500 && g_return_plan.slow_approach_mm == 12);
  path[1] = 501;
  assert(f413_path_run_prepare_return(&r21_mode2, &r21_cases2[3], &v));
  assert(g_return_codes[0] == 601 && !g_return_codes[1] && v == 500);
  path[0] = 300;
  assert(!f413_path_run_prepare_return(&r21_mode2, &r21_cases2[3], &v));
  path[0] = 203;
  path[1] = 701;
  assert(!f413_path_run_prepare_return(&r21_mode2, &r21_cases2[3], &v));
  f413_run_features_reset();
  assert(!f413_run_features_get().round_trip);
}

static void check_diagonal_offsets(void)
{
  /* Both directions, one and four diagonal steps. Check the distances
   * between timed cores including the preceding exit and next entry. */
  const uint16_t codes[][16] = {
    {202,701,802,801,802,801,1001,703,204,901,1004,704,205,300,0},
    {202,702,801,802,801,802,1001,704,204,902,1004,703,205,400,0}
  };
  for (unsigned side = 0; side < 2; ++side)
  {
    reset();
    reset_mask = edge_mask = 0;
    wall_end_after = INFINITY;
    f413_mode2_run_case(7);
    f413_run_features_set(&selected.features);
    memcpy(path, codes[side], sizeof codes[side]);
    f413_path_run_session_once(2, 7, 0, selected.label);
    assert(completed == 1 && !aborted && cores == 9 && !running && !fan && !tracing);
    for (int k = 2; k <= 4; ++k)
      assert(fabsf(core_start[k] - core_end[k-1] - 37.0f) < 0.6f);
    const float step = hypotf(45, 45);
    assert(fabsf(core_start[5] - core_end[4] - (21.5f + step + 23)) < 0.6f);
    assert(fabsf(core_start[6] - core_end[5] - (8.5f + 180 + 20.5f)) < 0.6f);
    assert(fabsf(core_start[7] - core_end[6] - (15 + 4 * step + 23)) < 0.6f);
  }
}

static void check_mode2_profiles(void)
{
  static const float straight[] = {300,1000,500,1100,1300,1500,500,1100,1300};
  static const float diagonal[] = {0,0,0,0,0,0,500,800,1000};
  /* Include a straight between small turns in case 3. It still targets 500. */
  static const uint16_t small[] = {203,300,212,400,202,0};
  static const uint16_t large[] = {202,501,212,601,202,0};
  static const uint16_t diag[] = {202,501,212,901,1008,703,202,0};
  for (uint8_t i = 1; i <= 9; ++i)
  {
    reset();
    reset_mask = edge_mask = 0;
    wall_end_after = INFINITY;
    f413_mode2_run_case(i);
    assert(selected.mode == 2 && selected.op_case == i);
    assert(selected.diagonal_time_plan == (i >= 7));
    assert(selected.features.wall_control_enabled && selected.features.angle_accum_mode);
    assert(selected.features.wall_end_correction_enabled && selected.features.bounded_wall_end);
    assert(selected.features.front_wall_correction_enabled && !selected.features.test_mode_run);
    assert(selected.features.round_trip == (i == 4));
    selected.features.round_trip = false; /* Return is tested separately. */
    f413_run_features_set(&selected.features);
    const ShortestRunCaseParams_t* cp = &r21_cases2[i-1];
    assert(cp->small_turns_only == (i <= 2));
    near(cp->velocity_d_straight, diagonal[i-1]);
    near(shortest_run_accel_switch_mm_s(&r21_mode2, cp), 700);
    if (i <= 3) memcpy(path, small, sizeof small);
    else if (i <= 6) memcpy(path, large, sizeof large);
    else memcpy(path, diag, sizeof diag);
    f413_path_run_session_once(2, i, 0, selected.label);
    assert(completed == 1 && !aborted && !running && !fan && !tracing);
    near(peak_profile_speed, straight[i-1]);
  }
}

int main(void)
{
  check_mode2_profiles();
  check_diagonal_offsets();
  check_straight_profile();
  goal_profiles();
  entry_profiles();
  interrupt_approach = true;
  round_trip(0, false, FRONT_MISSING);
  interrupt_approach = false;
  check_contact();
  round_trip(0, false, FRONT_MISSING);
  check_edge_distances(false, FRONT_MISSING);
  round_trip(0, false, FRONT_MISSING);
  check_edge_distances(true, FRONT_MISSING);
  round_trip(0, false, FRONT_PRESENT);
  round_trip(0, false, FRONT_OFF);
  check_edge_distances(false, FRONT_OFF);
  round_trip(2, false, FRONT_MISSING);
  round_trip(13, false, FRONT_MISSING);
  round_trip(16, false, FRONT_MISSING);
  round_trip(0, true, FRONT_MISSING);
  return_edges();
  const uint16_t right[] = {202,501,602,502,602,201,300,210};
  const uint16_t left[] = {202,601,502,602,502,201,400,210};
  const uint16_t longer[] = {202,501,602,502,602,502,210};
  check_path(4, right, 8, true, false, 0x11U);
  /* Large 180 exit + half cell + small 90 entry, both directions. */
  assert(fabsf(core_start[4] - core_end[3] - 53.5f) < 0.6f);
  check_path(4, left, 8, false, false, 0x11U);
  assert(fabsf(core_start[4] - core_end[3] - 53.5f) < 0.6f);
  check_path(4, longer, 7, false, false, 0x01U);
  near(core_start[4] - core_end[3], 2.5f);
  check_path(4, right, 8, false, true, 0x11U);
  check_path(3, right, 8, false, false, 0x11U);
  check_path(3, left, 8, true, false, 0x11U);
  puts("r2.1 mode 2: shared L/R offsets, different paths, OP3/4 bounded edge and test PASS");
  return 0;
}
