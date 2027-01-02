/* Real wall controller, synthetic 1 ms optical samples. No device I/O. */
#define CHAINED_REAL_WALL_RUNTIME
#define main chained_front_regression_main
#include "f413_chained_front_tests.c"
#undef main
#undef F413_WALL_CTRL_LOOKAHEAD_MM
static float test_lookahead_mm;
#define F413_WALL_CTRL_LOOKAHEAD_MM test_lookahead_mm
#include "../../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_wall_runtime.c"

static f413_wall_sensor_snapshot_t sample;
static float command;
static bool available;
static bool snapshot(f413_wall_sensor_snapshot_t *out)
{
  *out = sample;
  return available;
}
void f413_ctrl_set_heading_omega_correction(float value) { command = value; }
void f413_wall_sensor_get_control_base(uint16_t *l, uint16_t *r, uint16_t *f)
{
  if (l) *l = 900;
  if (r) *r = 900;
  if (f) *f = 1000;
}

static float poll(int left, int right)
{
  sample.l_delta = left;
  sample.r_delta = right;
  sample.sample_sequence++;
  tick++;
  f413_wall_runtime_poll_straight(true);
  return command;
}

static float approach(int side, float lookahead_mm)
{
  reset();
  const f413_wall_runtime_config_t config = {snapshot, HAL_Delay, HAL_GetTick, 0, 0, 4};
  f413_wall_runtime_config(&config);
  f413_wall_runtime_control_clear();
  f413_wall_runtime_set_control_gains(0.020f, 0.0f);
  velocity = 800;
  test_lookahead_mm = lookahead_mm;
  available = true;
  sample = (f413_wall_sensor_snapshot_t){0};
  tick = UINT32_MAX - 75U;
  for (int i = 0; i <= 120; ++i)
  {
    int offset = side * (200 - i);
    poll(900 + offset, 900 - offset);
  }
  return command;
}

/* Same wall gradient at 600 and 1200 mm/s. Both travel 240 mm,
 * with one ADC of differential change per 1.2 mm. */
static float ramp(unsigned interval, float speed)
{
  f413_wall_damping_t d = {0};
  float value = 0.0f;
  for (unsigned i = 0; i <= 200; ++i)
    value = f413_wall_damping_update(&d, interval*i, i, 900 + (int)(i/2),
        900 - (int)((i+1)/2), true, 0.020f, 150, speed);
  return value;
}

static void edge_sample(float remaining, int left, int right)
{
  position = 100.0f - remaining;
  sample.l_delta = left;
  sample.r_delta = right;
  ++sample.sample_sequence;
  ++tick;
  f413_wall_runtime_poll_straight(true);
}

/* Replay a narrow peak at 1 mm intervals on either side. The crossing
 * at 90% of 600 is at 6 mm, and a second reading is required. */
static void check_reflection(void)
{
  for (unsigned side = 0; side < 2; ++side)
  {
    for (unsigned test = 0; test <= 10; ++test)
    {
      const f413_edge_kind_t kind = test == 1 ? F413_EDGE_SMALL_90 :
          test == 2 ? F413_EDGE_LARGE_180 : F413_EDGE_LARGE_90;
      f413_wall_runtime_path_edge_begin(side != 0, 100, kind);
      for (int d = 45; d >= 5; --d)
      {
        int value = d >= 25 ? 120 + 7*(45-d) : d >= 8 ? 260 + 20*(25-d) : 600 - 30*(8-d);
        if (test == 3 && d > 16) value = 40; /* Late bright step without a rise. */
        if (test == 4 && d <= 17 && d > 8) value = 350; /* Too narrow. */
        if (test == 5 && d == 7) tick += 4;
        if (test == 6 && d == 5) value = 580; /* Rebound. */
        if (test == 7 && d == 6) sample.saturated = true;
        if (test == 8 && d == 10) available = false;
        if (test == 9 && d == 5) --sample.sample_sequence;
        if (test == 10 && d <= 16) value = d == 8 ? 700 : 450; /* Single spike. */
        edge_sample(d, side ? 1000 : value, side ? value : 1000);
        sample.saturated = false;
        available = true;
        if (d >= 6) assert(!g_wall_end.detected_r && !g_wall_end.detected_l);
      }
      float mm = -1, reference = 0;
      const f413_edge_result_t result = f413_wall_runtime_path_edge_finish(&mm, &reference);
      assert(result == (test == 0 ? F413_EDGE_PULSE : F413_EDGE_MISS));
      if (test != 0) continue;
      near(mm, 6);
      near(reference, 11);
      f413_wall_runtime_path_edge_applied(f413_path_edge_shift(mm, 11, 13));
      nvm_trace_log_record_t rec = {0};
      assert(f413_wall_runtime_fill_snapshot_fields(&rec, 0));
      assert((rec.reserved_u16_0 & 0x70C0U) == (side ? 0x5040U : 0x6080U));
      assert(rec.reserved_u16_0 & F413_WALL_RUNTIME_TRACE_WIDE_SHIFT_FLAG);
      assert(rec.reserved_u16_1 == 0x7870U);
    }
  }
}

static void check_path_edge(void)
{
  approach(1, 150);
  check_reflection();
  float mm;
  near(f413_path_edge_reference(F413_EDGE_LARGE_90, true, false, 1019, 1019), 9);
  near(f413_path_edge_reference(F413_EDGE_LARGE_90, false, false, 1072, 822), 4);
  near(f413_path_edge_reference(F413_EDGE_LARGE_90, false, false, 2000, 822), 3);
  near(f413_path_edge_reference(F413_EDGE_LARGE_90, false, false, 900, 0), 8);
  near(f413_path_edge_reference(F413_EDGE_SMALL_90, false, false, 875, 822), 2);
  near(f413_path_edge_reference(F413_EDGE_LARGE_180, true, false, 1030, 1019), 6.5f);
  near(f413_path_edge_shift(8.875f, 9, 13), 0.125f);
  near(f413_path_edge_shift(9.125f, 9, 13), -0.125f);
  near(f413_path_edge_shift(2.875f, 11, 13), 8.125f);
  near(f413_path_edge_shift(0, 9, 13), 9);
  near(f413_path_edge_shift(20, 9, 13), -10);
  near(f413_path_edge_shift(-6, 9, 13), 10);
  near(f413_path_edge_shift(20, 6.5f, 1.5f), -1);
  near(f413_path_edge_shift(20, 2, 7.5f), -7);
  near(f413_path_edge_shift(21, 9, 13), 0);
  near(f413_path_edge_shift(-7, 9, 13), 0);
  near(f413_path_edge_shift(NAN, 9, 13), 0);
  near(f413_path_edge_shift(6, NAN, 13), 0);
  near(f413_path_edge_shift(6, 9, 0.5f), 0);
  for (int scenario = 0; scenario < 9; ++scenario)
  {
    tick = UINT32_MAX - 10U;
    sample.sample_sequence = UINT32_MAX - 3U;
    f413_wall_runtime_path_edge_begin(true, 100, F413_EDGE_LARGE_90);
    edge_sample(46, 900, 1000);
    assert(!g_wall_end_gate_active);
    for (int i = 45; i > 10; --i)
      edge_sample(i, 900, (scenario == 6 && i >= 25) ? 40 : 1000);
    assert(g_wall_end_gate_active);
    edge_sample(10, 900, 750);
    if (scenario == 1) tick += 4;
    sample.saturated = scenario == 2;
    available = scenario != 3;
    edge_sample(9, 40, scenario == 4 ? 800 : 550);
    sample.saturated = false;
    available = true;
    for (int i = 0; i < 4; ++i) f413_wall_runtime_poll_straight(true);
    assert(!g_wall_end.detected_r && !g_wall_end.detected_l);
    if (scenario != 5)
      edge_sample(8, 40, (scenario == 4 || scenario == 7) ? 950 : 320);
    const bool expected = scenario == 0 || scenario == 8;
    if (scenario == 8) edge_sample(7, 20, 200);
    assert(g_wall_end.detected_r == expected && !g_wall_end.detected_l);
    assert(f413_wall_runtime_path_edge_finish(&mm, NULL) == expected);
    if (expected) near(mm, 9.5f);
    assert(!g_wall_end_gate_active && !f413_wall_runtime_path_edge_finish(&mm, NULL));
  }
  f413_wall_runtime_path_edge_begin(false, 100, F413_EDGE_LARGE_90);
  for (int i = 45; i >= 1; --i) edge_sample(i, 800, 100);
  edge_sample(0, 400, 100);
  edge_sample(-1, 180, 100);
  assert(g_wall_end.detected_l && !g_wall_end.detected_r);
  float reference;
  assert(f413_wall_runtime_path_edge_finish(&mm, &reference));
  near(mm, 0.3f);
  near(reference, 8.0f);

  /* A strong sustained left wall moves the reference, not the crossing. */
  f413_wall_runtime_path_edge_begin(false, 100, F413_EDGE_LARGE_90);
  for (int i = 45; i >= 6; --i) edge_sample(i, 1100, 100);
  edge_sample(5, 715, 100);
  edge_sample(4, 500, 100);
  assert(f413_wall_runtime_path_edge_finish(&mm, &reference) == F413_EDGE_WALL);
  near(mm, 5.0f);
  near(reference, 4.8f);
  near(f413_path_edge_shift(mm, reference, 13), -0.2f);

  /* 75% is below the 180 threshold but above the 90 threshold. */
  nvm_trace_log_record_t rec = {0};
  for (int half = 0; half < 2; ++half)
  {
    f413_wall_runtime_path_edge_begin(false, 100, half ? F413_EDGE_LARGE_180 : F413_EDGE_LARGE_90);
    for (int i = 45; i >= 9; --i) edge_sample(i, 1000, 100);
    edge_sample(8, 750, 100);
    assert(!g_wall_end.detected_l);
    assert(!f413_wall_runtime_path_edge_ready());
    edge_sample(7, 750, 100);
    assert(f413_wall_runtime_path_edge_ready() == (half != 0));
    assert(f413_wall_runtime_path_edge_finish(&mm, NULL) == (half ? F413_EDGE_WALL : F413_EDGE_MISS));
    assert(!f413_wall_runtime_path_edge_ready());
    if (half) near(mm, 8.2f);
  }
  assert(f413_wall_runtime_fill_observe(&rec, 0));
  assert(rec.reserved_u16_0 & F413_WALL_RUNTIME_TRACE_PATH_EDGE_FLAG);
  assert(rec.reserved_u16_1 == 0xFF82U);
  f413_wall_runtime_path_edge_applied(0.0f);
  assert(f413_wall_runtime_fill_snapshot_fields(&rec, 0));
  assert(rec.reserved_u16_1 == 0x5082U);
  f413_wall_runtime_path_edge_applied(3.0f);
  assert(f413_wall_runtime_fill_observe(&rec, 0) && rec.reserved_u16_1 == 0x5082U);
  f413_wall_runtime_path_edge_begin(true, 100, F413_EDGE_LARGE_90);
  assert(f413_wall_runtime_fill_snapshot_fields(&rec, 0));
  assert(!(rec.reserved_u16_0 & F413_WALL_RUNTIME_TRACE_PATH_EDGE_FLAG));
  assert(rec.reserved_u16_1 == 0U);
  for (int sign = -1; sign <= 1; sign += 2)
  {
    f413_wall_runtime_path_edge_begin(true, 100, F413_EDGE_LARGE_90);
    const int cross = sign < 0 ? 20 : -5;
    for (int i = 45; i > cross; --i) edge_sample(i, 0, 1000);
    edge_sample(cross, 0, 650);
    edge_sample(cross-1, 0, 500);
    assert(f413_wall_runtime_path_edge_finish(&mm, NULL));
    near(mm, cross);
    f413_wall_runtime_path_edge_applied(f413_path_edge_shift(mm, 9, 13));
    assert(f413_wall_runtime_fill_observe(&rec, 0));
    assert(rec.reserved_u16_1 == (sign < 0 ? 0x00E0U : 0xA018U));
  }
  f413_wall_runtime_end_clear();
  g_wall_end.detected_l = true;
  g_wall_end.dist_l_mm = 3.5f;
  assert(f413_wall_runtime_fill_observe(&rec, 0));
  assert(!(rec.reserved_u16_0 & F413_WALL_RUNTIME_TRACE_PATH_EDGE_FLAG));
  assert(rec.reserved_u16_1 == 0x0E00U);
  puts("PASS: bounded edge, side, interpolation, stale/duplicate, saturation, gap, pillar, narrow peak, limits");
}

int main(void)
{
  check_path_edge();
  const float slow = ramp(2, 600);
  assert(slow > 2.45f && slow < 2.51f);
  near(slow, ramp(1, 1200));
  assert(ramp(2, 300) < 0.95f * slow);
  assert(ramp(1, -600) == 0);
  for (int side = -1; side <= 1; side += 2)
  {
    float p = approach(side, 0);
    near(p, -0.020f * g_wall_ctrl_error_lpf);
    assert(!g_wall_damping.valid);
    float mild = approach(side, 60);
    assert(mild * side < 0 && fabsf(p) - fabsf(mild) > 1.5f);
    /* At 800 mm/s, remaining offset 160 ADC and slope -2.5 ADC/mm
     * imply a crossing in 64 mm. With 150 mm preview, countersteer. */
    float pd = approach(side, 150);
    assert(pd * side > 0 && g_wall_ctrl_error_lpf * side > 0);
    near(pd - p, side * 5.0f);
    assert(g_wall_damping.valid);
    float slope = g_wall_damping.slope;
    for (int i = 0; i < 20; i++) f413_wall_runtime_poll_straight(true);
    assert(slope == g_wall_damping.slope);
    tick++;
    f413_wall_runtime_poll_straight(true);
    assert(slope == g_wall_damping.slope);
    tick += 4;
    f413_wall_runtime_poll_straight(true);
    assert(g_wall_damping.slope == 0);
    poll(900, 900);
    for (int i = 1; i <= 100; ++i) poll(900 + side*i, 900 - side*i);
    assert(g_wall_damping.slope * side > 1);
    /* Common-mode reflection changes can be large even when neither
     * individual step exceeds the discontinuity threshold. */
    poll(950 + side*100, 950 - side*100);
    assert(g_wall_damping.slope == 0);
    poll(900 + side*100, 900 - side*100);
    poll(910 + side*100, 900 - side*100);
    assert(g_wall_damping.slope > 0);
    /* A post or edge can still be above the presence threshold. */
    poll(900 + side*100, 900 - side*100 - 140);
    assert(g_wall_damping.slope == 0);
    poll(side < 0 ? 0 : 900, side > 0 ? 0 : 900);
    assert(!g_wall_damping.valid);
    poll(820, 980);
    assert(g_wall_damping.slope == 0);
    poll(830, 980);
    assert(g_wall_damping.slope > 0);
    sample.saturated = true;
    assert(poll(830, 980) == 0 && !g_wall_damping.valid);
    sample.saturated = false;
    poll(820, 980);
    available = false;
    assert(poll(830, 980) == 0 && !g_wall_damping.valid);
    available = true;
    poll(820, 980);
    f413_wall_runtime_control_apply(false);
    assert(!g_wall_damping.valid && command == 0);
    poll(820, 980);
    velocity = 0;
    assert(poll(830, 980) == 0 && !g_wall_damping.valid);
    velocity = 800;
    poll(820, 980);
    const f413_run_features_t test = {.wall_control_enabled = true, .test_mode_run = true};
    f413_run_features_set(&test);
    assert(poll(830, 980) == 0 && !g_wall_damping.valid);
  }
  near(f413_wall_approach_rate(8, 3, 270, 1, true), 11);
  near(f413_wall_approach_rate(8, 3, 210, 1, true), 17);
  near(f413_wall_approach_rate(8, 3, 210, 1, false), 11);
  near(f413_wall_approach_rate(8, 3, 75, 90, false), 5.5f);
  near(f413_wall_approach_rate(8, 3, 0, -360.5f, true), -8);
  near(f413_wall_approach_rate(8, 3, 0, 451, true), 15);
  near(f413_wall_approach_rate(8, 3, 0, 45, true), 11);
  near(f413_wall_approach_rate(8, 3, 0, NAN, true), 11);
  near(f413_wall_approach_rate(8, 3, NAN, 1, true), 11);
  approach(1, 150);
  for (int i = 0; i < 8; ++i)
  {
    float before = command;
    f413_wall_runtime_poll_approach(0, 181);
    assert(fabsf(command - before) <= 5.001f);
  }
  near(command, -15);
  sample.saturated = true;
  f413_wall_runtime_poll_approach(0, 181);
  near(command, 0);
  sample.saturated = false;
  sample.l_delta = sample.r_delta = 0;
  f413_wall_runtime_poll_approach(0, 181);
  near(command, 0);

  f413_wall_damping_t filter = {0};
  for (int i = 0; i <= 100; ++i)
  {
    float correction = f413_wall_damping_update(&filter, i, i, 900 + 4*i,
                                                 900 - 4*i, true, 0.5f, 150, 800);
    assert(correction >= 0 && correction <= 5.0f);
    if (i == 100) near(correction, 5.0f);
  }
  assert(f413_wall_damping_update(&filter, 101, 101, 1300, 500, true, 0, 150, 800) == 0);
  assert(!filter.valid);
  puts("PASS: spatial wall damping, speed scaling, sign, duplicate, tick wrap, stale, edge, gap, reset and bypass");
  return 0;
}
