/* Real wall controller, synthetic 1 ms optical samples. No device I/O. */
#define CHAINED_REAL_WALL_RUNTIME
#define main chained_front_regression_main
#include "f413_chained_front_tests.c"
#undef main
#undef F413_WALL_CTRL_LEAD_MS
static float test_lead_ms;
#define F413_WALL_CTRL_LEAD_MS test_lead_ms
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

static float approach(int side, float lead)
{
  reset();
  const f413_wall_runtime_config_t config = {snapshot, HAL_Delay, HAL_GetTick, 0, 0, 4};
  f413_wall_runtime_config(&config);
  f413_wall_runtime_control_clear();
  f413_wall_runtime_set_control_gains(0.020f, 0.0f);
  velocity = 800;
  test_lead_ms = lead;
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

int main(void)
{
  for (int side = -1; side <= 1; side += 2)
  {
    float p = approach(side, 0);
    near(p, -0.020f * g_wall_ctrl_error_lpf);
    assert(!g_wall_damping.valid);
    float pd = approach(side, 60);
    assert(pd * side < 0 && fabsf(p) - fabsf(pd) > 1.5f);
    assert(fabsf(pd - p) <= 2.5f);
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
  f413_wall_damping_t filter = {0};
  for (int i = 0; i <= 100; ++i)
  {
    float correction = f413_wall_damping_update(&filter, i, i, 900 + 4*i,
                                                 900 - 4*i, true, 0.5f, 60);
    assert(correction >= 0 && correction <= 2.5f);
    if (i == 100) near(correction, 2.5f);
  }
  assert(f413_wall_damping_update(&filter, 101, 101, 1300, 500, true, 0, 60) == 0);
  assert(!filter.valid);
  puts("PASS: wall damping, sign, duplicate, tick wrap, stale, edge, gap, reset and bypass");
  return 0;
}
