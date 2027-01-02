#include <stdlib.h>
#include "../../params/f413_preorder/params.h"
#undef F413_MOTION_FEATURES
#define F413_MOTION_FEATURES F413_MOTION_DRIVE_VOLTAGE
#define main f413_control_stop_regression_main
#include "f413_control_stop_tests.c"
#undef main

static uint32_t sequence;
static uint16_t battery_adc;
bool f413_wall_sensor_try_battery(uint32_t *seq, uint16_t *adc)
{
  *seq = ++sequence;
  *adc = battery_adc;
  return true;
}

static void start_at(uint16_t adc)
{
  setup();
  f413_ctrl_stop();
  s_drive_supply = (f413_drive_supply_t){0};
  battery_adc = adc;
  for (int i = 0; i < 16; ++i) tick_at_position(0);
  assert(s_drive_supply.valid_ticks == 16 && !s_running);
  f413_ctrl_start();
}

static void test_supply(void)
{
  f413_drive_supply_t s = {0};
  for (unsigned i = 1; i <= 15; ++i)
    assert(f413_drive_supply_update(&s, true, i, 3.4f) == 3.9f);
  assert(f413_drive_supply_update(&s, true, 16, 3.4f) == 3.4f);
  for (unsigned i = 0; i < 7; ++i)
    assert(f413_drive_supply_update(&s, true, 16, 4.1f) == 3.4f);
  assert(f413_drive_supply_update(&s, false, 0, 0) == 3.9f && !s.valid_ticks);
  for (unsigned i = 17; i < 33; ++i)
    f413_drive_supply_update(&s, true, i, 4.1f);
  assert(fabsf(f413_drive_supply_update(&s, true, 33, 3.3f) - 4.075f) < 1e-6f);
  assert(f413_drive_supply_update(&s, true, 34, 4.93f) == 3.9f && !s.valid_ticks);
  assert(f413_drive_supply_update(&s, true, 35, 0) == 3.9f && !s.valid_ticks);
}

static void test_command(int sign, int direction)
{
  const uint16_t codes[] = {1241, 1318, 1512, 1628}; /* ~3.2 to ~4.2 V */
  float t = 0, r = 0;
  for (unsigned i = 0; i < sizeof(codes)/sizeof(codes[0]); ++i)
  {
    start_at(codes[i]);
    f413_ctrl_set_velocity(direction * 200);
    f413_ctrl_set_omega(sign * 60);
    tick_at_position(0);
    const float v = f413_battery_voltage(codes[i], 3.3f, 3.2f);
    const float left = f413_ctrl_get_motor_out_l() * v / 1000;
    const float right = f413_ctrl_get_motor_out_r() * v / 1000;
    if (!i) { t = s_out_translation; r = s_out_rotate; }
    assert(fabsf(t - direction * (45 + .035f*200 + (.8f+.012f)*200) * .0039f) < 1e-5f);
    assert(-sign * r > .25f && -sign * r < .40f);
    assert(fabsf(left - (t + r)) <= .000501f*v);
    assert(fabsf(right - (t - r)) <= .000501f*v);
    assert(htim2.compare[0] == f413_motor_pwm_encode(true, left >= 0, abs(s_motor_out_l)).compare);
    assert(htim2.compare[2] == f413_motor_pwm_encode(false, right >= 0, abs(s_motor_out_r)).compare);
  }
}

static void test_saturation(int direction)
{
  start_at(1318);
  f413_ctrl_set_velocity(direction * 800);
  f413_ctrl_set_omega(direction * 200);
  tick_at_position(0);
  assert(direction * s_motor_out_r == 1000 && abs(s_motor_out_l) < 1000);
  assert(s_velocity_integral == 0 && s_omega_integral == 0);

  /* Both wheels full: prevent sustained integration, allow recovery. */
  start_at(1318);
  f413_ctrl_set_velocity(direction * 1500);
  for (int i = 0; i < 100; ++i) tick_at_position(0);
  assert(direction * s_motor_out_l == 1000 && direction * s_motor_out_r == 1000);
  assert(s_velocity_integral == 0);
  s_velocity_integral = direction * 100000;
  f413_ctrl_set_velocity(-direction * 100);
  tick_at_position(0);
  assert(direction * s_motor_out_l == 1000 && s_velocity_integral == direction * 99900);
  f413_ctrl_stop();
  assert(!s_motor_out_l && !s_motor_out_r);
}

int main(void)
{
  test_supply();
  for (int sign = -1; sign <= 1; sign += 2)
  {
    test_command(sign, 1);
    test_command(sign, -1);
    test_saturation(sign);
  }
  start_at(1318);
  fan_active = true;
  f413_ctrl_set_velocity(50);
  f413_ctrl_set_omega(60);
  tick_at_position(0);
  assert(s_motor_out_l == lrintf(s_out_translation + s_out_rotate));
  assert(s_motor_out_r == lrintf(s_out_translation - s_out_rotate));
  puts("PASS: drive volts, ADC freshness, both polarities, mixed saturation and recovery");
  return 0;
}
