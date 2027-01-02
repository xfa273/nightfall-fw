#include "params.h"
#undef F413_MOTION_FEATURES
#define F413_MOTION_FEATURES F413_MOTION_YAW_VOLTAGE
#define main f413_control_stop_regression_main
#include "f413_control_stop_tests.c"
#undef main

static uint32_t sequence;
bool f413_wall_sensor_try_battery(uint32_t *seq, uint16_t *adc)
{
  *seq = ++sequence;
  *adc = 1318; /* about 3.40 V */
  return true;
}

static float settled_gain(float v)
{
  f413_yaw_voltage_t state = {0};
  float gain = 0;
  for (unsigned i = 1; i <= 100; ++i)
    gain = f413_yaw_voltage_gain(&state, true, i, v);
  return gain;
}

int main(void)
{
  assert(settled_gain(3.15f) == 1 && settled_gain(4.1f) == 1);
  assert(settled_gain(3.90f) == 1 && settled_gain(3.35f) == 1.14f);
  assert(fabsf(settled_gain(3.6f) - 3.9f / 3.6f) < 1e-6f);
  f413_yaw_voltage_t s = {0};
  for (unsigned i = 1; i <= 15; ++i)
    assert(f413_yaw_voltage_gain(&s, true, i, 3.4f) == 1);
  assert(f413_yaw_voltage_gain(&s, true, 16, 3.4f) == 1.002f);
  for (unsigned i = 0; i < 7; ++i)
    assert(f413_yaw_voltage_gain(&s, true, 16, 3.4f) == 1.002f);
  assert(f413_yaw_voltage_gain(&s, false, 0, 0) == 1 && !s.valid_ticks);
  for (unsigned i = 17; i <= 120; ++i)
    f413_yaw_voltage_gain(&s, true, i, 3.4f);
  assert(s.boost > 0 && f413_yaw_voltage_gain(&s, true, 121, 0) == 1);
  assert(!s.valid_ticks && !s.boost);

  for (int sign = -1; sign <= 1; sign += 2)
  {
    assert(f413_yaw_voltage_apply(sign * 100, -895, 1.14f, 1000) == sign * 105);
    assert(f413_yaw_voltage_apply(sign * 100, 910, 1.14f, 1000) == sign * 100);
    assert(f413_yaw_voltage_apply(sign * 100, 250, 1, 1000) == sign * 100);
    for (int on = 0; on <= 1; ++on)
    {
      setup();
      f413_ctrl_start();
      assert(!s_yaw_voltage.valid_ticks && !s_yaw_voltage.boost);
      fan_active = on;
      for (int i = 0; i < 100; ++i) tick_at_position(0);
      assert(fabsf(s_yaw_voltage.boost - 0.14f) < 1e-6f);
      f413_ctrl_set_velocity(50);
      f413_ctrl_set_omega(sign * 60);
      tick_at_position(0);
      const float rotation = s_out_rotate * (on ? 1.0f : 1.14f);
      assert(fabsf(rotation) > 10 && fabsf(s_out_translation) > 1);
      assert(f413_ctrl_get_motor_out_l() == lrintf(s_out_translation + rotation));
      assert(f413_ctrl_get_motor_out_r() == lrintf(s_out_translation - rotation));
      f413_ctrl_stop();
    }
  }
  puts("yaw voltage tests passed");
  return 0;
}
