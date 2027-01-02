#include <assert.h>
#include <stdio.h>
#include "../../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_control.c"

TIM_HandleTypeDef htim2, htim3, htim4, htim5;
SPI_HandleTypeDef hspi2;
static bool fan_active;
bool f413_hw_fan_is_running(void) { return fan_active; }
static const f413_hardware_config_t hardware = {
  .battery_divider_ratio = 3.2f, .encoder_cpr = 4096, .encoder_sign_l = 1, .encoder_sign_r = -1, .tread_mm = 36.0f
};
const f413_hardware_config_t* f413_machine_hardware(void) { return &hardware; }
bool f413_machine_has(uint32_t capability) { (void)capability; return true; }
void HAL_GPIO_WritePin(unsigned port, unsigned pin, GPIO_PinState state)
{ (void)port; (void)pin; (void)state; }
void HAL_Delay(uint32_t ms) { (void)ms; }
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef* h, unsigned c)
{ (void)h; (void)c; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef* h)
{ (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef* h, unsigned c)
{ (void)h; (void)c; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef* h, unsigned c)
{ (void)h; (void)c; return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef* h, uint8_t* tx,
                                       uint8_t* rx, uint16_t n, uint32_t timeout)
{ (void)h; (void)tx; (void)timeout; memset(rx, 0, n); return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef* h, uint8_t* tx,
                                 uint16_t n, uint32_t timeout)
{ (void)h; (void)tx; (void)n; (void)timeout; return HAL_OK; }

static void setup(void)
{
  fan_active = false;
  f413_ctrl_reset_pid_state();
  f413_ctrl_reset_profile_state();
  f413_ctrl_reset_distance();
  s_running = true;
  s_imu_ok = false;
  s_enc_to_mm = 0.01f;
  htim3.counter = htim4.counter = F413_CTRL_ENCODER_CENTER;
}

static void tick_at_position(float mm)
{
  s_encoder_distance_l = s_encoder_distance_r = mm;
  f413_ctrl_tick();
}

int main(void)
{
  setup();
  tick_at_position(12.0f);
  s_velocity_integral = -3000.0f;
  s_omega_integral = 12.5f;
  s_previous_velocity_error = -8.0f;
  f413_ctrl_set_velocity(500.0f);
  assert(s_velocity_integral == -3000.0f);
  f413_ctrl_set_velocity_and_reset_integral(500.0f);
  assert(s_target_velocity == 500.0f && s_velocity_integral == 0.0f);
  assert(s_omega_integral == 12.5f && s_previous_velocity_error == -8.0f);
  assert(f413_ctrl_get_distance() == 12.0f && s_running && test_primask == 0U);

  /* Reproduce residual braking just before an in-place return pivot. */
  setup();
  s_velocity_integral = -4400.0f;
  f413_ctrl_set_velocity(0.0f);
  tick_at_position(0);
  assert(s_out_translation < 0 && s_velocity_integral == -4400.0f);
  f413_ctrl_set_velocity_and_reset_integral(0.0f);
  tick_at_position(0);
  assert(s_out_translation == 0 && s_velocity_integral == 0);

  /* Reproduce the 10:34/10:36 suction launch: stationary yaw I drives left
   * although positive yaw already needs a right correction. Release only
   * stationary suction holding, preserving pose and translation feedback. */
  for (unsigned on = 0; on < 2; ++on)
  for (int sign = -1; sign <= 1; sign += 2)
  for (int direction = -1; direction <= 1; direction += 2)
  {
    setup(); fan_active = on;
    f413_ctrl_set_angle_target(0);
    s_real_angle = sign * 0.7f;
    s_velocity_integral = 1234.0f;
    s_omega_integral = -sign * 5000.0f;
    s_previous_omega_ref = sign * 14.0f;
    s_previous_omega_ref_valid = true;
    f413_ctrl_clear_angle_target(); /* Same ordering as the path runner. */
    f413_ctrl_set_velocity_profile(0, direction * 100.0f, 10);
    assert(test_primask == 0U && s_running);
    assert(s_velocity_integral == 1234.0f);
    assert(s_real_angle == sign * 0.7f && s_target_angle == 0);
    assert(s_distance_feedback_enabled);
    if (on)
    {
      assert(s_omega_integral == 0 && !s_previous_omega_ref_valid);
      tick_at_position(0);
      assert(s_omega_ref_accel == 0); /* No reset-induced FF kick. */
      assert(sign * (f413_ctrl_get_motor_out_r() - f413_ctrl_get_motor_out_l()) < 0);
    }
    else
    {
      assert(s_omega_integral == -sign * 5000.0f && s_previous_omega_ref_valid);
    }
  }
  /* Do not disturb integration at a moving segment or an active turn. */
  for (unsigned rotating = 0; rotating < 2; ++rotating)
  {
    setup(); fan_active = true;
    if (rotating) f413_ctrl_start_omega_profile(300, .1f, .1f);
    else f413_ctrl_set_velocity_profile(0, 100, 10);
    if (!rotating) s_velocity_interrupt = 100;
    s_omega_integral = 5000;
    s_previous_omega_ref_valid = true;
    f413_ctrl_set_velocity_profile(rotating ? 0 : 100, 200, 20);
    assert(s_omega_integral == 5000 && s_previous_omega_ref_valid);
  }

  /* Suction startup uses start()'s zero-distance hold, not set_velocity(0).
   * Exercise the production 1 kHz controller against either direction of
   * startup yaw and fore/aft displacement before releasing it into a run.
   */
  for (int sign = -1; sign <= 1; sign += 2)
  {
    setup();
    f413_ctrl_stop();
    f413_ctrl_start();
    f413_ctrl_set_angle_target(0);
    for (unsigned i = 0; i < 20; ++i) tick_at_position(0);
    assert(f413_ctrl_get_motor_out_l() == 0 && f413_ctrl_get_motor_out_r() == 0);
    s_real_angle = (float)sign * 3.0f;
    for (unsigned i = 0; i < 100; ++i) tick_at_position(0);
    assert(s_running && s_distance_feedback_enabled && s_angle_target_enabled);
    assert(f413_ctrl_get_target_angle() == 0 && f413_ctrl_get_target_distance() == 0);
    assert((float)sign * f413_ctrl_get_target_omega() < 0);
    /* Positive yaw is CCW: right minus left output must oppose it. */
    assert(sign * (f413_ctrl_get_motor_out_r() - f413_ctrl_get_motor_out_l()) < 0);
    assert(f413_ctrl_get_motor_out_l() * f413_ctrl_get_motor_out_r() < 0);
    f413_ctrl_clear_angle_target();
    f413_ctrl_set_velocity_profile(0, 100, 10);
    tick_at_position(0);
    assert(f413_ctrl_get_target_angle() == 0); /* Do not re-zero to shifted yaw. */
    assert(fabsf(f413_ctrl_get_angle() - (float)sign * 3.0f) < .001f);

    setup();
    f413_ctrl_stop();
    f413_ctrl_start();
    f413_ctrl_set_angle_target(0);
    for (unsigned i = 0; i < 100; ++i) tick_at_position((float)sign * 2.0f);
    assert(f413_ctrl_get_target_distance() == 0);
    assert((float)sign * f413_ctrl_get_motor_out_l() < 0);
    assert((float)sign * f413_ctrl_get_motor_out_r() < 0);
  }

  setup();
  f413_ctrl_set_velocity_profile(331.662f, 0, 45);
  assert(test_primask == 0U);
  for (unsigned i = 0; i < 300; ++i) tick_at_position(41.527f);
  assert(f413_ctrl_stop_profile_complete());
  assert(s_acceleration_interrupt == 0.0f && s_velocity_interrupt == 0.0f);
  assert(fabsf(f413_ctrl_get_target_distance() - 45.0f) < 0.001f);
  assert(fabsf(f413_ctrl_get_target_velocity() - 6.946f) < 0.01f);
  /* Feedforward now supports the small forward correction, never stale braking. */
  assert(f413_ctrl_translation_ff_output(s_target_velocity, s_acceleration_interrupt,
                                        35, .035f, .004f) > 35.0f);
  s_velocity_integral = 0.0f;
  tick_at_position(41.527f);
  assert(f413_ctrl_get_motor_out_l() > 0 && f413_ctrl_get_motor_out_r() > 0);
  tick_at_position(0.0f);
  assert(f413_ctrl_get_target_velocity() == F413_STOP_CORRECTION_MAX_MM_S);
  tick_at_position(46.0f);
  assert(f413_ctrl_get_target_velocity() < 0.0f);
  f413_ctrl_set_velocity(0);
  assert(test_primask == 0U);
  tick_at_position(41.527f);
  assert(!f413_ctrl_stop_profile_complete() && f413_ctrl_get_target_velocity() == 0);

  setup();
  tick_at_position(12.0f);
  s_velocity_integral = 100000.0f; /* Prior forward pushing must not defeat retreat. */
  f413_ctrl_set_velocity(-30);
  f413_ctrl_clear_velocity_feedback();
  assert(s_velocity_integral == 0 && f413_ctrl_get_distance() == 12.0f && s_running);
  assert(test_primask == 0U);
  tick_at_position(12.0f);
  assert(f413_ctrl_get_motor_out_l() < 0 && f413_ctrl_get_motor_out_r() < 0);
  setup();
  f413_ctrl_set_velocity_profile(600, 300, 135);
  for (unsigned i = 0; i < 500; ++i) f413_ctrl_tick();
  assert(s_velocity_interrupt == 300 && s_acceleration_interrupt == 0);
  assert(!f413_ctrl_stop_profile_complete());
  assert(f413_ctrl_get_target_velocity() >= 300); /* Preserve deceleration clamp direction. */
  setup();
  f413_ctrl_set_velocity_profile(0, 300, 45);
  for (unsigned i = 0; i < 500; ++i) f413_ctrl_tick();
  assert(s_velocity_interrupt == 300 && s_acceleration_interrupt == 0);
  assert(f413_ctrl_get_target_velocity() <= 300);
  puts("PASS: production control tick, suction yaw/position hold, exact stop endpoint, bounded correction, FF sign, nonzero clamps");
  return 0;
}
