/* Production angle integrator and profile, ideal gyro and simulated TIM5. */
#include <assert.h>
#include <stdio.h>
#include "../../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_control.c"
static struct { uint32_t CYCCNT, CTRL, DEMCR; } counters;
#define DWT (&counters)
#define CoreDebug (&counters)
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#include "../../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_yaw_clock.c"
uint32_t HAL_GetTick(void);
#include "../../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_yaw_test.c"

TIM_HandleTypeDef htim2, htim3, htim4, htim5;
SPI_HandleTypeDef hspi2;
static bool fan, strobe, capture, jam, fail_log, enabled, selected = true;
static unsigned tick, starts, abort_at, right, left, passive;
static float low;
static int result;
static uint8_t ctrl10_reg;
static bool bad_spi;
static unsigned delayed_reads;
static const f413_hardware_config_t hw = {
  .encoder_cpr = 200, .encoder_sign_l = 1, .encoder_sign_r = -1, .tread_mm = 36.0f
};
const f413_hardware_config_t* f413_machine_hardware(void) { return &hw; }
bool f413_machine_has(uint32_t caps) { (void)caps; return true; }
bool f413_hw_fan_is_running(void) { return fan; }
void HAL_GPIO_WritePin(unsigned port, unsigned pin, GPIO_PinState state)
{
  (void)port;
  if (pin == MOTOR_STBY_Pin) enabled = state == GPIO_PIN_SET;
}
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef* h, unsigned c)
{ (void)h; (void)c; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef* h)
{ (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef* h, unsigned c)
{ (void)h; (void)c; starts++; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef* h, unsigned c)
{ (void)h; (void)c; return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef* h, uint8_t* tx,
                                   uint16_t n, uint32_t timeout)
{ (void)h; (void)tx; (void)n; (void)timeout; return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef* h, uint8_t* tx,
                                       uint8_t* rx, uint16_t n, uint32_t timeout)
{
  (void)h; (void)timeout; memset(rx, 0, n);
  if (tx[0] == CTRL10_C) ctrl10_reg = tx[1];
  if (tx[0] == (CTRL10_C | 128)) rx[1] = ctrl10_reg;
  if (tx[0] == (FREQ_FINE | 128)) rx[1] = 254;
  if (tx[0] == (OUT_TEMP_L | 128)) rx[2] = 2;
  if (tx[0] == (TIMESTAMP0 | 128))
  {
    assert(ctrl10_reg == TIMESTAMP_EN && n == 5);
    if (bad_spi) return HAL_ERROR;
    uint32_t time = (uint32_t)((uint64_t)tick*397U/10U);
    memcpy(rx+1, &time, 4);
    if (delayed_reads) { counters.CYCCNT += 11000; delayed_reads--; }
    else counters.CYCCNT += 3000;
  }
  if (n == 3 && (tx[0] & 127) == F413_IMU_OUTZ_G_L)
  {
    int16_t v = s_observe_yaw ? 1 : jam ? 0 :
      (int16_t)lrintf(s_omega_interrupt / (F413_IMU_GYRO_SENSITIVITY * F413_IMU_GYRO_Z_SCALE));
    memcpy(rx + 1, &v, 2);
  }
  return HAL_OK;
}
uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms)
{
  if (!s_running && !s_observe_yaw && ms == 1) ms = 2; /* HAL tick rounding */
  while (ms--)
  {
    tick++;
    counters.CYCCNT += 100100;
    if (s_observe_yaw) { assert(!enabled && !starts); passive++; }
    f413_ctrl_tick();
    if (s_running && s_real_angle < low) low = s_real_angle;
  }
}
bool f413_strobe_selected(void) { return selected; }
bool f413_strobe_active(void) { return strobe; }
void f413_strobe_start(void) { strobe = true; }
void f413_strobe_stop(void) { assert(!s_running && !enabled); strobe = false; }
void f413_trace_log_sampled_start(uint8_t stride)
{ assert(stride == 10 || stride == 5); capture = !fail_log; }
void f413_trace_log_auto_stop(void) { assert(!enabled); capture = false; }
void f413_trace_log_auto_abort(void) { capture = false; }
bool f413_trace_log_auto_is_enabled(void) { return capture; }
void f413_trace_log_set_mode_flags(uint16_t flags)
{
  if (flags == NIGHTFALL_F413_TRACE_MODE_MOTOR_REV_FLAG) right++;
  if (flags == NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG) left++;
}
void f413_trace_sample_set_context(uint8_t m,uint8_t c,uint8_t s,uint8_t id)
{ assert(m == 8 && s == 255 && ((c == 5 && id == 'D') || (c == 6 && id == 'Y'))); }
void f413_trace_sample_record_result(uint8_t id, f413_run_session_abort_reason_t r, float d, float a)
{ (void)id; (void)d; (void)a; result = r; }
int trace_printf(const char* fmt, ...) { (void)fmt; return 0; }
bool f413_run_session_guard_prepare(f413_run_session_guard_t* g) { return g != NULL; }
void f413_run_session_guard_cleanup(f413_run_session_guard_t* g) { (void)g; }
f413_run_session_abort_reason_t f413_run_session_guard_check(f413_run_session_guard_t* g)
{ (void)g; return tick >= abort_at ? F413_RUN_SESSION_ABORT_SWITCH : F413_RUN_SESSION_ABORT_NONE; }
f413_run_session_abort_reason_t f413_run_session_wait_with_auto_step_guarded(
  uint32_t ms,f413_run_session_guard_t* g)
{
  assert(strobe && capture);
  HAL_Delay(ms);
  return f413_run_session_guard_check(g);
}
uint16_t f413_run_session_abort_reason_to_trace_flag(f413_run_session_abort_reason_t r)
{ return (uint16_t)r << 8; }
const char* f413_run_session_abort_reason_to_text(f413_run_session_abort_reason_t r)
{ (void)r; return "test"; }
static void reset(void)
{
  assert(!strobe && !capture && !enabled && !f413_ctrl_is_running());
  assert(!opened && !ctrl10_reg);
  tick = starts = right = left = passive = 0;
  abort_at = UINT32_MAX;
  low = 0; result = -1; jam = false; s_imu_ok = true;
}
static void check_estimator(void)
{
  begin_clock();
  fine = 254;
  clock_sample_t s = {.cycles=UINT32_MAX-30000000U, .imu=UINT32_MAX-20000U};
  for (int i = 0; i < 11; i++)
  {
    s.cycles += 10010000U;
    s.imu += 3988U;
    if (i == 8)
    {
      clock_sample_t bad = s;
      bad.imu -= 3988U;
      assert(!update_period(&bad, true));
      continue;
    }
    assert(update_period(&s, true));
  }
  assert(fabsf(period_us - 1000.0f) < .001f && fabsf(step_s - .00100453f) < 1e-8f);
  points = 0;
  float hold_step = step_s;
  for (int i = 0; i < 6; i++)
  {
    s.cycles += 10010000U;
    s.imu += 3984U;
    assert(update_period(&s, false));
    if (i < 5) assert(step_s == hold_step);
  }
  assert(fabsf(period_us - 999.0f) < .01f);
  hold_step = step_s;
  s.cycles += 10010000U;
  s.imu += 4020U;
  assert(!update_period(&s, false) && step_s == hold_step);
  s.cycles += 30030000U;
  s.imu += 11964U;
  assert(update_period(&s, false) && points == 1 && step_s == hold_step);
  end_clock(false);
}

int main(void)
{
  f413_yaw_clock_install(0.0f);
  assert(!yaw_clock);
  f413_yaw_clock_install(1.00453f);
  assert(yaw_clock);
  check_estimator();
  reset();
  f413_ctrl_start();
  assert(period_us > 994 && period_us < 996 && yaw_step_s == step_s && step_s != F413_CTRL_DT);
  s_real_omega = 100;
  hspi2.State = HAL_SPI_STATE_READY + 1;
  f413_ctrl_tick();
  assert(fabsf(s_real_angle - 100*step_s) < 1e-7f);
  hspi2.State = HAL_SPI_STATE_READY;
  bad_spi = true;
  float prior = step_s;
  HAL_Delay(100);
  assert(failures == 1 && latest.tag == CLOCK_ERROR && yaw_step_s == prior);
  bad_spi = false;
  HAL_Delay(600);
  assert(latest.tag == CLOCK_ACTIVE && points == RUN_POINTS);
  f413_ctrl_stop();
  reset();
  selected = false; f413_yaw_test_run(6); selected = true;
  fan = true; f413_yaw_test_run(6); fan = false;
  s_imu_ok = false; f413_yaw_test_run(6); s_imu_ok = true;
  fail_log = true; f413_yaw_test_run(6); fail_log = false;
  f413_yaw_test_run(7);
  assert(!starts && result == -1);
  reset(); f413_yaw_test_run(5);
  assert(!starts && result == 0 && passive == 30000 && s_real_angle > 3.9f);
  assert(count == 311 && !failures && latest.tag == CLOCK_ACTIVE);
  assert(first.tag == CLOCK_CAL && latest.imu - first.imu == 31000U*397U/10U);
  nvm_trace_log_record_t row = {.op_mode=8, .op_case=5, .test_id='D'};
  f413_yaw_clock_fill(&row);
  assert(row.reserved_i32_0 == (int32_t)latest.imu && row.reserved_i32_2 == 512);
  assert((row.reserved_i32_3 & 65535) == 3000 && (row.reserved_i32_3 >> 16) > 0 && row.reserved_u16_1 == 254);
  assert(row.reserved_u16_0 == CLOCK_ACTIVE && (uint32_t)row.reserved_i32_1 == latest.cycles);
  reset(); f413_yaw_test_run(6);
  assert(starts == 2 && right == 1 && left == 1 && result == 0);
  assert(count == 127 && !failures && latest.tag == CLOCK_ACTIVE);
  assert(fabsf(low + 1800) < 2 && fabsf(s_real_angle) < 2);
  reset(); jam = true; f413_yaw_test_run(6);
  assert(right && !left && result == F413_RUN_SESSION_ABORT_IMU_FAULT);
  reset(); abort_at = 2600; f413_yaw_test_run(6);
  assert(right && !left && result == F413_RUN_SESSION_ABORT_SWITCH);
  reset(); abort_at = 8500; f413_yaw_test_run(6);
  assert(right && left && result == F413_RUN_SESSION_ABORT_SWITCH);
  reset();
  bad_spi = true;
  imu_get_motion_offsets();
  end_clock(true);
  assert(yaw_step_s == F413_CTRL_DT && !period_us);
  assert(!count && failures == 11 && latest.tag == CLOCK_ERROR && !ctrl10_reg);
  bad_spi = false; delayed_reads = 2;
  imu_get_motion_offsets();
  end_clock(true);
  assert(retries == 2 && max_span == 11000);
  assert(count == 11 && !failures && latest.tag == CLOCK_CAL && !starts);
  reset();
  puts("PASS: yaw drift, both spins, jam, switch and preconditions");
}
