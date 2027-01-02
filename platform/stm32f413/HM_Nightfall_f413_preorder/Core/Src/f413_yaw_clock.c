#include "f413_yaw_clock.h"
#include "f413_control.h"
#include "f413_yaw_test.h"
#include "main.h"
#include <math.h>
#include "trace.h"

extern SPI_HandleTypeDef hspi2;

/* ISM330DHCX, AN5398 section 6.4. CTRL3_C already enables IF_INC and BDU.
 * Both counters run freely. Take unsigned differences across wrap. */
#define CTRL10_C        0x19U
#define TIMESTAMP_EN    0x20U
#define TIMESTAMP0      0x40U
#define OUT_TEMP_L      0x20U
#define FREQ_FINE       0x63U
#define CLOCK_CAL       0xC801U
#define CLOCK_ACTIVE    0xC802U
#define CLOCK_ERROR     0xC8FFU

typedef struct {
  uint32_t imu, cycles, span;
  int16_t temp;
  uint16_t tag, period_code;
} clock_sample_t;

static volatile clock_sample_t latest;
static clock_sample_t first;
static uint8_t ctrl10, fine, divider;
static bool configured, restore;
static unsigned count, failures, retries;
static uint32_t max_span;

/* Only called while the control code owns SPI2. The foreground never polls
 * the IMU while the control interrupt is sampling it. */
static bool transfer(uint8_t *tx, uint8_t *rx, uint16_t size)
{
  if (hspi2.State != HAL_SPI_STATE_READY) return false;
  HAL_GPIO_WritePin(FRAM_CS_GPIO_Port, FRAM_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, size, 2U);
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  return status == HAL_OK;
}

static bool read_byte(uint8_t reg, uint8_t *value)
{
  uint8_t tx[2] = {reg | 0x80U, 0U}, rx[2];
  if (!transfer(tx, rx, sizeof(tx))) return false;
  *value = rx[1];
  return true;
}

static bool write_ctrl10(uint8_t value)
{
  uint8_t tx[2] = {CTRL10_C, value}, rx[2];
  return transfer(tx, rx, sizeof(tx));
}

static bool enable_timestamp(void)
{
  uint8_t check;
  if (!read_byte(CTRL10_C, &ctrl10) || (ctrl10 & ~TIMESTAMP_EN) ||
      !read_byte(FREQ_FINE, &fine)) return false;
  restore = !(ctrl10 & TIMESTAMP_EN);
  if (restore && !write_ctrl10(ctrl10 | TIMESTAMP_EN)) return false;
  return read_byte(CTRL10_C, &check) && check == (ctrl10 | TIMESTAMP_EN);
}

static bool sample_clock(clock_sample_t *s, bool calibrating)
{
  uint8_t tx[5] = {TIMESTAMP0 | 0x80U}, rx[5];
  /* The offset loop can be preempted by the wall ADC scheduler. Retry a
   * slow foreground transaction twice at most. Never retry in TIM5. */
  for (unsigned attempt = 0U; ; ++attempt)
  {
    uint32_t start = DWT->CYCCNT;
    if (!transfer(tx, rx, sizeof(tx))) return false;
    s->span = DWT->CYCCNT - start;
    if (s->span > max_span) max_span = s->span;
    if (!s->span) return false;
    if (s->span <= 10000U)
    {
      s->cycles = start + s->span / 2U;
      break;
    }
    if (!calibrating || attempt >= 2U) return false;
    retries++;
  }
  s->imu = (uint32_t)rx[1] | ((uint32_t)rx[2] << 8U) |
           ((uint32_t)rx[3] << 16U) | ((uint32_t)rx[4] << 24U);
  tx[0] = OUT_TEMP_L | 0x80U;
  if (!transfer(tx, rx, 3U)) return false;
  s->temp = (int16_t)((uint16_t)rx[1] | ((uint16_t)rx[2] << 8U));
  return true;
}

/* TIM5 PSC=99, ARR=1000. Use the cycle counter rather than assuming
 * HAL_Delay or a set of 100 successful SPI polls spans exactly 100 ticks. */
#define CYCLES_PER_TICK 100100.0f
#define CAL_POINTS 11U
#define RUN_POINTS 6U
#define FIXED_STEP_S 0.001f

typedef struct {
  uint32_t cycles, imu;
} clock_point_t;

static clock_point_t window[CAL_POINTS];
static unsigned points;
static bool in_cal, opened;
static float scale, period_us, step_s;

/* Linear fit with integer subtraction BEFORE float conversion, so neither
 * absolute counter magnitude nor uint32_t wrap affects the slope. */
static bool fit_period(unsigned n, float *period)
{
  float x[CAL_POINTS], y[CAL_POINTS];
  float mx = 0, my = 0, xx = 0, xy = 0;
  const float imu_us = 25.0f / (1.0f + 0.0015f * (int8_t)fine);
  for (unsigned i = 0; i < n; i++)
  {
    x[i] = (window[i].cycles - window[0].cycles) / CYCLES_PER_TICK;
    y[i] = (window[i].imu - window[0].imu) * imu_us;
    mx += x[i];
    my += y[i];
  }
  mx /= n;
  my /= n;
  for (unsigned i = 0; i < n; i++)
  {
    xx += (x[i] - mx) * (x[i] - mx);
    xy += (x[i] - mx) * (y[i] - my);
  }
  if (xx <= 0.0f) return false;
  float slope = xy / xx;
  if (!(slope >= 985.0f && slope <= 1015.0f)) return false;
  /* Reject individual timestamp glitches and implausible abrupt changes.
   * The cold-start logs showed up to 95 us residual over the first second. */
  for (unsigned i = 0; i < n; i++)
    if (fabsf((y[i]-my) - slope*(x[i]-mx)) > 180.0f) return false;
  if (period_us > 0.0f && fabsf(slope - period_us) > 2.0f) return false;
  *period = slope;
  return true;
}

static bool update_period(const clock_sample_t *s, bool calibrating)
{
  if (points)
  {
    const clock_point_t prev = window[points-1];
    uint32_t elapsed = s->cycles - prev.cycles;
    /* Calibration may skip up to three reads. In motion require consecutive
     * samples. After a gap restart the fit while keeping the last step. */
    if (elapsed < 8000000U || elapsed > (calibrating ? 42000000U : 12000000U))
    {
      if (!calibrating) points = 0;
      else return false;
    }
    else
    {
      const float elapsed_us = (s->imu - prev.imu) * (25.0f / (1.0f + 0.0015f * (int8_t)fine));
      if (fabsf(elapsed_us * 100.0f - elapsed) > 0.025f * elapsed) return false;
    }
  }
  if (!calibrating && points == RUN_POINTS)
  {
    for (unsigned i = 1; i < RUN_POINTS; ++i) window[i-1] = window[i];
    points--;
  }
  if (points >= CAL_POINTS) return false;
  window[points++] = (clock_point_t){s->cycles, s->imu};
  if (points < (calibrating ? 8U : RUN_POINTS)) return true;
  float candidate;
  if (!fit_period(points, &candidate))
  {
    if (calibrating) points--;
    else points = 0;
    return false;
  }
  period_us = candidate;
  step_s = candidate * scale * 1e-6f;
  return true;
}

static float observe(bool calibrating)
{
  if (!calibrating && ++divider < 100U) return step_s;
  divider = 0U;
  if (!calibrating && in_cal)
  {
    in_cal = false;
    points = 0U;
  }
  clock_sample_t s = {0};
  if (!configured && calibrating && !failures) configured = enable_timestamp();
  if (configured && sample_clock(&s, calibrating) && update_period(&s, calibrating))
  {
    s.tag = calibrating ? CLOCK_CAL : CLOCK_ACTIVE;
    if (count++ == 0U) first = s;
  }
  else
  {
    if (!calibrating) points = 0;
    failures++;
    s.tag = CLOCK_ERROR;
  }
  if (period_us > 0.0f)
    s.period_code = (uint16_t)((period_us - 970.0f)*1000.0f + 0.5f);
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  latest = s;
  __set_PRIMASK(mask);
  return step_s;
}

static void begin_clock(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  first = (clock_sample_t){0};
  latest = first;
  fine = divider = 0U;
  count = failures = retries = max_span = 0U;
  configured = restore = false;
  points = 0U;
  opened = in_cal = true;
  period_us = 0.0f;
  step_s = FIXED_STEP_S;
}

static void end_clock(bool report_boot)
{
  if (!opened) return;
  opened = false;
  if (restore && !write_ctrl10(ctrl10)) failures++;
  if (report_boot)
    trace_printf("[YAW-CLOCK] samples=%u errors=%u dwt=%lu imu=%lu fine=%d temp_raw=%d span=%lu retries=%u max_span=%lu period_ns=%lu step_ns=%lu\r\n",
                 count, failures, (unsigned long)(latest.cycles - first.cycles),
                 (unsigned long)(latest.imu - first.imu), (int)(int8_t)fine,
                 (int)latest.temp, (unsigned long)latest.span, retries, (unsigned long)max_span,
                 (unsigned long)(period_us * 1000.0f + 0.5f),
                 (unsigned long)(step_s * 1e9f + 0.5f));
}

void f413_yaw_clock_install(float gain)
{
  static const f413_ctrl_yaw_clock_t clock = {begin_clock, observe, end_clock};
  scale = gain;
  f413_ctrl_set_yaw_clock(gain >= 0.98f && gain <= 1.02f ? &clock : NULL);
}

void f413_yaw_clock_fill(nvm_trace_log_record_t *out)
{
  if (out->op_mode != 8U ||
      !((out->op_case == 5U && out->test_id == F413_YAW_DRIFT_ID) ||
        (out->op_case == 6U && out->test_id == F413_YAW_SPIN_ID))) return;
  out->reserved_i32_0 = (int32_t)latest.imu;
  out->reserved_i32_1 = (int32_t)latest.cycles;
  out->reserved_i32_2 = latest.temp;
  /* Preserve the v6 slow fields and distinguish these from fixed-step C7 logs.
   * High word = period in ns minus 970000, or zero for legacy fallback. */
  out->reserved_i32_3 = (int32_t)(((uint32_t)latest.period_code << 16U) |
                                  (latest.span > 65535U ? 65535U : latest.span));
  out->reserved_u16_0 = latest.tag ? latest.tag : 0xC800U;
  out->reserved_u16_1 = fine;
}
