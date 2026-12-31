#include "f413_strobe.h"
#include "f413_machine.h"
#include "main.h"
#include "trace.h"

/* TIM5 PSC=99, ARR=1000 at 100 MHz: five ticks are 5005 us, not 5000.
 * TIM7 is dedicated to trailing edges. Never spin or print in an ISR. */
#define PULSE_TICKS 5U
#define PULSE_US 200U
#define LOG_CAPACITY 12000U
#define TEST_GROUP 200U

static const uint16_t test_us[] = {50U, 100U, 200U, 500U};
static volatile bool active, waiting;
static volatile bool lit;
static volatile uint32_t count;
static volatile uint32_t first_ms, first_sub_us, last_us, rise_us;
static volatile uint32_t max_width_us, late_edges, gaps;
static volatile uint16_t delta_us[LOG_CAPACITY];
static uint32_t divider;
static bool testing;

bool f413_strobe_selected(void)
{
  return f413_machine_profile_id() == f413_profile_mini_r2_1.id;
}

bool f413_strobe_active(void)
{
  return active;
}

static void leds(bool on)
{
  const uint32_t shift = on ? 0U : 16U;
  GPIOA->BSRR = ((uint32_t)LED_1_Pin | LED_2_Pin) << shift;
  GPIOH->BSRR = (uint32_t)LED_3_Pin << shift;
}

/* HAL tick plus the fraction since the last SysTick reload. Both callers
 * are above SysTick priority. Count a pending reload without clearing it. */
static uint32_t now_us(uint32_t *ms)
{
  uint32_t tick = HAL_GetTick();
  uint32_t pending = SCB->ICSR & SCB_ICSR_PENDSTSET_Msk;
  uint32_t value = SysTick->VAL;
  if (pending == 0U && (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0U)
  {
    pending = 1U;
    value = SysTick->VAL;
  }
  tick += pending != 0U;
  if (ms != NULL) *ms = tick;
  return tick * 1000U + (SysTick->LOAD - value) / 100U;
}

void TIM7_IRQHandler(void)
{
  TIM7->SR = 0U;
  leds(false);
  if (lit)
  {
    uint32_t width = now_us(NULL) - rise_us;
    if (width > max_width_us) max_width_us = width;
    if (width > TIM7->ARR + 51U) late_edges++;
    lit = false;
  }
}

void f413_strobe_tick_1ms(void)
{
  if (!active || waiting) return;
  if (divider != 0U)
  {
    divider--;
    return;
  }
  divider = PULSE_TICKS - 1U;
  if (lit) return; /* Never extend a pulse if the off IRQ was delayed. */

  uint32_t i = count;
  if (testing && i >= TEST_GROUP * (sizeof test_us / sizeof test_us[0])) return;
  uint32_t width = testing ? test_us[i / TEST_GROUP] : PULSE_US;
  TIM7->ARR = width - 1U;
  TIM7->CNT = 0U;
  TIM7->SR = 0U;
  uint32_t ms;
  uint32_t stamp = now_us(&ms);
  rise_us = stamp;
  lit = true;
  leds(true);
  TIM7->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
  if (i == 0U)
  {
    first_ms = ms;
    first_sub_us = stamp - ms * 1000U;
  }
  uint32_t dt = stamp - last_us;
  if (i != 0U && (dt < 4500U || dt > 5500U)) gaps++;
  if (i < LOG_CAPACITY)
  {
    /* Zero after index 0 indicates an unrepresentable gap, never wrap. */
    delta_us[i] = (i == 0U || dt > UINT16_MAX) ? 0U : (uint16_t)dt;
  }
  last_us = stamp;
  count = i + 1U;
}

static void begin(bool test)
{
  if (active || !f413_strobe_selected()) return;
  __HAL_RCC_TIM7_CLK_ENABLE();
  TIM7->CR1 = TIM_CR1_OPM;
  TIM7->PSC = 99U;
  TIM7->EGR = TIM_EGR_UG;
  TIM7->SR = 0U;
  TIM7->DIER = TIM_DIER_UIE;
  HAL_NVIC_ClearPendingIRQ(TIM7_IRQn);
  HAL_NVIC_SetPriority(TIM7_IRQn, 1U, 0U); /* below control and wall sensing */
  HAL_NVIC_EnableIRQ(TIM7_IRQn);
  leds(false);
  testing = test;
  waiting = !test;
  divider = 0U;
  count = first_ms = first_sub_us = last_us = 0U;
  max_width_us = late_edges = gaps = 0U;
  lit = false;
  __DMB();
  active = true;
}

void f413_strobe_start(void)
{
  begin(false);
}

/* On battery power the RAM timing dump disappears at power-off. Anchor
 * pulse zero to the first persistent trace sample / search SESSION_START.
 * GPIO activity starts on the next TIM5 tick, even if FRAM open failed. */
void f413_strobe_sync(void)
{
  waiting = false;
}

void f413_strobe_stop(void)
{
  if (!active) return;
  active = false;
  HAL_NVIC_DisableIRQ(TIM7_IRQn);
  TIM7->CR1 = 0U;
  TIM7->DIER = 0U;
  TIM7->SR = 0U;
  HAL_NVIC_ClearPendingIRQ(TIM7_IRQn);
  leds(false);
  bool truncated = lit;
  lit = false;
  trace_printf("[STROBE] test=%u first_ms=%lu sub_us=%lu width_us=%u pulses=%lu "
               "max_us=%lu late=%lu gaps=%lu truncated=%u overflow=%lu\r\n",
               (unsigned)testing, (unsigned long)first_ms, (unsigned long)first_sub_us,
               testing ? 0U : PULSE_US, (unsigned long)count, (unsigned long)max_width_us,
               (unsigned long)late_edges, (unsigned long)gaps, (unsigned)truncated,
               (unsigned long)(count > LOG_CAPACITY ? count - LOG_CAPACITY : 0U));
}

void f413_strobe_test(void)
{
  if (active || !f413_strobe_selected()) return;
  trace_printf("[STROBE] LED test 50/100/200/500 us, 200 each\r\n");
  begin(true);
  HAL_Delay(4100U); /* Bench diagnostic only. No delays in either run hook. */
  f413_strobe_stop();
}

void f413_strobe_dump(void)
{
  if (active || !f413_strobe_selected()) return;
  uint32_t n = count < LOG_CAPACITY ? count : LOG_CAPACITY;
  trace_printf("[STROBE] BEGIN test=%u first_ms=%lu sub_us=%lu saved=%lu pulses=%lu\r\n",
               (unsigned)testing, (unsigned long)first_ms, (unsigned long)first_sub_us,
               (unsigned long)n, (unsigned long)count);
  trace_printf("pulse,delta_us\r\n");
  for (uint32_t i = 0U; i < n; i++)
  {
    trace_printf("%lu,%u\r\n", (unsigned long)i, (unsigned)delta_us[i]);
  }
  trace_printf("[STROBE] END\r\n");
}
