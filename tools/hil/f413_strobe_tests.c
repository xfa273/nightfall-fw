/* Production ISR against a 100 MHz SysTick and a manually fired TIM7. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "f413_machine.h"
typedef struct TIM_HandleTypeDef TIM_HandleTypeDef;

static struct { uint32_t BSRR; } a, h;
static struct { uint32_t CR1, DIER, EGR, PSC, CNT, ARR, SR; } timer;
static struct { uint32_t LOAD, VAL; } systick = {99999U, 99999U};
static struct { uint32_t CTRL, CYCCNT; } dwt;
static struct { uint32_t DEMCR; } debug;
#define GPIOA (&a)
#define GPIOH (&h)
#define GPIO_PIN_1 2U
#define GPIO_PIN_11 0x800U
#define GPIO_PIN_15 0x8000U
#define TIM7 (&timer)
#define SysTick (&systick)
#define DWT (&dwt)
#define CoreDebug (&debug)
#define CoreDebug_DEMCR_TRCENA_Msk 0x1000000U
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define TIM_CR1_OPM 8U
#define TIM_CR1_CEN 1U
#define TIM_DIER_UIE 1U
#define TIM_EGR_UG 1U
#define TIM7_IRQn 55U
#define __HAL_RCC_TIM7_CLK_ENABLE() ((void)0)
#define __DMB() ((void)0)
#define HAL_NVIC_ClearPendingIRQ(n) assert((n) == 55U)
#define HAL_NVIC_SetPriority(n,p,s) assert((n) == 55U && (p) == 1U && (s) == 0U)
static bool irq;
#define HAL_NVIC_EnableIRQ(n) (irq = true)
#define HAL_NVIC_DisableIRQ(n) (irq = false)
static uint32_t tick, profile;
uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms);
int trace_printf(const char *fmt, ...) { (void)fmt; return 0; }
const f413_param_profile_t f413_profile_mini_r2_1 = {.id = 0x20101U};
uint32_t f413_machine_profile_id(void) { return profile; }
#include "../../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_strobe.c"

static uint64_t clock_us;
static void set_time(uint64_t t)
{
  tick = (uint32_t)(t / 1000U);
  dwt.CYCCNT = (uint32_t)(t * 100U);
  systick.VAL = systick.LOAD - (t % 1000U) * 100U;
}

void HAL_Delay(uint32_t ms)
{
  for (uint32_t i = 0; i < ms; i++, clock_us += 1001U)
  {
    set_time(clock_us);
    f413_strobe_tick_1ms();
    if (!lit) continue;
    assert(irq && timer.CR1 == 9U && timer.PSC == 99U);
    assert(a.BSRR == 0x8800U && h.BSRR == 2U);
    assert(timer.ARR + 1U == (testing ? test_us[(count - 1U) / 200U] : 200U));
    set_time(clock_us + timer.ARR + 1U);
    if (i == 5U) tick--; /* HAL_IncTick preempted on the falling edge. */
    TIM7_IRQHandler();
    assert(!lit && a.BSRR == 0x88000000U && h.BSRR == 0x20000U);
  }
}

int main(void)
{
  profile = 0x20001U;
  f413_strobe_start();
  assert(!active && !irq);
  profile = 0x20101U;
  f413_strobe_test();
  assert(count == 800U && !active && !irq && max_width_us == 500U && !gaps);
  f413_strobe_start();
  HAL_Delay(100U);
  assert(!count && !lit);
  clock_us = (uint64_t)UINT32_MAX * 1000U + 750U;
  f413_strobe_sync();
  HAL_Delay(60001U);
  assert(count == 12001U && first_ms == UINT32_MAX && first_sub_us == 750U);
  assert(!gaps && !late_edges && max_width_us == 200U && !delta_us[0]);
  for (unsigned i = 1; i < LOG_CAPACITY; i++) assert(delta_us[i] == 5005U);
  f413_strobe_stop();
  f413_strobe_dump();
  f413_strobe_start();
  f413_strobe_sync();
  f413_strobe_tick_1ms();
  assert(lit);
  f413_strobe_stop();
  assert(!active && !irq && !lit && !timer.DIER && a.BSRR == 0x88000000U);
  puts("strobe: profile, sweep, first trace, 5005 us, wrap, overflow and abort PASS");
}
