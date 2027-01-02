#!/usr/bin/env python3
"""Exercise the production hand encoder diagnostic with simulated HAL inputs."""
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_hw_diag.c"
OUT = ROOT / "build/hil_host"
OUT.mkdir(parents=True, exist_ok=True)
code = SRC.read_text()
definitions = "\n".join(line for line in code.splitlines() if line.startswith("#define F413_HW_DIAG_ENCODER_"))
diagnostic = code[code.index("static int32_t hand_delta("):]
stub = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef struct {uint32_t CR1,CNT,ARR;} Reg;
typedef struct {Reg *Instance;} TIM_HandleTypeDef;
static Reg l={1,59995,60000}, r={1,4,60000};
static TIM_HandleTypeDef htim3={&l}, htim4={&r};
static struct {int encoder_sign_l,encoder_sign_r; float encoder_cpr;} hw={1,-1,200};
static unsigned guard, fail_r, mask, mode;
static uint32_t ms;
static char line[200];
#define f413_machine_hardware() (&hw)
#define f413_machine_has(x) (guard!=1)
#define f413_ctrl_is_running() (guard==2)
#define f413_test_run_is_armed() (guard==3)
#define f413_trace_log_auto_is_enabled() (guard==4)
#define f413_strobe_active() (guard==5)
#define f413_hw_fan_is_running() (guard==6)
#define __HAL_TIM_GET_COMPARE(t,c) (guard==7)
#define HAL_GPIO_ReadPin(p,n) (guard==8)
#define GPIO_PIN_RESET 0
#define f413_hw_stop_switch_pressed() (guard==9 || (mode==1 && ms>=105 && ms<185))
#define __HAL_TIM_GET_AUTORELOAD(t) ((t)->Instance->ARR)
#define __HAL_TIM_GET_COUNTER(t) ((t)->Instance->CNT)
#define TIM_CR1_CEN 1
#define HAL_OK 0
#define HAL_TIM_Encoder_Start(t,c) start_timer(t)
#define HAL_TIM_Encoder_Stop(t,c) ((t)->Instance->CR1=0)
#define HAL_GetTick() (UINT32_MAX-60U+ms)
#define HAL_UART_Receive(u,p,n,t) receive(p,t)
#define trace_printf(...) snprintf(line,sizeof line,__VA_ARGS__)
#define F413_HW_LED_1_MASK 1
#define F413_HW_LED_REAR_LEFT_MASK 4
#define F413_HW_LED_REAR_RIGHT_MASK 2
#define f413_hw_show_led_mask(m) (mask=(m))
static int start_timer(TIM_HandleTypeDef *t) {
  assert(!t->Instance->CR1);
  if(fail_r && t==&htim4) return 1;
  t->Instance->CR1=1;
  return 0;
}
static int receive(uint8_t *p,unsigned delay) {
  ms+=delay;
  assert(ms<901000);
  if(mode==0 && ms<=20000) {
    if(ms<=10000) l.CNT=(l.CNT+1)%60001;
    else r.CNT=(r.CNT+60000)%60001;
    if(ms==10100) assert(strstr(line,"L=2000 R=0 "));
    if(ms==20) {*p='6'; return 0;}
  }
  if(mode==0 && ms==20005) {*p='e';return 0;}
  if(mode==1 && ms==105) {l.CNT=60000;r.CNT=1;}
  return 1;
}
'''
test = r'''
int main(void) {
  for(guard=1;guard<=9;guard++) {
    f413_hw_diag_run_encoder_test_once();
    assert(strstr(line,"REFUSED") && ms==0 && !mask);
  }
  guard=0;
  f413_hw_diag_run_encoder_test_once();
  assert(strstr(line,"END ms=20005 L=2000 R=2000 turns_L=10.000 turns_R=10.000"));
  assert(l.CR1 && r.CR1 && !mask);
  ms=0; mode=1; l.CR1=r.CR1=l.CNT=r.CNT=0; fail_r=1;
  f413_hw_diag_run_encoder_test_once();
  assert(strstr(line,"REFUSED encoder R") && !l.CR1 && !r.CR1);
  fail_r=0;
  f413_hw_diag_run_encoder_test_once();
  assert(strstr(line,"END ms=105 L=-1 R=-1 ") && ms>=230 && !mask && !l.CR1 && !r.CR1);
  ms=0; mode=2;
  f413_hw_diag_run_encoder_test_once();
  assert(strstr(line,"END ms=900000 L=0 R=0 ") && !mask && !l.CR1 && !r.CR1);
  puts("hand encoder: guards, 10 turns, wrap, reverse, PUSH, UART, timeout and timer cleanup PASS");
}
'''
src = OUT / "hand_encoder.c"
src.write_text(stub + definitions + "\n" + diagnostic + test)
binary = src.with_suffix("")
subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-g", str(src), "-o", str(binary)], check=True)
subprocess.run([str(binary)], check=True, env=dict(os.environ,
    ASAN_OPTIONS="detect_leaks=0:halt_on_error=1", UBSAN_OPTIONS="halt_on_error=1"))
