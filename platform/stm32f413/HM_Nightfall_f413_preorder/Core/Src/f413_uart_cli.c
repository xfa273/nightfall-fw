#include "f413_uart_cli.h"

#include <stddef.h>

#include "f413_control.h"
#include "f413_diag.h"
#include "f413_hw.h"
#include "f413_strobe.h"
#include "f413_hw_diag.h"
#include "f413_imu_diag.h"
#include "f413_nvm_diag.h"
#include "f413_op_ui.h"
#include "f413_path_run.h"
#include "f413_route_preview.h"
#include "f413_search_step.h"
#include "f413_test_run.h"
#include "f413_trace_diag.h"
#include "f413_trace_log.h"
#include "f413_trace_sample.h"
#include "f413_wall_runtime.h"
#include "trace.h"
#include "params.h"

static f413_uart_cli_config_t g_uart_cli_config;

void f413_uart_cli_config(const f413_uart_cli_config_t* config)
{
  if (config == NULL)
  {
    g_uart_cli_config = (f413_uart_cli_config_t){0};
    return;
  }

  g_uart_cli_config = *config;
}

void f413_uart_cli_print_help(void)
{
#if NIGHTFALL_F413_DESTRUCTIVE_NVM_DIAGNOSTICS
  trace_printf("[NVM-GUARD] WARNING destructive diagnostic writes ENABLED (maintenance only)\r\n");
#else
  trace_printf("[NVM-GUARD] LOCKED a/d/s/m/t/q/Q/r/k disabled; normal OP calibration and run logging unchanged\r\n");
#endif
  trace_printf("[NVM-TEST] commands: h=help, a=save+load all, A=load-only all\r\n");
  trace_printf("[NVM-TEST] d/s/m/t=save+load, D/S/M/T=load-only verify\r\n");
  trace_printf("[TRACE-LOG] q=format, r=append sample, R=dump latest, v/V=dump csv(256/all), </>=dump bin(256/all), k=selftest, u=run-start hook, U=run-stop hook\r\n");
  trace_printf("[ROUTE]    K=read-only/non-motor strict KERI #1..#5 route preview (FRAM maze, diagnostic center-2x2 goal, F413 mode2/case8)\r\n");
  trace_printf("[ROUTE]    +=read-only/non-motor saved-FRAM route preview (compiled goals, F413 mode2 diagonal cases)\r\n");
  trace_printf("[RUN-TEST]  x=idle-run-session(1000ms), y=motor-run-session(short), z=search-entry(solver/fallback), j=shortest-entry(solver/fallback)\r\n");
  trace_printf("[HW-TEST]  w=wall, n=wall-distance, :=wall-distance-debug, W=wall-end, O=search-map, G=search-preview, B=search-reset, N=search-step, [/]/@=state/clear/dump, p=switch, i=imu, I=imu-angle, c=imu-accel, b=buzzer, o/0=motor, ~=L/R-break-in-forward-50pct(reset-stop), e=hand-encoder (PUSH/e stops), l=led30s, ;=video START (r2.1 LED test), ,=video STOP (r2.1 timing dump), g=smoke+trace\r\n");
  trace_printf("[TEST]     1=S3straight, 2=S6straight, 3=R90turn, 4=L90turn, 5=S3+R90+S3, F=arm for button; OP mode9/case0/sub0-9=control tune\r\n");
  trace_printf("[TEST]     OP mode2-7/case0/sub0-9=path-code tests\r\n");
  trace_printf("[TUNE]     !/\"/#/$/%%/^/&/*/(/)=OP mode9 case0 sub0..9 shortcut, then V=dump CSV\r\n");
  trace_printf("[HW-ENC]  6=L-motor-fwd, 7=R-motor-fwd, 8=L-motor-rev, 9=R-motor-rev (open-loop+enc)\r\n");
  trace_printf("[BENCH]   {=MOTOR lifted/secured 7..9V bounded sweep; |=read-only calibration/status dump\r\n");
  trace_printf("[OP-UI]   F405-compatible select: PUSH increments 0..9 at each level, FR wall only=enter, mode9 case0=tune, case5=dump all retained logs(bin), case8=side base save, case9=sensor offset save\r\n");
  trace_printf("[OP-UART] P=PUSH increment, E=FR enter; reset via ST-LINK software reset\r\n");
}

static void f413_uart_cli_run_tune_sub(uint8_t sub)
{
  if (g_uart_cli_config.run_tune_sub != NULL)
  {
    g_uart_cli_config.run_tune_sub(sub);
  }
}

void f413_uart_cli_handle_command(uint8_t cmd)
{
  switch (cmd)
  {
    case 'h':
    case 'H':
    case '?':
      f413_uart_cli_print_help();
      break;

    case 'a':
      trace_printf("[NVM-TEST] run all\r\n");
      f413_nvm_diag_run_all_tests();
      break;

    case 'A':
      trace_printf("[NVM-TEST] verify all (load_only)\r\n");
      f413_nvm_diag_verify_all_load_only();
      break;

    case 'd':
      trace_printf("[NVM-TEST] run distance\r\n");
      (void)f413_nvm_diag_run_distance_test();
      break;

    case 'D':
      trace_printf("[NVM-TEST] verify distance (load_only)\r\n");
      (void)f413_nvm_diag_verify_distance_load_only();
      break;

    case 's':
      trace_printf("[NVM-TEST] run sensor\r\n");
      (void)f413_nvm_diag_run_sensor_test();
      break;

    case 'S':
      trace_printf("[NVM-TEST] verify sensor (load_only)\r\n");
      (void)f413_nvm_diag_verify_sensor_load_only();
      break;

    case 'm':
      trace_printf("[NVM-TEST] run maze\r\n");
      (void)f413_nvm_diag_run_maze_test();
      break;

    case 't':
      trace_printf("[NVM-TEST] run trace\r\n");
      (void)f413_nvm_diag_run_trace_log_test();
      break;

    case 'M':
      trace_printf("[NVM-TEST] verify maze (load_only)\r\n");
      (void)f413_nvm_diag_verify_maze_load_only();
      break;

    case 'T':
      trace_printf("[NVM-TEST] verify trace (load_only)\r\n");
      (void)f413_nvm_diag_verify_trace_log_load_only();
      break;

    case 'w':
      if (g_uart_cli_config.run_wall_sensor_test != NULL)
      {
        g_uart_cli_config.run_wall_sensor_test();
      }
      break;

    case 'n':
      if (g_uart_cli_config.run_wall_distance_test != NULL)
      {
        g_uart_cli_config.run_wall_distance_test();
      }
      break;

    case ':':
      if (g_uart_cli_config.run_wall_distance_debug_test != NULL)
      {
        g_uart_cli_config.run_wall_distance_debug_test();
      }
      break;

    case 'W':
      f413_wall_runtime_run_end_monitor_once();
      break;

    case 'p':
      f413_hw_diag_run_switch_test_once();
      break;

    case 'P':
      f413_op_ui_uart_push_once();
      break;

    case 'i':
      f413_imu_diag_run_whoami_test_once();
      break;

    case 'I':
      f413_imu_diag_run_manual_turn_test_once();
      break;

    case 'c':
    case 'C':
      f413_imu_diag_run_accel_test_once();
      break;

    case 'b':
      f413_hw_diag_run_buzzer_test_once();
      break;

    case 'o':
    case '0':
      f413_hw_diag_run_motor_driver_test_once();
      break;

    case '~':
      f413_hw_diag_start_motor_break_in_continuous();
      break;

    case 'e':
      f413_hw_diag_run_encoder_test_once();
      break;

    case '{':
      f413_hw_diag_run_lifted_sweep_once();
      break;

    case '|':
      if (!f413_ctrl_is_running() && !f413_trace_log_auto_is_enabled() && !f413_test_run_is_armed())
        f413_nvm_diag_run_calibration_dump_once();
      else trace_printf("[CAL-DUMP] REFUSED busy\r\n");
      break;

    case 'E':
      f413_op_ui_uart_enter_once();
      break;

    case '!':
      f413_uart_cli_run_tune_sub(0U);
      break;

    case '"':
      f413_uart_cli_run_tune_sub(1U);
      break;

    case '#':
      f413_uart_cli_run_tune_sub(2U);
      break;

    case '$':
      f413_uart_cli_run_tune_sub(3U);
      break;

    case '%':
      f413_uart_cli_run_tune_sub(4U);
      break;

    case '^':
      f413_uart_cli_run_tune_sub(5U);
      break;

    case '&':
      f413_uart_cli_run_tune_sub(6U);
      break;

    case '*':
      f413_uart_cli_run_tune_sub(7U);
      break;

    case '(':
      f413_uart_cli_run_tune_sub(8U);
      break;

    case ')':
      f413_uart_cli_run_tune_sub(9U);
      break;

    case 'G':
      f413_search_step_run_decision_preview_once();
      break;

    case 'B':
      f413_search_step_session_reset();
      trace_printf("[SEARCH-STEP] session reset\r\n");
      break;

    case 'N':
      f413_search_step_run_once();
      break;

    case '[':
      f413_search_step_run_status_once();
      break;

    case ']':
      f413_search_step_run_map_clear_once();
      break;

    case '@':
      f413_search_step_run_map_dump_once();
      break;

    case 'O':
      f413_search_step_run_map_probe_once();
      break;

    case 'q':
    case 'Q':
      f413_trace_diag_run_format_once();
      break;

    case 'r':
      f413_trace_diag_run_append_sample_once();
      break;

    case 'R':
      f413_trace_diag_run_dump_latest_once();
      break;

    case 'v':
      f413_trace_diag_run_dump_csv_once();
      break;

    case 'V':
      f413_trace_diag_run_dump_csv_all_once();
      break;

    case '<':
      f413_trace_diag_run_dump_bin_once();
      break;

    case '>':
      f413_trace_diag_run_dump_bin_all_once();
      break;

    case 'k':
      f413_trace_diag_run_selftest_once();
      break;

    case 'K':
      if (f413_ctrl_is_running() || f413_trace_log_auto_is_enabled() ||
          f413_test_run_is_armed())
      {
        trace_printf("[KERI-PREVIEW] REFUSED control/trace/test-arm active\r\n");
      }
      else
      {
        f413_route_preview_run_once();
      }
      break;

    case '+':
      if (f413_ctrl_is_running() || f413_trace_log_auto_is_enabled() ||
          f413_test_run_is_armed())
      {
        trace_printf("[KERI-RUN-SWEEP] REFUSED control/trace/test-arm active\r\n");
      }
      else
      {
        const uint8_t first = F413_MOTION_ENABLED(F413_MOTION_SHARED_TURNS) ? 7U : 6U;
        trace_printf("[KERI-RUN-SWEEP] START mode=2 cases=%u..9 "
                     "source=FRAM goals=compiled motors=off nvm=read-only\r\n", (unsigned int)first);
        for (uint8_t case_index = first; case_index <= 9U; case_index++)
        {
          trace_printf("[KERI-RUN-SWEEP] CASE %u begin\r\n",
                       (unsigned int)case_index);
          if (f413_route_build_mode2_path(case_index))
          {
            trace_printf("[KERI-RUN-SWEEP] CASE %u path follows\r\n",
                         (unsigned int)case_index);
            f413_path_run_print_preview();
          }
          else
          {
            trace_printf("[KERI-RUN-SWEEP] CASE %u failed\r\n",
                         (unsigned int)case_index);
          }
        }
        trace_printf("[KERI-RUN-SWEEP] END motors=off nvm=read-only\r\n");
      }
      break;

    case 'u':
      if (g_uart_cli_config.trace_run_start != NULL)
      {
        g_uart_cli_config.trace_run_start();
      }
      break;

    case 'U':
      if (g_uart_cli_config.trace_run_stop != NULL)
      {
        g_uart_cli_config.trace_run_stop();
      }
      break;

    case 'l':
    case 'L':
      f413_hw_diag_run_led_test_once();
      break;

    case ';':
      if (f413_strobe_selected())
      {
        if (f413_ctrl_is_running() || f413_hw_fan_is_running() ||
            f413_trace_log_auto_is_enabled() || f413_test_run_is_armed() ||
            f413_strobe_active())
          trace_printf("[STROBE] REFUSED busy\r\n");
        else
          f413_strobe_test();
      }
      else if (ENABLE_AUTO_VIDEO_CAPTURE != 0U)
      {
        trace_printf("[VIDEO-SYNC] optical TEST START fixed-slot SHORT token\r\n");
        f413_hw_emit_video_sync_start_pattern();
      }
      else
      {
        trace_printf("[VIDEO-SYNC] disabled: ENABLE_AUTO_VIDEO_CAPTURE=0\r\n");
      }
      break;

    case ',':
      if (f413_strobe_selected())
      {
        if (f413_ctrl_is_running() || f413_hw_fan_is_running() ||
            f413_trace_log_auto_is_enabled() || f413_test_run_is_armed() ||
            f413_strobe_active())
          trace_printf("[STROBE] REFUSED busy\r\n");
        else
          f413_strobe_dump();
      }
      else if (ENABLE_AUTO_VIDEO_CAPTURE != 0U)
      {
        trace_printf("[VIDEO-SYNC] optical TEST STOP fixed-slot LONG token\r\n");
        f413_hw_emit_video_sync_stop_pattern();
      }
      else
      {
        trace_printf("[VIDEO-SYNC] disabled: ENABLE_AUTO_VIDEO_CAPTURE=0\r\n");
      }
      break;

    case 'g':
      if (g_uart_cli_config.run_hardware_smoke_with_trace != NULL)
      {
        g_uart_cli_config.run_hardware_smoke_with_trace();
      }
      break;

    case 'x':
    case 'X':
      f413_trace_sample_set_context(0U, 0xFFU, 0xFFU, (uint8_t)'x');
      if (g_uart_cli_config.run_idle_trace != NULL)
      {
        g_uart_cli_config.run_idle_trace();
      }
      break;

    case 'y':
    case 'Y':
      f413_trace_sample_set_context(0U, 0xFFU, 0xFFU, (uint8_t)'y');
      if (g_uart_cli_config.run_motor_trace != NULL)
      {
        g_uart_cli_config.run_motor_trace();
      }
      break;

    case 'z':
    case 'Z':
      f413_trace_sample_set_context(1U, 4U, 0xFFU, (uint8_t)'z');
      if (g_uart_cli_config.run_search_trace_entry != NULL)
      {
        g_uart_cli_config.run_search_trace_entry();
      }
      break;

    case 'j':
    case 'J':
      f413_trace_sample_set_context(2U, 1U, 0xFFU, (uint8_t)'j');
      if (g_uart_cli_config.run_shortest_trace_entry != NULL)
      {
        g_uart_cli_config.run_shortest_trace_entry();
      }
      break;

    case '6':
    case '7':
    case '8':
    case '9':
      f413_trace_sample_set_context(8U, 0xFFU, 0xFFU, cmd);
      f413_test_run_run_now(cmd);
      break;

    case '1':
    case '2':
    case '3':
    case '4':
    case '5':
      f413_test_run_arm_for_button(cmd);
      break;

    case 'f':
    case 'F':
      {
        uint8_t arm_id = f413_test_run_is_armed() ? f413_test_run_armed_id() : (uint8_t)'1';
        f413_test_run_arm_for_button(arm_id);
      }
      break;

    case '\r':
    case '\n':
      break;

    default:
      trace_printf("[NVM-TEST] unknown command '%c' (0x%02X)\r\n", (char)cmd, (unsigned int)cmd);
      f413_uart_cli_print_help();
      break;
  }
}
