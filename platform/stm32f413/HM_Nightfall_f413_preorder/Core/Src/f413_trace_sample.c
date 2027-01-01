#include "f413_trace_sample.h"

#include <math.h>
#include <string.h>

#include "f413_control.h"
#include "f413_control_tune_run.h"
#include "f413_hw.h"
#include "f413_nvm_diag.h"
#include "f413_trace_compact.h"
#include "f413_strobe.h"
#include "f413_trace_flags.h"
#include "f413_trace_log.h"
#include "f413_wall_runtime.h"
#include "params.h"
#include "shortest_run_params.h"
#include "trace.h"

static f413_trace_sample_config_t g_config;
static nvm_status_t g_identity_status = NVM_STATUS_UNSUPPORTED;
static nvm_identity_block_t g_identity;
static bool g_identity_valid = false;
static volatile uint8_t g_context_mode = 0xFFU;
static volatile uint8_t g_context_case = 0xFFU;
static volatile uint8_t g_context_sub = 0xFFU;
static volatile uint8_t g_context_test_id = 0U;
static volatile uint16_t g_adc_fr = 0U;
static volatile uint16_t g_adc_r = 0U;
static volatile uint16_t g_adc_fl = 0U;
static volatile uint16_t g_adc_l = 0U;
static volatile uint16_t g_adc_vbat = 0U;
static volatile int32_t g_reserved_i32_0 = 0;
static volatile int32_t g_reserved_i32_1 = 0;
static volatile int32_t g_reserved_i32_2 = 0;
static volatile int32_t g_reserved_i32_3 = 0;
static volatile uint16_t g_reserved_u16_0 = 0U;
static volatile uint16_t g_reserved_u16_1 = 0U;
static volatile uint32_t g_front_match_generation = 0U;
static volatile uint8_t g_front_match_active = 0U;
static volatile uint8_t g_front_match_phase = 0U;
static volatile int32_t g_front_match_fr_mm_x1000 = 0;
static volatile int32_t g_front_match_fl_mm_x1000 = 0;
static volatile int32_t g_front_match_position_error_mm_x1000 = 0;
static volatile int32_t g_front_match_yaw_error_mm_x1000 = 0;
static volatile uint16_t g_front_match_state_elapsed_ms = 0U;
static uint8_t g_last_test_id = 0U;
static f413_run_session_abort_reason_t g_last_test_abort_reason = F413_RUN_SESSION_ABORT_NONE;
static float g_last_test_distance_mm = 0.0f;
static float g_last_test_angle_deg = 0.0f;

static uint32_t f413_trace_sample_tick(void)
{
  if (g_config.get_tick_ms != NULL)
  {
    return g_config.get_tick_ms();
  }
  return 0U;
}

static int32_t f413_trace_sample_scale_float(float value, float scale)
{
  float scaled = value * scale;

  if (scaled > 2147483000.0f)
  {
    return 2147483000L;
  }
  if (scaled < -2147483000.0f)
  {
    return -2147483000L;
  }
  return (int32_t)lrintf(scaled);
}

static bool f413_trace_sample_read_adc(uint16_t* fr,
                                       uint16_t* r,
                                       uint16_t* fl,
                                       uint16_t* l,
                                       uint16_t* vbat)
{
  if (g_config.read_adc_raw != NULL)
  {
    return g_config.read_adc_raw(fr, r, fl, l, vbat);
  }
  return false;
}

static void f413_trace_sample_fill_common(nvm_trace_log_record_t* out)
{
  out->target_distance_x1000 = f413_trace_sample_scale_float(f413_ctrl_get_target_distance(), 1000.0f);
  out->distance_mm = f413_trace_sample_scale_float(f413_ctrl_get_distance(), 1.0f);
  out->angle_mdeg = f413_trace_sample_scale_float(f413_ctrl_get_log_angle(), 1000.0f);
  out->target_velocity_mm_s = f413_trace_sample_scale_float(f413_ctrl_get_target_velocity(), 1.0f);
  out->real_velocity_mm_s = f413_trace_sample_scale_float(f413_ctrl_get_real_velocity(), 1.0f);
  out->accel_velocity_mm_s = f413_trace_sample_scale_float(f413_ctrl_get_accel_velocity(), 1.0f);
  out->target_omega_mdps = f413_trace_sample_scale_float(f413_ctrl_get_target_omega(), 1000.0f);
  out->real_omega_mdps = f413_trace_sample_scale_float(f413_ctrl_get_log_real_omega(), 1000.0f);
  out->gyro_z_raw_mdps = f413_trace_sample_scale_float(f413_ctrl_get_gyro_z_raw(), 1000.0f);
  out->target_angle_mdeg = f413_trace_sample_scale_float(f413_ctrl_get_target_angle(), 1000.0f);
  out->accel_forward_mm_s2 = f413_trace_sample_scale_float(f413_ctrl_get_accel_forward(), 1.0f);
  out->motor_out_l = f413_ctrl_get_motor_out_l();
  out->motor_out_r = f413_ctrl_get_motor_out_r();
}

static void f413_trace_sample_fill_tune_fields(nvm_trace_log_record_t* out)
{
  out->reserved_i32_0 = f413_trace_sample_scale_float(f413_ctrl_tune_get_reference(), 1000.0f);
  out->reserved_i32_1 = (int32_t)f413_ctrl_tune_get_axis();
  out->reserved_i32_2 = f413_trace_sample_scale_float(f413_ctrl_get_target_distance(), 1000.0f);
  out->reserved_i32_3 = f413_trace_sample_scale_float(f413_ctrl_get_target_angle(), 1000.0f);
  out->reserved_u16_0 = (uint16_t)(((uint16_t)f413_ctrl_tune_get_axis() << 8U) |
                                   (uint16_t)f413_ctrl_tune_get_pattern());
  out->reserved_u16_1 = (uint16_t)f413_ctrl_tune_get_set();
}

static void f413_trace_sample_fill_flags(nvm_trace_log_record_t* out)
{
  out->flags = f413_hw_stop_switch_pressed()
                   ? NIGHTFALL_F413_TRACE_SWITCH_FLAG
                   : 0U;
  if (f413_ctrl_angle_target_enabled())
  {
    out->flags |= NIGHTFALL_F413_TRACE_ANGLE_TARGET_FLAG;
  }
}

static void f413_trace_sample_fill_context(nvm_trace_log_record_t* out)
{
  out->op_mode = g_context_mode;
  out->op_case = g_context_case;
  out->op_sub = g_context_sub;
  out->test_id = g_context_test_id;
}

static void f413_trace_sample_fill_front_match(nvm_trace_log_record_t* out)
{
  uint32_t generation_before;
  uint32_t generation_after;
  uint8_t active;
  uint8_t phase;
  int32_t fr_mm_x1000;
  int32_t fl_mm_x1000;
  int32_t position_error_mm_x1000;
  int32_t yaw_error_mm_x1000;
  uint16_t state_elapsed_ms;

  generation_before = g_front_match_generation;
  if ((generation_before & 1U) != 0U)
  {
    return;
  }
  active = g_front_match_active;
  phase = g_front_match_phase;
  fr_mm_x1000 = g_front_match_fr_mm_x1000;
  fl_mm_x1000 = g_front_match_fl_mm_x1000;
  position_error_mm_x1000 = g_front_match_position_error_mm_x1000;
  yaw_error_mm_x1000 = g_front_match_yaw_error_mm_x1000;
  state_elapsed_ms = g_front_match_state_elapsed_ms;
  generation_after = g_front_match_generation;
  if (!active || (generation_before != generation_after) ||
      ((generation_after & 1U) != 0U))
  {
    return;
  }

  out->reserved_i32_0 = fr_mm_x1000;
  out->reserved_i32_1 = fl_mm_x1000;
  out->reserved_i32_2 = position_error_mm_x1000;
  out->reserved_i32_3 = yaw_error_mm_x1000;
  out->reserved_u16_0 = (uint16_t)(F413_TRACE_SAMPLE_FRONT_MATCH_MARKER | phase);
  out->reserved_u16_1 = state_elapsed_ms;
}

void f413_trace_sample_config(const f413_trace_sample_config_t* config)
{
  if (config != NULL)
  {
    g_config = *config;
  }
}

void f413_trace_sample_set_identity(nvm_status_t status, const nvm_identity_block_t* identity)
{
  g_identity_status = status;
  g_identity_valid = false;
  if (identity != NULL)
  {
    g_identity = *identity;
    g_identity_valid = true;
  }
}

void f413_trace_sample_set_context(uint8_t mode, uint8_t op_case, uint8_t sub, uint8_t test_id)
{
  g_context_mode = mode;
  g_context_case = op_case;
  g_context_sub = sub;
  g_context_test_id = test_id;
}

void f413_trace_sample_get_context(uint8_t* mode, uint8_t* op_case, uint8_t* sub, uint8_t* test_id)
{
  if (mode != NULL)
  {
    *mode = g_context_mode;
  }
  if (op_case != NULL)
  {
    *op_case = g_context_case;
  }
  if (sub != NULL)
  {
    *sub = g_context_sub;
  }
  if (test_id != NULL)
  {
    *test_id = g_context_test_id;
  }
}

void f413_trace_sample_set_front_match(bool active,
                                       uint8_t phase,
                                       float fr_mm,
                                       float fl_mm,
                                       float position_error_mm,
                                       float yaw_error_mm,
                                       uint16_t state_elapsed_ms)
{
  g_front_match_generation += 1U;
  g_front_match_active = 0U;
  g_front_match_phase = phase;
  g_front_match_fr_mm_x1000 = f413_trace_sample_scale_float(fr_mm, 1000.0f);
  g_front_match_fl_mm_x1000 = f413_trace_sample_scale_float(fl_mm, 1000.0f);
  g_front_match_position_error_mm_x1000 =
      f413_trace_sample_scale_float(position_error_mm, 1000.0f);
  g_front_match_yaw_error_mm_x1000 =
      f413_trace_sample_scale_float(yaw_error_mm, 1000.0f);
  g_front_match_state_elapsed_ms = state_elapsed_ms;
  g_front_match_active = active ? 1U : 0U;
  g_front_match_generation += 1U;
}

void f413_trace_sample_update_observe_cache(void)
{
  nvm_trace_log_record_t rec;
  uint16_t adc_fr = 0U;
  uint16_t adc_r = 0U;
  uint16_t adc_fl = 0U;
  uint16_t adc_l = 0U;
  uint16_t adc_vbat = 0U;

#if (NIGHTFALL_F413_DISABLE_WALL_TRACE_OBSERVE == 0U)
  memset(&rec, 0, sizeof(rec));
  if (f413_wall_runtime_fill_observe(&rec, f413_trace_log_get_mode_flags()))
  {
    g_adc_fr = rec.adc_fr;
    g_adc_r = rec.adc_r;
    g_adc_fl = rec.adc_fl;
    g_adc_l = rec.adc_l;
    g_adc_vbat = rec.adc_vbat;
    g_reserved_i32_0 = rec.reserved_i32_0;
    g_reserved_i32_1 = rec.reserved_i32_1;
    g_reserved_i32_2 = rec.reserved_i32_2;
    g_reserved_i32_3 = rec.reserved_i32_3;
    g_reserved_u16_0 = rec.reserved_u16_0;
    g_reserved_u16_1 = rec.reserved_u16_1;
    return;
  }
#endif

  if (f413_trace_sample_read_adc(&adc_fr, &adc_r, &adc_fl, &adc_l, &adc_vbat))
  {
    g_adc_fr = adc_fr;
    g_adc_r = adc_r;
    g_adc_fl = adc_fl;
    g_adc_l = adc_l;
    g_adc_vbat = adc_vbat;
  }
}

void f413_trace_sample_emit_extra_csv_meta(void)
{
  trace_printf("#machine_config_status=%s\r\n#param_profile_id=%lu\r\n#params_tune_version=%s\r\n",
      f413_machine_status_name(f413_machine_status()),
      (unsigned long)f413_machine_profile_id(), f413_machine_profile_name());
  trace_printf("#motor_forward_in2_high=%u,%u\r\n#encoder_sign=%d,%d\r\n",
      f413_machine_hardware()->left_forward_in2_high,
      f413_machine_hardware()->right_forward_in2_high,
      f413_machine_hardware()->encoder_sign_l, f413_machine_hardware()->encoder_sign_r);
  trace_printf("#imu_forward_accel_reg=0x%02X\r\n#imu_forward_accel_sign=%d\r\n#imu_forward_offset_mm=%.3f\r\n#battery_divider_ratio=%.6f\r\n",
      f413_machine_hardware()->imu_forward_accel_reg,
      f413_machine_hardware()->imu_forward_accel_sign,
      (double)f413_machine_hardware()->imu_forward_offset_mm,
      (double)f413_machine_hardware()->battery_divider_ratio);
  trace_printf("#accel_forward_reference=yaw_centre_bias_removed_no_gravity_comp\r\n");
  trace_printf("#front_distance_reference=%s\r\n#front_alignment_target_mm=%.2f\r\n",
      f413_machine_front_distance_body_centre() ? "body_centre" : "legacy_profile",
      (double)F_ALIGN_TARGET_MM);
  trace_printf("#front_distance_reference_meta_source=dump_time_profile\r\n");
  trace_printf("#side_distance_reference=%s\r\n#side_distance_reference_meta_source=dump_time_profile\r\n",
      f413_machine_side_distance_body_centre() ? "body_centre" : "legacy_profile");
  trace_printf("#accel_velocity_mm_s=encoder_avg_plus_accel_half_window\r\n");
  trace_printf("#velocity_accel_comp_window_ms=%u\r\n",
               (unsigned int)f413_ctrl_get_velocity_accel_comp_window_ms());
  trace_printf("#velocity_accel_comp_control=%u\r\n",
               f413_ctrl_velocity_accel_comp_control_enabled() ? 1U : 0U);
  trace_printf("#velocity_accel_comp_turn_control=%u\r\n",
               f413_ctrl_velocity_accel_comp_turn_control_enabled() ? 1U : 0U);
  trace_printf("#velocity_turn_control_source=%s\r\n",
               f413_ctrl_velocity_accel_comp_turn_control_enabled() ?
                   "accel_comp" : "encoder_lpf");
  trace_printf("#omega_ff_lead_time_s=%.6f\r\n", (double)FF_OMEGA_LEAD_TIME_S);
  trace_printf("#omega_ff_lead_mode4_180_time_s=%.6f\r\n#omega_ff_lead_mode4_180_meta_source=dump_time_profile\r\n",
      (double)(F413_MOTION_ENABLED(F413_MOTION_MODE4_180_TRAJECTORY_FF) ? 0.0f :
          (F413_MOTION_ENABLED(F413_MOTION_MODE4_180_LEAD) ?
              FF_OMEGA_LEAD_MODE4_180_TIME_S : FF_OMEGA_LEAD_TIME_S)));
  trace_printf("#omega_trajectory_ff_mode4_180=%u\r\n#omega_trajectory_ff_mode4_180_meta_source=dump_time_profile\r\n",
      F413_MOTION_ENABLED(F413_MOTION_MODE4_180_TRAJECTORY_FF) ? 1U : 0U);
  trace_printf("#omega_trajectory_ff_pwm_mode4_180=%.6f\r\n#omega_trajectory_ff_accel_pwm_mode4_180=%.9f\r\n",
      (double)FF_OMEGA_TRAJECTORY_PWM_MODE4_180, (double)FF_OMEGA_TRAJECTORY_ACCEL_PWM_MODE4_180);
  trace_printf("#omega_ff_lead_max_dps=%.3f\r\n", (double)FF_OMEGA_LEAD_MAX_DPS);
  trace_printf("#omega_ff_pwm_fan_on=%.6f\r\n", (double)FF_OMEGA_PWM_FAN_ON);
  trace_printf("#omega_ff_accel_pwm_fan_on=%.9f\r\n", (double)FF_OMEGA_ACCEL_PWM_FAN_ON);
  trace_printf("#omega_ff_pwm_fan_off=%.6f\r\n", (double)FF_OMEGA_PWM_FAN_OFF);
  trace_printf("#omega_ff_accel_pwm_fan_off=%.9f\r\n", (double)FF_OMEGA_ACCEL_PWM_FAN_OFF);
  trace_printf("#translation_ff_static_pwm_fan_on=%.6f\r\n",
               (double)FF_TRANSLATION_STATIC_PWM_FAN_ON);
  trace_printf("#translation_ff_velocity_pwm_fan_on=%.9f\r\n",
               (double)FF_TRANSLATION_VELOCITY_PWM_FAN_ON);
  trace_printf("#translation_ff_accel_pwm_fan_on=%.9f\r\n",
               (double)FF_TRANSLATION_ACCEL_PWM_FAN_ON);
  trace_printf("#translation_ff_static_pwm_fan_off=%.6f\r\n",
               (double)FF_TRANSLATION_STATIC_PWM_FAN_OFF);
  trace_printf("#translation_ff_velocity_pwm_fan_off=%.9f\r\n",
               (double)FF_TRANSLATION_VELOCITY_PWM_FAN_OFF);
  trace_printf("#translation_ff_accel_pwm_fan_off=%.9f\r\n",
               (double)FF_TRANSLATION_ACCEL_PWM_FAN_OFF);
  trace_printf("#search_step_context=op_mode1_case1_to_8:op_sub=(y<<4)|x,test_id=0x80|(next_rel<<2)|dir\r\n");
  trace_printf("#search_event_wall_read=wall_read_fr,wall_read_r,wall_read_fl,wall_read_l are latest wall-snapshot deltas used for search map update; adc_fr/r/fl/l remain event-time snapshot deltas\r\n");
  trace_printf("#search_event_front_match=motion_arg0/1 packed marker=0xA status,elapsed_5ms,position_error_0.05mm,yaw_error_0.05mm\r\n");
  trace_printf("#front_match_trace=mode1_case0_sub4 marker=0x%04X active_period_ms=%lu idle_period_ms=%lu\r\n",
               (unsigned int)F413_TRACE_SAMPLE_FRONT_MATCH_MARKER,
               (unsigned long)MATCH_POS_TRACE_PERIOD_MS,
               (unsigned long)MATCH_POS_TRACE_IDLE_PERIOD_MS);
  trace_printf("#front_match_reserved_i32=fr_mm_x1000,fl_mm_x1000,position_error_mm_x1000,yaw_error_mm_x1000\r\n");
  trace_printf("#front_match_reserved_u16=marker_or_phase,state_or_recovery_elapsed_ms\r\n");
  trace_printf("#auto_ram_staging=default_fast_period_ms=1,slow_every_fast_records=%u,omega_quantum_mdps=%ld,fast_capacity=%u,seq_reconstructed=1,scope=legacy\r\n",
               (unsigned int)F413_TRACE_COMPACT_SLOW_PERIOD_RECORDS,
               (long)F413_TRACE_COMPACT_OMEGA_QUANTUM_MDPS,
               (unsigned int)F413_TRACE_COMPACT_USABLE_RECORDS);
  if (f413_strobe_selected())
    trace_printf("#path_delta=tim5_each_tick=1,ram_bytes=%lu,ring_limit=%lu,snapshot_limit=%lu,slow_every=4\r\n",
                 (unsigned long)F413_TRACE_LOG_IDLE_SCRATCH_BYTES,
                 (unsigned long)nvm_trace_ring_capacity(), (unsigned long)nvm_trace_path_capacity());
  trace_printf("#path_trace=prepare_period_ms=%u,motion_period_ms=%u,actual_period_from_timestamp=1\r\n",
               f413_strobe_selected() ? 1U : (unsigned int)F413_TRACE_LOG_PATH_PREPARE_PERIOD_MS,
               (unsigned int)F413_TRACE_LOG_PATH_MOTION_PERIOD_MS);
  trace_printf("#chained_offset_wall_end=%u,exit_plus_next_entry=1,front_target_priority=1\r\n",
               F413_MOTION_ENABLED(F413_MOTION_CHAINED_OFFSET_WALL_END) ? 1U : 0U);
  trace_printf("#short_wall_end_all=%u,scope=existing_wall_end_gates,long_window_fallback=1\r\n",
               F413_MOTION_ENABLED(F413_MOTION_SHORT_WALL_END_ALL) ? 1U : 0U);
  trace_printf("#short_wall_end_straight_add_mm=mode2:%.1f,mode3:%.1f,mode4:%.1f,mode5:%.1f,mode6:%.1f,mode7:%.1f\r\n",
               (double)shortestRunModeParams2.dist_wall_end_short_add,
               (double)shortestRunModeParams3.dist_wall_end_short_add,
               (double)shortestRunModeParams4.dist_wall_end_short_add,
               (double)shortestRunModeParams5.dist_wall_end_short_add,
               (double)shortestRunModeParams6.dist_wall_end_short_add,
               (double)shortestRunModeParams7.dist_wall_end_short_add);
  trace_printf("#chained_short_wall_end=%u,window_ms=%u,drop_adc=%u,past_min_adc=%u,confirm=%u,prepare_ms=%u\r\n",
               F413_MOTION_ENABLED(F413_MOTION_CHAINED_SHORT_WALL_END) ? 1U : 0U,
               (unsigned int)F413_WALL_RUNTIME_SHORT_WINDOW_MS,
               (unsigned int)F413_WALL_RUNTIME_SHORT_DROP_ADC,
               (unsigned int)F413_WALL_RUNTIME_SHORT_PRESENT_ADC,
               (unsigned int)F413_WALL_RUNTIME_SHORT_CONFIRM_SAMPLES,
               (unsigned int)F413_WALL_RUNTIME_CHAINED_PREPARE_MS);
#if (NIGHTFALL_F413_DISABLE_WALL_TRACE_OBSERVE == 0U)
  trace_printf("#wall_trace_observe=%u\r\n", (unsigned int)F413_WALL_RUNTIME_TRACE_VERSION);
  trace_printf("#wall_trace_reserved_i32=deriv_r,deriv_l,detected_deriv_r,detected_deriv_l\r\n");
  trace_printf("#wall_trace_reserved_u16_0=flags\r\n");
  trace_printf("#wall_trace_short_flags=active:0x0800,right:0x1000,left:0x2000,long_derivative_fields_unchanged=1\r\n");
  trace_printf("#wall_trace_reserved_u16_1=dist_q4_lr\r\n");
  trace_printf("#wall_end_deriv=window=%u,total=%u,divisor=%d,fall_threshold=%u,confirm=%u\r\n",
               (unsigned int)F413_WALL_RUNTIME_END_DERIV_WINDOW_SAMPLES,
               (unsigned int)F413_WALL_RUNTIME_END_DERIV_BUFFER_SAMPLES,
               F413_WALL_RUNTIME_END_DERIV_DIVISOR,
               (unsigned int)WALL_END_DERIV_FALL_THR,
               (unsigned int)F413_WALL_RUNTIME_END_DERIV_CONFIRM_SAMPLES);
#else
  trace_printf("#wall_trace_observe=disabled\r\n");
#endif
  f413_control_tune_emit_extra_csv_meta();
  if ((g_identity_status == NVM_STATUS_OK) && g_identity_valid)
  {
    f413_nvm_diag_emit_identity_meta(&g_identity);
  }
  else
  {
    trace_printf("#fw_identity_status=%d\r\n", (int)g_identity_status);
  }
  if (g_last_test_id != 0U)
  {
    trace_printf("#last_test_id=%c\r\n", (char)g_last_test_id);
    trace_printf("#last_test_status=%s\r\n",
                 (g_last_test_abort_reason == F413_RUN_SESSION_ABORT_NONE) ? "OK" :
                 f413_run_session_abort_reason_to_text(g_last_test_abort_reason));
    trace_printf("#last_test_dist_mm=%.0f\r\n", (double)g_last_test_distance_mm);
    trace_printf("#last_test_angle_deg=%.0f\r\n", (double)g_last_test_angle_deg);
  }
}

void f413_trace_sample_fill(nvm_trace_log_record_t* out, uint32_t seq)
{
  uint16_t adc_fr = 0U;
  uint16_t adc_r = 0U;
  uint16_t adc_fl = 0U;
  uint16_t adc_l = 0U;
  uint16_t adc_vbat = 0U;

  if (out == NULL)
  {
    return;
  }

  memset(out, 0, sizeof(*out));
  out->seq = seq;
  out->timestamp_ms = f413_trace_sample_tick();
  f413_trace_sample_fill_common(out);
  if (f413_ctrl_is_running())
  {
    out->encoder_l = f413_ctrl_get_log_encoder_delta_l();
    out->encoder_r = f413_ctrl_get_log_encoder_delta_r();
  }
  else
  {
    if (g_config.encoder_l_count != NULL)
    {
      out->encoder_l = g_config.encoder_l_count();
    }
    if (g_config.encoder_r_count != NULL)
    {
      out->encoder_r = g_config.encoder_r_count();
    }
  }
#if (NIGHTFALL_F413_DISABLE_WALL_TRACE_OBSERVE == 0U)
  if (f413_wall_runtime_fill_observe(out, f413_trace_log_get_mode_flags()))
  {
    adc_fr = out->adc_fr;
    adc_r = out->adc_r;
    adc_fl = out->adc_fl;
    adc_l = out->adc_l;
    adc_vbat = out->adc_vbat;
  }
  else
#endif
  if (f413_trace_sample_read_adc(&adc_fr, &adc_r, &adc_fl, &adc_l, &adc_vbat))
  {
    out->adc_fr = adc_fr;
    out->adc_r = adc_r;
    out->adc_fl = adc_fl;
    out->adc_l = adc_l;
    out->adc_vbat = adc_vbat;
  }
  if ((f413_trace_log_get_mode_flags() & NIGHTFALL_F413_TRACE_MODE_TUNE_FLAG) != 0U)
  {
    f413_trace_sample_fill_tune_fields(out);
  }
  f413_trace_sample_fill_flags(out);
  f413_trace_sample_fill_context(out);
  f413_trace_sample_fill_front_match(out);
}

void f413_trace_sample_fill_control(nvm_trace_log_record_t* out,
                                    uint32_t seq,
                                    uint32_t timestamp_ms,
                                    uint16_t mode_flags)
{
  if (out == NULL)
  {
    return;
  }

  memset(out, 0, sizeof(*out));
  out->seq = seq;
  out->timestamp_ms = timestamp_ms;
  f413_trace_sample_fill_common(out);
  out->encoder_l = f413_ctrl_get_log_encoder_delta_l();
  out->encoder_r = f413_ctrl_get_log_encoder_delta_r();
  out->adc_fr = g_adc_fr;
  out->adc_r = g_adc_r;
  out->adc_fl = g_adc_fl;
  out->adc_l = g_adc_l;
  out->adc_vbat = g_adc_vbat;
  out->reserved_i32_0 = g_reserved_i32_0;
  out->reserved_i32_1 = g_reserved_i32_1;
  out->reserved_i32_2 = g_reserved_i32_2;
  out->reserved_i32_3 = g_reserved_i32_3;
  out->reserved_u16_0 = g_reserved_u16_0;
  out->reserved_u16_1 = g_reserved_u16_1;
  (void)f413_wall_runtime_fill_snapshot_fields(out, mode_flags);
  if ((mode_flags & NIGHTFALL_F413_TRACE_MODE_TUNE_FLAG) != 0U)
  {
    f413_trace_sample_fill_tune_fields(out);
  }
  f413_trace_sample_fill_flags(out);
  f413_trace_sample_fill_context(out);
  f413_trace_sample_fill_front_match(out);
}

void f413_trace_sample_record_result(uint8_t test_id,
                                     f413_run_session_abort_reason_t abort_reason,
                                     float distance_mm,
                                     float angle_deg)
{
  g_last_test_id = test_id;
  g_last_test_abort_reason = abort_reason;
  g_last_test_distance_mm = distance_mm;
  g_last_test_angle_deg = angle_deg;
}
