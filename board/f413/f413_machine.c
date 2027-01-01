#include "f413_machine.h"
#include <math.h>
#include <string.h>

static f413_machine_status_t s_status;
static f413_machine_selection_t s_selection;
static f413_runtime_params_t s_params;

static bool coordinate_valid(int32_t x, int32_t y, int32_t size)
{
  return x >= 0 && y >= 0 && x < size && y < size;
}

static bool maze_params_valid(const f413_scalar_params_t *s)
{
  if (s->v_MAZE_SIZE != F413_COMPILED_MAZE_SIZE ||
      !coordinate_valid(s->v_START_X, s->v_START_Y, s->v_MAZE_SIZE) ||
      !coordinate_valid(s->v_GOAL_X, s->v_GOAL_Y, s->v_MAZE_SIZE)) return false;
  const int32_t goals[9][2] = {
    {s->v_GOAL1_X, s->v_GOAL1_Y}, {s->v_GOAL2_X, s->v_GOAL2_Y},
    {s->v_GOAL3_X, s->v_GOAL3_Y}, {s->v_GOAL4_X, s->v_GOAL4_Y},
    {s->v_GOAL5_X, s->v_GOAL5_Y}, {s->v_GOAL6_X, s->v_GOAL6_Y},
    {s->v_GOAL7_X, s->v_GOAL7_Y}, {s->v_GOAL8_X, s->v_GOAL8_Y},
    {s->v_GOAL9_X, s->v_GOAL9_Y},
  };
  bool any_goal = false;
  for (size_t i = 0; i < 9; ++i) {
    if (!coordinate_valid(goals[i][0], goals[i][1], s->v_MAZE_SIZE)) return false;
    /* Shared solver convention: (0,0) is an unused goal slot. */
    any_goal |= goals[i][0] != 0 || goals[i][1] != 0;
  }
  return any_goal;
}

static bool valid_end(int32_t high, int32_t low)
{
  return high > 0 && high <= 4095 && low >= 0 && low <= high;
}

static bool valid_thresholds(f413_wall_thresholds_t t)
{
  /* The runtime fills a zero threshold from the unit's scalar defaults. */
  return t.right_high <= 4095 && t.left_high <= 4095 &&
         t.right_low <= 4095 && t.left_low <= 4095 &&
         (t.right_high == 0 || t.right_low <= t.right_high) &&
         (t.left_high == 0 || t.left_low <= t.left_high);
}

static bool wall_config_valid(const f413_unit_config_t *unit)
{
  const f413_unit_wall_t *w = unit->wall;
  if (w == NULL || w->family != unit->family || w->board_id != unit->board_id ||
      w->unit_serial != unit->unit_serial || w->load_sensor_luts == NULL)
    return false;
#define X(type, name)
#define WALL_FIELD(type, name) if (!isfinite((double)w->v_##name)) return false;
#include "f413_param_fields.def"
#undef X
  if (w->v_WALL_BASE_FR <= 0 || w->v_WALL_BASE_FR >= 4095 ||
      w->v_WALL_BASE_FL <= 0 || w->v_WALL_BASE_FL >= 4095 ||
      w->v_WALL_BASE_R <= 0 || w->v_WALL_BASE_R >= 4095 ||
      w->v_WALL_BASE_L <= 0 || w->v_WALL_BASE_L >= 4095 ||
      !valid_end(w->v_WALL_END_THR_R_HIGH, w->v_WALL_END_THR_R_LOW) ||
      !valid_end(w->v_WALL_END_THR_L_HIGH, w->v_WALL_END_THR_L_LOW) ||
      !valid_end(w->v_WALL_END_SHORT_PRESENT_ADC, 0) ||
      !valid_end(w->v_WALL_END_SHORT_DROP_ADC, 0) ||
      w->v_WALL_CTRL_DIFF_MARGIN < 0 || w->v_WALL_CTRL_DIFF_MARGIN > 4095 ||
      w->v_WALL_DIAGONAL_THR < 0 || w->v_WALL_DIAGONAL_THR >= 4095 ||
      w->v_WALL_ALIGN_FRONT_FACTOR <= 0 || w->v_WALL_ALIGN_SIDE_FACTOR <= 0 ||
      w->v_WALL_ALIGN_FRONT_FACTOR * w->v_WALL_BASE_FR >= 4095 ||
      w->v_WALL_ALIGN_FRONT_FACTOR * w->v_WALL_BASE_FL >= 4095 ||
      w->v_WALL_ALIGN_SIDE_FACTOR * w->v_WALL_BASE_R >= 4095 ||
      w->v_WALL_ALIGN_SIDE_FACTOR * w->v_WALL_BASE_L >= 4095 ||
      (w->v_WALL_TURN_REFERENCE_MM != 0.0f &&
       w->v_WALL_TURN_REFERENCE_MM <= w->v_F_ALIGN_TARGET_MM) ||
      w->v_SENSOR_DIST_GAIN <= 0 || w->v_F_ALIGN_TOO_CLOSE_MM <= 0 ||
      w->v_F_ALIGN_TOO_CLOSE_MM >= w->v_F_ALIGN_TARGET_MM)
    return false;
  for (size_t i = 0; i < 2; ++i) {
    const f413_search_wall_t *s = &w->search[i];
    if (!valid_thresholds(s->end) || !isfinite(s->sensor_kx) ||
        s->sensor_kx < 0.3f || s->sensor_kx > 2.0f ||
        !isfinite(s->fwall_kx) || !isfinite(s->kp_wall)) return false;
  }
  for (size_t i = 0; i < 6; ++i) {
    const f413_mode_wall_t *m = &w->modes[i];
    if (!valid_thresholds(m->end) || !isfinite(m->fwall_kx)) return false;
    for (size_t c = 0; c < 9; ++c)
      if (!isfinite(m->kp_wall[c]) || !isfinite(m->kp_diagonal[c])) return false;
  }
  return true;
}

/* Merge once, before any consumer can read the boot-selected parameters.
 * Travel distances, velocities and motion policy remain with the board. */
static void apply_wall_config(f413_runtime_params_t *dst, const f413_unit_wall_t *w)
{
#define X(type, name)
#define WALL_FIELD(type, name) dst->scalar.v_##name = w->v_##name;
#include "f413_param_fields.def"
#undef X
  for (size_t i = 0; i < 2; ++i) {
    SearchRunParams_t *s = &dst->search[i];
    const f413_search_wall_t *cfg = &w->search[i];
    s->sensor_kx = cfg->sensor_kx;
    s->fwall_kx = cfg->fwall_kx;
    s->kp_wall = cfg->kp_wall;
    s->wall_end_thr_r_high = cfg->end.right_high;
    s->wall_end_thr_r_low = cfg->end.right_low;
    s->wall_end_thr_l_high = cfg->end.left_high;
    s->wall_end_thr_l_low = cfg->end.left_low;
  }
  for (size_t i = 0; i < 6; ++i) {
    ShortestRunModeParams_t *m = &dst->modes[i];
    const f413_mode_wall_t *cfg = &w->modes[i];
    m->fwall_kx = cfg->fwall_kx;
    m->wall_end_thr_r_high = cfg->end.right_high;
    m->wall_end_thr_r_low = cfg->end.right_low;
    m->wall_end_thr_l_high = cfg->end.left_high;
    m->wall_end_thr_l_low = cfg->end.left_low;
    for (size_t c = 0; c < 9; ++c) {
      dst->cases[i][c].kp_wall = cfg->kp_wall[c];
      dst->cases[i][c].kp_diagonal = cfg->kp_diagonal[c];
    }
  }
}

f413_machine_status_t f413_machine_resolve(
    nvm_status_t status, const nvm_identity_block_t *id,
    const uint32_t uid[3], const f413_board_config_t *boards, size_t board_count,
    const f413_unit_config_t *units, size_t unit_count,
    f413_machine_selection_t *out)
{
  f413_machine_selection_t candidate = {0};
  size_t i;
  bool bound;
  if (out == NULL) return F413_MACHINE_CONFIG_INVALID;
  memset(out, 0, sizeof(*out));
  if (status != NVM_STATUS_OK || id == NULL ||
      nvm_identity_validate(id) != NVM_STATUS_OK ||
      id->unit_serial == 0U || id->hw_rev_major > 255U || id->hw_rev_minor > 255U ||
      (id->board_id >> 8) != (((uint32_t)id->hw_rev_major << 8) | id->hw_rev_minor))
    return F413_MACHINE_ID_INVALID;
  if (boards == NULL || units == NULL || uid == NULL) return F413_MACHINE_CONFIG_INVALID;
  for (i = 0; i < board_count; ++i) {
    if (boards[i].family == id->family && boards[i].board_id == id->board_id) {
      if (candidate.board != NULL) return F413_MACHINE_CONFIG_INVALID;
      candidate.board = &boards[i];
    }
  }
  if (candidate.board == NULL) return F413_MACHINE_BOARD_UNKNOWN;
  if (candidate.board->layout != F413_LAYOUT_MINI_R2) return F413_MACHINE_LAYOUT_UNSUPPORTED;
  for (i = 0; i < unit_count; ++i) {
    if (units[i].family == id->family && units[i].board_id == id->board_id &&
        units[i].unit_serial == id->unit_serial) {
      if (candidate.unit != NULL) return F413_MACHINE_CONFIG_INVALID;
      candidate.unit = &units[i];
    }
  }
  if (candidate.unit == NULL) return F413_MACHINE_UNIT_UNKNOWN;
  bound = (id->mcu_uid[0] | id->mcu_uid[1] | id->mcu_uid[2]) != 0U;
  if ((candidate.unit->require_uid && !bound) ||
      (bound && (id->mcu_uid[0] != uid[0] || id->mcu_uid[1] != uid[1] || id->mcu_uid[2] != uid[2])))
    return F413_MACHINE_UID_MISMATCH;
  if (id->capability_flags != 0U && id->capability_flags != candidate.board->capabilities)
    return F413_MACHINE_CONFIG_INVALID; /* Legacy zero = inherit board capabilities. */
  candidate.profile = candidate.unit->profile_override != NULL ?
      candidate.unit->profile_override : candidate.board->default_profile;
  if (candidate.profile == NULL || candidate.profile->family != id->family ||
      candidate.profile->board_id != id->board_id || candidate.profile->id == 0U ||
      (id->default_param_profile != 0U && id->default_param_profile != candidate.profile->id))
    return F413_MACHINE_PROFILE_MISMATCH;
  candidate.hardware = candidate.unit->hardware_override != NULL ?
      *candidate.unit->hardware_override : candidate.board->hardware;
  const f413_hardware_config_t *hw = &candidate.hardware;
  const f413_param_profile_t *p = candidate.profile;
  if ((hw->encoder_sign_l != 1 && hw->encoder_sign_l != -1) ||
      (hw->encoder_sign_r != 1 && hw->encoder_sign_r != -1) ||
      (hw->imu_forward_accel_sign != 1 && hw->imu_forward_accel_sign != -1) ||
      (hw->imu_forward_accel_reg != 0x28U && hw->imu_forward_accel_reg != 0x2AU) ||
      !isfinite(hw->encoder_cpr) || hw->encoder_cpr <= 0.0f ||
      !isfinite(hw->tread_mm) || hw->tread_mm <= 0.0f ||
      !isfinite(hw->imu_forward_offset_mm) ||
      !isfinite(hw->battery_divider_ratio) || hw->battery_divider_ratio <= 1.0f ||
      p->scalar == NULL || p->search == NULL || p->name == NULL || !wall_config_valid(candidate.unit))
    return F413_MACHINE_CONFIG_INVALID;
#define X(type, name) if (!isfinite((double)p->scalar->v_##name)) return F413_MACHINE_CONFIG_INVALID;
#include "f413_param_fields.def"
#undef X
  const f413_scalar_params_t *s = p->scalar;
  const float defer_mm = candidate.unit->wall->v_WALL_END_SEARCH_DEFER_MM;
  if (defer_mm != 0.0f && (defer_mm <= s->v_DIST_HALF_SEC || defer_mm > 2.0 * s->v_DIST_HALF_SEC))
    return F413_MACHINE_CONFIG_INVALID;
  if ((s->v_F413_MOTION_FEATURES & ~F413_MOTION_KNOWN_FEATURES) != 0U ||
      ((s->v_F413_MOTION_FEATURES & F413_MOTION_MODE2_CASE4_NO_WALL) != 0U &&
       (s->v_F413_MOTION_FEATURES & F413_MOTION_MODE2_CASE4_SIDE_ONLY) != 0U) ||
      ((s->v_F413_MOTION_FEATURES & F413_MOTION_FRONT_RECOVERY) != 0U &&
       (s->v_F413_MOTION_FEATURES & F413_MOTION_SETTLED_STOP) == 0U) ||
      ((s->v_F413_MOTION_FEATURES & F413_MOTION_PATH_GOAL_STOP) != 0U &&
       (s->v_F413_MOTION_FEATURES & F413_MOTION_SETTLED_STOP) == 0U) ||
      ((s->v_F413_MOTION_FEATURES & F413_MOTION_CHAINED_SHORT_WALL_END) != 0U &&
       (s->v_F413_MOTION_FEATURES & F413_MOTION_CHAINED_OFFSET_WALL_END) == 0U) ||
      ((s->v_F413_MOTION_FEATURES & F413_MOTION_SHORT_WALL_END_ALL) != 0U &&
       (s->v_F413_MOTION_FEATURES & F413_MOTION_CHAINED_SHORT_WALL_END) == 0U))
    return F413_MACHINE_CONFIG_INVALID;
  if (!maze_params_valid(s) || s->v_ENABLE_AUTO_VIDEO_CAPTURE > 1U ||
      s->v_D_TIRE <= 0.0 || s->v_DIST_HALF_SEC <= 0.0 || s->v_DIST_D_HALF_SEC <= 0.0 ||
      s->v_DIST_FIRST_SEC < 0.0 || s->v_VELOCITY_ACCEL_COMP_WINDOW_MS < 1U ||
      s->v_VELOCITY_ACCEL_COMP_WINDOW_MS > 64U ||
      s->v_FF_OMEGA_LEAD_MODE4_180_TIME_S < 0.0f ||
      s->v_FF_OMEGA_LEAD_MODE4_180_TIME_S > 0.01f ||
      s->v_FF_OMEGA_TRAJECTORY_PWM_MODE4_180 < 0.0f ||
      s->v_FF_OMEGA_TRAJECTORY_ACCEL_PWM_MODE4_180 < 0.0f ||
      (id->family == NVM_FAMILY_MINI && s->v_DIST_HALF_SEC != 45.0) ||
      (id->family == NVM_FAMILY_CLASSIC && s->v_DIST_HALF_SEC != 90.0) ||
      (id->family != NVM_FAMILY_MINI && id->family != NVM_FAMILY_CLASSIC))
    return F413_MACHINE_CONFIG_INVALID;
  for (i = 0; i < 6U; ++i) {
    if (p->modes[i] == NULL || p->cases[i] == NULL) return F413_MACHINE_CONFIG_INVALID;
  }
  const float limit = s->v_MODE2_CASE4_STRAIGHT_LIMIT_MM_S;
  const float advance = s->v_MODE2_CASE4_CHAIN_180_ADVANCE_MM;
  if (limit < 0.0f || (limit > 0.0f &&
      (limit < p->modes[0]->velocity_l_turn_180 || limit > p->cases[0][3].velocity_straight)) ||
      advance < 0.0f || (advance > 0.0f && advance >= p->modes[0]->dist_l_turn_in_180))
    return F413_MACHINE_CONFIG_INVALID;
  const float shift = s->v_MODE2_CASE4_TRIPLE_SHIFT_MM;
  const float entry = s->v_MODE2_CASE4_TRIPLE_IN_MM;
  const float exit_mm = s->v_MODE2_CASE4_TRIPLE_OUT_MM;
  if ((shift != 0.0f || entry != 0.0f || exit_mm != 0.0f) &&
      ((s->v_F413_MOTION_FEATURES & F413_MOTION_MODE2_CASE4_SIDE_ONLY) == 0U ||
       shift <= 0.0f || shift >= p->modes[0]->dist_l_turn_out_90 ||
       shift >= p->modes[0]->dist_l_turn_out_180 ||
       entry <= 0.0f || entry > p->modes[0]->dist_l_turn_in_180 ||
       exit_mm <= 0.0f || exit_mm > p->modes[0]->dist_l_turn_out_180))
    return F413_MACHINE_CONFIG_INVALID;
  *out = candidate;
  return F413_MACHINE_OK;
}

f413_machine_status_t f413_machine_boot(nvm_status_t status,
    const nvm_identity_block_t *id, const uint32_t uid[3])
{
  if (s_status != F413_MACHINE_NOT_SELECTED) return s_status;
  s_status = f413_machine_resolve(status, id, uid, f413_boards, f413_board_count,
      f413_units, f413_unit_count, &s_selection);
  if (s_status == F413_MACHINE_OK) {
    const f413_param_profile_t *p = s_selection.profile;
    s_params.scalar = *p->scalar;
    memcpy(s_params.search, p->search, sizeof(s_params.search));
    for (size_t i = 0; i < 6U; ++i) {
      s_params.modes[i] = *p->modes[i];
      memcpy(s_params.cases[i], p->cases[i], sizeof(s_params.cases[i]));
    }
    apply_wall_config(&s_params, s_selection.unit->wall);
  }
  return s_status;
}

f413_machine_status_t f413_machine_status(void) { return s_status; }
const char *f413_machine_status_name(f413_machine_status_t status)
{
  static const char *const names[] = {"not-selected", "ok", "identity-invalid",
    "board-unknown", "layout-unsupported", "unit-unknown", "uid-mismatch",
    "profile-mismatch", "config-invalid"};
  return (unsigned)status < sizeof(names) / sizeof(names[0]) ? names[status] : "invalid-status";
}
bool f413_machine_has(uint32_t capabilities)
{
  return s_status == F413_MACHINE_OK &&
      (s_selection.board->capabilities & capabilities) == capabilities;
}
const f413_hardware_config_t *f413_machine_hardware(void) { return &s_selection.hardware; }
const f413_runtime_params_t *f413_machine_params(void) { return &s_params; }
const char *f413_machine_profile_name(void)
{ return s_status == F413_MACHINE_OK ? s_selection.profile->name : "unselected"; }
uint32_t f413_machine_profile_id(void)
{ return s_status == F413_MACHINE_OK ? s_selection.profile->id : 0U; }
bool f413_machine_route_precomputed_compatible(void)
{ return s_status == F413_MACHINE_OK && s_selection.profile->route_precomputed_compatible; }
bool f413_machine_front_distance_body_centre(void)
{ return s_status == F413_MACHINE_OK && s_selection.unit->wall->front_distance_body_centre; }
bool f413_machine_side_distance_body_centre(void)
{ return s_status == F413_MACHINE_OK && s_selection.unit->wall->side_distance_body_centre; }

/* Overrides sensor_distance.c's weak hook without coupling the shared F405 code
   to an F413 identity. Individual FRAM warps remain a separate calibration layer. */
void sensor_distance_load_profile_luts(void)
{
  if (s_status == F413_MACHINE_OK) s_selection.unit->wall->load_sensor_luts();
}
