/* mini_r2_1_unit001 only. Included by ../profile.c. ADC values are offset-corrected deltas. */
#define sensor_distance_load_profile_luts mini_r2_1_unit001_load_distance
#include "distance_lut.c"
#undef sensor_distance_load_profile_luts

static void mini_r2_1_unit001_load(void)
{
  mini_r2_1_unit001_load_distance();
}

const f413_unit_wall_t mini_r2_1_unit001_wall = {
  .family = NVM_FAMILY_MINI, .board_id = 0x00020100U, .unit_serial = 1U,
  .front_distance_body_centre = true, .side_distance_body_centre = true,
  .load_sensor_luts = mini_r2_1_unit001_load,
  .v_F413_WALL_CTRL_LOOKAHEAD_MM = 150.0F,
  .v_F413_WALL_CTRL_LPF_ALPHA = 0.1F,

  /* 2026-12-31 isolated walls: front between 105/110 mm, sides 65/70 mm.
   * Each front threshold also exceeds the opposite sweep's peak (178/227). */
  .v_WALL_BASE_FR = 210,
  .v_WALL_BASE_FL = 280,
  .v_WALL_BASE_R = 420,
  .v_WALL_BASE_L = 310,
  .v_K_SENSOR = 1.00F,
  .v_SENSOR_DIST_GAIN = 1.0F,

  .v_WALL_END_THR_R_HIGH = 280,
  .v_WALL_END_THR_R_LOW = 200,
  .v_WALL_END_THR_L_HIGH = 280,
  .v_WALL_END_THR_L_LOW = 200,
  .v_WALL_END_SHORT_DROP_ADC = 150,
  .v_WALL_END_SHORT_PRESENT_ADC = 300,
  .v_WALL_CTRL_DIFF_MARGIN = 30,
  .v_WALL_DIAGONAL_THR = 0.0f,
  .v_WALL_ALIGN_FRONT_FACTOR = 1.5f,
  .v_WALL_ALIGN_SIDE_FACTOR = 1.3f,
  .v_WALL_END_DERIV_FALL_THR = 200,
  /* Midpoint between the nominal 45 mm edge and the 90 mm boundary.
   * Read the cell first for late edges (78.894-90.434 mm on 2026-12-31). */
  .v_WALL_END_SEARCH_DEFER_MM = 67.5F,
  .v_WALL_CTRL_DERIV_FALL_THR = 120,
  .v_WALL_END_EXTEND_MAX_MM = 10.0F,

  .v_WALL_CTRL_BASE_L = 1941,
  .v_WALL_CTRL_BASE_R = 1989,
  .v_CTRL_BASE_L = 1,
  .v_CTRL_BASE_R = 1,
  .v_WALL_CTRL_MAX = 100,
  .v_WALL_CTRL_MIN = 0.2F,
  .v_WALL_CTRL_SLEW_MAX = 5.0F,
  .v_KP_DEFAULT = 0.1F,
  .v_KP_TURN_AP = 0.3F,
  .v_IR_WAIT_US = 30,
  .v_WALL_ALIGN_ERR_THR = 700,

  /* 90 mm cell entrance: FR 335 + FL 438. Subtract the turn entry offset.
   * Shared search/shortest optical target: 81.5 mm (sum >= 1011). */
  .v_WALL_TURN_REFERENCE_MM = 90.0F,
  .v_F_ALIGN_TARGET_MM = 45.0F,
  .v_F_ALIGN_TOO_CLOSE_MM = 42.5F,
  .v_MATCH_POS_KP_TRANS_MM = 10.0F,
  .v_MATCH_POS_KP_ROT_MM = 20.0F,
  .v_MATCH_POS_VEL_MAX = 60.0F,
  .v_MATCH_POS_OMEGA_MAX = 300.0F,
  .v_MATCH_POS_TRANS_TOL_MM = 1.5F,
  .v_MATCH_POS_YAW_TOL_MM = 0.8F,
  .v_MATCH_POS_TRANS_RESTART_MM = 2.5F,
  .v_MATCH_POS_YAW_RESTART_MM = 1.2F,
  .v_MATCH_POS_SETTLE_GAP_MS = 3U,
  .v_MATCH_POS_YAW_SETTLE_MS = 25U,
  .v_MATCH_POS_FINAL_SETTLE_MS = 30U,
  .v_MATCH_POS_POST_COMPLETE_DELAY_MS = 50U,
  .v_MATCH_POS_RELAXED_AFTER_MS = 600U,
  .v_MATCH_POS_RELAXED_SETTLE_MS = 10U,
  .v_MATCH_POS_RELAXED_TRANS_TOL_MM = 2.5F,
  .v_MATCH_POS_RELAXED_YAW_TOL_MM = 1.2F,
  .v_MATCH_POS_REACQUIRE_TRANS_MM = 3.0F,
  .v_MATCH_POS_REACQUIRE_YAW_MM = 1.5F,
  .v_MATCH_POS_REACQUIRE_MS = 200U,
  .v_MATCH_POS_RECOVERY_VALID_MS = 20U,
  .v_MATCH_POS_TOO_CLOSE_RECOVERY_VEL_MM_S = 30.0F,
  .v_MATCH_POS_TOO_CLOSE_RECOVERY_MAX_MM = 12.0F,
  .v_MATCH_POS_TOO_CLOSE_RECOVERY_MAX_MS = 1500U,
  .v_MATCH_POS_MAX_DURATION_MS = 1000U,
  .v_MATCH_POS_SENSOR_LPF_ALPHA = 0.5F,
  .v_MATCH_POS_TRACE_PERIOD_MS = 10U,
  .v_MATCH_POS_TRACE_IDLE_PERIOD_MS = 50U,

  .v_SENSOR_WARP_ANCHOR0_MM = 0.0f,
  .v_SENSOR_WARP_ANCHOR1_MM = 26.0f,
  .v_SENSOR_WARP_ANCHOR2_MM = 113.0f,

  /* Search cases 1 and 5. End thresholds in R-high, R-low, L-high, L-low order.
   * Search uses WALL_END_THR_* above. Its end fields retain legacy values. */
  .search = {
    {.sensor_kx = 1.0f, .fwall_kx = 1.1f, .kp_wall = 0.02f, .end = {200, 100, 200, 100}},
    {.sensor_kx = 1.0f, .fwall_kx = 1.1f, .kp_wall = 0.02f, .end = {200, 100, 200, 100}},
  },
  /* Non-suction modes share the calibrated cardinal wall gain. */
  .modes = {
    [2 - 2] = {.fwall_kx = 1.1f, .end = {100, 1, 100, 1},
      .kp_wall = {0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f},
      .kp_diagonal = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.05f, 0.05f, 0.05f}},
    [3 - 2] = {.fwall_kx = 1.1f, .end = {100, 1, 100, 1},
      .kp_wall = {0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f},
      .kp_diagonal = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.05f, 0.05f, 0.05f, 0.05f}},
    [4 - 2] = {.fwall_kx = 0.6f, .end = {100, 1, 100, 1},
      .kp_wall = {0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f},
      .kp_diagonal = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.05f, 0.05f, 0.05f, 0.05f}},
    [5 - 2] = {.fwall_kx = 0.6f, .end = {100, 1, 100, 1},
      .kp_wall = {0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f},
      .kp_diagonal = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.05f, 0.05f, 0.05f, 0.05f}},
    [6 - 2] = {.fwall_kx = 1.1f, .end = {140, 130, 140, 130},
      .kp_wall = {0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f},
      .kp_diagonal = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.05f, 0.05f, 0.05f, 0.05f}},
    [7 - 2] = {.fwall_kx = 1.1f, .end = {120, 115, 120, 115},
      .kp_wall = {0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f, 0.020f},
      .kp_diagonal = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.05f, 0.05f, 0.05f, 0.05f}},
  },
};
