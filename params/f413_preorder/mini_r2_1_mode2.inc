/* mini r2.1 shared turn geometry and mode 2 straight profiles. Shared by both directions and all paths.
 * Turn timing for route planning uses the same 180deg acceleration and in/out offsets.
 * Unit-specific wall values are applied separately at boot. */
// ========================= Mode 2 =========================
const ShortestRunModeParams_t shortestRunModeParams2 = {
    // 90deg
    .velocity_turn90 = 300.0f,
    .alpha_turn90 = 10200.0f,
    .acceleration_turn = 0.0f,
    .dist_offset_in = 7.5f,
    .front_wall_target_tenth_mm = 815U,  // 81.5 mm for both small 90s
    .dist_offset_out = 10.4f,
    .val_offset_in = 630.0f,  // F413 uses calibrated distance; compatibility only
    .fwall_kx = 1.1f,
    .angle_turn_90 = 90.0f,
    // Large 90deg
    .velocity_l_turn_90 = 500.0f,
    .alpha_l_turn_90    = 6900.0f,
    .angle_l_turn_90    = 90.0f,
    .dist_l_turn_in_90  = 13.0f,
    .dist_l_turn_out_90 = 17.5f,
    // Large 180deg
    .velocity_l_turn_180= 500.0f,
    .alpha_l_turn_180   = 4200.0f,
    .angle_l_turn_180   = 180.0f,
    .dist_l_turn_in_180 = 1.5f,
    .dist_l_turn_out_180= 1.0f,
    // 45deg In
    .velocity_turn45in   = 500.0f,
    .alpha_turn45in      = 11200.0f,
    .angle_turn45in      = 44.6f,
    .dist_turn45in_in    = 5.5f,
    .dist_turn45in_out   = 29.6f,
    // 45deg Out
    .velocity_turn45out= 500.0f,
    .alpha_turn45out   = 9500.0f,
    .angle_turn45out   = 44.4f,
    .dist_turn45out_in = 23.0f,
    .dist_turn45out_out= 8.5f,
    // V90deg
    .velocity_turnV90  = 500.0f,
    .alpha_turnV90     = 17500.0f,
    .angle_turnV90     = 88.3f,
    .dist_turnV90_in   = 15.5f,
    .dist_turnV90_out  = 21.5f,
    // 135deg In
    .velocity_turn135in = 500.0f,
    .alpha_turn135in    = 8300.0f,
    .angle_turn135in    = 133.9f,
    .dist_turn135in_in  = 20.5f,
    .dist_turn135in_out = 15.0f,
    // 135deg Out
    .velocity_turn135out = 500.0f,
    .alpha_turn135out    = 8500.0f,
    .angle_turn135out    = 133.3f,
    .dist_turn135out_in  = 12.5f,
    .dist_turn135out_out = 22.0f,
    // Fan
    .fan_power          = 0,
    // Makepath
    .makepath_type_case3 = 0,
    .makepath_type_case47= 1,
    // 壁切れ検出しきい値（ヒステリシス付き）
    .wall_end_thr_r_high = 100, .wall_end_thr_r_low = 1,
    .wall_end_thr_l_high = 100, .wall_end_thr_l_low = 1,
    // 加速度切り替え速度
    .accel_switch_velocity = 700.0f
};

const ShortestRunCaseParams_t shortestRunCaseParamsMode2[9] = {
    {   // case 1
        .velocity_straight = 300.0f, .kp_wall = 0.020f,
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 3000.0f,
        .small_turns_only = 1U,
        .solver_profile = SOLVER_PROFILE_STANDARD
    },
    {   // case 2
        .velocity_straight = 1000.0f, .kp_wall = 0.020f,
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 3000.0f,
        .small_turns_only = 1U,
        .solver_profile = SOLVER_PROFILE_STANDARD
    },
    {   // case 3
        .velocity_straight = 500.0f, .kp_wall = 0.020f,
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 3000.0f,
        .solver_profile = SOLVER_PROFILE_STRAIGHT_STRONG
    },
    {   // case 4
        .velocity_straight = 1100.0f, .kp_wall = 0.020f,
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 3000.0f,
        .solver_profile = SOLVER_PROFILE_STRAIGHT_STRONG
    },
    {   // case 5
        .velocity_straight = 1300.0f, .kp_wall = 0.020f,
        .acceleration_straight = 5000.0f, .acceleration_straight_dash = 3500.0f,
        .solver_profile = SOLVER_PROFILE_STRAIGHT_STRONG
    },
    {   // case 6
        .velocity_straight = 1500.0f, .kp_wall = 0.020f,
        .acceleration_straight = 6000.0f, .acceleration_straight_dash = 4500.0f,
        .solver_profile = SOLVER_PROFILE_STRAIGHT_STRONG
    },
    {   // case 7
        .velocity_straight = 500.0f, .kp_wall = 0.020f,
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 3000.0f,
        .accel_switch_mm_s = 700U,
        .velocity_d_straight = 500.0f, .kp_diagonal = 0.05f,
        .acceleration_d_straight = 3000.0f, .acceleration_d_straight_dash = 2000.0f,
        .solver_profile = SOLVER_PROFILE_STANDARD
    },
    {   // case 8
        .velocity_straight = 1100.0f, .kp_wall = 0.020f,
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 3000.0f,
        .accel_switch_mm_s = 700U,
        .velocity_d_straight = 800.0f, .kp_diagonal = 0.05f,
        .acceleration_d_straight = 3000.0f, .acceleration_d_straight_dash = 2000.0f,
        .solver_profile = SOLVER_PROFILE_STANDARD
    },
    {   // case 9
        .velocity_straight = 1300.0f, .kp_wall = 0.020f,
        .acceleration_straight = 5000.0f, .acceleration_straight_dash = 3500.0f,
        .accel_switch_mm_s = 700U,
        .velocity_d_straight = 1000.0f, .kp_diagonal = 0.05f,
        .acceleration_d_straight = 4000.0f, .acceleration_d_straight_dash = 3000.0f,
        .solver_profile = SOLVER_PROFILE_STANDARD
    },
};
