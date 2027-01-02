/* mini r2.1 mode 2. Shared by both directions and all paths.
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
    .dist_turn45out_in = 24.0f,
    .dist_turn45out_out= 6.0f,
    // V90deg
    .velocity_turnV90  = 500.0f,
    .alpha_turnV90     = 17500.0f,
    .angle_turnV90     = 88.3f,
    .dist_turnV90_in   = 17.0f,
    .dist_turnV90_out  = 17.0f,
    // 135deg In
    .velocity_turn135in = 500.0f,
    .alpha_turn135in    = 8300.0f,
    .angle_turn135in    = 133.9f,
    .dist_turn135in_in  = 17.0f,
    .dist_turn135in_out = 22.0f,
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
    .accel_switch_velocity = 2000.0f
};

const ShortestRunCaseParams_t shortestRunCaseParamsMode2[9] = {
    // case1 (index 0): independent (initially same as former case3)
    {
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 4000.0f,
        .velocity_straight = 500.0f, .kp_wall = 0.06f,
        .solver_profile = SOLVER_PROFILE_STANDARD
    },
    // case2 (index 1): independent (initially same as former case4)
    {
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 4000.0f,
        .velocity_straight = 1500.0f, .kp_wall = 0.06f,
        .solver_profile = SOLVER_PROFILE_STRAIGHT_STRONG
    },
    // case3 (index 2)
    {
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 4000.0f,
        .velocity_straight = 500.0f, .kp_wall = 0.025f,
        .solver_profile = SOLVER_PROFILE_STRAIGHT_STRONG
    },
    // case4 (index 3)
    {
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 3000.0f,
        .accel_switch_mm_s = 700U,
        .velocity_straight = 1100.0f, .kp_wall = 0.020f,
        .solver_profile = SOLVER_PROFILE_STRAIGHT_STRONG
    },
    // case5 (index 4)
    {
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 4000.0f,
        .velocity_straight = 2500.0f, .kp_wall = 0.025f,
        .solver_profile = SOLVER_PROFILE_STRAIGHT_STRONG
    },
    // case6 (index 5)
    {
        .acceleration_straight = 1000.0f, .acceleration_straight_dash = 4000.0f,
        .velocity_straight = 1000.0f, .kp_wall = 0.025f, .kp_diagonal = 0.2f,
        .solver_profile = SOLVER_PROFILE_STANDARD,
        .acceleration_d_straight = 1000.0f, .acceleration_d_straight_dash = 1000.0f,
        .velocity_d_straight = 800.0f
    },
    // case7 (index 6)
    {
        .acceleration_straight = 3000.0f, .acceleration_straight_dash = 3000.0f,
        .velocity_straight = 1250.0f, .kp_wall = 0.025f, .kp_diagonal = 0.05f,
        .solver_profile = SOLVER_PROFILE_STANDARD,
        .acceleration_d_straight = 3000.0f, .acceleration_d_straight_dash = 3000.0f,
        .velocity_d_straight = 900.0f
    },
    // case8 (index 7): diagonal use
    {
        .acceleration_straight = 4000.0f, .acceleration_straight_dash = 4000.0f,
        .velocity_straight = 1500.0f, .kp_wall = 0.025f, .kp_diagonal = 0.2f,
        .solver_profile = SOLVER_PROFILE_STANDARD,
        .acceleration_d_straight = 4000.0f, .acceleration_d_straight_dash = 4000.0f,
        .velocity_d_straight = 1000.0f
    },
    // case9 (index 8): legacy high-speed comparison profile
    {
        .acceleration_straight = 1000.0f, .acceleration_straight_dash = 3500.0f,
        .velocity_straight = 4000.0f, .kp_wall = 0.025f, .kp_diagonal = 0.05f,
        .solver_profile = SOLVER_PROFILE_STANDARD,
        .acceleration_d_straight = 1000.0f, .acceleration_d_straight_dash = 3000.0f,
        .velocity_d_straight = 3000.0f
    },
};
