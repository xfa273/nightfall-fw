/* Compiled into the common F413 binary; selected once from NVM identity. */
#define F413_PARAMS_DEFINITION
#include "f413_machine.h"
#include "params.h"
#define searchRunParams mini_r2_search
#define shortestRunModeParams2 mini_r2_mode2
#define shortestRunCaseParamsMode2 mini_r2_cases2
#define shortestRunModeParams3 mini_r2_mode3
#define shortestRunCaseParamsMode3 mini_r2_cases3
#define shortestRunModeParams4 mini_r2_mode4
#define shortestRunCaseParamsMode4 mini_r2_cases4
#define shortestRunModeParams5 mini_r2_mode5
#define shortestRunCaseParamsMode5 mini_r2_cases5
#define shortestRunModeParams6 mini_r2_mode6
#define shortestRunCaseParamsMode6 mini_r2_cases6
#define shortestRunModeParams7 mini_r2_mode7
#define shortestRunCaseParamsMode7 mini_r2_cases7
#include "search_run_params_split.c"
#include "shortest_run_params_split.c"
#undef shortestRunModeParams2
#undef shortestRunCaseParamsMode2
#define shortestRunModeParams2 mini_r21_mode2
#define shortestRunCaseParamsMode2 mini_r21_cases2
#include "mini_r2_1_mode2.inc"
#undef shortestRunModeParams2
#undef shortestRunCaseParamsMode2
#include "mini_r2_0_unit001/wall.inc"
#include "mini_r2_1_unit001/wall.inc"

_Static_assert(sizeof(mini_r21_cases2) / sizeof(mini_r21_cases2[0]) == 9, "r2.1 mode 2 case count");
/* Resolver copies fixed counts; reject truncated tables at compile time. */
_Static_assert(sizeof(mini_r2_search) / sizeof(mini_r2_search[0]) == 2, "search profile count");
_Static_assert(sizeof(mini_r2_cases2) / sizeof(mini_r2_cases2[0]) == 9, "mode 2 case count");
_Static_assert(sizeof(mini_r2_cases3) / sizeof(mini_r2_cases3[0]) == 9, "mode 3 case count");
_Static_assert(sizeof(mini_r2_cases4) / sizeof(mini_r2_cases4[0]) == 9, "mode 4 case count");
_Static_assert(sizeof(mini_r2_cases5) / sizeof(mini_r2_cases5[0]) == 9, "mode 5 case count");
_Static_assert(sizeof(mini_r2_cases6) / sizeof(mini_r2_cases6[0]) == 9, "mode 6 case count");
_Static_assert(sizeof(mini_r2_cases7) / sizeof(mini_r2_cases7[0]) == 9, "mode 7 case count");
static const f413_scalar_params_t scalar_r20 = {
#define X(type, key) .v_##key = key,
#include "f413_param_fields.def"
#undef X
};
/* Effective diameter from the filmed r2.1 unit001 sub8 straights.
   Modes 2 through 7 use the same non-suction turns. */
#undef D_TIRE
#define D_TIRE 14.02
/* One diagonal step spans one half-cell on each axis. */
#undef DIST_D_HALF_SEC
#define DIST_D_HALF_SEC (DIST_HALF_SEC * 1.4142135623730951)
#undef F413_MOTION_FEATURES
#define F413_MOTION_FEATURES (F413_MOTION_TURN_RESET_VELOCITY_I | F413_MOTION_MODE2_CASE4_RETURN | F413_MOTION_PATH_SLOW_APPROACH | F413_MOTION_PATH_HEADING_PRIORITY | F413_MOTION_MODE2_BOUNDED_WALL_END | F413_MOTION_SHARED_TURNS | F413_MOTION_MODE2_CASE6_SAVED_MAZE | F413_MOTION_FULL_SPEED_FEEDBACK | F413_MOTION_SEARCH_DISTANCE | F413_MOTION_DRIVE_VOLTAGE)
static const f413_scalar_params_t scalar_r21 = {
#define X(type, key) .v_##key = key,
#include "f413_param_fields.def"
#undef X
};
#undef D_TIRE
#undef DIST_D_HALF_SEC
#undef F413_MOTION_FEATURES

#define MINI_R2_COMMON_FIELDS(mode2, cases2) \
  .family = NVM_FAMILY_MINI, .search = mini_r2_search, \
  .modes = {&(mode2), &mini_r2_mode3, &mini_r2_mode4, &mini_r2_mode5, &mini_r2_mode6, &mini_r2_mode7}, \
  .cases = {(cases2), mini_r2_cases3, mini_r2_cases4, mini_r2_cases5, mini_r2_cases6, mini_r2_cases7}, \
  .route_precomputed_compatible = true

const f413_param_profile_t f413_profile_mini_r2 = {
  MINI_R2_COMMON_FIELDS(mini_r2_mode2, mini_r2_cases2),
  .scalar = &scalar_r20,
  .id = 0x00020001U, .board_id = 0x00020000U,
  .name = PARAMS_TUNE_VERSION,
};
/* Preserve the low-speed search option. Scaling angular acceleration
 * with v^2 preserves the smooth turn's spatial profile at 250 mm/s. */
static const SearchRunParams_t mini_r21_search[2] = {
  {.acceleration_straight = 1000.0f, .acceleration_straight_dash = 1000.0f,
   .velocity_turn90 = 300.0f, .alpha_turn90 = 10200.0f, .angle_turn_90 = 90.0f,
   .dist_offset_in = 7.5f, .dist_offset_out = 10.4f, .dist_wall_end = 45.0f,
   .val_offset_in = 630.0f, .duty_setposition = 40.0f, .wall_align_enable = 1},
  {.acceleration_straight = 694.44f, .acceleration_straight_dash = 1000.0f,
   .velocity_turn90 = 250.0f, .alpha_turn90 = 10200.0f * 25.0f / 36.0f, .angle_turn_90 = 90.0f,
   .dist_offset_in = 7.5f, .dist_offset_out = 10.4f, .dist_wall_end = 45.0f,
   .val_offset_in = 650.0f, .duty_setposition = 40.0f, .wall_align_enable = 0},
};

const f413_param_profile_t f413_profile_mini_r2_1 = {
  .family = NVM_FAMILY_MINI, .search = mini_r21_search,
  .modes = {&mini_r21_mode2, &mini_r21_mode2, &mini_r21_mode2,
            &mini_r21_mode2, &mini_r21_mode2, &mini_r21_mode2},
  .cases = {mini_r21_cases2, mini_r2_cases3, mini_r2_cases4,
            mini_r2_cases5, mini_r2_cases6, mini_r2_cases7},
  .route_precomputed_compatible = true,
  .scalar = &scalar_r21,
  .id = 0x00020101U, .board_id = 0x00020100U,
  .name = "mini-r2.1-t0.42",
  .yaw_clock_scale = 1.00453f, /* unit001, Pixel R5/L5 trials 9-11 */
};
#undef MINI_R2_COMMON_FIELDS
