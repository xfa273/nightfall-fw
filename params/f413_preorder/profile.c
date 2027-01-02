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
   Mode 2 has a dedicated table. Modes 3 through 7 are shared. */
#undef D_TIRE
#define D_TIRE 14.02
#undef F413_MOTION_FEATURES
#define F413_MOTION_FEATURES (F413_MOTION_MODE2_CASE4_FRONT_OFF | F413_MOTION_TURN_RESET_VELOCITY_I | F413_MOTION_MODE2_CASE4_RETURN | F413_MOTION_PATH_SLOW_APPROACH | F413_MOTION_PATH_HEADING_PRIORITY | F413_MOTION_MODE2_BOUNDED_WALL_END)
static const f413_scalar_params_t scalar_r21 = {
#define X(type, key) .v_##key = key,
#include "f413_param_fields.def"
#undef X
};
#undef D_TIRE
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
const f413_param_profile_t f413_profile_mini_r2_1 = {
  MINI_R2_COMMON_FIELDS(mini_r21_mode2, mini_r21_cases2),
  .scalar = &scalar_r21,
  .id = 0x00020101U, .board_id = 0x00020100U,
  .name = "mini-r2.1-mode2-t0.33",
  .yaw_clock_scale = 1.00453f, /* unit001, Pixel R5/L5 trials 9-11 */
};
#undef MINI_R2_COMMON_FIELDS
