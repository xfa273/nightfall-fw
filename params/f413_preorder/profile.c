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
#define sensor_distance_load_profile_luts mini_r2_load_sensor_luts
#include "sensor_distance_lut.c"

/* Resolver copies fixed counts; reject truncated tables at compile time. */
_Static_assert(sizeof(mini_r2_search) / sizeof(mini_r2_search[0]) == 2, "search profile count");
_Static_assert(sizeof(mini_r2_cases2) / sizeof(mini_r2_cases2[0]) == 9, "mode 2 case count");
_Static_assert(sizeof(mini_r2_cases3) / sizeof(mini_r2_cases3[0]) == 9, "mode 3 case count");
_Static_assert(sizeof(mini_r2_cases4) / sizeof(mini_r2_cases4[0]) == 9, "mode 4 case count");
_Static_assert(sizeof(mini_r2_cases5) / sizeof(mini_r2_cases5[0]) == 9, "mode 5 case count");
_Static_assert(sizeof(mini_r2_cases6) / sizeof(mini_r2_cases6[0]) == 9, "mode 6 case count");
_Static_assert(sizeof(mini_r2_cases7) / sizeof(mini_r2_cases7[0]) == 9, "mode 7 case count");
static const f413_scalar_params_t scalar = {
#define X(type, key) .v_##key = key,
#include "f413_param_fields.def"
#undef X
};
/* Separate board/profile IDs keep the resolver strict. Both revisions
   reference the same r2 tables, scalars and calibration curves. */
#define MINI_R2_PROFILE(board, profile) { \
  .id = (profile), .family = NVM_FAMILY_MINI, .board_id = (board), \
  .name = PARAMS_TUNE_VERSION, .scalar = &scalar, .search = mini_r2_search, \
  .modes = {&mini_r2_mode2, &mini_r2_mode3, &mini_r2_mode4, &mini_r2_mode5, &mini_r2_mode6, &mini_r2_mode7}, \
  .cases = {mini_r2_cases2, mini_r2_cases3, mini_r2_cases4, mini_r2_cases5, mini_r2_cases6, mini_r2_cases7}, \
  .route_precomputed_compatible = true, \
  .front_distance_body_centre = true, \
  .load_sensor_luts = mini_r2_load_sensor_luts \
}
const f413_param_profile_t f413_profile_mini_r2 = MINI_R2_PROFILE(0x00020000U, 0x00020001U);
const f413_param_profile_t f413_profile_mini_r2_1 = MINI_R2_PROFILE(0x00020100U, 0x00020101U);
#undef MINI_R2_PROFILE
