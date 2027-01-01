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
#include "mini_r2_0_unit001/wall.inc"
#include "mini_r2_1_unit001/wall.inc"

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
   Keep r2.0 on the original params.h value and share the run tables. */
#undef D_TIRE
#define D_TIRE 14.02
/* Pixel 8 + 1 ms trace, 2027-01-01. Both OP cases 3/4 select row 4.
 * Leave headroom below the 1200 mm/s estimate ceiling. Advance only
 * consecutive large turns with a fresh wall edge before a 180. */
#undef MODE2_CASE4_STRAIGHT_LIMIT_MM_S
#define MODE2_CASE4_STRAIGHT_LIMIT_MM_S 1100.0f
#undef MODE2_CASE4_CHAIN_180_ADVANCE_MM
#define MODE2_CASE4_CHAIN_180_ADVANCE_MM 3.0f
/* Fixed-distance triple 180: shift the first apex, then cancel the
 * shift after three reversals. Internal connectors use OUT + IN. */
#undef MODE2_CASE4_TRIPLE_SHIFT_MM
#define MODE2_CASE4_TRIPLE_SHIFT_MM 9.0f
#undef MODE2_CASE4_TRIPLE_IN_MM
#define MODE2_CASE4_TRIPLE_IN_MM 1.5f
#undef MODE2_CASE4_TRIPLE_OUT_MM
#define MODE2_CASE4_TRIPLE_OUT_MM 1.0f
/* Isolate side-wall-only calibration to the physical case 4 selector. */
#undef F413_MOTION_FEATURES
#define F413_MOTION_FEATURES F413_MOTION_MODE2_CASE4_SIDE_ONLY
static const f413_scalar_params_t scalar_r21 = {
#define X(type, key) .v_##key = key,
#include "f413_param_fields.def"
#undef X
};
#undef D_TIRE
#undef F413_MOTION_FEATURES
#undef MODE2_CASE4_STRAIGHT_LIMIT_MM_S
#undef MODE2_CASE4_CHAIN_180_ADVANCE_MM
#undef MODE2_CASE4_TRIPLE_SHIFT_MM
#undef MODE2_CASE4_TRIPLE_IN_MM
#undef MODE2_CASE4_TRIPLE_OUT_MM

#define MINI_R2_COMMON_FIELDS \
  .family = NVM_FAMILY_MINI, .search = mini_r2_search, \
  .modes = {&mini_r2_mode2, &mini_r2_mode3, &mini_r2_mode4, &mini_r2_mode5, &mini_r2_mode6, &mini_r2_mode7}, \
  .cases = {mini_r2_cases2, mini_r2_cases3, mini_r2_cases4, mini_r2_cases5, mini_r2_cases6, mini_r2_cases7}, \
  .route_precomputed_compatible = true

const f413_param_profile_t f413_profile_mini_r2 = {
  MINI_R2_COMMON_FIELDS,
  .scalar = &scalar_r20,
  .id = 0x00020001U, .board_id = 0x00020000U,
  .name = PARAMS_TUNE_VERSION,
};
const f413_param_profile_t f413_profile_mini_r2_1 = {
  MINI_R2_COMMON_FIELDS,
  .scalar = &scalar_r21,
  .id = 0x00020101U, .board_id = 0x00020100U,
  .name = "mini-r2.1-side-t0.14",
};
#undef MINI_R2_COMMON_FIELDS
