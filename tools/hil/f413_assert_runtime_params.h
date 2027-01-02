#ifndef F413_ASSERT_RUNTIME_PARAMS_H
#define F413_ASSERT_RUNTIME_PARAMS_H

#include <assert.h>
#include <string.h>
#include "f413_machine.h"
#include "params.h"

/* Check the public aliases and the non-wall fields of every copied row. */
static void assert_runtime_params(const f413_param_profile_t *p, const f413_unit_wall_t *wall)
{
#define X(type, name) assert(name == p->scalar->v_##name);
#define WALL_FIELD(type, name) assert(name == wall->v_##name);
#include "f413_param_fields.def"
#undef X
  assert(f413_machine_front_distance_body_centre() == wall->front_distance_body_centre);
  assert(f413_machine_side_distance_body_centre() == wall->side_distance_body_centre);
  for (unsigned i = 0; i < 2; ++i) {
    SearchRunParams_t row = p->search[i];
    const f413_search_wall_t *w = &wall->search[i];
    row.sensor_kx = w->sensor_kx;
    row.fwall_kx = w->fwall_kx;
    row.kp_wall = w->kp_wall;
    row.wall_end_thr_r_high = w->end.right_high;
    row.wall_end_thr_r_low = w->end.right_low;
    row.wall_end_thr_l_high = w->end.left_high;
    row.wall_end_thr_l_low = w->end.left_low;
    assert(memcmp(&row, &searchRunParams[i], sizeof(row)) == 0);
  }
  for (unsigned i = 0; i < 6; ++i) {
    ShortestRunModeParams_t row = *p->modes[i];
    const f413_mode_wall_t *w = &wall->modes[i];
    row.fwall_kx = w->fwall_kx;
    row.wall_end_thr_r_high = w->end.right_high;
    row.wall_end_thr_r_low = w->end.right_low;
    row.wall_end_thr_l_high = w->end.left_high;
    row.wall_end_thr_l_low = w->end.left_low;
    assert(memcmp(&row, &f413_machine_params()->modes[i], sizeof(row)) == 0);
    for (unsigned c = 0; c < 9; ++c) {
      ShortestRunCaseParams_t entry = p->cases[i][c];
      entry.kp_wall = w->kp_wall[c];
      entry.kp_diagonal = w->kp_diagonal[c];
      assert(memcmp(&entry, &f413_machine_params()->cases[i][c], sizeof(entry)) == 0);
    }
  }
}

#endif
