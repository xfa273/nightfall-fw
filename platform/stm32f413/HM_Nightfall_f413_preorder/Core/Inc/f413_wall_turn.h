#ifndef F413_WALL_TURN_H
#define F413_WALL_TURN_H

#include <stdint.h>
#include "params.h"

/* Distance from the calibrated reference point to the wall at the cell
 * entrance. A zero override preserves the original centre-based geometry. */
static inline float f413_wall_turn_target_mm(float entry_offset_mm)
{
  const float reference = WALL_TURN_REFERENCE_MM;
  const float entrance = reference > 0.0f
      ? reference : F_ALIGN_TARGET_MM + (float)DIST_HALF_SEC;
  return entrance - entry_offset_mm;
}

/* The optical trigger can be tuned independently of the odometry fallback. */
static inline float f413_wall_path_turn_target_mm(float entry_offset_mm,
                                                  uint16_t target_tenth_mm)
{
  return target_tenth_mm != 0U ? (float)target_tenth_mm * 0.1f
                               : f413_wall_turn_target_mm(entry_offset_mm);
}

#endif
