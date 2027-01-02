#ifndef F413_PATH_EDGE_H_
#define F413_PATH_EDGE_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Foreground only. Distance is measured to the expected grid boundary,
 * excluding the entry offset and (for a small turn) the last half-cell. */
typedef struct {
  uint32_t sequence;
  uint32_t time_ms;
  float peak, last, last_mm, high_mm;
  float crossing_mm;
  unsigned high_count;
  bool pending, hit;
} f413_path_edge_t;

static inline void f413_path_edge_sample(f413_path_edge_t* s, uint32_t ms, uint32_t seq,
                                         int32_t adc, float remaining_mm, bool valid,
                                         bool half_turn)
{
  if (s->hit) return;
  if (!valid || !isfinite(remaining_mm) || remaining_mm > 45.0f || remaining_mm < -8.0f)
  {
    *s = (f413_path_edge_t){0};
    return;
  }
  if (s->peak > 0.0f)
  {
    if (ms - s->time_ms > 3U || remaining_mm > s->last_mm + 0.5f)
      *s = (f413_path_edge_t){0};
    else if (seq == s->sequence)
      return;
  }
  s->sequence = seq;
  s->time_ms = ms;
  const float value = fmaxf(0.0f, (float)adc);
  /* A pillar reflection close to the turn is not a sustained side wall.
   * Require three fresh bright readings in the first 20 mm of the window. */
  s->peak = fmaxf(value, s->peak);
  /* The short 180 entry leaves very little time to confirm a late edge. */
  const float threshold = (half_turn ? 0.80f : 0.65f) * s->peak;
  if (value >= 0.85f * s->peak && value >= 500.0f)
  {
    s->high_mm = remaining_mm;
    if (remaining_mm >= 25.0f) ++s->high_count;
  }
  /* Confirm on a second sample, but retain the interpolated first crossing. */
  if (s->pending && value <= threshold)
  {
    s->hit = true;
    return;
  }
  s->pending = false;
  if (s->high_count >= 3U && s->high_mm - remaining_mm <= 10.0f &&
      s->last > threshold && value <= threshold)
  {
    const float fraction = (s->last - threshold) / (s->last - value);
    s->crossing_mm = s->last_mm + fraction * (remaining_mm - s->last_mm);
    s->pending = s->crossing_mm <= 20.0f && s->crossing_mm >= -6.0f;
  }
  s->last = value;
  s->last_mm = remaining_mm;
}

/* Apply only the error beyond a 2 mm dead band. Leave room for the final
 * tick of deceleration even when the nominal entry is just 1.5 mm. */
static inline float f413_path_edge_shift(float crossing_mm, float reference_mm, float entry_mm)
{
  if (!isfinite(crossing_mm) || !isfinite(reference_mm) || !isfinite(entry_mm) ||
      entry_mm <= 0.5f) return 0.0f;
  const float error = reference_mm - crossing_mm;
  const float shift = copysignf(0.75f * fmaxf(0.0f, fabsf(error) - 2.0f), error);
  return fminf(3.0f, fmaxf(-fminf(3.0f, entry_mm - 0.5f), shift));
}
#endif
