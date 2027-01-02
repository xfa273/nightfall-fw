#ifndef F413_PATH_EDGE_H_
#define F413_PATH_EDGE_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

typedef enum {
  F413_EDGE_SMALL_90,
  F413_EDGE_LARGE_90,
  F413_EDGE_LARGE_180
} f413_edge_kind_t;

/* Foreground only. Distance is measured to the expected grid boundary,
 * excluding the entry offset and (for a small turn) the last half-cell. */
typedef struct {
  uint32_t sequence;
  uint32_t time_ms;
  float peak, last, last_mm, high_mm;
  float crossing_mm;
  float weak_mm, weak_adc, bright_mm, peak_mm;
  unsigned high_count, bright_count;
  bool bright;
  bool rising, pulse;
  bool pending, hit;
} f413_path_edge_t;

static inline void f413_path_edge_sample(f413_path_edge_t* s, uint32_t ms, uint32_t seq,
                                         int32_t adc, float remaining_mm, bool valid,
                                         f413_edge_kind_t kind)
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
  /* Confirm the interpolated crossing on a second fresh sample. Do this
   * before a steep falling edge clears the pulse history. */
  const float wall_fraction = kind == F413_EDGE_LARGE_180 ? 0.80f : 0.65f;
  const float pulse_fraction = 0.90f;
  if (s->pending && value <= (s->pulse ? pulse_fraction : wall_fraction) * s->peak)
  {
    s->hit = true;
    return;
  }
  s->pending = false;
  /* A large 90 can approach a short reflector across an opening. Keep
   * sustained walls on the original detector. Qualify a separate rise over
   * distance so an isolated bright sample cannot substitute for a wall. */
  if (kind == F413_EDGE_LARGE_90)
  {
    if (remaining_mm >= 34.0f && s->weak_mm == 0.0f && value >= 60.0f && value <= 300.0f)
    {
      s->weak_mm = remaining_mm;
      s->weak_adc = value;
    }
    if (s->weak_mm > 0.0f && s->weak_mm - remaining_mm >= 6.0f && value >= 220.0f &&
        value >= s->weak_adc + 60.0f && value < 420.0f && s->peak < 420.0f)
      s->rising = true;
    if (value < 180.0f) s->rising = false;
    if (value >= 420.0f)
    {
      if (!s->bright) s->bright_mm = remaining_mm;
      s->bright = true;
      if (value >= 480.0f) ++s->bright_count;
    }
    if (value > s->peak) s->peak_mm = remaining_mm;
  }
  s->peak = fmaxf(value, s->peak);
  if (value >= 0.85f * s->peak && value >= 500.0f)
  {
    s->high_mm = remaining_mm;
    if (remaining_mm >= 25.0f) ++s->high_count;
  }
  /* The falling 65% crossing may occur after the straight has ended.
   * Use 90% only for a qualified pulse, after at least 3 mm of brightness. */
  const bool wall = s->high_count >= 3U && s->high_mm - remaining_mm <= 10.0f;
  const bool short_edge = kind == F413_EDGE_LARGE_90 && s->high_count == 0U &&
      s->rising && s->peak >= 480.0f && s->peak <= 800.0f &&
      s->peak_mm >= 3.0f && s->peak_mm <= 20.0f && s->peak_mm - remaining_mm <= 7.0f &&
      remaining_mm >= 0.0f && s->bright_count >= 3U && s->bright_mm - remaining_mm >= 3.0f;
  const float threshold = (short_edge ? pulse_fraction : wall_fraction) * s->peak;
  if (value < 420.0f)
  {
    s->bright = false;
    s->bright_count = 0U;
  }
  if ((wall || short_edge) &&
      s->last > threshold && value <= threshold)
  {
    const float fraction = (s->last - threshold) / (s->last - value);
    s->crossing_mm = s->last_mm + fraction * (remaining_mm - s->last_mm);
    s->pulse = short_edge;
    s->pending = s->crossing_mm <= 20.0f && s->crossing_mm >= -6.0f;
  }
  s->last = value;
  s->last_mm = remaining_mm;
}

/* mini r2.1, straight-to-turn edges only. Reference is the remaining
 * distance at the optical crossing, before the calibrated turn entry.
 * On a sustained wall a stronger side reflection moves the 65% crossing
 * closer to the boundary. Limit the fit to the measured range. */
static inline float f413_path_edge_reference(f413_edge_kind_t kind, bool right, bool pulse,
                                             float peak, uint16_t side_base)
{
  if (kind == F413_EDGE_SMALL_90) return 2.0f;
  if (kind == F413_EDGE_LARGE_180) return 6.5f;
  if (pulse) return 11.0f;
  const float excess = side_base ? fmaxf(0.0f, peak - (float)side_base) : 0.0f;
  return (right ? 9.0f : 8.0f) - fminf(5.0f, 0.016f * excess);
}

#define F413_PATH_EDGE_LIMIT_MM (10.0f)

/* Anchor the next entry to the measured edge. Allow a final tick of
 * deceleration even on 1.5 mm entries. No carry into the next turn. */
static inline float f413_path_edge_shift(float crossing_mm, float reference_mm, float entry_mm)
{
  if (!isfinite(crossing_mm) || crossing_mm < -6.0f || crossing_mm > 20.0f ||
      !isfinite(reference_mm) || !isfinite(entry_mm) || entry_mm <= 0.5f) return 0.0f;
  const float shorten = fminf(F413_PATH_EDGE_LIMIT_MM, entry_mm - 0.5f);
  return fminf(F413_PATH_EDGE_LIMIT_MM, fmaxf(-shorten, reference_mm - crossing_mm));
}
#endif
