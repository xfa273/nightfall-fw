#ifndef F413_WALL_DAMPING_H_
#define F413_WALL_DAMPING_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Predict the change in lateral error over lookahead_mm. Near centre,
 * offset_mm = (left - right - baseline) / sensitivity. The baseline
 * cancels in the difference and sensitivity cancels when converting
 * the predicted displacement back to the P controller's ADC units.
 * slope is thus sensitivity times the small-angle wall heading (ADC/mm).
 * Only advance for fresh samples, even when polled several times per tick. */
typedef struct {
  bool valid;
  uint32_t ms;
  uint32_t sequence;
  int32_t left;
  int32_t right;
  float sum;
  float error;
  float slope;
} f413_wall_damping_t;

static inline float f413_wall_damping_update(f413_wall_damping_t *s,
                                              uint32_t ms, uint32_t sequence,
                                              int32_t left, int32_t right,
                                              bool both, float kp, float lookahead_mm,
                                              float speed_mm_s)
{
  if (!both || lookahead_mm <= 0.0f || speed_mm_s <= 0.0f || kp <= 0.0f)
  {
    s->valid = false;
    return 0.0f;
  }

  const uint32_t elapsed = ms - s->ms;
  const float sum = (float)(left + right);
  const float error = (float)(left - right);
  /* A side step or a change in total reflection (opening, post) must
   * not be differentiated, even before wall presence switches off. */
  if (!s->valid || elapsed > 3U ||
      fabsf((float)(left - s->left)) > 60.0f ||
      fabsf((float)(right - s->right)) > 60.0f ||
      fabsf(sum - s->sum) > 80.0f)
  {
    *s = (f413_wall_damping_t){true, ms, sequence, left, right, sum, error, 0.0f};
    return 0.0f;
  }
  if (elapsed != 0U && sequence != s->sequence)
  {
    /* Integrate commanded travel over this 1..3 ms sample interval.
     * Use 20 and 40 mm filter lengths, independent of cruise speed. */
    const float ds = (float)elapsed * speed_mm_s * 0.001f;
    const float rate = (error - s->error) / (20.0f + ds);
    s->error += ds * rate;
    s->slope += (ds / (40.0f + ds)) * (rate - s->slope);
    s->sum += (ds / (20.0f + ds)) * (sum - s->sum);
    s->ms = ms;
    s->sequence = sequence;
    s->left = left;
    s->right = right;
  }
  /* Fade at low speeds and bound the added rate separately from P. */
  const float extra = fminf(kp, 0.020f) * lookahead_mm * s->slope *
                      fminf(speed_mm_s / 600.0f, 1.0f);
  return fmaxf(-5.0f, fminf(5.0f, extra));
}

/* Return the wall controller's rate (deg/s) before its sign inversion,
 * dead band, cap and slew limit. The accumulated setpoint includes prior
 * steering. Do not feed transient gyro tracking error back into it. */
static inline float f413_wall_approach_rate(float p, float damping, float remaining_mm,
                                            float target_angle_deg, bool stable_pair)
{
  const float base = p + damping;
  if (!isfinite(remaining_mm) || remaining_mm < 0.0f || remaining_mm >= 270.0f ||
      !isfinite(target_angle_deg))
  {
    return base;
  }
  const float heading = target_angle_deg - 90.0f * roundf(target_angle_deg / 90.0f);
  if (fabsf(heading) > 6.0f) return base;

  /* Increase centring only with two reliable walls, ramping in over
   * 270..210 mm. In the last 150 mm progressively favour the corridor axis. */
  const float weight = fminf(1.0f, remaining_mm / 150.0f);
  const float assist = stable_pair ? weight * fminf(1.0f, (270.0f - remaining_mm) / 60.0f) : 0.0f;
  const float extra = fmaxf(-6.0f, fminf(6.0f, 0.5f * p + damping));
  const float align = fmaxf(-15.0f, fminf(15.0f, 16.0f * heading));
  return weight * (base + assist * extra) + (1.0f - weight) * align;
}

#endif
