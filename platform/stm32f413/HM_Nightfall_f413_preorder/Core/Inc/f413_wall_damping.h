#ifndef F413_WALL_DAMPING_H_
#define F413_WALL_DAMPING_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Two-pole filtered derivative of the left-minus-right ADC error.
 * A positive slope adds to the P term before the common steering sign.
 * Use time, not polling frequency: the path runner can poll repeatedly
 * between control ticks. Only a continuous pair of side walls is usable. */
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
                                              bool both, float kp, float lead_ms)
{
  if (!both || lead_ms <= 0.0f || kp <= 0.0f)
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
    const float dt = (float)elapsed;
    const float rate = (error - s->error) / (20.0f + dt);
    s->error += dt * rate;
    s->slope += (dt / (40.0f + dt)) * (rate - s->slope);
    s->sum += (dt / (20.0f + dt)) * (sum - s->sum);
    s->ms = ms;
    s->sequence = sequence;
    s->left = left;
    s->right = right;
  }
  /* Do not scale derivative noise up with higher proportional gains. */
  const float extra = fminf(kp, 0.020f) * lead_ms * s->slope;
  return fmaxf(-2.5f, fminf(2.5f, extra));
}

#endif
