#ifndef F413_YAW_VOLTAGE_H
#define F413_YAW_VOLTAGE_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Single-cell drive. Stay within the angular loop gain seen with a charged
 * cell, without reducing it at the high end. This is not a battery cutoff. */
#define F413_YAW_REFERENCE_V 3.90f
#define F413_YAW_MAX_GAIN 1.14f

typedef struct {
    uint32_t sequence;
    float filtered_v;
    float boost;
    uint8_t valid_ticks;
    uint8_t missed_ticks;
} f413_yaw_voltage_t;

/* Called once per 1 ms control tick. A repeated DMA frame cannot qualify a
 * reading. On loss of ADC updates discard the filter and resume at unity. */
static inline float f413_yaw_voltage_gain(f413_yaw_voltage_t *s, bool ready,
                                          uint32_t seq, float volts)
{
    if (!ready || seq == s->sequence)
    {
        if (++s->missed_ticks < 8U) return 1.0f + s->boost;
        *s = (f413_yaw_voltage_t){.sequence = s->sequence};
        return 1.0f;
    }
    if (!(volts >= 2.8f && volts <= 4.5f))
    {
        *s = (f413_yaw_voltage_t){.sequence = seq};
        return 1.0f;
    }
    s->sequence = seq;
    s->missed_ticks = 0U;
    if (!s->valid_ticks) s->filtered_v = volts;
    s->filtered_v += (volts - s->filtered_v) * (1.0f / 32.0f);
    if (s->valid_ticks < 16U) ++s->valid_ticks;
    if (s->valid_ticks < 16U || s->filtered_v < 3.2f || s->filtered_v >= F413_YAW_REFERENCE_V)
    {
        s->boost = 0.0f;
        return 1.0f;
    }
    /* Limit the rise to 0.2 percentage points per sample after startup. */
    const float target = fminf(F413_YAW_MAX_GAIN, F413_YAW_REFERENCE_V / s->filtered_v);
    s->boost = fminf(s->boost + 0.002f, target - 1.0f);
    return 1.0f + s->boost;
}

/* Limit only the extra differential command. Preserve the original mixer
 * when it already needs clipping and leave straight-line effort unchanged. */
static inline float f413_yaw_voltage_apply(float rotation, float translation,
                                           float gain, float limit)
{
    const float room = limit - fabsf(translation);
    if (gain <= 1.0f || room <= fabsf(rotation)) return rotation;
    return copysignf(fminf(fabsf(rotation) * gain, room), rotation);
}

#endif
