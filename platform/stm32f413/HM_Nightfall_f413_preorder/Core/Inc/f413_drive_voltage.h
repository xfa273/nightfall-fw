#ifndef F413_DRIVE_VOLTAGE_H
#define F413_DRIVE_VOLTAGE_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* The original inner-loop coefficients are in PWM counts at this voltage.
 * Convert them to volts once at the controller input. */
#define F413_DRIVE_REFERENCE_V 3.90f

typedef struct {
    uint32_t sequence;
    float filtered_v;
    uint8_t valid_ticks;
    uint8_t missed_ticks;
} f413_drive_supply_t;

/* Single-cell profile. Qualify fresh DMA frames even at idle, so launch
 * uses the measured supply. Fall back to nominal duty on loss of ADC.
 * This is a sensor plausibility check, not a battery cutoff. */
static inline float f413_drive_supply_update(f413_drive_supply_t *s, bool ready,
                                              uint32_t seq, float volts)
{
    if (!ready || seq == s->sequence)
    {
        if (++s->missed_ticks >= 8U)
            *s = (f413_drive_supply_t){.sequence = s->sequence};
    }
    else if (!(volts >= 2.8f && volts <= 4.5f))
    {
        *s = (f413_drive_supply_t){.sequence = seq};
    }
    else
    {
        s->sequence = seq;
        s->missed_ticks = 0U;
        if (!s->valid_ticks) s->filtered_v = volts;
        s->filtered_v += (volts - s->filtered_v) * (1.0f / 32.0f);
        if (s->valid_ticks < 16U) ++s->valid_ticks;
    }
    return s->valid_ticks < 16U ? F413_DRIVE_REFERENCE_V : s->filtered_v;
}

typedef struct {
    float left_v;
    float right_v;
    float translation_excess_v;
    float rotation_excess_v;
} f413_drive_voltage_t;

/* Clip after mixing PI(D) and feedforward. Project the unavailable voltage
 * back onto each controller axis for conditional integration. */
static inline f413_drive_voltage_t f413_drive_voltage_mix(float translation_v,
                                                          float rotation_v,
                                                          float supply_v)
{
    const float left = translation_v + rotation_v;
    const float right = translation_v - rotation_v;
    const float l = fmaxf(-supply_v, fminf(left, supply_v));
    const float r = fmaxf(-supply_v, fminf(right, supply_v));
    const float dl = left - l;
    const float dr = right - r;
    return (f413_drive_voltage_t){l, r, 0.5f * (dl + dr), 0.5f * (dl - dr)};
}

#endif
