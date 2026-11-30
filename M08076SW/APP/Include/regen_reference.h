#ifndef REGEN_REFERENCE_H
#define REGEN_REFERENCE_H

#include <float.h>

/* Base-speed region, Id = 0. Positive Iq produces positive shaft torque.
 * Caller supplies a qualified speed and live limits from the bench supervisor.
 * sink_current_a is positive into the supply. No hardware defaults. */
static inline float Regen_IqTarget(float rpm, float min_rpm, float max_rpm,
                                   float request_pu, float iq_limit_pu,
                                   float bus_v, float derate_v, float stop_v,
                                   float sink_current_a, float sink_limit_a)
{
    float speed = (rpm < 0.0f) ? -rpm : rpm;
    float magnitude;

    if (!(min_rpm > 0.0f && speed > min_rpm && speed < max_rpm &&
          max_rpm <= FLT_MAX &&
          request_pu >= 0.0f && request_pu <= 1.0f &&
          iq_limit_pu > 0.0f && iq_limit_pu <= 1.0f &&
          bus_v > 0.0f && derate_v > 0.0f && derate_v < stop_v &&
          bus_v < stop_v && stop_v <= FLT_MAX &&
          sink_limit_a > 0.0f && sink_limit_a <= FLT_MAX &&
          sink_current_a >= -FLT_MAX && sink_current_a < sink_limit_a))
    {
        return 0.0f;
    }

    magnitude = (request_pu < iq_limit_pu) ? request_pu : iq_limit_pu;
    if (bus_v > derate_v)
    {
        magnitude *= (stop_v - bus_v) / (stop_v - derate_v);
    }
    return (rpm > 0.0f) ? -magnitude : magnitude;
}

#endif
