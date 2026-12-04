/*
 * External C Math, Filter-Gain & Timing Primitives for TASK_BATTERY
 * Implements Betaflight's exact PT1 filter gain calculation from
 * src/main/common/filter.c so C reference and Heptagon share identical leaf math.
 */

#include "battery_ext.h"

#define M_PIf 3.14159265358979323846f

float pt1_gain_f(float f_cut_hz, float dt_s) {
    if (f_cut_hz <= 0.0f || dt_s <= 0.0f) {
        return 1.0f;
    }
    float omega = 2.0f * M_PIf * f_cut_hz * dt_s;
    return omega / (omega + 1.0f);
}

void Battery_ext__pt1_gain_step(float f_cut_hz, float dt_s, Battery_ext__pt1_gain_out *_out) {
    _out->k = pt1_gain_f(f_cut_hz, dt_s);
}
