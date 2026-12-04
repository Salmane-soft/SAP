#ifndef BATTERY_EXT_H
#define BATTERY_EXT_H

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>
#include "battery_ext_types.h"

/* Underlying C math, filter-gain & timing primitives (implemented in battery_ext_c.c) */
float pt1_gain_f(float f_cut_hz, float dt_s);

static inline int   abs_i(int x)                   { return (x < 0) ? -x : x; }
static inline int   max_i(int a, int b)            { return (a > b) ? a : b; }
static inline int   clamp_i(int x, int lo, int hi) { return (x < lo) ? lo : ((x > hi) ? hi : x); }
static inline float fabs_f(float x)                { return fabsf(x); }
static inline int   int_of_float_ext(float x)      { return (int)x; }
static inline int   lrint_f(float x)               { return (int)lrintf(x); }
static inline float float_of_int_ext(int n)        { return (float)n; }
static inline int   cmp_time_us(int a, int b) {
    return (int)((int32_t)((uint32_t)a - (uint32_t)b));
}

/* Classical Heptagon .epi C ABI declarations (Module: Battery_ext) */
typedef struct { int   y;  } Battery_ext__abs_i_out;
typedef struct { int   m;  } Battery_ext__max_i_out;
typedef struct { int   y;  } Battery_ext__clamp_i_out;
typedef struct { float y;  } Battery_ext__fabs_f_out;
typedef struct { int   n;  } Battery_ext__int_of_float_ext_out;
typedef struct { int   n;  } Battery_ext__lrint_f_out;
typedef struct { float y;  } Battery_ext__float_of_int_ext_out;
typedef struct { int   dt; } Battery_ext__cmp_time_us_out;
typedef struct { float k;  } Battery_ext__pt1_gain_out;

static inline void Battery_ext__abs_i_step(int x, Battery_ext__abs_i_out *_out) {
    _out->y = abs_i(x);
}
static inline void Battery_ext__max_i_step(int a, int b, Battery_ext__max_i_out *_out) {
    _out->m = max_i(a, b);
}
static inline void Battery_ext__clamp_i_step(int x, int lo, int hi, Battery_ext__clamp_i_out *_out) {
    _out->y = clamp_i(x, lo, hi);
}
static inline void Battery_ext__fabs_f_step(float x, Battery_ext__fabs_f_out *_out) {
    _out->y = fabsf(x);
}
static inline void Battery_ext__int_of_float_ext_step(float x, Battery_ext__int_of_float_ext_out *_out) {
    _out->n = (int)x;
}
static inline void Battery_ext__lrint_f_step(float x, Battery_ext__lrint_f_out *_out) {
    _out->n = (int)lrintf(x);
}
static inline void Battery_ext__float_of_int_ext_step(int n, Battery_ext__float_of_int_ext_out *_out) {
    _out->y = (float)n;
}
static inline void Battery_ext__cmp_time_us_step(int a, int b, Battery_ext__cmp_time_us_out *_out) {
    _out->dt = cmp_time_us(a, b);
}

void Battery_ext__pt1_gain_step(float f_cut_hz, float dt_s, Battery_ext__pt1_gain_out *_out);

#endif /* BATTERY_EXT_H */
