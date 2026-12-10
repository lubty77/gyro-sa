#ifndef GYRO_EXT_H
#define GYRO_EXT_H

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>
#include "gyro_ext_types.h"

/* Betaflight PT1 filter gain helper (implemented in gyro_ext_c.c) */
float pt1_filter_gain_f(float f_cut_hz, float dt_s);

static inline int   abs_int(int x)   { return abs(x); }
static inline float fabs_f(float x)  { return fabsf(x); }
static inline float sqrt_f(float x)  { return sqrtf(x); }
static inline int   lrint_f(float x) { return (int)lrintf(x); }

/* Classical Heptagon .epi C ABI declarations (Module: Gyro_ext) */
typedef struct { int   y; } Gyro_ext__abs_int_out;
typedef struct { float y; } Gyro_ext__fabs_f_out;
typedef struct { float y; } Gyro_ext__sqrt_f_out;
typedef struct { int   n; } Gyro_ext__lrint_f_out;
typedef struct { float y; } Gyro_ext__float_of_int_ext_out;

void Gyro_ext__abs_int_step(int x, Gyro_ext__abs_int_out *_out);
void Gyro_ext__fabs_f_step(float x, Gyro_ext__fabs_f_out *_out);
void Gyro_ext__sqrt_f_step(float x, Gyro_ext__sqrt_f_out *_out);
void Gyro_ext__lrint_f_step(float x, Gyro_ext__lrint_f_out *_out);
void Gyro_ext__float_of_int_ext_step(int n, Gyro_ext__float_of_int_ext_out *_out);

#endif /* GYRO_EXT_H */
