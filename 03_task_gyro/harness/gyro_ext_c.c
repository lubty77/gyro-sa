/*
 * External C Math Primitives for TASK_GYRO
 * Implements leaf math and Betaflight PT1 filter gain helpers shared by both
 * ref_gyro.c and the compiled Classical Heptagon Gyro_ext interface.
 */

#include "gyro_ext.h"

#define M_PIf 3.14159265358979323846f

/* Exact match to pt1FilterGain in src/main/common/filter.c */
float pt1_filter_gain_f(float f_cut_hz, float dt_s)
{
    if (f_cut_hz <= 0.0f || dt_s <= 0.0f) {
        return 1.0f;
    }
    const float omega = 2.0f * M_PIf * f_cut_hz * dt_s;
    return omega / (omega + 1.0f);
}

void Gyro_ext__abs_int_step(int x, Gyro_ext__abs_int_out *_out)
{
    _out->y = abs(x);
}

void Gyro_ext__fabs_f_step(float x, Gyro_ext__fabs_f_out *_out)
{
    _out->y = fabsf(x);
}

void Gyro_ext__sqrt_f_step(float x, Gyro_ext__sqrt_f_out *_out)
{
    _out->y = sqrtf(x);
}

void Gyro_ext__lrint_f_step(float x, Gyro_ext__lrint_f_out *_out)
{
    _out->n = (int)lrintf(x);
}

void Gyro_ext__float_of_int_ext_step(int n, Gyro_ext__float_of_int_ext_out *_out)
{
    _out->y = (float)n;
}
