/*
 * Cleaned-up Betaflight TASK_GYRO C Reference (8 kHz Fast-Loop Stage 1)
 * Extracted from:
 *   - src/main/fc/core.c              (taskGyroSample, gyroFilterReady, pidLoopReady)
 *   - src/main/sensors/gyro.c         (performGyroCalibration, gyroSlewLimiter, gyroUpdate)
 *   - src/main/sensors/boardalignment.c (alignSensorViaRotation)
 *   - src/main/common/maths.c         (devClear, devPush, devStandardDeviation)
 */

#include "ref_gyro.h"
#include "../harness/gyro_ext.h"

#define GYRO_SLEW_LIMIT_LSB (1 << 14)  /* 16384 counts: register overflow glitch clamp */

/* --- Welford Running Variance & Standard Deviation (maths.c:208-235) --- */
static void ref_dev_clear(ref_stdev_t *dev)
{
    dev->m_oldM = 0.0f;
    dev->m_newM = 0.0f;
    dev->m_oldS = 0.0f;
    dev->m_newS = 0.0f;
    dev->m_n    = 0;
}

static void ref_dev_push(ref_stdev_t *dev, float x)
{
    dev->m_n++;
    if (dev->m_n == 1) {
        dev->m_oldM = dev->m_newM = x;
        dev->m_oldS = 0.0f;
        dev->m_newS = 0.0f;
    } else {
        dev->m_newM = dev->m_oldM + (x - dev->m_oldM) / (float)dev->m_n;
        dev->m_newS = dev->m_oldS + (x - dev->m_oldM) * (x - dev->m_newM);
        dev->m_oldM = dev->m_newM;
        dev->m_oldS = dev->m_newS;
    }
}

static float ref_dev_standard_deviation(const ref_stdev_t *dev)
{
    const float variance = (dev->m_n > 1) ? (dev->m_newS / (float)(dev->m_n - 1)) : 0.0f;
    return (variance > 0.0f) ? sqrt_f(variance) : 0.0f;
}

void ref_gyro_reset(ref_gyro_state_t *st)
{
    for (int axis = 0; axis < 3; axis++) {
        st->prev_raw[axis] = 0;
        st->cal_sum[axis]  = 0.0f;
        ref_dev_clear(&st->cal_var[axis]);
    }
    st->aligned_lsb        = (ref_vec3_t){ 0.0f, 0.0f, 0.0f };
    st->cal_initialized    = false;
    st->cycles_remaining   = 0;
    st->gyro_zero          = (ref_vec3_t){ 0.0f, 0.0f, 0.0f };
    st->lpf2_state         = (ref_vec3_t){ 0.0f, 0.0f, 0.0f };
    st->sample_sum         = (ref_vec3_t){ 0.0f, 0.0f, 0.0f };
    st->sample_count       = 0;
    st->was_filter_ready   = false;
    st->downsampled_dps    = (ref_vec3_t){ 0.0f, 0.0f, 0.0f };
    st->pid_update_counter = 0;
}

/* --- Participant 1: Raw 16-bit Slew Limiter & 3D Board Alignment --- */
static int ref_gyro_slew_limiter(int raw, bool enabled, int *prev_raw)
{
    int ret = raw;
    if (!enabled) {
        return ret;
    }
    if (abs_int(ret - *prev_raw) > GYRO_SLEW_LIMIT_LSB) {
        ret = *prev_raw;
    } else {
        *prev_raw = ret;
    }
    return ret;
}

static ref_vec3_t ref_align_sensor_via_rotation(ref_vec3_t src, int rotation)
{
    switch (rotation) {
    default:
    case REF_ALIGN_CW0:        return (ref_vec3_t){  src.x,  src.y,  src.z };
    case REF_ALIGN_CW90:       return (ref_vec3_t){  src.y, -src.x,  src.z };
    case REF_ALIGN_CW180:      return (ref_vec3_t){ -src.x, -src.y,  src.z };
    case REF_ALIGN_CW270:      return (ref_vec3_t){ -src.y,  src.x,  src.z };
    case REF_ALIGN_CW0_FLIP:   return (ref_vec3_t){ -src.x,  src.y, -src.z };
    case REF_ALIGN_CW90_FLIP:  return (ref_vec3_t){  src.y,  src.x, -src.z };
    case REF_ALIGN_CW180_FLIP: return (ref_vec3_t){  src.x, -src.y, -src.z };
    case REF_ALIGN_CW270_FLIP: return (ref_vec3_t){ -src.y, -src.x, -src.z };
    }
}

static ref_vec3_t ref_slew_and_align(
    ref_ivec3_t raw_xyz,
    ref_vec3_t gyro_zero,
    bool slew_limiter_enabled,
    int gyro_align,
    ref_gyro_state_t *st)
{
    const int sx = ref_gyro_slew_limiter(raw_xyz.x, slew_limiter_enabled, &st->prev_raw[0]);
    const int sy = ref_gyro_slew_limiter(raw_xyz.y, slew_limiter_enabled, &st->prev_raw[1]);
    const int sz = ref_gyro_slew_limiter(raw_xyz.z, slew_limiter_enabled, &st->prev_raw[2]);

    const ref_vec3_t unaligned = {
        .x = (float)sx - gyro_zero.x,
        .y = (float)sy - gyro_zero.y,
        .z = (float)sz - gyro_zero.z
    };
    return ref_align_sensor_via_rotation(unaligned, gyro_align);
}

/* --- Participant 2: Startup Stationary Zero-Offset Calibration (gyro.c:224-278) --- */
static void ref_perform_gyro_calibration(
    ref_ivec3_t raw_xyz,
    int target_cycles,
    float movement_threshold,
    ref_gyro_state_t *st)
{
    const int raw_arr[3] = { raw_xyz.x, raw_xyz.y, raw_xyz.z };

    if (st->cycles_remaining == target_cycles) {
        for (int axis = 0; axis < 3; axis++) {
            st->cal_sum[axis] = 0.0f;
            ref_dev_clear(&st->cal_var[axis]);
        }
        st->gyro_zero = (ref_vec3_t){ 0.0f, 0.0f, 0.0f };
    }

    for (int axis = 0; axis < 3; axis++) {
        const float sample = (float)raw_arr[axis];
        st->cal_sum[axis] += sample;
        ref_dev_push(&st->cal_var[axis], sample);
    }

    if (st->cycles_remaining == 1) {
        bool cal_failed = false;
        for (int axis = 0; axis < 3; axis++) {
            const float stddev = ref_dev_standard_deviation(&st->cal_var[axis]);
            if (movement_threshold > 0.0f && stddev > movement_threshold) {
                cal_failed = true;
            }
        }
        if (cal_failed) {
            st->cycles_remaining = target_cycles;
            st->gyro_zero = (ref_vec3_t){ 0.0f, 0.0f, 0.0f };
            return;
        }
        st->gyro_zero.x = st->cal_sum[0] / (float)target_cycles;
        st->gyro_zero.y = st->cal_sum[1] / (float)target_cycles;
        st->gyro_zero.z = st->cal_sum[2] / (float)target_cycles;
    }

    st->cycles_remaining--;
}

/* --- Participant 3 & 4: Sensor Gate, Downsampling & Multi-Rate Clocks --- */
void ref_task_gyro_sample(
    int current_time_us,
    const ref_gyro_config_t *cfg,
    const ref_gyro_inputs_t *inp,
    ref_gyro_outputs_t *out,
    ref_gyro_state_t *st)
{
    (void)current_time_us;
    const int target_cycles = (cfg->calibrating_cycles > 1) ? cfg->calibrating_cycles : 1;

    if (!st->cal_initialized) {
        st->cycles_remaining = target_cycles;
        st->cal_initialized  = true;
    }

    /* 1. Sensor sample processing gated on SPI data_ready (gyro.c:400-428) */
    if (inp->data_ready) {
        if (inp->recalibrate_req) {
            st->cycles_remaining = target_cycles;
            st->gyro_zero = (ref_vec3_t){ 0.0f, 0.0f, 0.0f };
        }

        if (st->cycles_remaining > 0) {
            ref_perform_gyro_calibration(inp->raw_xyz, target_cycles, cfg->movement_threshold, st);
        }

        if (st->cycles_remaining == 0) {
            st->aligned_lsb = ref_slew_and_align(
                inp->raw_xyz, st->gyro_zero, cfg->slew_limiter_enabled, cfg->gyro_align, st);
        } else {
            st->aligned_lsb = (ref_vec3_t){ 0.0f, 0.0f, 0.0f };
        }
    }

    /* 2. Scale calibrated LSBs to deg/s (gyro.c:441-453) */
    const ref_vec3_t gyro_adc = {
        .x = st->aligned_lsb.x * cfg->gyro_scale,
        .y = st->aligned_lsb.y * cfg->gyro_scale,
        .z = st->aligned_lsb.z * cfg->gyro_scale
    };

    /* 3. Advance fast-loop clock counter & derive filter/PID triggers (core.c:1480-1501) */
    const int denom = (cfg->active_pid_loop_denom > 0) ? cfg->active_pid_loop_denom : 1;
    if ((st->pid_update_counter % denom) == 0) {
        st->pid_update_counter = 0;
    }
    st->pid_update_counter++;

    const int  cnt_mod      = st->pid_update_counter % denom;
    const bool filter_ready = (cnt_mod == 0);
    const bool pid_ready    = (cnt_mod == (denom / 2));

    /* 4. Anti-aliasing PT1 lowpass2 or boxcar downsampler (gyro.c:455-466) */
    if (cfg->downsample_filter_enabled) {
        st->lpf2_state.x = st->lpf2_state.x + cfg->lpf2_k * (gyro_adc.x - st->lpf2_state.x);
        st->lpf2_state.y = st->lpf2_state.y + cfg->lpf2_k * (gyro_adc.y - st->lpf2_state.y);
        st->lpf2_state.z = st->lpf2_state.z + cfg->lpf2_k * (gyro_adc.z - st->lpf2_state.z);
        st->sample_sum   = st->lpf2_state;
        st->sample_count = 0;
    } else {
        if (st->was_filter_ready) {
            st->sample_sum   = (ref_vec3_t){ 0.0f, 0.0f, 0.0f };
            st->sample_count = 0;
        }
        st->sample_sum.x += gyro_adc.x;
        st->sample_sum.y += gyro_adc.y;
        st->sample_sum.z += gyro_adc.z;
        st->sample_count += 1;
    }

    if (filter_ready) {
        if (cfg->downsample_filter_enabled) {
            st->downsampled_dps = st->sample_sum;
        } else if (st->sample_count > 0) {
            const float cnt_f = (float)st->sample_count;
            st->downsampled_dps.x = st->sample_sum.x / cnt_f;
            st->downsampled_dps.y = st->sample_sum.y / cnt_f;
            st->downsampled_dps.z = st->sample_sum.z / cnt_f;
        } else {
            st->downsampled_dps = (ref_vec3_t){ 0.0f, 0.0f, 0.0f };
        }
    }
    st->was_filter_ready = filter_ready;

    out->gyro_adc             = gyro_adc;
    out->downsampled_dps      = st->downsampled_dps;
    out->sample_sum           = st->sample_sum;
    out->sample_count         = st->sample_count;
    out->gyro_zero            = st->gyro_zero;
    out->cycles_remaining     = st->cycles_remaining;
    out->calibration_complete = (st->cycles_remaining == 0);
    out->pid_update_counter   = st->pid_update_counter;
    out->filter_ready         = filter_ready;
    out->pid_ready            = pid_ready;
}
