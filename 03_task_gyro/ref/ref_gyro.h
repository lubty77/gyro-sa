#ifndef REF_GYRO_H
#define REF_GYRO_H

#include <stdbool.h>
#include <stdint.h>

/* Standard 3D board-alignment rotations (src/main/common/sensor_alignment.h) */
typedef enum {
    REF_ALIGN_DEFAULT    = 0,
    REF_ALIGN_CW0        = 1,
    REF_ALIGN_CW90       = 2,
    REF_ALIGN_CW180      = 3,
    REF_ALIGN_CW270      = 4,
    REF_ALIGN_CW0_FLIP   = 5,
    REF_ALIGN_CW90_FLIP  = 6,
    REF_ALIGN_CW180_FLIP = 7,
    REF_ALIGN_CW270_FLIP = 8
} ref_sensor_align_e;

typedef struct {
    int x;
    int y;
    int z;
} ref_ivec3_t;

typedef struct {
    float x;
    float y;
    float z;
} ref_vec3_t;

/* Welford running variance accumulator (src/main/common/maths.h: stdev_t) */
typedef struct {
    float m_oldM;
    float m_newM;
    float m_oldS;
    float m_newS;
    int   m_n;
} ref_stdev_t;

/* Static configuration parameters (from gyroConfig / gyro_t / systemConfig) */
typedef struct {
    float gyro_scale;                /* Sensor LSB to deg/s scale (e.g. 1.0f / 16.4f) */
    bool  slew_limiter_enabled;      /* Clamps |raw - prev_raw| > (1 << 14) SPI glitches */
    int   gyro_align;                /* Board rotation enum (REF_ALIGN_CW0 .. CW270_FLIP) */
    int   calibrating_cycles;        /* Stationary samples required to lock gyro_zero */
    float movement_threshold;        /* Max Welford std-dev in LSBs (0.0f disables check) */
    bool  downsample_filter_enabled; /* true: PT1 lowpass2; false: boxcar sample average */
    float lpf2_k;                    /* PT1 lowpass2 gain k = omega / (omega + 1.0f) */
    int   active_pid_loop_denom;     /* Fast-loop divider (1=8kHz, 2=4kHz, 4=2kHz) */
} ref_gyro_config_t;

/* Per-tick 8 kHz inputs sampled from SPI gyro driver & flight controller */
typedef struct {
    bool        data_ready;          /* True when SPI/EXTI poll has a fresh raw sample */
    ref_ivec3_t raw_xyz;             /* Raw signed 16-bit ADC counts [X, Y, Z] */
    bool        recalibrate_req;     /* Request fresh stationary zero-offset calibration */
} ref_gyro_inputs_t;

/* Per-tick 8 kHz outputs published to TASK_FILTER, TASK_PID & fast-loop scheduler */
typedef struct {
    ref_vec3_t gyro_adc;             /* Calibrated, aligned, scaled angular rate (deg/s) */
    ref_vec3_t downsampled_dps;      /* Decimated rate latched on filter_ready ticks (deg/s) */
    ref_vec3_t sample_sum;           /* Current PT1 lowpass2 output or boxcar running sum */
    int        sample_count;         /* Current boxcar sample count (0 when LPF2 enabled) */
    ref_vec3_t gyro_zero;            /* Latched zero-offset bias in raw sensor LSBs */
    int        cycles_remaining;     /* Calibration cycles remaining (0 when complete) */
    bool       calibration_complete; /* True once stationary zero-offset lock succeeds */
    int        pid_update_counter;   /* Fast-loop modulo counter in [1 .. denom] */
    bool       filter_ready;         /* Activate TASK_FILTER on this 8 kHz slot */
    bool       pid_ready;            /* Activate TASK_PID on this 8 kHz slot */
} ref_gyro_outputs_t;

/* Persistent state of the C reference (makes all gyro.c / core.c statics explicit) */
typedef struct {
    int         prev_raw[3];
    ref_vec3_t  aligned_lsb;
    bool        cal_initialized;
    int         cycles_remaining;
    float       cal_sum[3];
    ref_stdev_t cal_var[3];
    ref_vec3_t  gyro_zero;
    ref_vec3_t  lpf2_state;
    ref_vec3_t  sample_sum;
    int         sample_count;
    bool        was_filter_ready;
    ref_vec3_t  downsampled_dps;
    int         pid_update_counter;
} ref_gyro_state_t;

void ref_gyro_reset(ref_gyro_state_t *st);

void ref_task_gyro_sample(
    int current_time_us,
    const ref_gyro_config_t *cfg,
    const ref_gyro_inputs_t *inp,
    ref_gyro_outputs_t *out,
    ref_gyro_state_t *st);

#endif /* REF_GYRO_H */
