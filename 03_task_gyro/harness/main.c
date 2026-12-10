/*
 * Test & Benchmark Harness for Student Project 03: Betaflight TASK_GYRO (8 kHz)
 *
 * Modes:
 *   ./gyro_sil          -> Runs 3 fast-loop scenarios + tick-by-tick C oracle diff
 *   ./gyro_sil --bench  -> Runs 1,000,000-tick throughput & memory footprint benchmark
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <time.h>

#include "../ref/ref_gyro.h"
#include "gyro_ext.h"
#include "gyro.h"

#define FLOAT_TOL  1e-4f
#define GYRO_SCALE (1.0f / 16.4f)  /* ICM-42688P / MPU-6000 +/-2000 dps: 16.4 LSB/(deg/s) */
#define DT_8KHZ_US 125             /* 8 kHz fast-loop period = 125 us */

/* Convert harness config & input structs from C ref format to Heptagon types */
static Gyro_types__gyro_config to_hept_cfg(const ref_gyro_config_t *c)
{
    Gyro_types__gyro_config h;
    h.gyro_scale                = c->gyro_scale;
    h.slew_limiter_enabled      = c->slew_limiter_enabled;
    h.gyro_align                = c->gyro_align;
    h.calibrating_cycles        = c->calibrating_cycles;
    h.movement_threshold        = c->movement_threshold;
    h.downsample_filter_enabled = c->downsample_filter_enabled;
    h.lpf2_k                    = c->lpf2_k;
    h.active_pid_loop_denom     = c->active_pid_loop_denom;
    return h;
}

static Gyro_types__gyro_inputs to_hept_inp(const ref_gyro_inputs_t *in)
{
    Gyro_types__gyro_inputs h;
    h.data_ready      = in->data_ready;
    h.raw_xyz.iv_x    = in->raw_xyz.x;
    h.raw_xyz.iv_y    = in->raw_xyz.y;
    h.raw_xyz.iv_z    = in->raw_xyz.z;
    h.recalibrate_req = in->recalibrate_req;
    return h;
}

typedef struct {
    int   ticks;
    int   diff_failures;
    float max_adc_err;
    float max_down_err;
    float max_sum_err;
    float max_zero_err;
    int   max_int_err;
} diff_stats_t;

static float vec3_max_err(ref_vec3_t r, Gyro_types__vec3 h)
{
    float ex = fabsf(r.x - h.v_x);
    float ey = fabsf(r.y - h.v_y);
    float ez = fabsf(r.z - h.v_z);
    return fmaxf(fmaxf(ex, ey), ez);
}

static void check_tick_diff(
    const char *scen_name,
    int tick,
    int t_us,
    const ref_gyro_outputs_t *r,
    const Gyro_types__gyro_outputs *h,
    diff_stats_t *st)
{
    st->ticks++;

    float adc_e  = vec3_max_err(r->gyro_adc,        h->gyro_adc);
    float down_e = vec3_max_err(r->downsampled_dps, h->downsampled_dps);
    float sum_e  = vec3_max_err(r->sample_sum,      h->sample_sum);
    float zero_e = vec3_max_err(r->gyro_zero,       h->gyro_zero);

    if (adc_e  > st->max_adc_err)  st->max_adc_err  = adc_e;
    if (down_e > st->max_down_err) st->max_down_err = down_e;
    if (sum_e  > st->max_sum_err)  st->max_sum_err  = sum_e;
    if (zero_e > st->max_zero_err) st->max_zero_err = zero_e;

    int sc_e  = abs(r->sample_count       - h->sample_count);
    int cyc_e = abs(r->cycles_remaining   - h->cycles_remaining);
    int cnt_e = abs(r->pid_update_counter - h->pid_update_counter);
    int int_e = (sc_e > cyc_e) ? ((sc_e > cnt_e) ? sc_e : cnt_e)
                               : ((cyc_e > cnt_e) ? cyc_e : cnt_e);
    if (int_e > st->max_int_err) st->max_int_err = int_e;

    bool flag_mismatch =
        (r->calibration_complete != h->calibration_complete) ||
        (r->filter_ready         != h->filter_ready) ||
        (r->pid_ready            != h->pid_ready);

    if (adc_e > FLOAT_TOL || down_e > FLOAT_TOL || sum_e > FLOAT_TOL ||
        zero_e > FLOAT_TOL || int_e > 0 || flag_mismatch) {
        if (st->diff_failures < 5) {
            printf("  [DIFF FAIL] %s @ tick %d (t=%d us):\n", scen_name, tick, t_us);
            printf("    Ref : adc=(%.3f,%.3f,%.3f) dwn=(%.3f,%.3f,%.3f) zero=(%.2f,%.2f,%.2f) "
                   "cyc=%d cal=%d sc=%d pcnt=%d flt=%d pid=%d\n",
                   r->gyro_adc.x, r->gyro_adc.y, r->gyro_adc.z,
                   r->downsampled_dps.x, r->downsampled_dps.y, r->downsampled_dps.z,
                   r->gyro_zero.x, r->gyro_zero.y, r->gyro_zero.z,
                   r->cycles_remaining, r->calibration_complete, r->sample_count,
                   r->pid_update_counter, r->filter_ready, r->pid_ready);
            printf("    Hept: adc=(%.3f,%.3f,%.3f) dwn=(%.3f,%.3f,%.3f) zero=(%.2f,%.2f,%.2f) "
                   "cyc=%d cal=%d sc=%d pcnt=%d flt=%d pid=%d\n",
                   h->gyro_adc.v_x, h->gyro_adc.v_y, h->gyro_adc.v_z,
                   h->downsampled_dps.v_x, h->downsampled_dps.v_y, h->downsampled_dps.v_z,
                   h->gyro_zero.v_x, h->gyro_zero.v_y, h->gyro_zero.v_z,
                   h->cycles_remaining, h->calibration_complete, h->sample_count,
                   h->pid_update_counter, h->filter_ready, h->pid_ready);
        }
        st->diff_failures++;
    }
}

static ref_gyro_config_t default_config(void)
{
    return (ref_gyro_config_t){
        .gyro_scale                = GYRO_SCALE,
        .slew_limiter_enabled      = true,
        .gyro_align                = REF_ALIGN_CW0,
        .calibrating_cycles        = 40,
        .movement_threshold        = 4.0f,
        .downsample_filter_enabled = false,
        .lpf2_k                    = pt1_filter_gain_f(500.0f, 0.000125f),
        .active_pid_loop_denom     = 2
    };
}

/* ========================================================================== */
/* Scenario 1: Bench Bump During Startup Calibration & Stationary Zero Lock   */
/* ========================================================================== */
static bool run_scenario_1(void)
{
    printf("Scenario 1: Bench Bump During Startup Calibration & Stationary Lock...\n");
    ref_gyro_config_t cfg = default_config();
    ref_gyro_state_t ref_st;
    Gyro__task_gyro_sample_mem hept_mem;

    ref_gyro_reset(&ref_st);
    Gyro__task_gyro_sample_reset(&hept_mem);

    diff_stats_t stats = {0};
    bool prop_ok = true;

    for (int tick = 0; tick < 160; tick++) {
        int t_us = (tick + 1) * DT_8KHZ_US;

        /* Sensor bias [+24, -18, +9] before tick 110; thermally shifted [+28, -16, +10] after */
        ref_ivec3_t raw = (tick < 110) ? (ref_ivec3_t){ 24, -18, 9 }
                                       : (ref_ivec3_t){ 28, -16, 10 };

        /* Ticks 20..23: bench bump during first 40-sample calibration window (ticks 4..43) */
        if (tick >= 20 && tick <= 23) {
            raw.x += 180;
            raw.y -= 120;
        }
        /* Ticks 44..83: tiny +/-1 LSB stationary thermal noise (stddev ~1.01 < threshold 4.0) */
        if (tick >= 44 && tick <= 83) {
            raw.x += ((tick & 1) == 0) ? 1 : -1;
        }
        /* Ticks 84..109: steady +100.0 deg/s roll rotation (+1640 LSB above +24 bias) */
        if (tick >= 84 && tick < 110) {
            raw.x += 1640;
        }

        ref_gyro_inputs_t inp = {
            .data_ready      = (tick >= 4),    /* SPI not ready on boot ticks 0..3 */
            .raw_xyz         = raw,
            .recalibrate_req = (tick == 110)   /* Explicit recalibration command at tick 110 */
        };

        ref_gyro_outputs_t ref_out;
        Gyro__task_gyro_sample_out hept_res;

        ref_task_gyro_sample(t_us, &cfg, &inp, &ref_out, &ref_st);
        Gyro__task_gyro_sample_step(t_us, to_hept_cfg(&cfg), to_hept_inp(&inp), &hept_res, &hept_mem);

        check_tick_diff("Scenario 1", tick, t_us, &ref_out, &hept_res.out, &stats);

        /* Boot gate: calibration must not advance while data_ready == false */
        if (tick < 4 && (hept_res.out.calibration_complete || hept_res.out.cycles_remaining != 40)) {
            printf("  [PROP FAIL] Tick %d: expected cycles_remaining=40 while data_ready=false, got %d\n",
                   tick, hept_res.out.cycles_remaining);
            prop_ok = false;
        }
        /* End of bumped window (tick 43): Welford stddev >> 4.0 -> must restart to 40 cycles! */
        if (tick == 43 && (hept_res.out.calibration_complete || hept_res.out.cycles_remaining != 40)) {
            printf("  [PROP FAIL] Tick 43: bench bump failed to restart calibration (cal=%d, cyc=%d)\n",
                   hept_res.out.calibration_complete, hept_res.out.cycles_remaining);
            prop_ok = false;
        }
        /* End of clean stationary window (tick 83): must lock gyro_zero = (24, -18, 9) */
        if (tick == 83) {
            if (!hept_res.out.calibration_complete || hept_res.out.cycles_remaining != 0 ||
                fabsf(hept_res.out.gyro_zero.v_x - 24.0f) > 1e-3f ||
                fabsf(hept_res.out.gyro_zero.v_y + 18.0f) > 1e-3f ||
                fabsf(hept_res.out.gyro_zero.v_z - 9.0f)  > 1e-3f) {
                printf("  [PROP FAIL] Tick 83: expected clean zero lock (24,-18,9), got (%.2f,%.2f,%.2f) cal=%d\n",
                       hept_res.out.gyro_zero.v_x, hept_res.out.gyro_zero.v_y,
                       hept_res.out.gyro_zero.v_z, hept_res.out.calibration_complete);
                prop_ok = false;
            }
        }
        /* Post-calibration +100 deg/s roll check */
        if (tick == 90 && fabsf(hept_res.out.gyro_adc.v_x - 100.0f) > 0.05f) {
            printf("  [PROP FAIL] Tick 90: expected +100.0 deg/s roll, got %.3f\n",
                   hept_res.out.gyro_adc.v_x);
            prop_ok = false;
        }
        /* End of on-demand recalibration window (tick 149): must lock (28, -16, 10) */
        if (tick == 149 && (!hept_res.out.calibration_complete ||
                            fabsf(hept_res.out.gyro_zero.v_x - 28.0f) > 1e-3f)) {
            printf("  [PROP FAIL] Tick 149: recalibrate_req failed to re-lock (28,-16,10)\n");
            prop_ok = false;
        }
    }

    bool ok = prop_ok && (stats.diff_failures == 0);
    printf("  -> %s (ticks=%d, diff_fails=%d, max_adc_err=%.2e, max_zero_err=%.2e)\n\n",
           ok ? "PASS" : "FAIL", stats.ticks, stats.diff_failures, stats.max_adc_err, stats.max_zero_err);
    return ok;
}

/* ========================================================================== */
/* Scenario 2: SPI Glitch Slew Limiter & Board Alignment (CW90..CW180_FLIP)   */
/* ========================================================================== */
typedef struct {
    int   align;
    float exp_x;
    float exp_y;
    float exp_z;
    const char *label;
} align_case_t;

static bool run_scenario_2(void)
{
    printf("Scenario 2: SPI Glitch Slew Limiter & 3D Board Alignment (CW90/CW180/FLIP)...\n");

    /* Unaligned calibrated rates: X = +100 dps (+1640 LSB), Y = +50 dps (+820 LSB), Z = -30 dps (-492 LSB) */
    const align_case_t cases[4] = {
        { REF_ALIGN_CW90,       +50.0f, -100.0f, -30.0f, "CW90"       },
        { REF_ALIGN_CW180,     -100.0f,  -50.0f, -30.0f, "CW180"      },
        { REF_ALIGN_CW90_FLIP,  +50.0f, +100.0f, +30.0f, "CW90_FLIP"  },
        { REF_ALIGN_CW180_FLIP,+100.0f,  -50.0f, +30.0f, "CW180_FLIP" }
    };

    diff_stats_t stats = {0};
    bool prop_ok = true;

    for (int c = 0; c < 4; c++) {
        ref_gyro_config_t cfg = default_config();
        cfg.calibrating_cycles = 16;
        cfg.gyro_align         = cases[c].align;
        cfg.slew_limiter_enabled = true;

        ref_gyro_state_t ref_st;
        Gyro__task_gyro_sample_mem hept_mem;
        ref_gyro_reset(&ref_st);
        Gyro__task_gyro_sample_reset(&hept_mem);

        for (int tick = 0; tick < 50; tick++) {
            int t_us = (tick + 1) * DT_8KHZ_US;
            ref_ivec3_t raw = { 10, -20, 5 }; /* Bias */

            if (tick >= 16) {
                raw.x += 1640; /* +100.0 deg/s */
                raw.y += 820;  /*  +50.0 deg/s */
                raw.z -= 492;  /*  -30.0 deg/s */
            }
            /* Single-tick SPI register rollover glitch (> 16384 jump) at tick 30 */
            if (tick == 30) {
                raw.x = -31000;
            }

            ref_gyro_inputs_t inp = {
                .data_ready      = true,
                .raw_xyz         = raw,
                .recalibrate_req = false
            };

            ref_gyro_outputs_t ref_out;
            Gyro__task_gyro_sample_out hept_res;

            ref_task_gyro_sample(t_us, &cfg, &inp, &ref_out, &ref_st);
            Gyro__task_gyro_sample_step(t_us, to_hept_cfg(&cfg), to_hept_inp(&inp), &hept_res, &hept_mem);

            check_tick_diff("Scenario 2", c * 100 + tick, t_us, &ref_out, &hept_res.out, &stats);

            /* Both during the SPI glitch (tick 30) and steady state (tick 35), output must equal aligned rate */
            if (tick == 30 || tick == 35) {
                if (fabsf(hept_res.out.gyro_adc.v_x - cases[c].exp_x) > 0.05f ||
                    fabsf(hept_res.out.gyro_adc.v_y - cases[c].exp_y) > 0.05f ||
                    fabsf(hept_res.out.gyro_adc.v_z - cases[c].exp_z) > 0.05f) {
                    printf("  [PROP FAIL] %s @ tick %d: expected (%.1f,%.1f,%.1f), got (%.2f,%.2f,%.2f)\n",
                           cases[c].label, tick,
                           cases[c].exp_x, cases[c].exp_y, cases[c].exp_z,
                           hept_res.out.gyro_adc.v_x, hept_res.out.gyro_adc.v_y, hept_res.out.gyro_adc.v_z);
                    prop_ok = false;
                }
            }
        }
    }

    bool ok = prop_ok && (stats.diff_failures == 0);
    printf("  -> %s (ticks=%d, diff_fails=%d, max_adc_err=%.2e)\n\n",
           ok ? "PASS" : "FAIL", stats.ticks, stats.diff_failures, stats.max_adc_err);
    return ok;
}

/* ========================================================================== */
/* Scenario 3: 8 kHz -> 4/2 kHz Downsampling (Boxcar vs LPF2) & Clock Phases  */
/* ========================================================================== */
static bool run_scenario_3(void)
{
    printf("Scenario 3: 8->4/2 kHz Downsampling (Boxcar vs PT1 LPF2), Clocks & Hold...\n");
    diff_stats_t stats = {0};
    bool prop_ok = true;

    /* --- Part A: Boxcar downsampler (denom = 2, 8 kHz -> 4 kHz) + data_ready=false hold --- */
    {
        ref_gyro_config_t cfg = default_config();
        cfg.calibrating_cycles        = 16;
        cfg.downsample_filter_enabled = false;
        cfg.active_pid_loop_denom     = 2;

        ref_gyro_state_t ref_st;
        Gyro__task_gyro_sample_mem hept_mem;
        ref_gyro_reset(&ref_st);
        Gyro__task_gyro_sample_reset(&hept_mem);

        for (int tick = 0; tick < 60; tick++) {
            int t_us = (tick + 1) * DT_8KHZ_US;
            ref_ivec3_t raw = { 0, 0, 0 };

            if (tick >= 16) {
                /* Alternating +80 dps (1312 LSB) on even ticks and +120 dps (1968 LSB) on odd ticks */
                raw.x = ((tick % 2) == 0) ? 1312 : 1968;
            }
            /* On tick 41, simulate missed SPI sample with bogus raw spike that must be ignored */
            bool ready = (tick != 41);
            if (!ready) {
                raw.x = 8200;
            }

            ref_gyro_inputs_t inp = { .data_ready = ready, .raw_xyz = raw, .recalibrate_req = false };
            ref_gyro_outputs_t ref_out;
            Gyro__task_gyro_sample_out hept_res;

            ref_task_gyro_sample(t_us, &cfg, &inp, &ref_out, &ref_st);
            Gyro__task_gyro_sample_step(t_us, to_hept_cfg(&cfg), to_hept_inp(&inp), &hept_res, &hept_mem);

            check_tick_diff("Scenario 3A (Boxcar/4kHz)", tick, t_us, &ref_out, &hept_res.out, &stats);

            /* Verify interleaved 4 kHz clocks: even ticks -> pid_ready, odd ticks -> filter_ready */
            bool exp_pid = ((tick % 2) == 0);
            bool exp_flt = ((tick % 2) == 1);
            if (hept_res.out.pid_ready != exp_pid || hept_res.out.filter_ready != exp_flt) {
                printf("  [PROP FAIL] Denom=2 @ tick %d: expected flt=%d pid=%d, got flt=%d pid=%d\n",
                       tick, exp_flt, exp_pid, hept_res.out.filter_ready, hept_res.out.pid_ready);
                prop_ok = false;
            }
            /* At tick 21 (odd filter_ready): boxcar average of 80 and 120 dps must be 100.0 dps, count=2 */
            if (tick == 21 && (hept_res.out.sample_count != 2 ||
                               fabsf(hept_res.out.downsampled_dps.v_x - 100.0f) > 0.05f)) {
                printf("  [PROP FAIL] Tick 21: expected 2-sample boxcar=100.0 dps (got %.2f, sc=%d)\n",
                       hept_res.out.downsampled_dps.v_x, hept_res.out.sample_count);
                prop_ok = false;
            }
            /* At tick 41 (data_ready=false): must zero-order hold tick 40's +80 dps -> avg (80+80)/2 = 80 dps */
            if (tick == 41 && (fabsf(hept_res.out.gyro_adc.v_x - 80.0f) > 0.05f ||
                               fabsf(hept_res.out.downsampled_dps.v_x - 80.0f) > 0.05f)) {
                printf("  [PROP FAIL] Tick 41: data_ready=false ZOH failed (adc=%.2f, dwn=%.2f)\n",
                       hept_res.out.gyro_adc.v_x, hept_res.out.downsampled_dps.v_x);
                prop_ok = false;
            }
        }
    }

    /* --- Part B: PT1 lowpass2 anti-aliasing filter + denom = 4 (8 kHz -> 2 kHz) --- */
    {
        ref_gyro_config_t cfg = default_config();
        cfg.calibrating_cycles        = 16;
        cfg.downsample_filter_enabled = true;
        cfg.lpf2_k                    = pt1_filter_gain_f(500.0f, 0.000125f);
        cfg.active_pid_loop_denom     = 4;

        ref_gyro_state_t ref_st;
        Gyro__task_gyro_sample_mem hept_mem;
        ref_gyro_reset(&ref_st);
        Gyro__task_gyro_sample_reset(&hept_mem);

        for (int tick = 0; tick < 80; tick++) {
            int t_us = (tick + 1) * DT_8KHZ_US;
            /* Step to +200.0 deg/s (3280 LSB) after calibration */
            ref_ivec3_t raw = { (tick >= 16) ? 3280 : 0, 0, 0 };
            ref_gyro_inputs_t inp = { .data_ready = true, .raw_xyz = raw, .recalibrate_req = false };

            ref_gyro_outputs_t ref_out;
            Gyro__task_gyro_sample_out hept_res;

            ref_task_gyro_sample(t_us, &cfg, &inp, &ref_out, &ref_st);
            Gyro__task_gyro_sample_step(t_us, to_hept_cfg(&cfg), to_hept_inp(&inp), &hept_res, &hept_mem);

            check_tick_diff("Scenario 3B (LPF2/2kHz)", tick, t_us, &ref_out, &hept_res.out, &stats);

            int phase = (tick % 4) + 1; /* pid_update_counter cycles 1, 2, 3, 4 */
            if (hept_res.out.pid_update_counter != phase ||
                hept_res.out.pid_ready    != (phase == 2) ||
                hept_res.out.filter_ready != (phase == 4) ||
                hept_res.out.sample_count != 0) {
                printf("  [PROP FAIL] Denom=4 @ tick %d: pcnt=%d flt=%d pid=%d sc=%d\n",
                       tick, hept_res.out.pid_update_counter,
                       hept_res.out.filter_ready, hept_res.out.pid_ready,
                       hept_res.out.sample_count);
                prop_ok = false;
            }
            /* First step tick (tick 16): PT1 attenuates +200 dps step to k * 200 ~ 56.4 dps */
            if (tick == 16 && (hept_res.out.sample_sum.v_x < 40.0f || hept_res.out.sample_sum.v_x > 75.0f)) {
                printf("  [PROP FAIL] Tick 16: expected PT1 step ~56.4 dps, got %.2f\n",
                       hept_res.out.sample_sum.v_x);
                prop_ok = false;
            }
            /* Settled PT1 response at tick 79 (phase == 4 -> filter_ready): ~200.0 dps */
            if (tick == 79 && fabsf(hept_res.out.downsampled_dps.v_x - 200.0f) > 0.1f) {
                printf("  [PROP FAIL] Tick 79: expected settled PT1 ~200.0 dps, got %.2f\n",
                       hept_res.out.downsampled_dps.v_x);
                prop_ok = false;
            }
        }
    }

    bool ok = prop_ok && (stats.diff_failures == 0);
    printf("  -> %s (ticks=%d, diff_fails=%d, max_dwn_err=%.2e, max_int_err=%d)\n\n",
           ok ? "PASS" : "FAIL", stats.ticks, stats.diff_failures, stats.max_down_err, stats.max_int_err);
    return ok;
}

/* ========================================================================== */
/* 1,000,000-Tick Throughput & State-Footprint Benchmark (--bench)            */
/* ========================================================================== */
static double now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e9 + (double)ts.tv_nsec;
}

static int run_benchmark(void)
{
    const int N = 1000000;
    ref_gyro_config_t cfg = default_config();
    cfg.downsample_filter_enabled = true;

    ref_gyro_inputs_t inp = {
        .data_ready      = true,
        .raw_xyz         = { 420, -215, 95 },
        .recalibrate_req = false
    };
    Gyro_types__gyro_config h_cfg = to_hept_cfg(&cfg);
    Gyro_types__gyro_inputs h_inp = to_hept_inp(&inp);

    ref_gyro_state_t ref_st;
    ref_gyro_outputs_t ref_out;
    ref_gyro_reset(&ref_st);

    Gyro__task_gyro_sample_mem hept_mem;
    Gyro__task_gyro_sample_out hept_out;
    Gyro__task_gyro_sample_reset(&hept_mem);

    volatile float sink = 0.0f;

    double t0 = now_ns();
    for (int i = 1; i <= N; i++) {
        inp.raw_xyz.x = 400 + (i & 31);
        ref_task_gyro_sample(i * DT_8KHZ_US, &cfg, &inp, &ref_out, &ref_st);
        sink += ref_out.downsampled_dps.x;
    }
    double ref_ns_per_tick = (now_ns() - t0) / (double)N;

    double t1 = now_ns();
    for (int i = 1; i <= N; i++) {
        h_inp.raw_xyz.iv_x = 400 + (i & 31);
        Gyro__task_gyro_sample_step(i * DT_8KHZ_US, h_cfg, h_inp, &hept_out, &hept_mem);
        sink += hept_out.out.downsampled_dps.v_x;
    }
    double hept_ns_per_tick = (now_ns() - t1) / (double)N;

    if (sink == 123456789.0f) printf("%f\n", sink);

    printf("  Persistent State Size (bytes):\n");
    printf("    C Reference (`sizeof(ref_gyro_state_t)`)               : %zu B\n",
           sizeof(ref_gyro_state_t));
    printf("    Heptagon    (`sizeof(Gyro__task_gyro_sample_mem)`)     : %zu B\n",
           sizeof(Gyro__task_gyro_sample_mem));
    printf("\n  Host Execution Throughput (%d ticks @ -O2):\n", N);
    printf("    C Reference : %6.2f ns / tick\n", ref_ns_per_tick);
    printf("    Heptagon C  : %6.2f ns / tick  (%+.1f%% vs C ref)\n",
           hept_ns_per_tick,
           100.0 * (hept_ns_per_tick - ref_ns_per_tick) / ref_ns_per_tick);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "--bench") == 0) {
        return run_benchmark();
    }

    printf("======================================================================\n");
    printf("  Betaflight TASK_GYRO (8 kHz) — Classical Heptagon SIL Verification\n");
    printf("======================================================================\n\n");

    bool s1 = run_scenario_1();
    bool s2 = run_scenario_2();
    bool s3 = run_scenario_3();

    printf("======================================================================\n");
    if (s1 && s2 && s3) {
        printf("  OVERALL RESULT: [PASSED] All 3 scenarios & C-oracle checks passed!\n");
        printf("======================================================================\n");
        return 0;
    } else {
        printf("  OVERALL RESULT: [FAILED] One or more scenarios failed.\n");
        printf("======================================================================\n");
        return 1;
    }
}
