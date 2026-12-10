# Student Project 03: Refactoring `TASK_GYRO` to Synchronous Heptagon

## 1. Role of `TASK_GYRO` in Betaflight
In Betaflight's real-time fast control loop (`TASK_GYRO` $\to$ `TASK_FILTER` $\to$ `TASK_PID`), **`TASK_GYRO`** (`taskGyroSample`) executes unconditionally on every EXTI/SPI tick at **8 kHz** ($\Delta t = 125\,\mu\text{s}$) as the front-end sensor acquisition and multi-rate clock generator:

1. **Startup Stationary Calibration & Welford Motion Gate (`performGyroCalibration`):** Accumulates raw 16-bit signed XYZ gyroscope counts and Welford's online variance (`devPush` / `devStandardDeviation`) over `calibrating_cycles` samples. If a bench bump causes any axis's standard deviation to exceed `movement_threshold` on the final cycle, calibration automatically restarts instead of locking a corrupted bias; otherwise it latches `gyro_zero` and transitions to `StCalibrated` (until `recalibrate_req` triggers).
2. **SPI Glitch Slew Limiter & 3D Board Alignment (`gyroSlewLimiter`, `alignSensorViaRotation`):** Clamps single-tick register-rollover / SPI glitches exceeding $2^{14} = 16384$ raw LSBs when `slew_limiter_enabled` is active, subtracts `gyro_zero`, and rotates sensor axes into the aircraft body frame across all 8 standard orientations (`CW0`..`CW270_FLIP`).
3. **Anti-Aliasing / Boxcar Downsampling & Multi-Rate Clock Generation (`gyroUpdate`, `gyroFilterReady`, `pidLoopReady`):** Scales aligned counts by `gyro_scale` to $\text{deg/s}$ (`gyro_adc`), runs either a 1st-order `PT1` anti-aliasing filter (`lowpass2`) or a multi-sample boxcar accumulator (`sample_sum`, `sample_count`, resetting after each `filter_ready` tick), and advances `pid_update_counter` modulo `active_pid_loop_denom` to schedule interleaved `TASK_FILTER` and `TASK_PID` activations (e.g., 8 kHz $\to$ 4 kHz or 2 kHz).

The cleaned-up C reference implementation is provided in [`ref/ref_gyro.h`](ref/ref_gyro.h) and [`ref/ref_gyro.c`](ref/ref_gyro.c).

---

## 2. Target Heptagon Signature & `t = 0` Initial State

### Top-Level Node Signature ([`heptagon/gyro.ept`](heptagon/gyro.ept))
```heptagon
node task_gyro_sample(
  current_time_us : int;
  cfg             : gyro_config;
  inp             : gyro_inputs
) returns (out : gyro_outputs)
```
All public record types (`ivec3`, `vec3`, `gyro_config`, `gyro_inputs`, `gyro_outputs`) and alignment/slew constants are defined in [`heptagon/gyro_types.ept`](heptagon/gyro_types.ept), and external C math primitives (`abs_int`, `fabs_f`, `sqrt_f`, `lrint_f`, `float_of_int_ext`) are declared in [`heptagon/gyro_ext.epi`](heptagon/gyro_ext.epi).

### Persistent State Initialization Table (`t = 0` / Reset)
| State Variable | Type | Initial Value at Reset | Role |
| :--- | :--- | :--- | :--- |
| `cal_state` | automaton | `StCalibrating` | Startup calibration state (`StCalibrating`, `StCalibrated`) |
| `cycles_remaining` | `int` | `max(1, cfg.calibrating_cycles)` | Remaining stationary samples before bias lock |
| `welford` (`n`, `mean`, `s`) | `int`, `float` | `(0, 0.0, 0.0)` per axis | Welford running variance state (resets on motion fail / recalibrate) |
| `gyro_zero` | `vec3` | `{ v_x=0.0; v_y=0.0; v_z=0.0 }` | Latched stationary DC bias in raw sensor LSBs |
| `prev_raw` | `int` $\times 3$ | `(0, 0, 0)` | Previous non-glitched raw ADC count per axis for slew limiting |
| `aligned_lsb` | `vec3` | `{ v_x=0.0; v_y=0.0; v_z=0.0 }` | Held calibrated & board-aligned sensor vector (LSBs) |
| `lpf2_state` | `vec3` | `{ v_x=0.0; v_y=0.0; v_z=0.0 }` | PT1 `lowpass2` anti-aliasing filter state ($\text{deg/s}$) |
| `sample_sum` / `sample_count` | `vec3` / `int` | `zero_vec3` / `0` | Boxcar downsampling sum & count (reset on tick after `filter_ready`) |
| `downsampled_dps` | `vec3` | `{ v_x=0.0; v_y=0.0; v_z=0.0 }` | Decimated angular rate latched on `filter_ready` ticks ($\text{deg/s}$) |
| `pid_update_counter` | `int` | `0` (advances to `1` on tick 0) | Modulo clock divider counter in `[1 .. active_pid_loop_denom]` |

> **Important Sub-Clock Rule:** When `not inp.data_ready` (SPI poll reports no fresh gyro sample on an 8 kHz slot), **sensor processing** (`gyro_calibration_automaton` and `slew_and_align`) **must not advance**—use a Heptagon boolean clock (`when` / `whenot` / `merge`) to hold `aligned_lsb`, `gyro_zero`, `calibration_complete`, and `cycles_remaining` while **still advancing** `downsample_and_clock` at 8 kHz with the zero-order-held `aligned_lsb`.

---

## 3. Team Split (3–4 Participants, 2–3 Weeks)

[`heptagon/gyro.ept`](heptagon/gyro.ept) is pre-partitioned into **4 decoupled sub-nodes** so all team members can work in parallel from Day 1:

1. **Participant 1 — Raw Slew Limiter, Zero-Offset Subtraction & 3D Board Alignment (`slew_and_align`):**
   * Implement per-axis integer slew limiting (`|raw - prev_raw| > 16384` clamps to `prev_raw` without updating `prev_raw` when `slew_limiter_enabled`), subtract `gyro_zero`, and apply the 8-orientation 3D rotation (`align_cw0`..`align_cw270_flip`).
2. **Participant 2 — Welford Variance Motion-Gated Calibration Automaton (`gyro_calibration_automaton`):**
   * Implement Welford's online variance (`devPush` / `devStandardDeviation`) and a 2-state Heptagon `automaton` (`StCalibrating` $\to$ `StCalibrated`) that restarts `StCalibrating` via `until cal_failed then StCalibrating` on bench bumps (`stddev >. movement_threshold`), latches `gyro_zero` via `until cal_passed then StCalibrated` when stationary, and preempts via `unless recalibrate_req then StCalibrating`.
3. **Participant 3 — Scaling, PT1/Boxcar Downsampler & Multi-Rate Clock Divider (`downsample_and_clock`):**
   * Scale `aligned_lsb` by `gyro_scale`, advance `pid_update_counter` modulo `max(1, active_pid_loop_denom)` to generate interleaved `filter_ready` (`cnt % denom = 0`) and `pid_ready` (`cnt % denom = denom / 2`) clocks, update either PT1 `lowpass2` or the boxcar accumulator (resetting on the tick *after* `filter_ready`), and latch `downsampled_dps`.
4. **Participant 4 — SPI `data_ready` Sub-Clock Orchestration, Scenario Testing & Metrics (`task_gyro_sample` + Verification):**
   * Gate sensor calibration and alignment on `inp.data_ready` (`when ck` / `merge ck`) and `cal_complete`, connect Participants 1–3, verify `0` differential errors against `ref_gyro.c`, and analyze `make metrics`.

---

## 4. Building, Testing & Scenarios

### Commands
```bash
make          # Compile Heptagon (.epi/.ept) -> C -> ./build/gyro_sil
make test     # Run all 3 fast-loop scenarios + tick-by-tick C-reference oracle
make metrics  # Report LOC, .text bytes, _mem bytes, struct copies & ns/tick speed
make clean    # Clean build directory
```

### Built-In Verification Scenarios (`harness/main.c`)
Every tick in `main.c` runs `ref_task_gyro_sample` and your compiled `Gyro__task_gyro_sample_step` in lockstep (`FLOAT_TOL = 1e-4`, exact integer & boolean parity):
* **Scenario 1 (Bench Bump During Startup Calibration & Stationary Lock):** Tests `data_ready = false` boot gating (`ticks 0..3`), injects bias `[+24, -18, +9]` with a mid-window bench bump (`ticks 20..23`) exceeding the Welford `movement_threshold = 4.0` LSBs to verify automatic restart, locks cleanly under $\pm 1$ LSB thermal noise, verifies $+100^\circ/\text{s}$ roll tracking, and tests `recalibrate_req` preemption.
* **Scenario 2 (SPI Glitch Slew Limiter & Board Alignment):** Injects a single-tick `-31000` LSB register-rollover glitch (`> 16384` jump) clamped by `slew_and_align`, and verifies exact 3D axis permutations and sign flips across `CW90`, `CW180`, `CW90_FLIP`, and `CW180_FLIP`.
* **Scenario 3 (8 kHz $\to$ 4/2 kHz Downsampling, Clock Interleaving & Hold):** Verifies 2-sample boxcar Nyquist ripple cancellation and `data_ready = false` zero-order hold at `active_pid_loop_denom = 2` (interleaved 4 kHz `pid_ready` / `filter_ready`), plus PT1 `lowpass2` step response and 4-phase clock scheduling at `active_pid_loop_denom = 4` (2 kHz).

---

## 5. Rules & Classical Heptagon Subset

* **Allowed edits:** Modify only [`heptagon/gyro.ept`](heptagon/gyro.ept) (you may add helper `fun`/`node`s or private types if needed). **Do not** modify `gyro_ext.epi`, `gyro_types.ept`, `harness/*`, or `ref/*`.
* **Allowed language subset (see [`../syntax.txt`](../syntax.txt) for full guide & manual page references):**
  * **Delays:** Use `e_init fby e_next` only (`e_init` may be a constant or any expression on the same clock). **Do not** use `pre` or `->`.
  * **Clocks & branching:** Use `when` / `whenot` / `merge` or pseudo-imperative `if ... then ... else ... end` / `switch ... end`. **Do not** use `present` or `reset/every`.
  * **Automata:** Use memoryless `until ... then S` (post-step) and `unless ... then S` (pre-step) transitions only (**no** `continue` and **no** `last`). In every state, write `until` clauses **before** `unless` clauses.
  * **Floats & math:** Operators carry a trailing dot (`+.`, `-.`, `*.`, `/.`, `<.`, `<=.`, `>.`, `>=.`); write negation as `0.0 -. x`; never write float literals whose significant digits fall below `0.000001`; casts and math helpers use `float_of_int_ext(n)`, `lrint_f(x)`, `abs_int(n)`, `fabs_f(x)`, and `sqrt_f(x)` from `Gyro_ext`.

---

## 6. Performance Metrics Deliverable
Run `make metrics` once all 3 scenarios pass and include a short analysis in your report comparing your generated Heptagon C against `ref_gyro.c` across:
1. **Non-comment C LOC** (`ref_gyro.c` vs. `build/gyro_c/gyro.c`)
2. **Compiled `.text` Object Size** (`ref_gyro.o` vs. `gyro.o` at `-O2`)
3. **Persistent State Size** (`sizeof(ref_gyro_state_t)` vs. `sizeof(Gyro__task_gyro_sample_mem)`) and generated local struct temporaries
4. **Execution Throughput** (ns / tick averaged over 1,000,000 ticks at `-O2`)
