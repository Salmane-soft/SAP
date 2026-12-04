# Student Project 02: Refactoring `TASK_BATTERY` Suite to Synchronous Heptagon

## 1. Role of the Battery Monitoring Suite in Betaflight
In Betaflight's cooperative scheduler (`src/main/fc/tasks.c`), battery health and power telemetry are split across **three multi-rate background tasks** backed by `src/main/sensors/voltage.c`, `src/main/sensors/current.c`, and `src/main/sensors/battery.c`:

1. **`TASK_BATTERY_VOLTAGE` (50 Hz, $\Delta t = 20\,\text{ms}$):** Converts raw 12-bit resistor-divider ADC readings (`adc_vbat`) into centivolts ($0.01\,\text{V}$), runs **dual PT1 low-pass filters**—a slower filter (`vbat_display_cv`) for OSD/alerts and a faster filter (`vbat_sag_cv`) for real-time PID motor-output sag compensation—and evaluates voltage settling stability ($|V_{\text{unfilt}} - V_{\text{disp}}| \le \Delta V_{\text{stable}}$) so cell auto-detection never triggers mid-ramp during XT60 plug-in.
2. **`TASK_BATTERY_CURRENT` (50 Hz, $\Delta t = 20\,\text{ms}$):** Computes instantaneous and PT1-filtered current in centiamps ($0.01\,\text{A}$) from either a hardware shunt/Hall ADC sensor (`CURRENT_SOURCE_ADC`) or Betaflight's quadratic virtual throttle-curve estimator (`CURRENT_SOURCE_VIRTUAL`), and integrates cumulative capacity (`mah_drawn`) and energy (`watt_hours_drawn`) across $\Delta t$ whenever a battery is present.
3. **`TASK_BATTERY_ALERTS` (5 Hz sub-clock, $\Delta t = 200\,\text{ms}$ = every 10th tick):** Rejects ~5 V USB bench power (`4.31 V .. 6.00 V`), latches `1S..6S` cell count on disarmed stable connection, runs a **4-state timed hysteresis automaton** (`StNotPresent`, `StOk`, `StWarning`, `StCritical`) that rejects brief full-throttle voltage sag transients shorter than `duration_for_warning_ms` / `duration_for_critical_ms`, ramps the **10-second Low-Voltage Cutoff (`LVC`)** throttle limit upon entering `StCritical`, and merges voltage alerts with capacity consumption alerts (`battery_state = max(voltage_state, consumption_state)`).

The cleaned-up C reference implementation is provided in [`ref/ref_battery.h`](ref/ref_battery.h) and [`ref/ref_battery.c`](ref/ref_battery.c).

---

## 2. Target Heptagon Signature & `t = 0` Initial State

### Top-Level Node Signature ([`heptagon/battery.ept`](heptagon/battery.ept))
```heptagon
node battery_system_step(
  current_time_us : int;
  cfg             : battery_config;
  inp             : battery_inputs
) returns (out : battery_outputs)
```
All flat depth-1 record types (`battery_config`, `battery_inputs`, `battery_outputs`) and constants are defined in [`heptagon/battery_types.ept`](heptagon/battery_types.ept), and external C math/timing helpers (`abs_i`, `max_i`, `clamp_i`, `fabs_f`, `int_of_float_ext`, `lrint_f`, `float_of_int_ext`, `cmp_time_us`, `pt1_gain`) are declared in [`heptagon/battery_ext.epi`](heptagon/battery_ext.epi).

### Persistent State Initialization Table (`t = 0` / Reset)
| State Variable | Type | Initial Value at Reset | Role |
| :--- | :--- | :--- | :--- |
| `prev_time_us` | `int` | `0` | Timestamp of last 50 Hz battery step ($\mu\text{s}$) |
| `vbat_display_filter` | `float` | `0.0` | PT1 filter state for display/alerts ADC sample |
| `vbat_sag_filter` | `float` | `0.0` | PT1 filter state for fast sag-compensation ADC sample |
| `ibat_filter` | `float` | `0.0` | PT1 filter state for ADC current sample |
| `mah_f`, `wh_drawn` | `float` | `0.0`, `0.0` | Cumulative capacity ($\text{mAh}$) & energy ($\text{Wh}$) integrators |
| `alerts_state` | automaton | `StNotPresent` | 4-state hysteresis automaton (`StNotPresent`, `StOk`, `StWarning`, `StCritical`) |
| `cell_count` | `int` | `0` | Latched pack cell count (`0` unplugged, `1..6` connected) |
| `lvc_en`, `lvc_pct` | `bool`, `int` | `false`, `100` | Low-Voltage Cutoff latch and throttle percentage (`100%` = full) |

> **Important Multi-Rate Sub-Clock Rule:** `update_battery_voltage` and `update_battery_current` execute every tick (50 Hz), whereas `battery_alerts_automaton` **must only step when `alerts_clk` (`inp.alerts_trig`) is `true`** (5 Hz = every 10th tick). Use Heptagon sub-clocking (`when alerts_clk` / `whenot alerts_clk` / `merge alerts_clk`) so the automaton's internal timers and state are frozen on non-alert ticks and its outputs (`voltage_state`, `cell_count`, `warning_voltage_cv`, `critical_voltage_cv`, `lvc_percentage`) hold their previous values.

---

## 3. Team Split (4 Participants, 2–3 Weeks)

[`heptagon/battery.ept`](heptagon/battery.ept) is pre-partitioned into **4 decoupled sub-nodes** so all team members can work in parallel from Day 1:

1. **Participant 1 — Voltage ADC Scaling, Dual PT1 Filters & Stability (`pt1_filter`, `voltage_adc_to_cv`, `update_battery_voltage`):**
   * Implement the reusable first-order `pt1_filter` node (`y = prev_y +. k *. (x -. prev_y)` initialized at `0.0`), 12-bit resistor-divider scaling to centivolts, dual display/sag filtering, and settling check `abs_i(v_unfiltered_cv - v_display_cv) <= cfg.vbat_stable_max_delta_cv`.
2. **Participant 2 — Current Sensing (ADC & Virtual) & Capacity/Energy Integration (`current_adc_to_centiamps`, `virtual_current_centiamps`, `update_battery_current`):**
   * Implement hardware ADC millivolt-to-centiamp conversion (with PT1 filtering) and Betaflight's quadratic virtual throttle-curve current model (`thr + thr^2 / 50`), plus Euler integration of `mah_drawn` ($\Delta\text{mAh} = I_{\text{cA}} \cdot \Delta t_{\text{s}} / 360.0$) and `watt_hours_drawn` ($\Delta\text{Wh} = V_{\text{cV}} \cdot \Delta\text{mAh} / 100000.0$) gated on `battery_present` (`cell_count > 0`).
3. **Participant 3 — Cell Auto-Detection, 4-State Timed Hysteresis Automaton & LVC Ramp (`is_voltage_from_battery`, `auto_detect_cells`, `update_lvc`, `battery_alerts_automaton`):**
   * Implement USB-voltage rejection (`3.00..4.30 V` or `> 6.00 V`), `1S..6S` cell latching on disarmed stable connect, hysteresis thresholds (`warn_hyst = warn_v - hyst`, `crit_hyst = crit_v - hyst`), the 4-state `automaton` (`StNotPresent`, `StOk`, `StWarning`, `StCritical` using `until` for timed sag persistence and `unless` for disconnect & hysteresis recovery `v > warn_v` / `v > crit_v`), and the 10-second linear LVC ramp (`10,000,000 us`).
4. **Participant 4 — Multi-Rate Sub-Clock Coordination, Consumption Alerts & Verification (`calc_remaining_percentage`, `calc_consumption_state`, `battery_system_step`):**
   * Wire Participants 1–3 inside `battery_system_step` using `when alerts_clk` / `whenot alerts_clk` / `merge alerts_clk`, compute remaining capacity percentage and `consumption_state`, form `battery_state = max_i(voltage_state, consumption_state)`, verify `0` differential errors against `ref_battery.c`, and analyze `make metrics`.

---

## 4. Building, Testing & Scenarios

### Commands
```bash
make          # Compile Heptagon (.epi/.ept) -> C -> ./build/battery_sil
make test     # Run all 3 flight scenarios + tick-by-tick C-reference oracle
make metrics  # Report LOC, .text bytes, _mem bytes, struct copies & ns/tick speed
make clean    # Clean build directory
```

### Built-In Verification Scenarios (`harness/main.c`)
Every tick in `main.c` runs `ref_battery_system_step` and your compiled `Battery__battery_system_step_step` in lockstep (`FLOAT_TOL = 1e-4`, `INT_TOL = 0`):
* **Scenario 1 (4S Battery Plug-In, Auto Cell Detection & Idle Stability):** Sweeps from `0 V` to `16.60 V` across the ~5 V USB and 2S/3S bands; verifies `voltage_stable` blocks premature cell latching during the ramp, then auto-detects `4S` (`warn = 14.00 V`, `crit = 13.20 V`), enters `StOk`, and holds `lvc_percentage = 100%`.
* **Scenario 2 (Full-Throttle Punch-Out Sag Transient vs. Hysteresis Timer):** Executes an armed `0.40 s` full-throttle punch-out (`13.60 V` @ `60 A`) shorter than `duration_for_warning_ms` (`0.80 s`); verifies `StOk` does **not** false-trigger `StWarning` despite `vbat_display_cv` dropping below `13.90 V`, and checks `mah_drawn` & `watt_hours_drawn` integration.
* **Scenario 3 (Sustained Discharge, Hysteresis Band, Critical 10s LVC Ramp & Unplug):** Sustains discharge into `StWarning`, rebounds slightly into the hysteresis band (`13.95 V` $\in (13.90, 14.00]\,\text{V}$) verifying no chatter back to `StOk`, drops into `StCritical` (`12.80 V`) verifying the 10-second linear LVC ramp down to `75%`, then lands, disarms, and unplugs (`0 V` $\to$ `StNotPresent`, resetting cells and integrators).

---

## 5. Rules & Classical Heptagon Subset

* **Allowed edits:** Modify only [`heptagon/battery.ept`](heptagon/battery.ept) (you may add helper `fun`/`node`s or private types if needed). **Do not** modify `battery_ext.epi`, `battery_types.ept`, `harness/*`, or `ref/*`.
* **Allowed language subset (see [`../syntax.txt`](../syntax.txt) for full guide & manual page references):**
  * **Delays:** Use `e_init fby e_next` only (`e_init` may be a constant or any expression on the same clock). **Do not** use `pre` or `->`.
  * **Clocks & branching:** Use `when` / `whenot` / `merge` or pseudo-imperative `if ... then ... else ... end` / `switch ... end`. **Do not** use `present` or `reset/every`.
  * **Automata:** Use memoryless `until ... then S` (post-step) and `unless ... then S` (pre-step) transitions only (**no** `continue` and **no** `last`). In every state, write `until` clauses **before** `unless` clauses.
  * **Floats & casts:** Operators carry a trailing dot (`+.`, `-.`, `*.`, `/.`, `<.`, `<=.`, `>.`, `>=.`); write negation as `0.0 -. x`; use explicit division (`/. 1000000.0`, `/. 3600000.0`) instead of float literals below `0.000001`; casts use `float_of_int_ext(n)`, `int_of_float_ext(x)`, and `lrint_f(x)` from `Battery_ext`.

---

## 6. Performance Metrics Deliverable
Run `make metrics` once all 3 scenarios pass and include a short analysis in your report comparing your generated Heptagon C against `ref_battery.c` across:
1. **Non-comment C LOC** (`ref_battery.c` vs. `build/battery_c/battery.c`)
2. **Compiled `.text` Object Size** (`ref_battery.o` vs. `battery.o` at `-O2`)
3. **Persistent State Size** (`sizeof(ref_battery_state_t)` vs. `sizeof(Battery__battery_system_step_mem)`) and generated local struct temporaries
4. **Execution Throughput** (ns / tick averaged over 1,000,000 ticks at `-O2`)
