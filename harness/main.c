/*
 * Test & Benchmark Harness for Student Project 02: Betaflight Battery Suite
 * (`TASK_BATTERY_VOLTAGE` + `TASK_BATTERY_CURRENT` + `TASK_BATTERY_ALERTS`)
 *
 * Modes:
 *   ./battery_sil          -> Runs 3 flight scenarios + tick-by-tick C reference diff
 *   ./battery_sil --bench  -> Runs 1,000,000-tick throughput & memory footprint benchmark
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <time.h>

#include "../ref/ref_battery.h"
#include "battery_ext.h"
#include "battery.h"

#define FLOAT_TOL 1e-4f
#define INT_TOL   0

/* Convert harness structs from C reference format to Heptagon generated types */
static Battery_types__battery_config to_hept_cfg(const ref_battery_config_t *c) {
    Battery_types__battery_config h;
    h.voltage_meter_source     = c->voltage_meter_source;
    h.current_meter_source     = c->current_meter_source;
    h.vref_mv                  = c->vref_mv;
    h.vbat_scale               = c->vbat_scale;
    h.vbat_res_div_val         = c->vbat_res_div_val;
    h.vbat_res_div_mult        = c->vbat_res_div_mult;
    h.vbat_display_lpf_k       = c->vbat_display_lpf_k;
    h.vbat_sag_lpf_k           = c->vbat_sag_lpf_k;
    h.vbat_stable_max_delta_cv = c->vbat_stable_max_delta_cv;
    h.vbat_max_cell_cv         = c->vbat_max_cell_cv;
    h.vbat_min_cell_cv         = c->vbat_min_cell_cv;
    h.vbat_warning_cell_cv     = c->vbat_warning_cell_cv;
    h.vbat_not_present_cv      = c->vbat_not_present_cv;
    h.vbat_hysteresis_cv       = c->vbat_hysteresis_cv;
    h.force_cell_count         = c->force_cell_count;
    h.duration_for_warning_ms  = c->duration_for_warning_ms;
    h.duration_for_critical_ms = c->duration_for_critical_ms;
    h.lvc_target_pct           = c->lvc_target_pct;
    h.ibat_scale               = c->ibat_scale;
    h.ibat_offset              = c->ibat_offset;
    h.ibat_lpf_k               = c->ibat_lpf_k;
    h.virt_scale               = c->virt_scale;
    h.virt_offset              = c->virt_offset;
    h.battery_capacity_mah     = c->battery_capacity_mah;
    h.use_consumption_alerts   = c->use_consumption_alerts;
    h.consumption_warning_pct  = c->consumption_warning_pct;
    return h;
}

static Battery_types__battery_inputs to_hept_inp(const ref_battery_inputs_t *in) {
    Battery_types__battery_inputs h;
    h.adc_vbat        = in->adc_vbat;
    h.adc_ibat        = in->adc_ibat;
    h.armed           = in->armed;
    h.throttle_offset = in->throttle_offset;
    h.motor_stop      = in->motor_stop;
    h.alerts_trig     = in->alerts_trig;
    return h;
}

typedef struct {
    int   ticks;
    int   diff_failures;
    int   max_vbat_err;
    int   max_ibat_err;
    int   max_mah_err;
    float max_wh_err;
} diff_stats_t;

static void check_tick_diff(
    const char *scen_name,
    int tick,
    int t_us,
    const ref_battery_outputs_t *r,
    const Battery_types__battery_outputs *h,
    diff_stats_t *st)
{
    st->ticks++;

    int v1 = abs(r->vbat_unfiltered_cv - h->vbat_unfiltered_cv);
    int v2 = abs(r->vbat_display_cv    - h->vbat_display_cv);
    int v3 = abs(r->vbat_sag_cv        - h->vbat_sag_cv);
    int v_err = max_i(v1, max_i(v2, v3));
    if (v_err > st->max_vbat_err) st->max_vbat_err = v_err;

    int i1 = abs(r->amperage_latest_ca   - h->amperage_latest_ca);
    int i2 = abs(r->amperage_filtered_ca - h->amperage_filtered_ca);
    int i_err = max_i(i1, i2);
    if (i_err > st->max_ibat_err) st->max_ibat_err = i_err;

    int m_err = abs(r->mah_drawn - h->mah_drawn);
    if (m_err > st->max_mah_err) st->max_mah_err = m_err;

    float wh_err = fabsf(r->watt_hours_drawn - h->watt_hours_drawn);
    if (wh_err > st->max_wh_err) st->max_wh_err = wh_err;

    bool state_mismatch =
        ((bool)r->voltage_stable != (bool)h->voltage_stable) ||
        (r->cell_count           != h->cell_count) ||
        (r->warning_voltage_cv   != h->warning_voltage_cv) ||
        (r->critical_voltage_cv  != h->critical_voltage_cv) ||
        (r->remaining_pct        != h->remaining_pct) ||
        (r->lvc_percentage       != h->lvc_percentage) ||
        (r->voltage_state        != h->voltage_state) ||
        (r->consumption_state    != h->consumption_state) ||
        (r->battery_state        != h->battery_state);

    if (v_err > INT_TOL || i_err > INT_TOL || m_err > INT_TOL || wh_err > FLOAT_TOL || state_mismatch) {
        if (st->diff_failures < 5) {
            printf("  [DIFF FAIL] %s @ tick %d (t=%d us):\n", scen_name, tick, t_us);
            printf("    Ref : v=(%d,%d,%d st=%d) i=(%d,%d) mAh=%d Wh=%.5f cells=%d thr=(%d,%d) rem=%d%% lvc=%d%% st=(%d,%d,%d)\n",
                   r->vbat_unfiltered_cv, r->vbat_display_cv, r->vbat_sag_cv, r->voltage_stable,
                   r->amperage_latest_ca, r->amperage_filtered_ca,
                   r->mah_drawn, r->watt_hours_drawn, r->cell_count,
                   r->warning_voltage_cv, r->critical_voltage_cv,
                   r->remaining_pct, r->lvc_percentage,
                   r->voltage_state, r->consumption_state, r->battery_state);
            printf("    Hept: v=(%d,%d,%d st=%d) i=(%d,%d) mAh=%d Wh=%.5f cells=%d thr=(%d,%d) rem=%d%% lvc=%d%% st=(%d,%d,%d)\n",
                   h->vbat_unfiltered_cv, h->vbat_display_cv, h->vbat_sag_cv, (int)h->voltage_stable,
                   h->amperage_latest_ca, h->amperage_filtered_ca,
                   h->mah_drawn, h->watt_hours_drawn, h->cell_count,
                   h->warning_voltage_cv, h->critical_voltage_cv,
                   h->remaining_pct, h->lvc_percentage,
                   h->voltage_state, h->consumption_state, h->battery_state);
        }
        st->diff_failures++;
    }
}

/* Inverse sensor helpers for synthesizing clean 12-bit ADC stimuli */
static int vbat_adc_from_cv(int target_cv) {
    if (target_cv <= 0) return 0;
    /* Inverse of ((adc * 110 * 330) + 20475) / 40950 */
    int adc = (target_cv * 40950 + 18150) / 36300;
    return clamp_i(adc, 0, 4095);
}

static int ibat_adc_from_ca(int target_ca) {
    if (target_ca <= 0) return 0;
    /* For vref=3300mV, scale=400 (40mV/A), offset=0: mv = ca * 4 / 10 */
    int mv  = (target_ca * 4) / 10;
    int adc = (mv * 4096 + 1650) / 3300;
    return clamp_i(adc, 0, 4095);
}

static ref_battery_config_t default_config(void) {
    const float dt_50hz = 0.02f;
    return (ref_battery_config_t){
        .voltage_meter_source     = REF_VOLTAGE_SOURCE_ADC,
        .current_meter_source     = REF_CURRENT_SOURCE_ADC,
        .vref_mv                  = 3300,
        .vbat_scale               = 110,
        .vbat_res_div_val         = 10,
        .vbat_res_div_mult        = 1,
        .vbat_display_lpf_k       = pt1_gain_f(2.0f, dt_50hz),
        .vbat_sag_lpf_k           = pt1_gain_f(6.0f, dt_50hz),
        .vbat_stable_max_delta_cv = 10,   /* 0.10 V stability band */
        .vbat_max_cell_cv         = 430,  /* 4.30 V/cell auto-detect cap */
        .vbat_min_cell_cv         = 330,  /* 3.30 V/cell critical (13.20 V on 4S) */
        .vbat_warning_cell_cv     = 350,  /* 3.50 V/cell warning  (14.00 V on 4S) */
        .vbat_not_present_cv      = 300,  /* 3.00 V/cell; 4.31..6.00 V = USB ignore */
        .vbat_hysteresis_cv       = 10,   /* 0.10 V hysteresis margin */
        .force_cell_count         = 0,    /* Auto-detect 1S..6S */
        .duration_for_warning_ms  = 800,  /* 0.8 s sustain before StWarning */
        .duration_for_critical_ms = 600,  /* 0.6 s sustain before StCritical */
        .lvc_target_pct           = 75,   /* Ramp LVC down to 75% over 10 s */
        .ibat_scale               = 400,  /* 40 mV/A */
        .ibat_offset              = 0,
        .ibat_lpf_k               = pt1_gain_f(2.5f, dt_50hz),
        .virt_scale               = 300,
        .virt_offset              = 100,
        .battery_capacity_mah     = 1300,
        .use_consumption_alerts   = true,
        .consumption_warning_pct  = 15
    };
}

/* ========================================================================== */
/* Scenario 1: 4S Battery Plug-In, Auto Cell Detection & Idle Stability       */
/* ========================================================================== */
static bool run_scenario_1(void) {
    printf("Scenario 1: 4S Battery Plug-In Ramp (0V -> 16.6V), Auto Cell Detection & Idle Stability...\n");
    ref_battery_config_t cfg = default_config();
    ref_battery_state_t ref_st;
    Battery__battery_system_step_mem hept_mem;

    ref_battery_reset(&ref_st);
    Battery__battery_system_step_reset(&hept_mem);

    diff_stats_t stats = {0};
    bool prop_ok = true;
    bool saw_unplugged_boot = false;
    bool misdetected_partial_ramp = false;
    Battery_types__battery_outputs last_out = {0};

    for (int tick = 0; tick < 100; tick++) {
        int t_us = (tick + 1) * 20000; /* 50 Hz base rate */
        int v_cv = 0;
        if (tick >= 10 && tick < 20) {
            /* XT60 plug-in ramp 0V -> 16.60V sweeping across USB (~5V) and 2S/3S bands */
            v_cv = ((tick - 9) * 1660) / 10;
        } else if (tick >= 20) {
            v_cv = 1660;
        }

        ref_battery_inputs_t inp = {
            .adc_vbat        = vbat_adc_from_cv(v_cv),
            .adc_ibat        = 0,
            .armed           = false,
            .throttle_offset = 0,
            .motor_stop      = true,
            .alerts_trig     = (tick % 10 == 0) /* 5 Hz alerts sub-clock */
        };

        ref_battery_outputs_t ref_out;
        Battery__battery_system_step_out hept_res;

        ref_battery_system_step(t_us, &cfg, &inp, &ref_out, &ref_st);
        Battery__battery_system_step_step(t_us, to_hept_cfg(&cfg), to_hept_inp(&inp), &hept_res, &hept_mem);

        check_tick_diff("Scenario 1", tick, t_us, &ref_out, &hept_res.out, &stats);
        last_out = hept_res.out;

        if (tick == 5 && hept_res.out.voltage_state == REF_BAT_NOT_PRESENT && hept_res.out.cell_count == 0) {
            saw_unplugged_boot = true;
        }
        if (hept_res.out.cell_count > 0 && hept_res.out.cell_count != 4) {
            misdetected_partial_ramp = true;
        }
    }

    if (!saw_unplugged_boot || misdetected_partial_ramp) {
        printf("  [PROP FAIL] Boot/ramp detection error (boot_ok=%d, partial_misdetect=%d)\n",
               saw_unplugged_boot, misdetected_partial_ramp);
        prop_ok = false;
    }
    if (last_out.cell_count != 4 ||
        last_out.voltage_state != REF_BAT_OK ||
        last_out.battery_state != REF_BAT_OK ||
        last_out.warning_voltage_cv != 1400 ||
        last_out.critical_voltage_cv != 1320 ||
        last_out.lvc_percentage != 100 ||
        !last_out.voltage_stable) {
        printf("  [PROP FAIL] End of Scenario 1: cells=%d v_st=%d b_st=%d warn=%d crit=%d lvc=%d%% stable=%d\n",
               last_out.cell_count, last_out.voltage_state, last_out.battery_state,
               last_out.warning_voltage_cv, last_out.critical_voltage_cv,
               last_out.lvc_percentage, (int)last_out.voltage_stable);
        prop_ok = false;
    }

    bool ok = prop_ok && (stats.diff_failures == 0);
    printf("  -> %s (ticks=%d, diff_fails=%d, cells=%dS, v_disp=%d cV, lvc=%d%%)\n\n",
           ok ? "PASS" : "FAIL", stats.ticks, stats.diff_failures,
           last_out.cell_count, last_out.vbat_display_cv, last_out.lvc_percentage);
    return ok;
}

/* ========================================================================== */
/* Scenario 2: Full-Throttle Punch-Out Sag Transient vs. Hysteresis Timer     */
/* ========================================================================== */
static bool run_scenario_2(void) {
    printf("Scenario 2: Full-Throttle Punch-Out Sag (0.4s @ 13.6V, 60A) vs. Warning Timer...\n");
    ref_battery_config_t cfg = default_config(); /* duration_for_warning_ms = 800 ms */
    ref_battery_state_t ref_st;
    Battery__battery_system_step_mem hept_mem;

    ref_battery_reset(&ref_st);
    Battery__battery_system_step_reset(&hept_mem);

    diff_stats_t stats = {0};
    bool prop_ok = true;
    int  min_disp_during_flight = 9999;
    int  peak_filt_ca = 0;
    bool false_warning_triggered = false;
    Battery_types__battery_outputs last_out = {0};

    for (int tick = 0; tick < 150; tick++) {
        int t_us = (tick + 1) * 20000;
        bool is_armed  = (tick >= 50);
        bool punch_out = (tick >= 70 && tick < 90); /* 20 ticks = 0.40 s < 0.80 s timer */

        int target_cv = !is_armed ? 1640 : (punch_out ? 1360 : 1580);
        int target_ca = !is_armed ? 0    : (punch_out ? 6000 : 1200);

        ref_battery_inputs_t inp = {
            .adc_vbat        = vbat_adc_from_cv(target_cv),
            .adc_ibat        = ibat_adc_from_ca(target_ca),
            .armed           = is_armed,
            .throttle_offset = punch_out ? 1000 : (is_armed ? 350 : 0),
            .motor_stop      = !is_armed,
            .alerts_trig     = (tick % 10 == 0)
        };

        ref_battery_outputs_t ref_out;
        Battery__battery_system_step_out hept_res;

        ref_battery_system_step(t_us, &cfg, &inp, &ref_out, &ref_st);
        Battery__battery_system_step_step(t_us, to_hept_cfg(&cfg), to_hept_inp(&inp), &hept_res, &hept_mem);

        check_tick_diff("Scenario 2", tick, t_us, &ref_out, &hept_res.out, &stats);
        last_out = hept_res.out;

        if (is_armed) {
            if (hept_res.out.vbat_display_cv < min_disp_during_flight) {
                min_disp_during_flight = hept_res.out.vbat_display_cv;
            }
            if (hept_res.out.amperage_filtered_ca > peak_filt_ca) {
                peak_filt_ca = hept_res.out.amperage_filtered_ca;
            }
            if (hept_res.out.voltage_state != REF_BAT_OK) {
                false_warning_triggered = true;
            }
        }
    }

    if (min_disp_during_flight > 1390 || false_warning_triggered) {
        printf("  [PROP FAIL] Sag transient handling: min_disp=%d cV (expected <=1390), false_warn=%d\n",
               min_disp_during_flight, false_warning_triggered);
        prop_ok = false;
    }
    if (peak_filt_ca < 4500 || last_out.mah_drawn < 10 || last_out.watt_hours_drawn < 0.14f) {
        printf("  [PROP FAIL] Current/energy integration: peak_i=%d cA, mAh=%d, Wh=%.4f\n",
               peak_filt_ca, last_out.mah_drawn, last_out.watt_hours_drawn);
        prop_ok = false;
    }

    bool ok = prop_ok && (stats.diff_failures == 0);
    printf("  -> %s (ticks=%d, diff_fails=%d, min_v=%d cV, peak_i=%d cA, mAh=%d, Wh=%.3f)\n\n",
           ok ? "PASS" : "FAIL", stats.ticks, stats.diff_failures,
           min_disp_during_flight, peak_filt_ca, last_out.mah_drawn, last_out.watt_hours_drawn);
    return ok;
}

/* ========================================================================== */
/* Scenario 3: Sustained Discharge, Hysteresis Band, Critical LVC & Unplug    */
/* ========================================================================== */
static bool run_scenario_3(void) {
    printf("Scenario 3: Sustained Discharge, Hysteresis Band, Critical 10s LVC Ramp & Unplug...\n");
    ref_battery_config_t cfg = default_config();
    cfg.current_meter_source    = REF_CURRENT_SOURCE_VIRTUAL;
    cfg.duration_for_warning_ms = 600;
    cfg.battery_capacity_mah    = 250; /* Small pack so consumption alert is also exercised */
    cfg.consumption_warning_pct = 20;

    ref_battery_state_t ref_st;
    Battery__battery_system_step_mem hept_mem;

    ref_battery_reset(&ref_st);
    Battery__battery_system_step_reset(&hept_mem);

    diff_stats_t stats = {0};
    bool prop_ok = true;

    bool saw_warning_entry     = false;
    bool held_hysteresis_band  = false;
    bool saw_critical_entry    = false;
    int  lvc_mid_ramp          = -1;
    int  lvc_end_ramp          = -1;
    Battery_types__battery_outputs last_out = {0};

    for (int tick = 0; tick < 900; tick++) {
        int t_us = (tick + 1) * 20000; /* 18.0 s total @ 50 Hz */

        int  target_cv = 1640;
        bool is_armed  = false;
        int  thr_off   = 0;

        if (tick < 50) {
            /* Phase A (0..1.0s): Disarmed plug-in & 4S latch at 16.40 V */
            target_cv = 1640;
            is_armed  = false;
        } else if (tick < 130) {
            /* Phase B (1.0..2.6s): Armed discharge at 13.70 V (<= warn_hyst 13.90 V) */
            target_cv = 1370;
            is_armed  = true;
            thr_off   = 650;
        } else if (tick < 180) {
            /* Phase C (2.6..3.6s): Rebound into hysteresis band 13.95 V (in (13.90, 14.00]) */
            target_cv = 1395;
            is_armed  = true;
            thr_off   = 300;
        } else if (tick < 780) {
            /* Phase D (3.6..15.6s): Critical sag at 12.80 V (<= crit_hyst 13.10 V) + 10s LVC ramp */
            target_cv = 1280;
            is_armed  = true;
            thr_off   = 750;
        } else {
            /* Phase E (15.6..18.0s): Land, disarm, and unplug XT60 (0 V) */
            target_cv = 0;
            is_armed  = false;
            thr_off   = 0;
        }

        ref_battery_inputs_t inp = {
            .adc_vbat        = vbat_adc_from_cv(target_cv),
            .adc_ibat        = 0,
            .armed           = is_armed,
            .throttle_offset = thr_off,
            .motor_stop      = !is_armed,
            .alerts_trig     = (tick % 10 == 0)
        };

        ref_battery_outputs_t ref_out;
        Battery__battery_system_step_out hept_res;

        ref_battery_system_step(t_us, &cfg, &inp, &ref_out, &ref_st);
        Battery__battery_system_step_step(t_us, to_hept_cfg(&cfg), to_hept_inp(&inp), &hept_res, &hept_mem);

        check_tick_diff("Scenario 3", tick, t_us, &ref_out, &hept_res.out, &stats);
        last_out = hept_res.out;

        if (tick == 125 && hept_res.out.voltage_state == REF_BAT_WARNING) {
            saw_warning_entry = true;
        }
        if (tick == 175 && hept_res.out.voltage_state == REF_BAT_WARNING) {
            held_hysteresis_band = true;
        }
        if (tick == 260 && hept_res.out.voltage_state == REF_BAT_CRITICAL) {
            saw_critical_entry = true;
        }
        if (tick == 480) {
            lvc_mid_ramp = hept_res.out.lvc_percentage;
        }
        if (tick == 775) {
            lvc_end_ramp = hept_res.out.lvc_percentage;
        }
    }

    if (!saw_warning_entry || !held_hysteresis_band || !saw_critical_entry) {
        printf("  [PROP FAIL] Hysteresis automaton states: warn=%d, hyst_hold=%d, crit=%d\n",
               saw_warning_entry, held_hysteresis_band, saw_critical_entry);
        prop_ok = false;
    }
    if (lvc_mid_ramp <= 75 || lvc_mid_ramp >= 100 || lvc_end_ramp != 75) {
        printf("  [PROP FAIL] LVC 10s ramp: mid=%d%% (expected 76..99%%), end=%d%% (expected 75%%)\n",
               lvc_mid_ramp, lvc_end_ramp);
        prop_ok = false;
    }
    if (last_out.voltage_state != REF_BAT_NOT_PRESENT ||
        last_out.battery_state != REF_BAT_NOT_PRESENT ||
        last_out.cell_count != 0 ||
        last_out.lvc_percentage != 100 ||
        last_out.mah_drawn != 0) {
        printf("  [PROP FAIL] Unplug reset failed: v_st=%d b_st=%d cells=%d lvc=%d%% mAh=%d\n",
               last_out.voltage_state, last_out.battery_state,
               last_out.cell_count, last_out.lvc_percentage, last_out.mah_drawn);
        prop_ok = false;
    }

    bool ok = prop_ok && (stats.diff_failures == 0);
    printf("  -> %s (ticks=%d, diff_fails=%d, lvc_mid=%d%%, lvc_end=%d%%, end_state=%d)\n\n",
           ok ? "PASS" : "FAIL", stats.ticks, stats.diff_failures,
           lvc_mid_ramp, lvc_end_ramp, last_out.battery_state);
    return ok;
}

/* ========================================================================== */
/* 1,000,000-Tick Throughput & State-Footprint Benchmark (--bench)            */
/* ========================================================================== */
static double now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e9 + (double)ts.tv_nsec;
}

static int run_benchmark(void) {
    const int N = 1000000;
    ref_battery_config_t cfg = default_config();
    ref_battery_inputs_t inp = {
        .adc_vbat        = vbat_adc_from_cv(1520),
        .adc_ibat        = ibat_adc_from_ca(1800),
        .armed           = true,
        .throttle_offset = 450,
        .motor_stop      = false,
        .alerts_trig     = false
    };
    Battery_types__battery_config h_cfg = to_hept_cfg(&cfg);
    Battery_types__battery_inputs h_inp = to_hept_inp(&inp);

    ref_battery_state_t ref_st;
    ref_battery_outputs_t ref_out;
    ref_battery_reset(&ref_st);

    Battery__battery_system_step_mem hept_mem;
    Battery__battery_system_step_out hept_out;
    Battery__battery_system_step_reset(&hept_mem);

    volatile float sink = 0.0f;

    double t0 = now_ns();
    for (int i = 1; i <= N; i++) {
        inp.armed       = (i > 60);
        inp.adc_vbat    = 1700 + (i & 31);
        inp.alerts_trig = ((i % 10) == 0);
        ref_battery_system_step(i * 20000, &cfg, &inp, &ref_out, &ref_st);
        sink += ref_out.watt_hours_drawn + (float)ref_out.vbat_display_cv;
    }
    double ref_ns_per_tick = (now_ns() - t0) / (double)N;

    double t1 = now_ns();
    for (int i = 1; i <= N; i++) {
        h_inp.armed       = (i > 60);
        h_inp.adc_vbat    = 1700 + (i & 31);
        h_inp.alerts_trig = ((i % 10) == 0);
        Battery__battery_system_step_step(i * 20000, h_cfg, h_inp, &hept_out, &hept_mem);
        sink += hept_out.out.watt_hours_drawn + (float)hept_out.out.vbat_display_cv;
    }
    double hept_ns_per_tick = (now_ns() - t1) / (double)N;

    if (sink == 123456789.0f) printf("%f\n", sink);

    printf("  Persistent State Size (bytes):\n");
    printf("    C Reference (`sizeof(ref_battery_state_t)`)             : %zu B\n", sizeof(ref_battery_state_t));
    printf("    Heptagon    (`sizeof(Battery__battery_system_step_mem)`): %zu B\n", sizeof(Battery__battery_system_step_mem));
    printf("\n  Host Execution Throughput (%d ticks @ -O2):\n", N);
    printf("    C Reference : %6.2f ns / tick\n", ref_ns_per_tick);
    printf("    Heptagon C  : %6.2f ns / tick  (%+.1f%% vs C ref)\n",
           hept_ns_per_tick,
           100.0 * (hept_ns_per_tick - ref_ns_per_tick) / ref_ns_per_tick);
    return 0;
}

int main(int argc, char **argv) {
    if (argc > 1 && strcmp(argv[1], "--bench") == 0) {
        return run_benchmark();
    }

    printf("======================================================================\n");
    printf("  Betaflight TASK_BATTERY — Classical Heptagon SIL Verification\n");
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
