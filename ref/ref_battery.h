#ifndef REF_BATTERY_H
#define REF_BATTERY_H

#include <stdbool.h>
#include <stdint.h>

enum {
    REF_VOLTAGE_SOURCE_NONE = 0,
    REF_VOLTAGE_SOURCE_ADC  = 1
};

enum {
    REF_CURRENT_SOURCE_NONE    = 0,
    REF_CURRENT_SOURCE_ADC     = 1,
    REF_CURRENT_SOURCE_VIRTUAL = 2
};

enum {
    REF_BAT_OK          = 0,
    REF_BAT_WARNING     = 1,
    REF_BAT_CRITICAL    = 2,
    REF_BAT_NOT_PRESENT = 3
};

#define REF_ADC_MAX_RAW           4095
#define REF_MAX_AUTO_DETECT_CELLS 6
#define REF_LVC_AFFECT_TIME_US    10000000

/* Static configuration parameters (from Betaflight batteryConfig / batteryProfile / sensorConfig) */
typedef struct {
    int   voltage_meter_source;
    int   current_meter_source;
    int   vref_mv;
    int   vbat_scale;
    int   vbat_res_div_val;
    int   vbat_res_div_mult;
    float vbat_display_lpf_k;
    float vbat_sag_lpf_k;
    int   vbat_stable_max_delta_cv;
    int   vbat_max_cell_cv;
    int   vbat_min_cell_cv;
    int   vbat_warning_cell_cv;
    int   vbat_not_present_cv;
    int   vbat_hysteresis_cv;
    int   force_cell_count;
    int   duration_for_warning_ms;
    int   duration_for_critical_ms;
    int   lvc_target_pct;
    int   ibat_scale;
    int   ibat_offset;
    float ibat_lpf_k;
    int   virt_scale;
    int   virt_offset;
    int   battery_capacity_mah;
    bool  use_consumption_alerts;
    int   consumption_warning_pct;
} ref_battery_config_t;

/* Per-tick inputs sampled from ADC, flight state, mixer, and scheduler */
typedef struct {
    int  adc_vbat;
    int  adc_ibat;
    bool armed;
    int  throttle_offset;
    bool motor_stop;
    bool alerts_trig;
} ref_battery_inputs_t;

/* Per-tick outputs published to OSD, PID sag compensator, beeper & telemetry */
typedef struct {
    int   vbat_unfiltered_cv;
    int   vbat_display_cv;
    int   vbat_sag_cv;
    bool  voltage_stable;
    int   amperage_latest_ca;
    int   amperage_filtered_ca;
    int   mah_drawn;
    float watt_hours_drawn;
    int   cell_count;
    int   warning_voltage_cv;
    int   critical_voltage_cv;
    int   remaining_pct;
    int   lvc_percentage;
    int   voltage_state;
    int   consumption_state;
    int   battery_state;
} ref_battery_outputs_t;

/* Explicit persistent state of the C reference (makes all hidden statics explicit) */
typedef struct {
    int   previous_update_us;
    float vbat_display_filter;
    float vbat_sag_filter;
    float ibat_filter;
    int   vbat_unfiltered_cv;
    int   vbat_display_cv;
    int   vbat_sag_cv;
    bool  voltage_stable;
    int   amperage_latest_ca;
    int   amperage_filtered_ca;
    float mah_drawn_f;
    int   mah_drawn;
    float watt_hours_drawn;
    int   automaton_state;
    bool  state_just_entered;
    int   state_anchor_ms;
    bool  was_not_present;
    int   voltage_state;
    int   cell_count;
    int   warning_voltage_cv;
    int   critical_voltage_cv;
    bool  lvc_enabled;
    int   lvc_start_us;
    int   lvc_percentage;
} ref_battery_state_t;

void ref_battery_reset(ref_battery_state_t *st);

void ref_battery_system_step(
    int current_time_us,
    const ref_battery_config_t *cfg,
    const ref_battery_inputs_t *inp,
    ref_battery_outputs_t *out,
    ref_battery_state_t *st);

#endif /* REF_BATTERY_H */
