/*
 * Cleaned-up Betaflight Battery Monitoring Suite C Reference
 * Extracted from:
 *   - src/main/sensors/voltage.c  (TASK_BATTERY_VOLTAGE @ 50 Hz)
 *   - src/main/sensors/current.c  (TASK_BATTERY_CURRENT @ 50 Hz)
 *   - src/main/sensors/battery.c  (TASK_BATTERY_ALERTS  @  5 Hz)
 */

#include "ref_battery.h"
#include "../harness/battery_ext.h"

static float ref_pt1_apply(float *state, float x, float k)
{
    *state = *state + k * (x - *state);
    return *state;
}

static int ref_voltage_adc_to_cv(int adc_sample, int vbat_scale, int res_div_val, int res_div_mult, int vref_mv)
{
    if (res_div_val <= 0 || res_div_mult <= 0) return 0;
    int src_clamped = clamp_i(adc_sample, 0, REF_ADC_MAX_RAW);
    int denom = REF_ADC_MAX_RAW * res_div_val;
    int numer = (src_clamped * vbat_scale * (vref_mv / 10)) + (REF_ADC_MAX_RAW * 5);
    return (numer / denom) / res_div_mult;
}

static void ref_update_battery_voltage(const ref_battery_config_t *cfg, int adc_vbat, ref_battery_state_t *st)
{
    float raw_f      = float_of_int_ext(adc_vbat);
    float disp_adc_f = ref_pt1_apply(&st->vbat_display_filter, raw_f, cfg->vbat_display_lpf_k);
    float sag_adc_f  = ref_pt1_apply(&st->vbat_sag_filter, raw_f, cfg->vbat_sag_lpf_k);

    int unfilt_cv = ref_voltage_adc_to_cv(adc_vbat, cfg->vbat_scale, cfg->vbat_res_div_val, cfg->vbat_res_div_mult, cfg->vref_mv);
    int disp_cv   = ref_voltage_adc_to_cv(int_of_float_ext(disp_adc_f), cfg->vbat_scale, cfg->vbat_res_div_val, cfg->vbat_res_div_mult, cfg->vref_mv);
    int sag_cv    = ref_voltage_adc_to_cv(int_of_float_ext(sag_adc_f), cfg->vbat_scale, cfg->vbat_res_div_val, cfg->vbat_res_div_mult, cfg->vref_mv);

    bool use_adc           = (cfg->voltage_meter_source == REF_VOLTAGE_SOURCE_ADC);
    st->vbat_unfiltered_cv = use_adc ? unfilt_cv : 0;
    st->vbat_display_cv    = use_adc ? disp_cv   : 0;
    st->vbat_sag_cv        = use_adc ? sag_cv    : 0;
    st->voltage_stable     = abs_i(st->vbat_unfiltered_cv - st->vbat_display_cv) <= cfg->vbat_stable_max_delta_cv;
}

static int ref_current_adc_to_centiamps(int adc_sample, int ibat_scale, int ibat_offset, int vref_mv)
{
    if (ibat_scale == 0) return 0;
    int src_clamped = clamp_i(adc_sample, 0, REF_ADC_MAX_RAW);
    int millivolts  = (src_clamped * vref_mv) / 4096;
    return (((millivolts * 10000) / ibat_scale) + ibat_offset) / 10;
}

static int ref_virtual_current_centiamps(bool armed, bool motor_stop, int throttle_offset, int virt_scale, int virt_offset)
{
    if (!armed) return virt_offset;
    int thr = motor_stop ? 0 : clamp_i(throttle_offset, 0, 1000);
    int throttle_factor = thr + ((thr * thr) / 50);
    return virt_offset + ((throttle_factor * virt_scale) / 1000);
}

static void ref_update_battery_current(int dt_us, const ref_battery_config_t *cfg, const ref_battery_inputs_t *inp, ref_battery_state_t *st)
{
    float ibat_filt_f = ref_pt1_apply(&st->ibat_filter, float_of_int_ext(inp->adc_ibat), cfg->ibat_lpf_k);
    int adc_raw_ca    = ref_current_adc_to_centiamps(inp->adc_ibat, cfg->ibat_scale, cfg->ibat_offset, cfg->vref_mv);
    int adc_filt_ca   = ref_current_adc_to_centiamps(int_of_float_ext(ibat_filt_f), cfg->ibat_scale, cfg->ibat_offset, cfg->vref_mv);
    int virt_ca       = ref_virtual_current_centiamps(inp->armed, inp->motor_stop, inp->throttle_offset, cfg->virt_scale, cfg->virt_offset);

    int raw_ca  = (cfg->current_meter_source == REF_CURRENT_SOURCE_ADC)     ? adc_raw_ca
                : (cfg->current_meter_source == REF_CURRENT_SOURCE_VIRTUAL) ? virt_ca : 0;
    int filt_ca = (cfg->current_meter_source == REF_CURRENT_SOURCE_ADC)     ? adc_filt_ca
                : (cfg->current_meter_source == REF_CURRENT_SOURCE_VIRTUAL) ? virt_ca : 0;

    float dt_s      = (dt_us > 0) ? (float_of_int_ext(dt_us) / 1000000.0f) : 0.0f;
    float delta_mah = (float_of_int_ext(raw_ca) * dt_s) / 360.0f;
    float delta_wh  = (float_of_int_ext(st->vbat_display_cv) * delta_mah) / 100000.0f;

    if (st->cell_count > 0) {
        st->amperage_latest_ca   = raw_ca;
        st->amperage_filtered_ca = filt_ca;
        st->mah_drawn_f         += delta_mah;
        st->watt_hours_drawn    += delta_wh;
        st->mah_drawn            = int_of_float_ext(st->mah_drawn_f);
    } else {
        st->amperage_latest_ca   = 0;
        st->amperage_filtered_ca = 0;
        st->mah_drawn_f          = 0.0f;
        st->watt_hours_drawn     = 0.0f;
        st->mah_drawn            = 0;
    }
}

static bool ref_is_voltage_from_battery(int v_display_cv, int not_present_cv, int max_cell_cv)
{
    return ((v_display_cv >= not_present_cv) && (v_display_cv <= max_cell_cv)) ||
           (v_display_cv > (2 * not_present_cv));
}

static int ref_auto_detect_cells(int v_display_cv, int max_cell_cv, int force_cells)
{
    int safe_max = (max_cell_cv <= 0) ? 430 : max_cell_cv;
    int detected = clamp_i((v_display_cv / safe_max) + 1, 1, REF_MAX_AUTO_DETECT_CELLS);
    return (force_cells > 0) ? force_cells : detected;
}

static void ref_update_lvc(int current_time_us, int lvc_target_pct, int voltage_state, ref_battery_state_t *st)
{
    bool prev_en   = st->lvc_enabled;
    int prev_start = st->lvc_start_us;

    if (voltage_state == REF_BAT_NOT_PRESENT || lvc_target_pct >= 100) {
        st->lvc_enabled = false;
    } else {
        st->lvc_enabled = prev_en || (voltage_state == REF_BAT_CRITICAL);
    }

    if (!st->lvc_enabled) {
        st->lvc_start_us   = 0;
        st->lvc_percentage = 100;
        return;
    }

    st->lvc_start_us = (!prev_en) ? current_time_us : prev_start;
    int elapsed_us   = cmp_time_us(current_time_us, st->lvc_start_us);
    if (elapsed_us <= 0) {
        st->lvc_percentage = 100;
    } else if (elapsed_us < REF_LVC_AFFECT_TIME_US) {
        st->lvc_percentage = 100 - ((elapsed_us * (100 - lvc_target_pct)) / REF_LVC_AFFECT_TIME_US);
    } else {
        st->lvc_percentage = lvc_target_pct;
    }
}

static void ref_battery_alerts_step(int current_time_us, const ref_battery_config_t *cfg, bool armed, ref_battery_state_t *st)
{
    int now_ms           = current_time_us / 1000;
    bool from_bat        = ref_is_voltage_from_battery(st->vbat_display_cv, cfg->vbat_not_present_cv, cfg->vbat_max_cell_cv);
    bool connect_cond    = (!armed) && st->voltage_stable && from_bat;
    bool disconnect_cond = (!armed) && st->voltage_stable && (!from_bat);

    if (st->was_not_present) {
        st->cell_count = connect_cond ? ref_auto_detect_cells(st->vbat_display_cv, cfg->vbat_max_cell_cv, cfg->force_cell_count) : 0;
    } else if (disconnect_cond) {
        st->cell_count = 0;
    }

    st->warning_voltage_cv  = st->cell_count * cfg->vbat_warning_cell_cv;
    st->critical_voltage_cv = st->cell_count * cfg->vbat_min_cell_cv;
    int warn_hyst_cv = (st->warning_voltage_cv > cfg->vbat_hysteresis_cv) ? (st->warning_voltage_cv - cfg->vbat_hysteresis_cv) : 0;
    int crit_hyst_cv = (st->critical_voltage_cv > cfg->vbat_hysteresis_cv) ? (st->critical_voltage_cv - cfg->vbat_hysteresis_cv) : 0;

    if (st->automaton_state == REF_BAT_NOT_PRESENT && connect_cond) {
        st->automaton_state    = REF_BAT_OK;
        st->state_just_entered = true;
    } else if (st->automaton_state != REF_BAT_NOT_PRESENT && disconnect_cond) {
        st->automaton_state    = REF_BAT_NOT_PRESENT;
        st->state_just_entered = true;
    } else if (st->automaton_state == REF_BAT_WARNING && st->vbat_display_cv > st->warning_voltage_cv) {
        st->automaton_state    = REF_BAT_OK;
        st->state_just_entered = true;
    } else if (st->automaton_state == REF_BAT_CRITICAL && st->vbat_display_cv > st->critical_voltage_cv) {
        st->automaton_state    = REF_BAT_WARNING;
        st->state_just_entered = true;
    }

    switch (st->automaton_state) {
    default:
    case REF_BAT_NOT_PRESENT:
        st->state_just_entered = false;
        st->voltage_state      = REF_BAT_NOT_PRESENT;
        break;
    case REF_BAT_OK:
        if (st->state_just_entered || (st->vbat_display_cv > warn_hyst_cv)) st->state_anchor_ms = now_ms;
        st->state_just_entered = false;
        st->voltage_state      = REF_BAT_OK;
        if ((st->vbat_display_cv <= warn_hyst_cv) && (cmp_time_us(now_ms, st->state_anchor_ms) >= cfg->duration_for_warning_ms)) {
            st->automaton_state    = REF_BAT_WARNING;
            st->state_just_entered = true;
        }
        break;
    case REF_BAT_WARNING:
        if (st->state_just_entered || (st->vbat_display_cv > crit_hyst_cv)) st->state_anchor_ms = now_ms;
        st->state_just_entered = false;
        st->voltage_state      = REF_BAT_WARNING;
        if ((st->vbat_display_cv <= crit_hyst_cv) && (cmp_time_us(now_ms, st->state_anchor_ms) >= cfg->duration_for_critical_ms)) {
            st->automaton_state    = REF_BAT_CRITICAL;
            st->state_just_entered = true;
        }
        break;
    case REF_BAT_CRITICAL:
        st->state_just_entered = false;
        st->voltage_state      = REF_BAT_CRITICAL;
        break;
    }

    st->was_not_present = (st->voltage_state == REF_BAT_NOT_PRESENT);
    ref_update_lvc(current_time_us, cfg->lvc_target_pct, st->voltage_state, st);
}

static int ref_calc_remaining_percentage(int cell_count, int capacity_mah, int mah_drawn, int v_display_cv, int min_cell_cv, int max_cell_cv)
{
    if (cell_count <= 0) return 0;
    if (capacity_mah > 0) return clamp_i(((capacity_mah - mah_drawn) * 100) / capacity_mah, 0, 100);
    int v_min = cell_count * min_cell_cv;
    int v_max = cell_count * max_cell_cv;
    if (v_display_cv <= v_min) return 0;
    if (v_display_cv >= v_max) return 100;
    return (v_max > v_min) ? (((v_display_cv - v_min) * 100) / (v_max - v_min)) : 0;
}

void ref_battery_reset(ref_battery_state_t *st)
{
    *st = (ref_battery_state_t){0};
    st->voltage_stable     = true;
    st->automaton_state    = REF_BAT_NOT_PRESENT;
    st->state_just_entered = true;
    st->was_not_present    = true;
    st->voltage_state      = REF_BAT_NOT_PRESENT;
    st->lvc_percentage     = 100;
}

void ref_battery_system_step(
    int current_time_us,
    const ref_battery_config_t *cfg,
    const ref_battery_inputs_t *inp,
    ref_battery_outputs_t *out,
    ref_battery_state_t *st)
{
    int dt_us = cmp_time_us(current_time_us, st->previous_update_us);
    st->previous_update_us = current_time_us;

    ref_update_battery_voltage(cfg, inp->adc_vbat, st);
    if (inp->alerts_trig) {
        ref_battery_alerts_step(current_time_us, cfg, inp->armed, st);
    }
    ref_update_battery_current(dt_us, cfg, inp, st);

    int rem_pct = ref_calc_remaining_percentage(
        st->cell_count, cfg->battery_capacity_mah, st->mah_drawn,
        st->vbat_display_cv, cfg->vbat_min_cell_cv, cfg->vbat_max_cell_cv);

    int c_state = REF_BAT_OK;
    if (st->cell_count <= 0) {
        c_state = REF_BAT_NOT_PRESENT;
    } else if (cfg->use_consumption_alerts && cfg->battery_capacity_mah > 0) {
        c_state = (rem_pct <= 0) ? REF_BAT_CRITICAL
                : ((rem_pct <= cfg->consumption_warning_pct) ? REF_BAT_WARNING : REF_BAT_OK);
    }

    *out = (ref_battery_outputs_t){
        .vbat_unfiltered_cv   = st->vbat_unfiltered_cv,
        .vbat_display_cv      = st->vbat_display_cv,
        .vbat_sag_cv          = st->vbat_sag_cv,
        .voltage_stable       = st->voltage_stable,
        .amperage_latest_ca   = st->amperage_latest_ca,
        .amperage_filtered_ca = st->amperage_filtered_ca,
        .mah_drawn            = st->mah_drawn,
        .watt_hours_drawn     = st->watt_hours_drawn,
        .cell_count           = st->cell_count,
        .warning_voltage_cv   = st->warning_voltage_cv,
        .critical_voltage_cv  = st->critical_voltage_cv,
        .remaining_pct        = rem_pct,
        .lvc_percentage       = st->lvc_percentage,
        .voltage_state        = st->voltage_state,
        .consumption_state    = c_state,
        .battery_state        = max_i(st->voltage_state, c_state)
    };
}
