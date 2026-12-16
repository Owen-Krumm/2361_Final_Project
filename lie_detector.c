#include "lie_detector.h"
#include <math.h>
#include <stddef.h>

// Per-question phasic anchors (file-local so SensorState layout stays clean)
static float s_gsr_q_sum = 0.0f;
static uint32_t s_gsr_q_count = 0;
static float s_gsr_q_anchor = 0.0f;

static float s_hr_q_sum = 0.0f;
static uint32_t s_hr_q_count = 0;
static float s_hr_q_anchor = 0.0f;

static float s_temp_q_sum = 0.0f;
static uint32_t s_temp_q_count = 0;
static float s_temp_q_anchor = 0.0f;

static bool s_q_anchors_locked = false;

static void init_sensor_folder(SensorState *state, float alpha, CheckMode mode, float min_spike_floor) {
    uint8_t i;

    for (i = 0; i < MA_WINDOW_SIZE; i++) {
        state->raw_buffer[i] = 0.0f;
    }

    state->buffer_index = 0;
    state->last_cleaned = 0.0f;
    state->filter_initialized = false;
    state->alpha = alpha;

    state->baseline_avg = 0.0f;
    state->baseline_min = 0.0f;
    state->baseline_max = 0.0f;
    state->max_expected_spike = min_spike_floor;
    state->min_spike_floor = min_spike_floor;
    state->baseline_sum = 0.0f;
    state->baseline_count = 0;

    state->question_extreme = 0.0f;
    state->check_mode = mode;
}

static void accumulate_baseline(SensorState *state, float cleaned_value) {
    if (state->baseline_count == 0) {
        state->baseline_min = cleaned_value;
        state->baseline_max = cleaned_value;
    } else {
        if (cleaned_value < state->baseline_min) {
            state->baseline_min = cleaned_value;
        }
        if (cleaned_value > state->baseline_max) {
            state->baseline_max = cleaned_value;
        }
    }

    state->baseline_sum += cleaned_value;
    state->baseline_count++;
}

static void lock_sensor_baseline(SensorState *state, float max_spike_ceiling, bool use_pct_scaling) {
    float range;
    float scaled_spike;

    if (state->baseline_count > 0) {
        state->baseline_avg = state->baseline_sum / (float)state->baseline_count;
    } else if (state->filter_initialized) {
        state->baseline_avg = state->last_cleaned;
        state->baseline_min = state->last_cleaned;
        state->baseline_max = state->last_cleaned;
    } else {
        state->baseline_avg = 0.0f;
        state->baseline_min = 0.0f;
        state->baseline_max = 0.0f;
    }

    if (use_pct_scaling) {
        // Percentage-based GSR scaling adapts cleanly to both low (20) and high (90) resting conductance
        scaled_spike = state->baseline_avg * GSR_SPIKE_PCT;
    } else {
        range = state->baseline_max - state->baseline_min;
        scaled_spike = range * SPIKE_RANGE_MULT;
    }

    if (scaled_spike < state->min_spike_floor) {
        state->max_expected_spike = state->min_spike_floor;
    } else if (scaled_spike > max_spike_ceiling) {
        state->max_expected_spike = max_spike_ceiling;
    } else {
        state->max_expected_spike = scaled_spike;
    }
}

static void nudge_baseline(SensorState *state) {
    float delta;

    if (!state->filter_initialized || state->baseline_count == 0) {
        return;
    }

    delta = BASELINE_DRIFT_ALPHA * (state->last_cleaned - state->baseline_avg);
    state->baseline_avg += delta;
    state->baseline_min += delta;
    state->baseline_max += delta;
}

// Rejects LUT endpoint extremes (999.99 / -999.99) if thermistor wire floats
static bool is_valid_temp(float t) {
    return (t > 0.0f && t < 60.0f);
}

// Scores GSR phasic rise above this question's starting anchor with a percentage-capped deadband
static float calculate_gsr_phasic_score(const SensorState *state, float q_start_anchor) {
    float upper_wiggle;
    float pct_cap;
    float deadband;
    float excess;
    float score;

    if (state == NULL || !state->filter_initialized || state->baseline_count == 0 || state->max_expected_spike <= 0.0f) {
        return 0.0f;
    }

    upper_wiggle = state->baseline_max - state->baseline_avg;
    if (upper_wiggle < 0.0f) {
        upper_wiggle = 0.0f;
    }

    pct_cap = state->baseline_avg * GSR_DEADBAND_PCT;
    if (pct_cap < 1.0f) {
        pct_cap = 1.0f;
    } else if (pct_cap > 4.0f) {
        pct_cap = 4.0f;
    }

    deadband = upper_wiggle * 0.4f;
    if (deadband > pct_cap) {
        deadband = pct_cap;
    }

    excess = state->question_extreme - (q_start_anchor + deadband);
    if (excess <= 0.0f) {
        return 0.0f;
    }

    score = (excess / state->max_expected_spike) * 100.0f;
    if (score > 100.0f) {
        score = 100.0f;
    }

    return score;
}

// Scores HR phasic rise above this question's starting anchor (avoids slow session-drift false alarms)
static float calculate_hr_phasic_score(const SensorState *state, float q_start_anchor) {
    float upper_wiggle;
    float deadband;
    float excess;
    float score;

    if (state == NULL || !state->filter_initialized || state->baseline_count == 0 || state->max_expected_spike <= 0.0f) {
        return 0.0f;
    }

    upper_wiggle = state->baseline_max - state->baseline_avg;
    if (upper_wiggle < 0.0f) {
        upper_wiggle = 0.0f;
    }

    deadband = upper_wiggle * 0.5f;
    if (deadband > 4.0f) {
        deadband = 4.0f;
    }

    excess = state->question_extreme - (q_start_anchor + deadband);
    if (excess <= 0.0f) {
        return 0.0f;
    }

    score = (excess / state->max_expected_spike) * 100.0f;
    if (score > 100.0f) {
        score = 100.0f;
    }

    return score;
}

// Scores temperature shift relative to this question's starting value
static float calculate_phasic_temp_score(const SensorState *state) {
    float upper_wiggle;
    float lower_wiggle;
    float normal_radius;
    float deadband;
    float excess;
    float score;

    if (state == NULL || !state->filter_initialized || state->baseline_count == 0 || state->max_expected_spike <= 0.0f) {
        return 0.0f;
    }

    upper_wiggle = state->baseline_max - state->baseline_avg;
    lower_wiggle = state->baseline_avg - state->baseline_min;
    normal_radius = (upper_wiggle > lower_wiggle) ? upper_wiggle : lower_wiggle;

    deadband = normal_radius * 0.5f;
    if (deadband < 0.12f) {
        deadband = 0.12f; // ignore single 0.10 C ADC quantization toggle
    }

    excess = state->question_extreme - deadband;
    if (excess <= 0.0f) {
        return 0.0f;
    }

    score = (excess / state->max_expected_spike) * 100.0f;
    if (score > 100.0f) {
        score = 100.0f;
    }

    return score;
}

// ===================== REUSABLE HELPER FUNCTIONS =====================

float clean_reading(float raw_value, SensorState *state) {
    uint8_t i;
    float sum = 0.0f;
    float ma_out;
    float cleaned;

    if (state == NULL) {
        return raw_value;
    }

    // Prevent cold-start ramp-up from 0 on sample 1 (or after per-question reset)
    if (!state->filter_initialized) {
        for (i = 0; i < MA_WINDOW_SIZE; i++) {
            state->raw_buffer[i] = raw_value;
        }
        state->buffer_index = 0;
        state->last_cleaned = raw_value;
        state->filter_initialized = true;
        return raw_value;
    }

    // Stage 1: moving average DSP filter
    state->raw_buffer[state->buffer_index] = raw_value;
    state->buffer_index++;
    if (state->buffer_index >= MA_WINDOW_SIZE) {
        state->buffer_index = 0;
    }

    for (i = 0; i < MA_WINDOW_SIZE; i++) {
        sum += state->raw_buffer[i];
    }
    ma_out = sum / (float)MA_WINDOW_SIZE;

    // Stage 2: low-pass exponential smoothing DSP filter
    cleaned = (state->alpha * ma_out) + ((1.0f - state->alpha) * state->last_cleaned);
    state->last_cleaned = cleaned;

    return cleaned;
}

void update_peak(float cleaned_value, SensorState *state) {
    float shift;

    if (state == NULL || !state->filter_initialized) {
        return;
    }

    if (state->check_mode == CHECK_UP_ONLY) {
        if (cleaned_value > state->question_extreme) {
            state->question_extreme = cleaned_value;
        }
    } else {
        shift = fabsf(cleaned_value - s_temp_q_anchor);
        if (shift > state->question_extreme) {
            state->question_extreme = shift;
        }
    }
}

float calculate_score(const SensorState *state) {
    float excess;
    float upper_wiggle;
    float lower_wiggle;
    float normal_radius;
    float score;

    if (state == NULL || !state->filter_initialized || state->baseline_count == 0 || state->max_expected_spike <= 0.0f) {
        return 0.0f;
    }

    if (state->check_mode == CHECK_UP_ONLY) {
        upper_wiggle = state->baseline_max - state->baseline_avg;
        if (upper_wiggle < 0.0f) {
            upper_wiggle = 0.0f;
        }
        excess = state->question_extreme - (state->baseline_avg + (upper_wiggle * 0.5f));
    } else {
        upper_wiggle = state->baseline_max - state->baseline_avg;
        lower_wiggle = state->baseline_avg - state->baseline_min;
        normal_radius = (upper_wiggle > lower_wiggle) ? upper_wiggle : lower_wiggle;
        excess = state->question_extreme - (normal_radius * 0.5f);
    }

    if (excess <= 0.0f) {
        return 0.0f;
    }

    score = (excess / state->max_expected_spike) * 100.0f;
    if (score > 100.0f) {
        score = 100.0f;
    }

    return score;
}

// ===================== PHASE 1: BASELINE & PACE =====================

void ld_init(LieDetector *ld) {
    if (ld == NULL) {
        return;
    }

    init_sensor_folder(&ld->gsr_state,  ALPHA_GSR,  CHECK_UP_ONLY,   MIN_SPIKE_GSR);
    init_sensor_folder(&ld->hr_state,   ALPHA_HR,   CHECK_UP_ONLY,   MIN_SPIKE_HR);
    init_sensor_folder(&ld->temp_state, ALPHA_TEMP, CHECK_ABS_SHIFT, MIN_SPIKE_TEMP);

    ld->question_start_ms = 0;
    ld->baseline_time_sum_ms = 0;
    ld->baseline_question_count = 0;
    ld->avg_question_time_ms = 6000UL;
    ld->start_delay_ms = START_DELAY_MS;
    ld->temp_start_delay_ms = 2500UL;

    ld->last_final_score = 0.0f;
    ld->yellow_confirm = 0;
    ld->red_confirm = 0;
    ld->verdict = VERDICT_GREEN;

    s_gsr_q_sum = 0.0f;
    s_gsr_q_count = 0;
    s_gsr_q_anchor = 0.0f;

    s_hr_q_sum = 0.0f;
    s_hr_q_count = 0;
    s_hr_q_anchor = 0.0f;

    s_temp_q_sum = 0.0f;
    s_temp_q_count = 0;
    s_temp_q_anchor = 0.0f;

    s_q_anchors_locked = false;
}

void ld_start_baseline_question(LieDetector *ld, uint32_t now_ms) {
    if (ld == NULL) {
        return;
    }
    ld->question_start_ms = now_ms;
}

void ld_update_baseline(LieDetector *ld, float raw_gsr, float raw_hr, float raw_temp) {
    float clean_gsr;

    if (ld == NULL) {
        return;
    }

    clean_gsr = clean_reading(raw_gsr, &ld->gsr_state);
    accumulate_baseline(&ld->gsr_state, clean_gsr);

    // Ignore 0 BPM while MAX30102 is still acquiring pulse lock
    if (raw_hr > 0.0f) {
        float clean_hr = clean_reading(raw_hr, &ld->hr_state);
        accumulate_baseline(&ld->hr_state, clean_hr);
    }

    if (is_valid_temp(raw_temp)) {
        float clean_temp = clean_reading(raw_temp, &ld->temp_state);
        accumulate_baseline(&ld->temp_state, clean_temp);
    }
}

void ld_end_baseline_question(LieDetector *ld, uint32_t now_ms) {
    uint32_t elapsed;

    if (ld == NULL) {
        return;
    }

    elapsed = now_ms - ld->question_start_ms;
    ld->baseline_time_sum_ms += elapsed;
    ld->baseline_question_count++;
}

void ld_finish_baseline(LieDetector *ld) {
    uint32_t adaptive_delay;

    if (ld == NULL) {
        return;
    }

    // GSR uses percentage-based scaling; HR and Temp use 1.5x baseline wiggle room
    lock_sensor_baseline(&ld->gsr_state,  MAX_SPIKE_GSR,  true);
    lock_sensor_baseline(&ld->hr_state,   MAX_SPIKE_HR,   false);
    lock_sensor_baseline(&ld->temp_state, MAX_SPIKE_TEMP, false);

    if (ld->baseline_question_count > 0) {
        ld->avg_question_time_ms = ld->baseline_time_sum_ms / ld->baseline_question_count;
    } else {
        ld->avg_question_time_ms = 6000UL;
    }

    adaptive_delay = ld->avg_question_time_ms / 2UL;
    if (adaptive_delay < MIN_TEMP_DELAY_MS) {
        adaptive_delay = MIN_TEMP_DELAY_MS;
    } else if (adaptive_delay > MAX_TEMP_DELAY_MS) {
        adaptive_delay = MAX_TEMP_DELAY_MS;
    }

    ld->start_delay_ms = START_DELAY_MS;
    ld->temp_start_delay_ms = adaptive_delay;
}

// ===================== PHASE 2 & 3: LIVE LATCHING LOOP =====================

void ld_start_question(LieDetector *ld, uint32_t now_ms) {
    if (ld == NULL) {
        return;
    }

    // Reset DSP filter history on each new question so the previous question's tail
    // cannot bleed into and corrupt this question's 0..1.0s starting anchor
    ld->gsr_state.filter_initialized  = false;
    ld->hr_state.filter_initialized   = false;
    ld->temp_state.filter_initialized = false;

    s_gsr_q_sum = 0.0f;
    s_gsr_q_count = 0;
    s_gsr_q_anchor = ld->gsr_state.baseline_avg;
    ld->gsr_state.question_extreme = s_gsr_q_anchor;

    s_hr_q_sum = 0.0f;
    s_hr_q_count = 0;
    s_hr_q_anchor = ld->hr_state.baseline_avg;
    ld->hr_state.question_extreme = s_hr_q_anchor;

    s_temp_q_sum = 0.0f;
    s_temp_q_count = 0;
    s_temp_q_anchor = ld->temp_state.baseline_avg;
    ld->temp_state.question_extreme = 0.0f;

    s_q_anchors_locked = false;

    ld->question_start_ms = now_ms;
    ld->last_final_score = 0.0f;
    ld->yellow_confirm = 0;
    ld->red_confirm = 0;
    ld->verdict = VERDICT_GREEN;
}

LedVerdict ld_process_question(LieDetector *ld, float raw_gsr, float raw_hr, float raw_temp, uint32_t now_ms) {
    float clean_gsr;
    float clean_hr = 0.0f;
    float clean_temp = 0.0f;
    bool hr_valid = false;
    bool temp_valid = false;
    float gsr_score;
    float hr_score;
    float temp_score;
    float final_score;
    uint32_t elapsed_ms;

    if (ld == NULL) {
        return VERDICT_GREEN;
    }

    clean_gsr = clean_reading(raw_gsr, &ld->gsr_state);

    if (raw_hr > 0.0f) {
        clean_hr = clean_reading(raw_hr, &ld->hr_state);
        hr_valid = true;
    }

    if (is_valid_temp(raw_temp)) {
        clean_temp = clean_reading(raw_temp, &ld->temp_state);
        temp_valid = true;
    }

    elapsed_ms = now_ms - ld->question_start_ms;

    // During 0..start_delay_ms (1.0s), average all 3 sensors to lock this question's starting levels
    if (elapsed_ms < ld->start_delay_ms) {
        s_gsr_q_sum += clean_gsr;
        s_gsr_q_count++;

        if (hr_valid) {
            s_hr_q_sum += clean_hr;
            s_hr_q_count++;
        }

        if (temp_valid) {
            s_temp_q_sum += clean_temp;
            s_temp_q_count++;
        }
    } else {
        if (!s_q_anchors_locked) {
            if (s_gsr_q_count > 0) {
                s_gsr_q_anchor = s_gsr_q_sum / (float)s_gsr_q_count;
            } else {
                s_gsr_q_anchor = clean_gsr;
            }
            ld->gsr_state.question_extreme = s_gsr_q_anchor;

            if (s_hr_q_count > 0) {
                s_hr_q_anchor = s_hr_q_sum / (float)s_hr_q_count;
            } else if (hr_valid) {
                s_hr_q_anchor = clean_hr;
            }
            ld->hr_state.question_extreme = s_hr_q_anchor;

            if (s_temp_q_count > 0) {
                s_temp_q_anchor = s_temp_q_sum / (float)s_temp_q_count;
            } else if (temp_valid) {
                s_temp_q_anchor = clean_temp;
            }
            ld->temp_state.question_extreme = 0.0f;

            s_q_anchors_locked = true;
        }

        update_peak(clean_gsr, &ld->gsr_state);
        if (hr_valid) {
            update_peak(clean_hr, &ld->hr_state);
        }
    }

    if (elapsed_ms >= ld->temp_start_delay_ms && temp_valid && s_q_anchors_locked) {
        update_peak(clean_temp, &ld->temp_state);
    }

    if (elapsed_ms >= ld->start_delay_ms && s_q_anchors_locked) {
        gsr_score  = calculate_gsr_phasic_score(&ld->gsr_state, s_gsr_q_anchor);
        hr_score   = calculate_hr_phasic_score(&ld->hr_state, s_hr_q_anchor);
        temp_score = calculate_phasic_temp_score(&ld->temp_state);

        final_score = (gsr_score  * WEIGHT_GSR)  +
                      (hr_score   * WEIGHT_HR)   +
                      (temp_score * WEIGHT_TEMP);
        ld->last_final_score = final_score;

        if (final_score >= CUTOFF_LIE) {
            if (ld->red_confirm < 255) ld->red_confirm++;
            if (ld->yellow_confirm < 255) ld->yellow_confirm++;
        } else if (final_score >= CUTOFF_UNSURE) {
            ld->red_confirm = 0;
            if (ld->yellow_confirm < 255) ld->yellow_confirm++;
        } else {
            ld->red_confirm = 0;
            ld->yellow_confirm = 0;
        }

        // Latch upward only
        if (ld->verdict < VERDICT_RED && ld->red_confirm >= CONFIRM_LIMIT) {
            ld->verdict = VERDICT_RED;
        } else if (ld->verdict < VERDICT_YELLOW && ld->yellow_confirm >= CONFIRM_LIMIT) {
            ld->verdict = VERDICT_YELLOW;
        }
    }

    return ld->verdict;
}

void ld_finish_question(LieDetector *ld) {
    if (ld == NULL) {
        return;
    }

    if (ld->verdict == VERDICT_GREEN) {
        nudge_baseline(&ld->gsr_state);
        nudge_baseline(&ld->hr_state);
        nudge_baseline(&ld->temp_state);
    }
}