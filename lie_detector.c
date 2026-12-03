#include "lie_detector.h"
#include <math.h>
#include <stddef.h>

// sets up one sensor folder with its filter strength, mode, and spike floor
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

// records one cleaned reading into a sensor's baseline stats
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

// locks in baseline average and scales max_expected_spike from baseline wiggle room
static void lock_sensor_baseline(SensorState *state) {
    float range;
    float scaled_spike;

    if (state->baseline_count > 0) {
        state->baseline_avg = state->baseline_sum / (float)state->baseline_count;
    } else {
        state->baseline_avg = state->last_cleaned;
        state->baseline_min = state->last_cleaned;
        state->baseline_max = state->last_cleaned;
    }

    range = state->baseline_max - state->baseline_min;
    scaled_spike = range * SPIKE_RANGE_MULT;

    // use floor if the user was rock-steady during baseline
    if (scaled_spike < state->min_spike_floor) {
        state->max_expected_spike = state->min_spike_floor;
    } else {
        state->max_expected_spike = scaled_spike;
    }
}

// resets live question extreme back to calm baseline before a new question
static void reset_question_extreme(SensorState *state) {
    if (state->check_mode == CHECK_UP_ONLY) {
        state->question_extreme = state->baseline_avg;
    } else {
        state->question_extreme = 0.0f;
    }
}

// gently shifts baseline window toward current calm reading to fight slow hand warming
static void nudge_baseline(SensorState *state) {
    float delta = BASELINE_DRIFT_ALPHA * (state->last_cleaned - state->baseline_avg);

    state->baseline_avg += delta;
    state->baseline_min += delta;
    state->baseline_max += delta;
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

    // prevent cold-start ramp-up from 0 on the very first reading
    if (!state->filter_initialized) {
        for (i = 0; i < MA_WINDOW_SIZE; i++) {
            state->raw_buffer[i] = raw_value;
        }
        state->buffer_index = 0;
        state->last_cleaned = raw_value;
        state->filter_initialized = true;
        return raw_value;
    }

    // stage 1: hand-written moving average dsp filter over raw circular buffer
    state->raw_buffer[state->buffer_index] = raw_value;
    state->buffer_index++;
    if (state->buffer_index >= MA_WINDOW_SIZE) {
        state->buffer_index = 0;
    }

    for (i = 0; i < MA_WINDOW_SIZE; i++) {
        sum += state->raw_buffer[i];
    }
    ma_out = sum / (float)MA_WINDOW_SIZE;

    // stage 2: hand-written low-pass (exponential smoothing) dsp filter
    cleaned = (state->alpha * ma_out) + ((1.0f - state->alpha) * state->last_cleaned);
    state->last_cleaned = cleaned;

    return cleaned;
}

void update_peak(float cleaned_value, SensorState *state) {
    float shift;

    if (state == NULL) {
        return;
    }

    if (state->check_mode == CHECK_UP_ONLY) {
        if (cleaned_value > state->question_extreme) {
            state->question_extreme = cleaned_value;
        }
    } else {
        // track largest drop or upward shift away from baseline_avg
        shift = fabsf(cleaned_value - state->baseline_avg);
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

    if (state == NULL || state->max_expected_spike <= 0.0f) {
        return 0.0f;
    }

    if (state->check_mode == CHECK_UP_ONLY) {
        // only count spikes that clear the top of normal baseline wiggle room
        excess = state->question_extreme - state->baseline_max;
    } else {
        upper_wiggle = state->baseline_max - state->baseline_avg;
        lower_wiggle = state->baseline_avg - state->baseline_min;
        normal_radius = (upper_wiggle > lower_wiggle) ? upper_wiggle : lower_wiggle;
        excess = state->question_extreme - normal_radius;
    }

    if (excess <= 0.0f) {
        return 0.0f;
    }

    score = (excess / state->max_expected_spike) * 100.0f;

    // clamp to 0..100 so one sensor spike cannot break the weighted sum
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
    ld->temp_start_delay_ms = 3000UL;

    ld->last_final_score = 0.0f;
    ld->yellow_confirm = 0;
    ld->red_confirm = 0;
    ld->verdict = VERDICT_GREEN;
}

void ld_start_baseline_question(LieDetector *ld, uint32_t now_ms) {
    if (ld == NULL) {
        return;
    }
    ld->question_start_ms = now_ms;
}

void ld_update_baseline(LieDetector *ld, float raw_gsr, float raw_hr, float raw_temp) {
    float clean_gsr;
    float clean_hr;
    float clean_temp;

    if (ld == NULL) {
        return;
    }

    clean_gsr  = clean_reading(raw_gsr,  &ld->gsr_state);
    clean_hr   = clean_reading(raw_hr,   &ld->hr_state);
    clean_temp = clean_reading(raw_temp, &ld->temp_state);

    accumulate_baseline(&ld->gsr_state,  clean_gsr);
    accumulate_baseline(&ld->hr_state,   clean_hr);
    accumulate_baseline(&ld->temp_state, clean_temp);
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

    lock_sensor_baseline(&ld->gsr_state);
    lock_sensor_baseline(&ld->hr_state);
    lock_sensor_baseline(&ld->temp_state);

    // compute subject's average reading/answering pace
    if (ld->baseline_question_count > 0) {
        ld->avg_question_time_ms = ld->baseline_time_sum_ms / ld->baseline_question_count;
    } else {
        ld->avg_question_time_ms = 6000UL;
    }

    // set thermistor delay to half of their average pace, clamped to sensible bounds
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

    // keep baselines and filter history intact; only reset per-question trackers
    reset_question_extreme(&ld->gsr_state);
    reset_question_extreme(&ld->hr_state);
    reset_question_extreme(&ld->temp_state);

    ld->question_start_ms = now_ms;
    ld->last_final_score = 0.0f;
    ld->yellow_confirm = 0;
    ld->red_confirm = 0;
    ld->verdict = VERDICT_GREEN;
}

LedVerdict ld_process_question(LieDetector *ld, float raw_gsr, float raw_hr, float raw_temp, uint32_t now_ms) {
    float clean_gsr;
    float clean_hr;
    float clean_temp;
    float gsr_score;
    float hr_score;
    float temp_score;
    float final_score;
    uint32_t elapsed_ms;

    if (ld == NULL) {
        return VERDICT_GREEN;
    }

    // always filter every cycle so the dsp filters stay warm and smooth
    clean_gsr  = clean_reading(raw_gsr,  &ld->gsr_state);
    clean_hr   = clean_reading(raw_hr,   &ld->hr_state);
    clean_temp = clean_reading(raw_temp, &ld->temp_state);

    elapsed_ms = now_ms - ld->question_start_ms;

    // track gsr and hr peaks once the post-button delay passes
    if (elapsed_ms >= ld->start_delay_ms) {
        update_peak(clean_gsr, &ld->gsr_state);
        update_peak(clean_hr,  &ld->hr_state);
    }

    // track thermistor shift once the adaptive delay passes
    if (elapsed_ms >= ld->temp_start_delay_ms) {
        update_peak(clean_temp, &ld->temp_state);
    }

    // compute live weighted score and latch led upward only
    if (elapsed_ms >= ld->start_delay_ms) {
        gsr_score  = calculate_score(&ld->gsr_state);
        hr_score   = calculate_score(&ld->hr_state);
        temp_score = calculate_score(&ld->temp_state);

        final_score = (gsr_score  * WEIGHT_GSR)  +
                      (hr_score   * WEIGHT_HR)   +
                      (temp_score * WEIGHT_TEMP);
        ld->last_final_score = final_score;

        if (final_score >= CUTOFF_LIE) {
            if (ld->red_confirm < 255) {
                ld->red_confirm++;
            }
            if (ld->yellow_confirm < 255) {
                ld->yellow_confirm++;
            }
        } else if (final_score >= CUTOFF_UNSURE) {
            ld->red_confirm = 0;
            if (ld->yellow_confirm < 255) {
                ld->yellow_confirm++;
            }
        } else {
            ld->red_confirm = 0;
            ld->yellow_confirm = 0;
        }

        // latch upward once consecutive confirm count is hit (never downgrade)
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

    // if the finished question stayed green, gently nudge baselines for slow drift
    if (ld->verdict == VERDICT_GREEN) {
        nudge_baseline(&ld->gsr_state);
        nudge_baseline(&ld->hr_state);
        nudge_baseline(&ld->temp_state);
    }
}