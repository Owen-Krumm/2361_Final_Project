#ifndef LIE_DETECTOR_H
#define LIE_DETECTOR_H

#include <stdint.h>
#include <stdbool.h>

// DSP filter settings (tuned so short GSR phasic spikes aren't flattened)
#define MA_WINDOW_SIZE          3       // moving average slots
#define ALPHA_GSR               0.55f   // low-pass strength for GSR (responsive)
#define ALPHA_HR                0.40f   // low-pass strength for heart rate
#define ALPHA_TEMP              0.25f   // low-pass strength for thermistor

// Sensor weights (must add up to 1.0) ? weighted toward statistically significant GSR
#define WEIGHT_GSR              0.70f
#define WEIGHT_HR               0.25f
#define WEIGHT_TEMP             0.05f

// 0 to 100 score cutoffs
#define CUTOFF_UNSURE           28.0f   // green -> yellow cutoff
#define CUTOFF_LIE              50.0f   // yellow -> red cutoff

// Latching and timing controls
#define CONFIRM_LIMIT           3       // consecutive readings (0.3s @ 10 Hz) to latch
#define START_DELAY_MS          1000UL  // 1.0s post-button anchor window for GSR, HR, Temp
#define MIN_TEMP_DELAY_MS       1500UL  // lower clamp for adaptive temp delay
#define MAX_TEMP_DELAY_MS       3500UL  // upper clamp for adaptive temp delay

// Baseline scaling settings
#define GSR_SPIKE_PCT           0.18f   // GSR max_expected_spike = 18% of subject's baseline_avg
#define GSR_DEADBAND_PCT        0.05f   // GSR deadband cap = 5% of baseline_avg (min 1.0, max 4.0)
#define SPIKE_RANGE_MULT        1.5f    // HR/Temp max_expected_spike = 1.5x baseline wiggle room
#define BASELINE_DRIFT_ALPHA    0.05f   // gentle nudge (unused when rebaselining is off)

// Min and max spike bounds so neither low-baseline nor high-baseline subjects break sensitivity
#define MIN_SPIKE_GSR           5.0f    // raw 10-bit ADC counts from getGSR()
#define MAX_SPIKE_GSR           30.0f
#define MIN_SPIKE_HR            10.0f   // BPM from getBPM()
#define MAX_SPIKE_HR            18.0f
#define MIN_SPIKE_TEMP          0.25f   // degrees C from readThermistor()
#define MAX_SPIKE_TEMP          0.80f

typedef enum {
    CHECK_UP_ONLY = 0,                  // stress pushes reading upward (GSR, HR)
    CHECK_ABS_SHIFT = 1                 // stress causes drop or shift from baseline (temp)
} CheckMode;

typedef enum {
    VERDICT_GREEN = 0,                  // truth
    VERDICT_YELLOW = 1,                 // unsure
    VERDICT_RED = 2                     // lie
} LedVerdict;

// Reusable state folder for one sensor
typedef struct {
    // filter memory
    float raw_buffer[MA_WINDOW_SIZE];
    uint8_t buffer_index;
    float last_cleaned;
    bool filter_initialized;
    float alpha;

    // baseline memory
    float baseline_avg;
    float baseline_min;
    float baseline_max;
    float max_expected_spike;
    float min_spike_floor;
    float baseline_sum;
    uint32_t baseline_count;

    // live question memory
    float question_extreme;
    CheckMode check_mode;
} SensorState;

// Full polygraph controller holding all three folders, pace timing, and latch state
typedef struct {
    SensorState gsr_state;
    SensorState hr_state;
    SensorState temp_state;

    // pace and timing
    uint32_t question_start_ms;
    uint32_t baseline_time_sum_ms;
    uint8_t baseline_question_count;
    uint32_t avg_question_time_ms;
    uint32_t start_delay_ms;
    uint32_t temp_start_delay_ms;

    // live scoring and latching
    float last_final_score;
    uint8_t yellow_confirm;
    uint8_t red_confirm;
    LedVerdict verdict;
} LieDetector;

// Core reusable helper functions
float clean_reading(float raw_value, SensorState *state);
void update_peak(float cleaned_value, SensorState *state);
float calculate_score(const SensorState *state);

// Phase 1: setup, baseline calibration, and pace learning
void ld_init(LieDetector *ld);
void ld_start_baseline_question(LieDetector *ld, uint32_t now_ms);
void ld_update_baseline(LieDetector *ld, float raw_gsr, float raw_hr, float raw_temp);
void ld_end_baseline_question(LieDetector *ld, uint32_t now_ms);
void ld_finish_baseline(LieDetector *ld);

// Phase 2 & 3: polygraph question live latching and operator advance
void ld_start_question(LieDetector *ld, uint32_t now_ms);
LedVerdict ld_process_question(LieDetector *ld, float raw_gsr, float raw_hr, float raw_temp, uint32_t now_ms);
void ld_finish_question(LieDetector *ld);

#endif