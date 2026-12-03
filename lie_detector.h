#ifndef LIE_DETECTOR_H
#define LIE_DETECTOR_H

#include <stdint.h>
#include <stdbool.h>

// dsp filter settings
#define MA_WINDOW_SIZE          8       // moving average slots (4 to 8)
#define ALPHA_GSR               0.30f   // low-pass strength for gsr (faster)
#define ALPHA_HR                0.30f   // low-pass strength for heart rate (faster)
#define ALPHA_TEMP              0.20f   // low-pass strength for thermistor (smoother)

// sensor weights (must add up to 1.0)
#define WEIGHT_GSR              0.50f
#define WEIGHT_HR               0.35f
#define WEIGHT_TEMP             0.15f

// 0 to 100 score cutoffs
#define CUTOFF_UNSURE           40.0f   // green -> yellow cutoff
#define CUTOFF_LIE              70.0f   // yellow -> red cutoff

// latching and timing controls
#define CONFIRM_LIMIT           4       // consecutive readings above cutoff to latch
#define START_DELAY_MS          2000UL  // post-button delay for gsr and hr
#define MIN_TEMP_DELAY_MS       2000UL  // lower clamp for adaptive temp delay
#define MAX_TEMP_DELAY_MS       4500UL  // upper clamp for adaptive temp delay

// baseline scaling settings
#define SPIKE_RANGE_MULT        3.0f    // max_expected_spike = 3x baseline wiggle room
#define BASELINE_DRIFT_ALPHA    0.05f   // gentle nudge after a calm (green) question

// minimum spike floors so a super-flat baseline never causes divide-by-zero or twitchy scores
// tune these after seeing live raw values from each sensor on hardware
#define MIN_SPIKE_GSR           20.0f   // raw 10-bit adc counts
#define MIN_SPIKE_HR            10.0f   // bpm (increase if passing raw 18-bit max30102 ir)
#define MIN_SPIKE_TEMP          8.0f    // raw 10-bit adc counts

typedef enum {
    CHECK_UP_ONLY = 0,                  // stress pushes reading upward (gsr, hr)
    CHECK_ABS_SHIFT = 1                 // stress causes drop or shift from baseline (temp)
} CheckMode;

typedef enum {
    VERDICT_GREEN = 0,                  // truth
    VERDICT_YELLOW = 1,                 // unsure
    VERDICT_RED = 2                     // lie
} LedVerdict;

// reusable state folder for one sensor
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

// full polygraph controller holding all three folders, pace timing, and latch state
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

// core reusable helper functions (written once, kept separate)
float clean_reading(float raw_value, SensorState *state);
void update_peak(float cleaned_value, SensorState *state);
float calculate_score(const SensorState *state);

// phase 1: setup, baseline calibration, and pace learning
void ld_init(LieDetector *ld);
void ld_start_baseline_question(LieDetector *ld, uint32_t now_ms);
void ld_update_baseline(LieDetector *ld, float raw_gsr, float raw_hr, float raw_temp);
void ld_end_baseline_question(LieDetector *ld, uint32_t now_ms);
void ld_finish_baseline(LieDetector *ld);

// phase 2 & 3: polygraph question live latching and operator advance
void ld_start_question(LieDetector *ld, uint32_t now_ms);
LedVerdict ld_process_question(LieDetector *ld, float raw_gsr, float raw_hr, float raw_temp, uint32_t now_ms);
void ld_finish_question(LieDetector *ld);

#endif