#include <xc.h>
#include <stdint.h>             // kept above pushButton_led.h so uint32_t is defined
#include <stdbool.h>
#include <stdio.h>

#define FCY 16000000UL
#include <libpic30.h>

#include "gsr.h"
#include "pushButton_led.h"
#include "LCD.h"
#include "NTC.h"
#include "heartbeat_sensor.h"
#include "lie_detector.h"

// PIC24FJ64GA002 Configuration Bits
#pragma config ICS = PGx1
#pragma config FWDTEN = OFF
#pragma config GWRP = OFF
#pragma config GCP = OFF
#pragma config JTAGEN = OFF
#pragma config POSCMOD = NONE   // keeps RA2 and RA3 free as LED outputs
#pragma config I2C1SEL = PRI    // RB8 (SCL1) and RB9 (SDA1) shared by LCD + MAX30102
#pragma config IOL1WAY = OFF
#pragma config OSCIOFNC = ON
#pragma config FCKSM = CSECME
#pragma config FNOSC = FRCPLL

// Active-low LED mapping matched to your breadboard (false = ON, true = OFF)
#define LED_RED          LED_1  // RA2
#define LED_YELLOW       LED_2  // RA3
#define LED_GREEN        LED_3  // RA4
#define LED_ON           false
#define LED_OFF          true

// Button mapping matched to your breadboard (swap BTN_2 / BTN_1 if rewired)
#define BTN_ADVANCE      BTN_2  // RB12 (green button): Press 1 = start 10s, Press 2 = next Q
#define BTN_RESTART      BTN_1  // RB13 (red button): restart for a new subject
#define DEBOUNCE_MS      50UL
#define SAMPLE_PERIOD_MS 100UL  // 10 Hz algorithm sampling
#define LCD_REFRESH_MS   200UL  // 5 Hz live sensor refresh on LCD
#define BLINK_PERIOD_MS  250UL  // LED blink speed once 10s capture is complete

// ===================== SINGLE-ARRAY LOGGING FORMAT (2s PRE + 10s POST) =====================
// 2 Hz (every 500 ms): 4 pre-press samples (2s) + 20 post-press samples (10s) = 24 samples/Q
// Each sample = 4 int16_t values: [GSR, Temp_x100, Heartbeat, Slot_ID]
//   Slot_ID: -1..-3 = Baseline B1..B3 | 1..12 = Test Q1..Q12 | 0 = empty
// 96 ints per question x 15 questions (3 baseline + 12 test) = 1440 ints (2880 bytes)
#define LOG_PERIOD_MS      500UL
#define PRE_LOG_SAMPLES    4U       // 2.0 seconds before Press 1 (logged for offline analysis)
#define POST_LOG_SAMPLES   20U      // 10.0 seconds after Press 1 (live algorithm scoring window)
#define LOG_SAMPLES_PER_Q  (PRE_LOG_SAMPLES + POST_LOG_SAMPLES)
#define LOG_VALS_PER_SAMP  4U
#define LOG_INTS_PER_Q     (LOG_SAMPLES_PER_Q * LOG_VALS_PER_SAMP)

#define NUM_BASELINE_Q     3U
#define QUESTIONS_PER_TEST 12U
#define TOTAL_LOG_Q        (NUM_BASELINE_Q + QUESTIONS_PER_TEST)
#define TOTAL_LOG_INTS     (TOTAL_LOG_Q * LOG_INTS_PER_Q)

// ===================== 2-SECOND PRE-TRIGGER RING BUFFER =====================
typedef struct {
    uint16_t gsr;
    float temp;
    unsigned int hr;
} PreSample;

static PreSample s_pre_buf[PRE_LOG_SAMPLES];
static uint8_t s_pre_head = 0;
static uint8_t s_pre_count = 0;

static void clear_pre_buffer(void) {
    s_pre_head = 0;
    s_pre_count = 0;
}

static void push_pre_sample(uint16_t raw_gsr, float raw_temp, unsigned int raw_hr) {
    s_pre_buf[s_pre_head].gsr  = raw_gsr;
    s_pre_buf[s_pre_head].temp = raw_temp;
    s_pre_buf[s_pre_head].hr   = raw_hr;
    s_pre_head = (uint8_t)((s_pre_head + 1U) % PRE_LOG_SAMPLES);
    if (s_pre_count < PRE_LOG_SAMPLES) {
        s_pre_count++;
    }
}

// ===================== GIGANTO FLAT DATA ARRAY (MPLAB X WATCH) =====================
// Export g_data_log as a single CSV at the breakpoint in on_test_complete_export_logs()
// Format per sample: [GSR, Temp_x100, Heartbeat, Slot_ID]
// Slot 0..2 = Baseline B1..B3 (-1..-3) | Slot 3..14 = Test Q1..Q12 (1..12) | 96 ints per slot (1440 total)
volatile int16_t g_data_log[TOTAL_LOG_INTS];
volatile uint8_t g_debug_log_counts[TOTAL_LOG_Q];
volatile uint16_t g_completed_runs = 0;

// Global so you can inspect locked baselines and scores in MPLAB X Watch
LieDetector g_ld;

// SET YOUR MPLAB X BREAKPOINT INSIDE THIS FUNCTION
// Fires once after the 12th test question is completed.
static void __attribute__((noinline)) on_test_complete_export_logs(void) {
    g_completed_runs++;
    Nop();                      // <-- place breakpoint here to export g_data_log in Watch
}

static void clear_debug_logs(void) {
    uint16_t i;
    for (i = 0; i < TOTAL_LOG_INTS; i++) {
        g_data_log[i] = 0;
    }
    for (i = 0; i < TOTAL_LOG_Q; i++) {
        g_debug_log_counts[i] = 0;
    }
}

static void append_log_sample(uint8_t q_slot, int16_t slot_id, uint8_t *sample_idx,
                              uint16_t raw_gsr, float raw_temp, unsigned int raw_hr) {
    uint16_t base;
    int16_t temp_x100 = 0;

    if (q_slot >= TOTAL_LOG_Q || *sample_idx >= LOG_SAMPLES_PER_Q) {
        return;
    }

    base = (uint16_t)q_slot * LOG_INTS_PER_Q +
           (uint16_t)(*sample_idx) * LOG_VALS_PER_SAMP;

    if (raw_temp > -99.0f && raw_temp < 199.0f) {
        temp_x100 = (int16_t)(raw_temp * 100.0f + ((raw_temp >= 0.0f) ? 0.5f : -0.5f));
    }

    // Exact order: GSR, Temp (x100), Heartbeat, Slot_ID
    g_data_log[base + 0U] = (int16_t)raw_gsr;
    g_data_log[base + 1U] = temp_x100;
    g_data_log[base + 2U] = (int16_t)raw_hr;
    g_data_log[base + 3U] = slot_id;

    (*sample_idx)++;
    g_debug_log_counts[q_slot] = *sample_idx;
}

// Writes exactly PRE_LOG_SAMPLES (4) aligned pre-trigger samples into the log
// so sample index 4 is always exact Press 1 (t = 0.0s)
static void flush_pre_buffer_to_log(uint8_t q_slot, int16_t slot_id, uint8_t *sample_idx,
                                    uint16_t fallback_gsr, float fallback_temp, unsigned int fallback_hr) {
    uint8_t i;
    uint8_t start_pos;
    PreSample pad;

    if (s_pre_count > 0U) {
        start_pos = (uint8_t)((s_pre_head + PRE_LOG_SAMPLES - s_pre_count) % PRE_LOG_SAMPLES);
        pad = s_pre_buf[start_pos];
    } else {
        start_pos = 0U;
        pad.gsr  = fallback_gsr;
        pad.temp = fallback_temp;
        pad.hr   = fallback_hr;
    }

    // Pad leading slots if Press 1 occurred before 2.0s elapsed
    for (i = 0; i < (uint8_t)(PRE_LOG_SAMPLES - s_pre_count); i++) {
        append_log_sample(q_slot, slot_id, sample_idx, pad.gsr, pad.temp, pad.hr);
    }

    for (i = 0; i < s_pre_count; i++) {
        uint8_t idx = (uint8_t)((start_pos + i) % PRE_LOG_SAMPLES);
        append_log_sample(q_slot, slot_id, sample_idx,
                          s_pre_buf[idx].gsr, s_pre_buf[idx].temp, s_pre_buf[idx].hr);
    }
}

static void log_sample_if_due(uint8_t q_slot, int16_t slot_id, uint8_t *sample_idx,
                              uint32_t *last_log_ms, uint32_t now_ms,
                              uint16_t raw_gsr, float raw_temp, unsigned int raw_hr) {
    if (q_slot >= TOTAL_LOG_Q || *sample_idx >= LOG_SAMPLES_PER_Q) {
        return;
    }

    if ((now_ms - *last_log_ms) >= LOG_PERIOD_MS) {
        *last_log_ms = now_ms;
        append_log_sample(q_slot, slot_id, sample_idx, raw_gsr, raw_temp, raw_hr);
    }
}

// ===================== 1 MS SYSTEM TIMER (TIMER1) =====================
static volatile uint32_t g_millis = 0;

void __attribute__((interrupt, no_auto_psv)) _T1Interrupt(void) {
    g_millis++;
    IFS0bits.T1IF = 0;
}

static void init_timer1_ms(void) {
    T1CON = 0;
    TMR1 = 0;
    T1CONbits.TCKPS = 0b01;     // 1:8 prescaler -> 2 MHz tick at 16 MHz FCY
    PR1 = 1999;                 // 2000 ticks = 1 ms
    IFS0bits.T1IF = 0;
    IEC0bits.T1IE = 1;
    T1CONbits.TON = 1;
}

static uint32_t get_millis(void) {
    uint32_t ms;
    IEC0bits.T1IE = 0;
    ms = g_millis;
    IEC0bits.T1IE = 1;
    return ms;
}

// ===================== HARDWARE WRAPPERS =====================
static void clear_leds(void) {
    writeLEDNum(LED_GREEN,  LED_OFF);
    writeLEDNum(LED_YELLOW, LED_OFF);
    writeLEDNum(LED_RED,    LED_OFF);
}

static void show_verdict_led(LedVerdict v) {
    writeLEDNum(LED_GREEN,  (v == VERDICT_GREEN)  ? LED_ON : LED_OFF);
    writeLEDNum(LED_YELLOW, (v == VERDICT_YELLOW) ? LED_ON : LED_OFF);
    writeLEDNum(LED_RED,    (v == VERDICT_RED)    ? LED_ON : LED_OFF);
}

// Pre-selects AN9 and waits 20 us before calling readThermistor()
// so switching from AN0 (GSR) does not cause ADC cross-talk
static float read_thermistor_safe(void) {
    AD1CHS = 9;
    __delay_us(20);
    return readThermistor();
}

// Prints exactly 10 characters on one row of the 4x10 LCD
static void lcd_print_row(uint8_t row, const char *text) {
    char buf[11];
    uint8_t i = 0;

    while (i < 10 && text[i] != '\0') {
        buf[i] = text[i];
        i++;
    }
    while (i < 10) {
        buf[i++] = ' ';
    }
    buf[10] = '\0';

    lcd_setCursor(0, (char)row);
    lcd_printStr(buf);
}

// Always-on Live Raw vs. Filtered sensor readout on rows 0..2 + custom status on row 3
static void display_live_sensors(uint16_t raw_gsr, float clean_gsr,
                                 float raw_temp, float clean_temp,
                                 unsigned int raw_hr, float clean_hr,
                                 const char *footer) {
    char line[11];
    unsigned int r_gsr = (raw_gsr > 999U) ? 999U : (unsigned int)raw_gsr;
    unsigned int f_gsr = (clean_gsr < 0.0f) ? 0U : ((clean_gsr > 999.0f) ? 999U : (unsigned int)(clean_gsr + 0.5f));

    // Row 0: GSR raw / filtered
    snprintf(line, sizeof(line), "G:%3u/%3u", r_gsr, f_gsr);
    lcd_print_row(0, line);

    // Row 1: Temp raw / filtered (e.g. T34.2/34.2)
    if (raw_temp > 0.0f && raw_temp < 99.9f && clean_temp > 0.0f && clean_temp < 99.9f) {
        int rt = (int)(raw_temp * 10.0f + 0.5f);
        int ft = (int)(clean_temp * 10.0f + 0.5f);
        snprintf(line, sizeof(line), "T%2d.%1d/%2d.%1d", rt / 10, rt % 10, ft / 10, ft % 10);
    } else {
        snprintf(line, sizeof(line), "T: ERR/ERR");
    }
    lcd_print_row(1, line);

    // Row 2: HR raw / filtered
    if (raw_hr > 0U) {
        unsigned int r_hr = (raw_hr > 999U) ? 999U : raw_hr;
        unsigned int f_hr = (clean_hr < 0.0f) ? 0U : ((clean_hr > 999.0f) ? 999U : (unsigned int)(clean_hr + 0.5f));
        snprintf(line, sizeof(line), "H:%3u/%3u", r_hr, f_hr);
    } else {
        snprintf(line, sizeof(line), "H:wait/-- ");
    }
    lcd_print_row(2, line);

    // Row 3: Status / phase prompt
    lcd_print_row(3, footer);
}

// ===================== MAIN POLYGRAPH FLOW =====================
int main(void) {
    uint16_t raw_gsr = 0;
    unsigned int raw_hr = 0;
    float raw_temp = 0.0f;
    uint32_t now_ms;
    uint32_t last_sample_ms;
    uint32_t last_lcd_ms;
    uint32_t last_log_ms;
    uint32_t last_blink_ms;
    bool blink_on;
    uint8_t log_idx;
    uint8_t q;
    LedVerdict verdict;
    char status_line[11];
    bool restart_requested;

    CLKDIVbits.RCDIV = 0;       // 16 MHz FCY
    AD1PCFG = 0xFFFF;           // all pins digital first; analog drivers clear their own bit

    init_timer1_ms();
    InitPushButton();
    InitLED();
    clear_leds();

    // Configure pins that NTC.c and LCD.c do not set themselves
    TRISBbits.TRISB15 = 1;      // AN9 input for thermistor
    TRISBbits.TRISB8  = 1;      // SCL1 input for I2C1
    TRISBbits.TRISB9  = 1;      // SDA1 input for I2C1
    TRISBbits.TRISB6  = 0;      // RB6 output for LCD reset pin

    // Call initThermistor() BEFORE initGSR() so both AN9 and AN0 stay analog
    // with GSR's slower 31 TAD sample time
    initThermistor();
    initGSR();

    configI2C();                // initialize shared I2C1 once for LCD and MAX30102
    lcd_init();
    delayMs(2);
    lcd_cmd(0x0C);              // display ON, cursor OFF
    initMAX30102();

    while (1) {
        restart_requested = false;
        ld_init(&g_ld);
        clear_debug_logs();
        clear_leds();

        // ---------- READY SCREEN: LIVE RAW/FX SENSOR CHECK UNTIL GREEN BUTTON ----------
        lcd_cmd(0x01);
        delayMs(2);
        now_ms = get_millis();
        last_sample_ms = now_ms - SAMPLE_PERIOD_MS;
        last_lcd_ms = now_ms - LCD_REFRESH_MS;

        while (1) {
            now_ms = get_millis();

            if ((now_ms - last_sample_ms) >= SAMPLE_PERIOD_MS) {
                last_sample_ms = now_ms;
                getGSR(&raw_gsr);
                raw_temp = read_thermistor_safe();
                raw_hr = getBPM();

                clean_reading((float)raw_gsr, &g_ld.gsr_state);
                if (raw_temp > 0.0f && raw_temp < 60.0f) {
                    clean_reading(raw_temp, &g_ld.temp_state);
                }
                if (raw_hr > 0U) {
                    clean_reading((float)raw_hr, &g_ld.hr_state);
                }
            }

            if ((now_ms - last_lcd_ms) >= LCD_REFRESH_MS) {
                last_lcd_ms = now_ms;
                display_live_sensors(raw_gsr, g_ld.gsr_state.last_cleaned,
                                     raw_temp, g_ld.temp_state.last_cleaned,
                                     raw_hr, g_ld.hr_state.last_cleaned,
                                     "RAW/FX GRN");
            }

            if (ReadPushButtonDebounced(BTN_ADVANCE, now_ms, DEBOUNCE_MS)) {
                break;
            }
        }

        // ---------- PHASE 1: 3 VERBAL BASELINE QUESTIONS (2-PRESS, 10s WINDOW) ----------
        for (q = 0; q < NUM_BASELINE_Q && !restart_requested; q++) {
            int16_t base_slot_id = -(int16_t)(q + 1U); // -1, -2, -3
            snprintf(status_line, sizeof(status_line), "B%u ASK GRN", (unsigned)(q + 1));
            clear_leds();
            clear_pre_buffer();

            now_ms = get_millis();
            last_sample_ms = now_ms - SAMPLE_PERIOD_MS;
            last_lcd_ms = now_ms - LCD_REFRESH_MS;
            last_log_ms = now_ms - LOG_PERIOD_MS;

            // STEP 1: Ask baseline question verbally while LCD shows live RAW/FX values
            while (1) {
                now_ms = get_millis();

                if ((now_ms - last_sample_ms) >= SAMPLE_PERIOD_MS) {
                    last_sample_ms = now_ms;
                    getGSR(&raw_gsr);
                    raw_hr = getBPM();
                    raw_temp = read_thermistor_safe();

                    clean_reading((float)raw_gsr, &g_ld.gsr_state);
                    if (raw_temp > 0.0f && raw_temp < 60.0f) {
                        clean_reading(raw_temp, &g_ld.temp_state);
                    }
                    if (raw_hr > 0U) {
                        clean_reading((float)raw_hr, &g_ld.hr_state);
                    }

                    if ((now_ms - last_log_ms) >= LOG_PERIOD_MS) {
                        last_log_ms = now_ms;
                        push_pre_sample(raw_gsr, raw_temp, raw_hr);
                    }
                }

                if ((now_ms - last_lcd_ms) >= LCD_REFRESH_MS) {
                    last_lcd_ms = now_ms;
                    display_live_sensors(raw_gsr, g_ld.gsr_state.last_cleaned,
                                         raw_temp, g_ld.temp_state.last_cleaned,
                                         raw_hr, g_ld.hr_state.last_cleaned,
                                         status_line);
                }

                if (ReadPushButtonDebounced(BTN_RESTART, now_ms, DEBOUNCE_MS)) {
                    restart_requested = true;
                    break;
                }

                if (ReadPushButtonDebounced(BTN_ADVANCE, now_ms, DEBOUNCE_MS)) {
                    break;
                }
            }

            if (restart_requested) {
                break;
            }

            // STEP 2: 10s locked baseline window -> blink Green when unlocked for Press 2
            now_ms = get_millis();
            ld_start_baseline_question(&g_ld, now_ms);
            log_idx = 0;
            flush_pre_buffer_to_log(q, base_slot_id, &log_idx, raw_gsr, raw_temp, raw_hr);

            last_sample_ms = now_ms - SAMPLE_PERIOD_MS;
            last_lcd_ms = now_ms - LCD_REFRESH_MS;
            last_log_ms = now_ms - LOG_PERIOD_MS; // capture 0.0s post-press sample immediately
            last_blink_ms = now_ms;
            blink_on = false;

            while (1) {
                now_ms = get_millis();

                if ((now_ms - last_sample_ms) >= SAMPLE_PERIOD_MS) {
                    last_sample_ms = now_ms;
                    getGSR(&raw_gsr);
                    raw_hr = getBPM();
                    raw_temp = read_thermistor_safe();
                    ld_update_baseline(&g_ld, (float)raw_gsr, (float)raw_hr, raw_temp);
                    log_sample_if_due(q, base_slot_id, &log_idx, &last_log_ms, now_ms, raw_gsr, raw_temp, raw_hr);
                }

                if ((now_ms - last_lcd_ms) >= LCD_REFRESH_MS) {
                    last_lcd_ms = now_ms;
                    if (log_idx < LOG_SAMPLES_PER_Q) {
                        uint8_t rem_s = (uint8_t)(((LOG_SAMPLES_PER_Q - log_idx) + 1U) / 2U);
                        snprintf(status_line, sizeof(status_line), "B%u M:%2us  ", (unsigned)(q + 1), (unsigned)rem_s);
                    } else {
                        snprintf(status_line, sizeof(status_line), "B%u NEXT   ", (unsigned)(q + 1));
                    }
                    display_live_sensors(raw_gsr, g_ld.gsr_state.last_cleaned,
                                         raw_temp, g_ld.temp_state.last_cleaned,
                                         raw_hr, g_ld.hr_state.last_cleaned,
                                         status_line);
                }

                // Blink Green once 10s (20 post-press samples) finishes
                if (log_idx >= LOG_SAMPLES_PER_Q) {
                    if ((now_ms - last_blink_ms) >= BLINK_PERIOD_MS) {
                        last_blink_ms = now_ms;
                        blink_on = !blink_on;
                        if (blink_on) {
                            show_verdict_led(VERDICT_GREEN);
                        } else {
                            clear_leds();
                        }
                    }
                }

                if (ReadPushButtonDebounced(BTN_RESTART, now_ms, DEBOUNCE_MS)) {
                    clear_leds();
                    restart_requested = true;
                    break;
                }

                // Green button is locked until 10s completes; Press 2 advances
                if (ReadPushButtonDebounced(BTN_ADVANCE, now_ms, DEBOUNCE_MS)) {
                    if (log_idx >= LOG_SAMPLES_PER_Q) {
                        clear_leds();
                        ld_end_baseline_question(&g_ld, now_ms);
                        break;
                    }
                }
            }
        }

        if (restart_requested) {
            continue;
        }

        // Lock in baselines, max expected spikes, and adaptive thermistor delay
        ld_finish_baseline(&g_ld);

        // ---------- PHASE 2: 12 VERBAL POLYGRAPH QUESTIONS (2-PRESS, 10s WINDOW) ----------
        for (q = 0; q < QUESTIONS_PER_TEST && !restart_requested; q++) {
            int16_t test_slot_id = (int16_t)(q + 1U); // 1..12
            snprintf(status_line, sizeof(status_line), "Q%02u ASK   ", (unsigned)(q + 1));
            clear_leds();
            clear_pre_buffer();

            now_ms = get_millis();
            last_sample_ms = now_ms - SAMPLE_PERIOD_MS;
            last_lcd_ms = now_ms - LCD_REFRESH_MS;
            last_log_ms = now_ms - LOG_PERIOD_MS;

            // STEP 1: Read question off your list; LCD shows live RAW/FX values
            while (1) {
                now_ms = get_millis();

                if ((now_ms - last_sample_ms) >= SAMPLE_PERIOD_MS) {
                    last_sample_ms = now_ms;
                    getGSR(&raw_gsr);
                    raw_hr = getBPM();
                    raw_temp = read_thermistor_safe();

                    clean_reading((float)raw_gsr, &g_ld.gsr_state);
                    if (raw_temp > 0.0f && raw_temp < 60.0f) {
                        clean_reading(raw_temp, &g_ld.temp_state);
                    }
                    if (raw_hr > 0U) {
                        clean_reading((float)raw_hr, &g_ld.hr_state);
                    }

                    if ((now_ms - last_log_ms) >= LOG_PERIOD_MS) {
                        last_log_ms = now_ms;
                        push_pre_sample(raw_gsr, raw_temp, raw_hr);
                    }
                }

                if ((now_ms - last_lcd_ms) >= LCD_REFRESH_MS) {
                    last_lcd_ms = now_ms;
                    display_live_sensors(raw_gsr, g_ld.gsr_state.last_cleaned,
                                         raw_temp, g_ld.temp_state.last_cleaned,
                                         raw_hr, g_ld.hr_state.last_cleaned,
                                         status_line);
                }

                if (ReadPushButtonDebounced(BTN_RESTART, now_ms, DEBOUNCE_MS)) {
                    restart_requested = true;
                    break;
                }

                if (ReadPushButtonDebounced(BTN_ADVANCE, now_ms, DEBOUNCE_MS)) {
                    break;
                }
            }

            if (restart_requested) {
                break;
            }

            // STEP 2: 10s locked measurement window -> blink active verdict LED to unlock Press 2
            now_ms = get_millis();
            ld_start_question(&g_ld, now_ms);
            verdict = VERDICT_GREEN;
            log_idx = 0;
            flush_pre_buffer_to_log((uint8_t)(NUM_BASELINE_Q + q), test_slot_id, &log_idx,
                                    raw_gsr, raw_temp, raw_hr);

            show_verdict_led(verdict);
            last_sample_ms = now_ms - SAMPLE_PERIOD_MS;
            last_lcd_ms = now_ms - LCD_REFRESH_MS;
            last_log_ms = now_ms - LOG_PERIOD_MS; // capture 0.0s post-press sample immediately
            last_blink_ms = now_ms;
            blink_on = true;

            while (1) {
                now_ms = get_millis();

                if ((now_ms - last_sample_ms) >= SAMPLE_PERIOD_MS) {
                    last_sample_ms = now_ms;
                    getGSR(&raw_gsr);
                    raw_hr = getBPM();
                    raw_temp = read_thermistor_safe();
                    verdict = ld_process_question(&g_ld, (float)raw_gsr, (float)raw_hr, raw_temp, now_ms);
                    log_sample_if_due((uint8_t)(NUM_BASELINE_Q + q), test_slot_id, &log_idx, &last_log_ms,
                                      now_ms, raw_gsr, raw_temp, raw_hr);

                    // Solid verdict LED while collecting; respect blink state once 10s is done
                    if (log_idx < LOG_SAMPLES_PER_Q || blink_on) {
                        show_verdict_led(verdict);
                    }
                }

                if ((now_ms - last_lcd_ms) >= LCD_REFRESH_MS) {
                    last_lcd_ms = now_ms;
                    if (log_idx < LOG_SAMPLES_PER_Q) {
                        uint8_t rem_s = (uint8_t)(((LOG_SAMPLES_PER_Q - log_idx) + 1U) / 2U);
                        snprintf(status_line, sizeof(status_line), "Q%02u M:%2us ", (unsigned)(q + 1), (unsigned)rem_s);
                    } else {
                        snprintf(status_line, sizeof(status_line), "Q%02u NEXT  ", (unsigned)(q + 1));
                    }
                    display_live_sensors(raw_gsr, g_ld.gsr_state.last_cleaned,
                                         raw_temp, g_ld.temp_state.last_cleaned,
                                         raw_hr, g_ld.hr_state.last_cleaned,
                                         status_line);
                }

                // Blink active verdict LED once 10s finishes
                if (log_idx >= LOG_SAMPLES_PER_Q) {
                    if ((now_ms - last_blink_ms) >= BLINK_PERIOD_MS) {
                        last_blink_ms = now_ms;
                        blink_on = !blink_on;
                        if (blink_on) {
                            show_verdict_led(verdict);
                        } else {
                            clear_leds();
                        }
                    }
                }

                if (ReadPushButtonDebounced(BTN_RESTART, now_ms, DEBOUNCE_MS)) {
                    clear_leds();
                    restart_requested = true;
                    break;
                }

                // Green button is locked until 10s completes; Press 2 advances
                if (ReadPushButtonDebounced(BTN_ADVANCE, now_ms, DEBOUNCE_MS)) {
                    if (log_idx >= LOG_SAMPLES_PER_Q) {
                        clear_leds();
                        break;
                    }
                }
            }
        }

        if (restart_requested) {
            continue;
        }

        // ---------- TEST COMPLETE: FIRE BREAKPOINT HOOK & HOLD DATA ----------
        lcd_cmd(0x01);
        delayMs(2);
        lcd_print_row(0, "TEST DONE!");
        lcd_print_row(1, "EXPORT CSV");
        lcd_print_row(2, "IN WATCH  ");
        lcd_print_row(3, "RED: RESET");
        on_test_complete_export_logs();

        // Hold here so g_data_log is not cleared until Red is pressed
        while (1) {
            now_ms = get_millis();
            if (ReadPushButtonDebounced(BTN_RESTART, now_ms, DEBOUNCE_MS)) {
                break;
            }
        }
    }

    return 0;
}