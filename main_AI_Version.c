#include <xc.h>
#include <stdint.h>             // included before pushButton_led.h so uint32_t is defined
#include <stdbool.h>

#define FCY 16000000UL
#include <libpic30.h>

#include "gsr.h"
#include "pushButton_led.h"
#include "lie_detector.h"

// uncomment these once Nick and Owen share their final header files
// #include "heartbeat.h"
// #include "lcd_thermistor.h"

#pragma config ICS = PGx1
#pragma config FWDTEN = OFF
#pragma config GWRP = OFF
#pragma config GCP = OFF
#pragma config JTAGEN = OFF
#pragma config I2C1SEL = PRI
#pragma config IOL1WAY = OFF
#pragma config OSCIOFNC = ON
#pragma config FCKSM = CSECME
#pragma config FNOSC = FRCPLL

// map your three leds here (swap numbers if wired in a different color order)
#define LED_GREEN       LED_1   // ra2
#define LED_YELLOW      LED_2   // ra3
#define LED_RED         LED_3   // ra4

#define BTN_ADVANCE     BTN_1   // operator button on rb13
#define DEBOUNCE_MS     50UL
#define SAMPLE_PERIOD_MS 100UL  // 10 hz sampling (4 confirm samples = 0.4s)

// baseline and polygraph questions (edit strings to fit your lcd width)
static const char *const BASELINE_QUESTIONS[] = {
    "Is today Thurs?",
    "Are you seated?",
    "Is sky blue?"
};
#define NUM_BASELINE_Q  (sizeof(BASELINE_QUESTIONS) / sizeof(BASELINE_QUESTIONS[0]))

static const char *const POLYGRAPH_QUESTIONS[] = {
    "Did you study?",
    "Like EE 2361?",
    "Ever skip lab?",
    "Telling truth?"
};
#define NUM_POLYGRAPH_Q (sizeof(POLYGRAPH_QUESTIONS) / sizeof(POLYGRAPH_QUESTIONS[0]))

// ===================== 1 MS SYSTEM TIMER (TIMER1) =====================
static volatile uint32_t g_millis = 0;

void __attribute__((interrupt, no_auto_psv)) _T1Interrupt(void) {
    g_millis++;
    IFS0bits.T1IF = 0;
}

static void init_timer1_ms(void) {
    T1CON = 0;                  // stop timer1 while configuring
    TMR1 = 0;
    T1CONbits.TCKPS = 0b01;     // 1:8 prescaler -> 2 mhz tick at 16 mhz fcy
    PR1 = 1999;                 // 2000 ticks = exact 1 ms interrupt
    IFS0bits.T1IF = 0;
    IEC0bits.T1IE = 1;
    T1CONbits.TON = 1;
}

static uint32_t get_millis(void) {
    uint32_t ms;
    IEC0bits.T1IE = 0;          // brief pause so 32-bit read cannot tear mid-interrupt
    ms = g_millis;
    IEC0bits.T1IE = 1;
    return ms;
}

// ===================== LED & DRIVER HELPERS =====================
static void clear_leds(void) {
    writeLEDNum(LED_GREEN,  false);
    writeLEDNum(LED_YELLOW, false);
    writeLEDNum(LED_RED,    false);
}

static void show_verdict_led(LedVerdict v) {
    writeLEDNum(LED_GREEN,  v == VERDICT_GREEN);
    writeLEDNum(LED_YELLOW, v == VERDICT_YELLOW);
    writeLEDNum(LED_RED,    v == VERDICT_RED);
}

// replace the body of these 3 wrappers with Nick's and Owen's final driver calls
static float read_hr_sensor(void) {
    // return (float)getHeartBeat();
    return 70.0f;
}

static float read_temp_sensor(void) {
    // return (float)readThermistor();
    return 512.0f;
}

static void display_question(const char *text) {
    (void)text;
    // call Owen's lcd print function here to display the current question
}

// ===================== MAIN POLYGRAPH FLOW =====================
int main(void) {
    LieDetector ld;
    uint16_t raw_gsr = 0;
    uint32_t now_ms;
    uint32_t last_sample_ms;
    uint8_t q;
    LedVerdict verdict;

    CLKDIVbits.RCDIV = 0;       // 16 mhz fcy
    AD1PCFG = 0xFFFF;           // start all pins digital; analog drivers clear their own bit

    init_timer1_ms();
    InitPushButton();
    InitLED();
    initGSR();
    // InitThermistor();
    // initLCD();
    // InitHeartBeat();

    ld_init(&ld);
    clear_leds();

    // ---------- PHASE 1: BASELINE CALIBRATION & PACE LEARNING ----------
    for (q = 0; q < NUM_BASELINE_Q; q++) {
        display_question(BASELINE_QUESTIONS[q]);
        now_ms = get_millis();
        ld_start_baseline_question(&ld, now_ms);
        last_sample_ms = now_ms;

        while (1) {
            now_ms = get_millis();

            if ((now_ms - last_sample_ms) >= SAMPLE_PERIOD_MS) {
                last_sample_ms = now_ms;
                getGSR(&raw_gsr);
                ld_update_baseline(&ld, (float)raw_gsr, read_hr_sensor(), read_temp_sensor());
            }

            // operator presses button to advance to the next baseline question
            if (ReadPushButtonDebounced(BTN_ADVANCE, now_ms, DEBOUNCE_MS)) {
                ld_end_baseline_question(&ld, now_ms);
                break;
            }
        }
    }

    // lock in baselines, max expected spikes, and adaptive thermistor delay
    ld_finish_baseline(&ld);

    // ---------- PHASE 2 & 3: POLYGRAPH QUESTIONS & LIVE LATCHING ----------
    while (1) {
        for (q = 0; q < NUM_POLYGRAPH_Q; q++) {
            display_question(POLYGRAPH_QUESTIONS[q]);
            now_ms = get_millis();
            ld_start_question(&ld, now_ms);
            show_verdict_led(VERDICT_GREEN);
            last_sample_ms = now_ms;

            while (1) {
                now_ms = get_millis();

                if ((now_ms - last_sample_ms) >= SAMPLE_PERIOD_MS) {
                    last_sample_ms = now_ms;
                    getGSR(&raw_gsr);
                    verdict = ld_process_question(&ld, (float)raw_gsr, read_hr_sensor(), read_temp_sensor(), now_ms);
                    show_verdict_led(verdict);
                }

                // operator advances once subject answers and final led is observed
                if (ReadPushButtonDebounced(BTN_ADVANCE, now_ms, DEBOUNCE_MS)) {
                    ld_finish_question(&ld);
                    clear_leds();
                    break;
                }
            }
        }
    }

    return 0;
}