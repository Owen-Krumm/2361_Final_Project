
#include "pushButton_led.h"

void InitPushButton(void) {
    //RB12 (AN12) and RB13 (AN11) as digital
    AD1PCFGbits.PCFG12 = 1;
    AD1PCFGbits.PCFG11 = 1;

    //RB12 and RB13 as inputs
    TRISBbits.TRISB12 = 1;
    TRISBbits.TRISB13 = 1;

    // internal  pull-ups
    CNPU1bits.CN13PUE = 1;
    CNPU1bits.CN14PUE = 1;
}

int ReadPushButton(int ButtonNumber) {
    // Active-low: pressed reads 0 (LOW), unpressed reads 1 (HIGH)
    if (ButtonNumber == BTN_1) {
        return (_RB13 == 0) ? 1 : 0;
    } else if (ButtonNumber == BTN_2) {
        return (_RB12 == 0) ? 1 : 0;
    }
    return 0;
}

void InitLED(void) {
    //RA2 (AN4) and RA3 (AN5) digital
    AD1PCFGbits.PCFG4 = 1;
    AD1PCFGbits.PCFG5 = 1;

    // RA2, RA3, RA4 as output
    TRISAbits.TRISA2 = 0;
    TRISAbits.TRISA3 = 0;
    TRISAbits.TRISA4 = 0;

    //all LEDs off
    _LATA2 = 0;
    _LATA3 = 0;
    _LATA4 = 0;
}

void writeLEDNum(int LEDNumber, bool State) {
    unsigned int val = State ? 1 : 0;

    if (LEDNumber == LED_1) {
        _LATA2 = val;
    } else if (LEDNumber == LED_2) {
        _LATA3 = val;
    } else if (LEDNumber == LED_3) {
        _LATA4 = val;
    }
}

// controls led 1
void writeLED(bool State) {
    _LATA2 = State ? 1 : 0;
}


int ReadPushButtonDebounced(int ButtonNumber, uint32_t now_ms, uint32_t debounce_ms) {
    // Index 0 unused; indices 1 and 2 track BTN_1 and BTN_2 independently
    static uint32_t last_change_ms[3] = {0U, 0U, 0U};
    static int last_raw[3] = {0, 0, 0};
    static int stable_state[3] = {0, 0, 0};
    static int reported_press[3] = {0, 0, 0};

    if (ButtonNumber != BTN_1 && ButtonNumber != BTN_2) {
        return 0;
    }

    int raw = ReadPushButton(ButtonNumber);

    // Restart debounce timer whenever raw pin reading changes
    if (raw != last_raw[ButtonNumber]) {
        last_raw[ButtonNumber] = raw;
        last_change_ms[ButtonNumber] = now_ms;
    }

    // Accept state change only after pin stays steady for at least debounce_ms
    if ((now_ms - last_change_ms[ButtonNumber]) >= debounce_ms) {
        if (stable_state[ButtonNumber] != raw) {
            stable_state[ButtonNumber] = raw;

            // Allow a new press report when button returns to unpressed
            if (stable_state[ButtonNumber] == 0) {
                reported_press[ButtonNumber] = 0;
            }
        }
    }

    // Return 1 once per debounced press event
    if (stable_state[ButtonNumber] == 1 && reported_press[ButtonNumber] == 0) {
        reported_press[ButtonNumber] = 1;
        return 1;
    }

    return 0;
}
