/*
 * File:   gsr.c
 * Author: aaldana
 *
 * Created on December 1, 2026, 4:01 PM
 */


#include "xc.h"
#include "gsr.h"

#ifndef FCY
#define FCY 16000000UL          // make sure fcy is set for the delay function
#endif
#include <libpic30.h>
#include <stddef.h>

void initGSR(void) {
    TRISAbits.TRISA0 = 1;       // set pin 2 (ra0 / an0) as an input
    AD1PCFGbits.PCFG0 = 0;      // only turn an0 to analog so we dont mess up other pins

    AD1CON1 = 0x00E0;           // basic 10-bit adc mode with auto convert
    AD1CON2 = 0x0000;           // use 3.3v and gnd as the voltage range
    AD1CON3 = 0x1F0F;           // slow sample time so the reading settles
    AD1CSSL = 0x0000;
    AD1CON1bits.ADON = 1;       // turn the adc on
}

void getGSR(uint16_t *value) {
    if (value == NULL) {        // skip if nothing was passed in
        return;
    }

    AD1CHS = 0;                 // pick channel 0 (ra0) every time in case another sensor used the adc
    __delay_us(20);             // short wait so the adc settles after switching pins
    AD1CON1bits.SAMP = 1;       // start reading
    while (!AD1CON1bits.DONE);  // wait until the reading is done
    AD1CON1bits.DONE = 0;

    *value = ADC1BUF0;          // save the raw 0 to 1023 number
}