/* 
 * File:   pushButton_led.h
 * Author: gpres
 *
 */

#ifndef PUSHBUTTON_LED_H
#define	PUSHBUTTON_LED_H

#ifdef	__cplusplus
extern "C" {
#endif




#ifdef	__cplusplus
}
#endif



#include <xc.h>
#include <stdbool.h>

#define BTN_1 1
#define BTN_2 2

// LED 1 -> (RA2), LED 2 -> (RA3), LED 3 -> (RA4)
#define LED_1 1
#define LED_2 2
#define LED_3 3

void InitPushButton(void);
int ReadPushButton(int ButtonNumber);

void InitLED(void);
void writeLED(bool State);

void writeLEDNum(int LEDNumber, bool State);

// returns 1 once per new press after debounce_ms elapses
int ReadPushButtonDebounced(int ButtonNumber, uint32_t now_ms, uint32_t debounce_ms);
#endif	/* PUSHBUTTON_LED_H */