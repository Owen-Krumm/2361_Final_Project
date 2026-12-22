//Owen Krumm's LCD Library
#include <stdio.h>
#include "xc.h"
#include "LCD.h"
#define LCD_CONTRAST 15

void configI2C() {

    I2C1CONbits.I2CEN = 0; // turn off i2c so that we can set the speed
    I2C1BRG = 157;
    _MI2C1IF = 0;
    I2C1CONbits.I2CEN = 1;

}

void delayMs(int ms) {
    int i;
    int j;
    for (i = 0; i < ms; i++) {
        for (j = 0; j < 2000; j++) {
            Nop();
        }
    }
}

void lcd_init() {
    LATBbits.LATB6 = 0; // reset the LCD to wipe any configs or values that are display'ed
    delayMs(100); // wait about 100ms
    LATBbits.LATB6 = 1; //take the LCD out of reset mode to resume operation
    delayMs(100); // wait about 100 ms

    //the following are from the lab background datasheet. Do not touch these they are magical.

    lcd_cmd(0x3a);
    lcd_cmd(0x09);
    lcd_cmd(0x06);
    lcd_cmd(0x1E);
    lcd_cmd(0x39);
    lcd_cmd(0x1B);
    lcd_cmd(0x6E);
    lcd_cmd(0x57);
    lcd_cmd(0x70 | LCD_CONTRAST);
    lcd_cmd(0x38);
    lcd_cmd(0x0F);
    lcd_cmd(0x01); // clear command

}

void lcd_printStr(const char *stringStart) {
     //   Prints the specified string to the display
    //   inputs: how many mS to delay
    //   return: nothing
    while (*stringStart != '\0') {
        lcd_printChar(*stringStart++);
    }
}

void lcd_setCursor(char x, char y) {
    //   Sets the cursor to the specified x and y coordinates on the display
    //   inputs: X and Y coordinates to set the display
    //   return: nothing
    char payload = 0x20 * (y) + x; //0x20*(row) + (column) = 0x25 per lab background
    payload |= 0b10000000; // change db7 to 1 to edit DDRAM
    lcd_cmd(payload);
}

void lcd_printChar(char char2Send) {
    //   Prints the specified character to the display
    //   inputs: Character to send to the display
    //   return: nothing
    _MI2C1IF = 0;
    I2C1CONbits.SEN = 1; // step 1 wait for SEN to fall
    while (I2C1CONbits.SEN != 0) {
        asm("nop");
    }
    //start the transaction
    _MI2C1IF = 0; // step 2 initiate transaction

    //send the target device address
    I2C1TRN = 0x078; // 0x3c shifted one to the right to get 1 for the RW bit.  This sends the address frame
    while (I2C1STATbits.TRSTAT != 0 || !_MI2C1IF == 1) { // wait for transaction to finish
        asm("nop");
    }
    _MI2C1IF = 0;
    //send the control byte
    I2C1TRN = 0x40; // step 4 // This will send the data byte
    while (I2C1STATbits.TRSTAT != 0 || !_MI2C1IF == 1) { // step 5]
        asm("nop");
    }
    _MI2C1IF = 0;
    //send the data byte

    I2C1TRN = char2Send; // send 'char'
    // I2C1TRN = 0x40;
    while (I2C1STATbits.TRSTAT != 0 || !_MI2C1IF == 1) {
        asm("nop");
    }
    _MI2C1IF = 0;

    //initiate the stop condition
    I2C1CONbits.PEN = 1; // step 8
    //wait for stop to clear
    while (I2C1STATbits.TRSTAT != 0 || !_MI2C1IF == 1) { // step 9
        asm("nop");
    }
}

void lcd_cmd(char cmd2Send) {
    //   Sends the specified command to the display
    //   inputs: Command to send to the display
    //   return: nothing
    _MI2C1IF = 0;
    I2C1CONbits.SEN = 1; // step 1 wait for SEN to fall
    while (I2C1CONbits.SEN != 0) {
        asm("nop");
    }
    //start the transaction
    _MI2C1IF = 0; // step 2 initiate transaction

    //send the target device address
    I2C1TRN = 0x078; // 0x3c shifted one to the right to get 1 for the RW bit.  This sends the address frame
    while (I2C1STATbits.TRSTAT != 0 || !_MI2C1IF == 1) { // wait for transaction to finish
        asm("nop");
    }
    _MI2C1IF = 0;
    //send the control byte
    I2C1TRN = 0x00; // step 4 // This will send the first control byte no need to shift for RW
    while (I2C1STATbits.TRSTAT != 0 || !_MI2C1IF == 1) { // step 5]
        asm("nop");
    }
    _MI2C1IF = 0;
    //send the data byte

    I2C1TRN = cmd2Send; // send the command byte
    // I2C1TRN = 0x40;
    while (I2C1STATbits.TRSTAT != 0 || !_MI2C1IF == 1) {
        asm("nop");
    }
    _MI2C1IF = 0;

    //initiate the stop condition
    I2C1CONbits.PEN = 1; // step 8
    //wait for stop to clear
    while (I2C1STATbits.TRSTAT != 0 || !_MI2C1IF == 1) { // step 9
        asm("nop");
    }

}

void writeDisplay(int GSR, int thermistor, int heartbeat) {
    int offset = 0;
    lcd_setCursor(0, 0);
    char lcdString[9];
    sprintf(lcdString, "%-8d", GSR);
    for (int i = 0; i < 8; i++) { // for each position on the screen
        lcd_printChar(lcdString[offset + i]); // print char at array offset plus our position in the loop
    }

    lcd_setCursor(0, 1);
    
    sprintf(lcdString, "%-8d", thermistor);
    for (int i = 0; i < 8; i++) { // for each position on the screen
        lcd_printChar(lcdString[offset + i]); // print char at array offset plus our position in the loop
    }

    lcd_setCursor(0, 2);
    
    sprintf(lcdString, "%-8d", heartbeat);
    for (int i = 0; i < 8; i++) { // for each position on the screen
        lcd_printChar(lcdString[offset + i]); // print char at array offset plus our position in the loop
    }

}


